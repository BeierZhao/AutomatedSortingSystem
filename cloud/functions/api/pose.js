// /api/pose on Cloudflare Pages.
//
//   POST  from the ESP32 (arm4dof build, src/arm4dof/CloudReporter.cpp):
//         {"q":[base,shoulder,elbow,wrist], "x":..,"y":..,"z":.., "uptime_ms":..}
//         Header X-Device-Token must equal the DEVICE_TOKEN variable when
//         that variable is set.
//   GET   from the twin page: the latest pose, plus server_time so the page
//         can tell how old it is without trusting the viewer's clock.
//
// Bindings (Pages project > Settings > Bindings): D1 database as "DB".
// Only one row is kept (id = 1): this is a live view, not a history.

const SCHEMA = `CREATE TABLE IF NOT EXISTS pose (
  id INTEGER PRIMARY KEY CHECK (id = 1),
  q TEXT NOT NULL,
  x REAL NOT NULL,
  y REAL NOT NULL,
  z REAL NOT NULL,
  uptime_ms INTEGER,
  updated_at INTEGER NOT NULL
)`;

let schemaReady = false;

async function ensureSchema(db) {
  if (schemaReady) return;
  await db.prepare(SCHEMA).run();
  schemaReady = true;
}

function json(body, status = 200) {
  return new Response(JSON.stringify(body), {
    status,
    headers: { "Content-Type": "application/json", "Cache-Control": "no-store" },
  });
}

const isNum = (v) => typeof v === "number" && Number.isFinite(v);

export async function onRequestGet({ env }) {
  if (!env.DB) return json({ error: "D1 binding DB is missing" }, 500);
  await ensureSchema(env.DB);
  const row = await env.DB.prepare(
    "SELECT q, x, y, z, uptime_ms, updated_at FROM pose WHERE id = 1",
  ).first();
  const server_time = Date.now();
  if (!row) return json({ pose: null, server_time });
  return json({
    pose: {
      q: JSON.parse(row.q),
      x: row.x,
      y: row.y,
      z: row.z,
      uptime_ms: row.uptime_ms,
      updated_at: row.updated_at,
    },
    server_time,
  });
}

export async function onRequestPost({ request, env }) {
  if (!env.DB) return json({ error: "D1 binding DB is missing" }, 500);
  if (env.DEVICE_TOKEN && request.headers.get("X-Device-Token") !== env.DEVICE_TOKEN) {
    return json({ error: "bad token" }, 401);
  }
  let b;
  try {
    b = await request.json();
  } catch {
    return json({ error: "body is not JSON" }, 400);
  }
  if (!b || !Array.isArray(b.q) || b.q.length !== 4 || !b.q.every(isNum) ||
      !isNum(b.x) || !isNum(b.y) || !isNum(b.z)) {
    return json({ error: "need q (4 numbers), x, y, z" }, 400);
  }
  const uptime = isNum(b.uptime_ms) ? Math.round(b.uptime_ms) : null;

  await ensureSchema(env.DB);
  await env.DB.prepare(
    `INSERT INTO pose (id, q, x, y, z, uptime_ms, updated_at) VALUES (1, ?, ?, ?, ?, ?, ?)
     ON CONFLICT(id) DO UPDATE SET q = excluded.q, x = excluded.x, y = excluded.y,
       z = excluded.z, uptime_ms = excluded.uptime_ms, updated_at = excluded.updated_at`,
  ).bind(JSON.stringify(b.q), b.x, b.y, b.z, uptime, Date.now()).run();
  return json({ ok: true });
}
