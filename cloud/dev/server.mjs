// Local test server for the twin page, without wrangler or a Cloudflare
// account. Serves cloud/public and runs the real functions/api/pose.js
// against an in-memory SQLite database that stands in for D1.
//
//   node cloud/dev/server.mjs [--port 8095] [--demo]
//
// --demo plays a fake ESP32 that POSTs a moving pose 4 times a second.
// Needs Node 22.5 or newer (node:sqlite).
import { createServer } from "node:http";
import { readFile } from "node:fs/promises";
import { DatabaseSync } from "node:sqlite";
import { extname, join, normalize } from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const root = fileURLToPath(new URL("..", import.meta.url));
const args = process.argv.slice(2);
const port = Number(args[args.indexOf("--port") + 1]) || 8095;
const demo = args.includes("--demo");

const api = await import(pathToFileURL(join(root, "functions/api/pose.js")).href);

// The small part of the D1 API that pose.js uses.
const sqlite = new DatabaseSync(":memory:");
const DB = {
  prepare(sql) {
    let params = [];
    const stmt = {
      bind(...p) { params = p; return stmt; },
      async run() { sqlite.prepare(sql).run(...params); return { success: true }; },
      async first() { return sqlite.prepare(sql).get(...params) ?? null; },
    };
    return stmt;
  },
};
const env = { DB, DEVICE_TOKEN: "dev-token" };

const types = { ".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
  ".css": "text/css", ".svg": "image/svg+xml", ".json": "application/json" };

createServer(async (req, res) => {
  const url = new URL(req.url, "http://localhost");
  if (url.pathname === "/api/pose") {
    const chunks = [];
    for await (const c of req) chunks.push(c);
    const request = new Request(url, {
      method: req.method, headers: req.headers,
      body: ["GET", "HEAD"].includes(req.method) ? undefined : Buffer.concat(chunks),
    });
    const handler = req.method === "POST" ? api.onRequestPost : req.method === "GET" ? api.onRequestGet : null;
    const out = handler ? await handler({ request, env }) : new Response("method not allowed", { status: 405 });
    res.writeHead(out.status, Object.fromEntries(out.headers));
    res.end(Buffer.from(await out.arrayBuffer()));
    return;
  }
  const rel = normalize(url.pathname === "/" ? "index.html" : url.pathname.slice(1));
  if (rel.startsWith("..")) { res.writeHead(403).end(); return; }
  try {
    const body = await readFile(join(root, "public", rel));
    res.writeHead(200, { "Content-Type": types[extname(rel)] ?? "application/octet-stream" });
    res.end(body);
  } catch {
    res.writeHead(404).end("not found");
  }
}).listen(port, () => {
  console.log(`twin page on http://localhost:${port}  (device token: ${env.DEVICE_TOKEN})`);
  if (demo) startDemo();
});

// Fake ESP32: sweeps every joint inside its limits, same body as CloudReporter.
function startDemo() {
  const t0 = Date.now();
  const rad = (d) => (d * Math.PI) / 180;
  const r1 = (v) => Math.round(v * 10) / 10;
  setInterval(async () => {
    const t = (Date.now() - t0) / 1000;
    const q = [50 * Math.sin(t * 0.5), 67 + 30 * Math.sin(t * 0.7), 28 + 18 * Math.sin(t * 0.9 + 1), 40 * Math.sin(t * 0.6)];
    const r = 140 * Math.cos(rad(q[1])) + 155 * Math.cos(rad(q[2]));
    const z = 140 * Math.sin(rad(q[1])) - 155 * Math.sin(rad(q[2])) - 85; // gripper TCP
    const body = { q: q.map(r1), x: r1(r * Math.cos(rad(q[0]))), y: r1(r * Math.sin(rad(q[0]))), z: r1(z), uptime_ms: Date.now() - t0 };
    await fetch(`http://localhost:${port}/api/pose`, {
      method: "POST",
      headers: { "Content-Type": "application/json", "X-Device-Token": env.DEVICE_TOKEN },
      body: JSON.stringify(body),
    }).catch(() => {});
  }, 250);
}
