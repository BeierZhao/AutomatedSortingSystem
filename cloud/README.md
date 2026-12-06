# 4-DOF arm cloud twin

A web page on Cloudflare Pages that shows the arm live: the four joint angles,
the TCP and a 3D twin. The ESP32 (`arm` firmware) posts its pose over HTTPS
straight to the page's `/api/pose`. No computer in between and no port
forwarding.

```
ESP32 --HTTPS POST /api/pose--> Pages Function --> D1 (one row: latest pose)
browser --GET /api/pose every 0.5 s--> Pages Function
```

| Path | What |
| --- | --- |
| `public/` | The page: `index.html`, `twin.js` (three.js from a CDN, no build step) |
| `functions/api/pose.js` | POST from the ESP32 (token checked), GET for the page. Creates its table on first use |
| `dev/server.mjs` | Local test server, no Cloudflare needed: `node cloud/dev/server.mjs --demo` (fake ESP32) |

The firmware side is `controller/src/network/CloudReporter.cpp`. It sends at
most 4 reports a second while the joints move and one every 5 s otherwise.
The page counts as offline after 15 s without a report.

## Cloudflare setup (dashboard only)

1. **D1**: Storage & Databases > D1 > Create database, for example `arm-twin`.
   No schema to run: the function creates the table.
2. **Pages**: Workers & Pages > Create > Pages > Connect to Git, pick this
   repository and the branch. Build settings: framework *None*, build command
   empty, **root directory `cloud`**, **build output directory `public`**.
3. **Bindings** (project > Settings > Bindings): D1 database, variable name
   `DB`, the database from step 1.
4. **Token** (project > Settings > Variables and Secrets): secret
   `DEVICE_TOKEN`, any long random string. Without it anyone could post a pose.
5. Redeploy (Deployments > ... > Retry deployment) so 3 and 4 take effect.

## ESP32

In `controller/include/NetConfig.h` (copy of `NetConfig.example.h`, not
committed):

```c
#define NET_CLOUD_URL "https://<project>.pages.dev/api/pose"
#define NET_CLOUD_TOKEN "<the DEVICE_TOKEN value>"
```

Then `pio run -e arm -t upload`. The serial log prints
`Cloud twin: reporting to ...` at boot, and a line when sends fail.

## Free plan limits

Pages Functions share the Workers free quota of 100,000 requests a day. A
moving arm uses up to 14,400 an hour, an open page 7,200 an hour (it stops
polling while its tab is hidden). Static files do not count.

Geometry and joint limits in `twin.js` are copied from
`controller/lib/ArmKinematics/ArmConfig.h` and `ToolHead.h` (gripper): update both if the arm is
re-measured.
