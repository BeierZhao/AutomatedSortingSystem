// Arm controller serial panel: monitoring, simple control and network
// configuration over the serial console of the ESP32 firmware.
//
// The panel polls "INFO" twice a second. The firmware answers with one
// line "#INFO:{json}" (controller/src/common/HmiCommands.cpp).

const POLL_MS = 500;
const JOINT_NAMES = ['1 Base', '2 Shoulder', '3 Elbow', '4 Wrist'];

const params = new URLSearchParams(location.search);
const demo = params.has('demo');
// ?demo simulates the 4-DOF build, ?demo=sorting the sorting build.
const serial = demo ? new DemoSerial(params.get('demo') === 'sorting' ? 'sorting' : 'arm4dof') : new SerialManager();

const $ = (id) => document.getElementById(id);
let info = null;          // last INFO object
let pollTimer = null;
let lastInfoAt = 0;
let cfgDirty = false;     // the user is editing the configuration fields
let epDirty = false;      // the user is editing the SCADA endpoint fields
let prmDirty = false;     // the user is editing the engineering parameters

// ---------------- Serial log ----------------

function log(text, kind) {
    const out = $('terminal-output');
    const line = document.createElement('div');
    line.className = 'log-' + kind;
    line.textContent = `${new Date().toLocaleTimeString()}  ${text}`;
    out.appendChild(line);
    while (out.childElementCount > 500) out.removeChild(out.firstChild);
    out.scrollTop = out.scrollHeight;
}

function send(cmd) {
    return serial.send(cmd);
}

// ---------------- Rendering ----------------

function setBadge(el, text, kind) {
    el.textContent = text;
    el.className = 'badge badge-' + kind;
}

function fmt(v) {
    return typeof v === 'number' ? v.toFixed(1) : '--';
}

function render() {
    const live = serial.isConnected && info && Date.now() - lastInfoAt < 3 * POLL_MS + 500;
    if (!serial.isConnected) {
        setBadge($('badge-conn'), 'Disconnected', 'secondary');
    } else if (live) {
        setBadge($('badge-conn'), demo ? 'Demo' : 'Connected', 'success');
    } else {
        setBadge($('badge-conn'), 'No answer from board', 'warning');
    }
    if (!info) return;

    $('app-name').textContent = info.app + (demo ? ' (demo data)' : '');

    const statusKind = { idle: 'success', stop: 'secondary', manual: 'warning' }[info.status] || 'info';
    // Sorting build: mode, sequence counters and latched alarms.
    const seq = info.sequence;
    $('v-mode').textContent = (info.mode || info.status || '--').toUpperCase() + (info.recovering ? ' (recovering)' : '');
    const alarms = seq ? [...seq.alarms] : [];
    if (info.alarm) alarms.unshift('Obstacle detected');
    $('v-alarms').textContent = alarms.length ? 'Alarm: ' + alarms.join(', ') : 'No active alarm.';
    $('v-alarms').classList.toggle('active', alarms.length > 0);
    $('sequence-block').hidden = !seq;
    $('btn-start').hidden = !seq;
    if (seq) {
        $('v-part').textContent = info.part_present ? 'Present' : 'None';
        $('v-conv').textContent = info.conveyor_moving ? 'Running' : 'Stopped';
        $('v-sorted').textContent = `${seq.sorted} / ${seq.manual_parts}`;
        $('v-last-part').textContent = seq.last_part || '--';
        $('btn-start').disabled = !serial.isConnected || info.mode !== 'idle' || seq.busy;
        $('jog-hint').textContent = 'Serial moves and GRIP work in IDLE only (STOP: nothing moves). They are refused while a command is running.';
    } else {
        $('run-hint').textContent = 'Permit ON: STOP -> IDLE. Permit OFF or the obstacle alarm: STOP.';
    }
    setBadge($('badge-status'), info.status, statusKind);
    $('v-permit').textContent = info.permit ? 'ON' : 'OFF';
    $('v-permit').style.color = info.permit ? 'var(--accent-green)' : 'var(--text-secondary)';
    $('v-moving').textContent = info.moving ? 'Moving' : 'At target';
    $('v-manual').textContent = info.manual ? 'Joystick' : 'HMI / auto';

    // Obstacle sensor (both builds; older firmware may not send it).
    const hasSensor = 'distance' in info;
    $('tile-distance').hidden = !hasSensor;
    if (hasSensor) {
        const d = $('v-distance');
        d.textContent = info.distance < 0 ? 'Nothing in range' : `${info.distance} mm`;
        d.classList.toggle('small', info.distance < 0);
        d.style.color = info.alarm ? 'var(--accent-red)' : '';
        if (info.alarm) d.textContent += '  ALARM';
    }

    $('v-x').textContent = fmt(info.x);
    $('v-y').textContent = fmt(info.y);
    $('v-z').textContent = fmt(info.z);
    info.joints.forEach((q, i) => { $(`v-j${i + 1}`).textContent = fmt(q); });
    info.limits.forEach((lim, i) => {
        $(`jr-range-${i}`).textContent = `${lim[0]} to ${lim[1]}`;
        const input = $(`jr-in-${i}`);
        if (document.activeElement !== input && !input.dataset.edited) input.value = info.target[i];
    });

    // Joystick readings (both builds; older firmware may not send them).
    const js = info.joystick;
    $('joystick-block').hidden = !js;
    if (js) {
        $('v-joy-x').textContent = js.x.toFixed(2);
        $('v-joy-y').textContent = js.y.toFixed(2);
        $('v-joy-rawx').textContent = js.raw_x;
        $('v-joy-rawy').textContent = js.raw_y;
        $('v-joy-cx').textContent = js.centre_x;
        $('v-joy-cy').textContent = js.centre_y;
        setBadge($('badge-sw'), js.sw ? 'SW pressed' : 'SW released', js.sw ? 'warning' : 'secondary');
        // World X (forward) is drawn upward, world Y (side) to the right.
        const dot = $('joy-dot');
        dot.style.left = `${50 + 42 * js.y}%`;
        dot.style.top = `${50 - 42 * js.x}%`;
        dot.style.backgroundColor = js.x || js.y ? 'var(--accent-cyan)' : 'var(--text-muted)';
    }

    // The gripper exists only in the sorting build.
    const g = info.gripper;
    $('gripper-card').hidden = !g;
    if (g) {
        const kind = { open: 'success', closed: 'info', moving: 'warning', off: 'secondary' }[g.state] || 'secondary';
        setBadge($('badge-grip'), g.attached === false ? 'not attached' : g.state, g.attached === false ? 'danger' : kind);
        $('v-grip-angle').textContent = fmt(g.angle);
        $('v-grip-target').textContent = fmt(g.target);
        $('v-grip-tcp').textContent = fmt(g.tcp_z);
        $('grip-range').textContent = `${g.min} to ${g.max}`;
        const slider = $('rng-grip');
        slider.min = g.min;
        slider.max = g.max;
        const input = $('in-grip');
        if (document.activeElement !== input && !input.dataset.edited) input.value = g.target;
        if (document.activeElement !== slider) slider.value = g.target;
    }

    // The conveyor exists only in the sorting build.
    const hasConv = 'conveyor_moving' in info;
    $('conveyor-card').hidden = !hasConv;
    if (hasConv) {
        setBadge($('badge-conv'), info.conveyor_moving ? 'running' : 'stopped', info.conveyor_moving ? 'warning' : 'secondary');
        const jogOk = serial.isConnected && info.mode === 'idle' && !info.conveyor_moving && !info.moving;
        $('btn-conv-fwd').disabled = !jogOk;
        $('btn-conv-back').disabled = !jogOk;
    }

    const w = info.wifi;
    setBadge($('badge-wifi'), w.connected ? 'Wi-Fi connected' : 'Wi-Fi not connected', w.connected ? 'success' : 'danger');
    $('v-ssid').textContent = w.ssid || '--';
    $('v-ip').textContent = w.connected ? w.ip : '--';
    $('v-rssi').textContent = w.connected ? `${w.rssi} dBm` : '--';
    $('v-gw').textContent = `${w.gwhost}:${w.gwport}`;

    // Engineering parameters exist only in the sorting build.
    const prm = info.params;
    $('params-card').hidden = !prm;
    $('vision-block').hidden = !prm;
    if (prm) {
        $('badge-prm-baud').hidden = prm.baud === prm.baud_active;
        if (!prmDirty) fillParams();
    }

    if (!cfgDirty) fillConfig();

    // The sorting result report (2.3) exists only in the sorting build.
    const hasResult = hasResultPath();
    $('ep-result-block').hidden = !hasResult;
    $('btn-ep-test').hidden = !hasResult;
    if (!epDirty) fillEndpoints();
    updateUrlPreview();
}

function hasResultPath() {
    return !!info && info.app === 'sorting' && typeof info.cfg.srpath === 'string';
}

function fillEndpoints() {
    if (!info) return;
    $('cfg-gwhost').value = info.cfg.gwhost;
    $('cfg-gwport').value = info.cfg.gwport;
    if (typeof info.cfg.stpath !== 'string') return;
    $('ep-status').value = info.cfg.stpath;
    $('ep-alarm').value = info.cfg.alpath;
    if (hasResultPath()) $('ep-result').value = info.cfg.srpath;
}

// Full URLs the reports would go to, with the host and port being edited.
function updateUrlPreview() {
    const host = $('cfg-gwhost').value.trim() || (info ? info.cfg.gwhost : '');
    const port = $('cfg-gwport').value || (info ? info.cfg.gwport : '');
    const base = `http://${host}:${port}`;
    $('ep-status-url').textContent = base + $('ep-status').value.trim();
    $('ep-alarm-url').textContent = base + $('ep-alarm').value.trim();
    $('ep-result-url').textContent = base + $('ep-result').value.trim();
}

// Same rule as the firmware (src/common/Settings.cpp).
function checkPath(path, name) {
    if (!path.startsWith('/')) return `${name} must start with /.`;
    if (path.length > 100) return `${name} must be at most 100 characters.`;
    if (!/^[\x21-\x7e]+$/.test(path)) return `${name} must not contain spaces or special characters.`;
    return null;
}

function fillParams() {
    const p = info && info.params;
    if (!p) return;
    $('prm-gopen').value = p.grip_open;
    $('prm-gclose').value = p.grip_closed;
    p.limits.forEach((lim, i) => {
        $(`prm-lmin-${i}`).value = lim[0];
        $(`prm-lmax-${i}`).value = lim[1];
    });
    p.home.forEach((q, i) => { $(`prm-home-${i}`).value = q; });
    $('prm-approach').value = p.approach;
    $('prm-feed').value = p.feed_max;
    $('prm-vhost').value = p.vhost;
    $('prm-vport').value = p.vport;
    $('prm-vpath').value = p.vpath;
    $('prm-vtimeout').value = p.vtimeout;
    $('prm-baud').value = String(p.baud);
}

function fillConfig() {
    if (!info) return;
    $('cfg-ssid').value = info.cfg.ssid;
    $('cfg-pass').value = '';
    $('cfg-pass').placeholder = info.cfg.pass_set ? 'stored, leave blank to keep' : 'none stored (open network)';
}

function setConnectedUi(connected) {
    document.querySelectorAll('.need-conn').forEach((b) => { b.disabled = !connected; });
    $('btn-connect').textContent = connected ? 'Disconnect' : 'Connect serial';
    $('btn-connect').className = connected ? 'btn btn-secondary' : 'btn btn-primary';
}

// ---------------- Serial events ----------------

serial.onConnect = () => {
    log(demo ? 'Demo mode: no board, simulated answers.' : 'Serial port open.', 'system');
    setConnectedUi(true);
    pollTimer = setInterval(() => { send('INFO'); render(); }, POLL_MS);
    send('INFO');
};

serial.onDisconnect = () => {
    clearInterval(pollTimer);
    log('Serial port closed.', 'system');
    setConnectedUi(false);
    render();
};

serial.onError = (err) => log(err.message || String(err), 'error');

serial.onTx = (cmd) => {
    if (cmd === 'INFO' && !$('chk-show-poll').checked) return;
    // Never show a password in the log.
    log('> ' + cmd.replace(/^(SET\s+PASS)\s.*$/i, '$1 ********'), 'tx');
};

serial.onLine = (line) => {
    if (line.startsWith('#INFO:')) {
        try {
            info = JSON.parse(line.slice(6));
            lastInfoAt = Date.now();
            render();
        } catch (e) {
            // A line cut by a log message from another task: wait for the next one.
        }
        if ($('chk-show-poll').checked) log(line, 'rx');
        return;
    }
    let kind = 'rx';
    if (line.includes('[Nano OK]') || line.startsWith('#CFG:OK') || line.startsWith('#J:OK') ||
        line.startsWith('#SR:OK') || line.startsWith('#GR:OK') || line.startsWith('#PRM:OK') ||
        line.startsWith('#ST:OK') || line.startsWith('#CV:OK') || line === '#CV:DONE') kind = 'success';
    if (line.includes('IK FAIL') || line.includes('ERR') || line.includes('ERROR') ||
        line.includes('Unknown command') || line.includes('Format error')) kind = 'error';
    log(line, kind);
    if (line.startsWith('#CFG:ERR')) $('cfg-hint').textContent = line.slice(9);
    if (line.startsWith('#PRM:')) $('prm-hint').textContent = line.slice(5);
};

// ---------------- Controls ----------------

$('btn-connect').addEventListener('click', async () => {
    try {
        if (serial.isConnected) {
            await serial.disconnect();
        } else {
            await serial.connect(parseInt($('sel-baud').value, 10));
        }
    } catch (err) {
        // The user closing the port chooser is not an error worth showing.
        if (err.name !== 'NotFoundError') log(err.message, 'error');
    }
});

$('btn-permit-on').addEventListener('click', () => send('PERMIT 1'));
$('btn-permit-off').addEventListener('click', () => send('PERMIT 0'));
$('btn-home').addEventListener('click', () => send('HOME'));
$('btn-stop').addEventListener('click', () => send('STOP'));
$('btn-start').addEventListener('click', () => send('START'));

$('btn-xyz').addEventListener('click', () => {
    const v = ['in-x', 'in-y', 'in-z'].map((id) => parseFloat($(id).value));
    if (v.some(Number.isNaN)) {
        log('X, Y and Z must be numbers.', 'error');
        return;
    }
    send(`XYZ ${v[0]} ${v[1]} ${v[2]}`);
});

$('btn-xyz-copy').addEventListener('click', () => {
    if (!info) return;
    $('in-x').value = info.x;
    $('in-y').value = info.y;
    $('in-z').value = info.z;
});

// One row per joint: name, range, target field, Go, and step buttons.
JOINT_NAMES.forEach((name, i) => {
    const row = document.createElement('div');
    row.className = 'row';
    row.innerHTML = `
        <span class="joint-name">${name}<br><span class="joint-range" id="jr-range-${i}">--</span></span>
        <button class="btn btn-secondary btn-jog need-conn" data-dir="-1" aria-label="${name} minus">&minus;</button>
        <input id="jr-in-${i}" class="field num" type="number" step="1" aria-label="${name} angle">
        <button class="btn btn-secondary btn-jog need-conn" data-dir="1" aria-label="${name} plus">+</button>
        <button class="btn btn-primary need-conn" data-go="1">Go</button>`;
    const input = row.querySelector('input');
    const go = (angle) => {
        if (Number.isNaN(angle)) return;
        delete input.dataset.edited;
        input.value = angle;
        send(`J ${i + 1} ${angle}`);
    };
    input.addEventListener('input', () => { input.dataset.edited = '1'; });
    input.addEventListener('keydown', (e) => { if (e.key === 'Enter') go(parseFloat(input.value)); });
    row.querySelector('[data-go]').addEventListener('click', () => go(parseFloat(input.value)));
    row.querySelectorAll('[data-dir]').forEach((b) => b.addEventListener('click', () => {
        if (!info) return;
        const step = parseFloat($('sel-step').value) * parseFloat(b.dataset.dir);
        const [lo, hi] = info.limits[i];
        go(Math.min(hi, Math.max(lo, +(info.target[i] + step).toFixed(1))));
    }));
    $('joint-rows').appendChild(row);
});

// ---------------- Gripper ----------------

function gripTo(angle) {
    if (Number.isNaN(angle)) return;
    const g = info && info.gripper;
    if (g) angle = Math.min(g.max, Math.max(g.min, angle));
    const input = $('in-grip');
    delete input.dataset.edited;
    input.value = angle;
    send(`GRIP ${angle}`);
}

$('btn-grip-open').addEventListener('click', () => send('GRIP OPEN'));
$('btn-grip-close').addEventListener('click', () => send('GRIP CLOSE'));
$('btn-grip-off').addEventListener('click', () => send('GRIP OFF'));
$('btn-grip-go').addEventListener('click', () => gripTo(parseFloat($('in-grip').value)));
$('in-grip').addEventListener('input', () => { $('in-grip').dataset.edited = '1'; });
$('in-grip').addEventListener('keydown', (e) => { if (e.key === 'Enter') gripTo(parseFloat($('in-grip').value)); });
[['btn-grip-minus', -1], ['btn-grip-plus', 1]].forEach(([id, dir]) => {
    $(id).addEventListener('click', () => {
        if (!info || !info.gripper) return;
        gripTo(+(info.gripper.target + dir * parseFloat($('sel-step').value)).toFixed(1));
    });
});
// Sent on release only, so dragging does not flood the serial line.
$('rng-grip').addEventListener('change', () => gripTo(parseFloat($('rng-grip').value)));

// ---------------- Conveyor ----------------

const CONV_MAX_MM = 470;  // sorting::kConveyorMaxDistanceMm

function convJog(dir) {
    const custom = $('in-conv').value.trim();
    const mm = custom ? parseInt(custom, 10) : parseInt($('sel-conv-step').value, 10);
    if (!(mm >= 1 && mm <= CONV_MAX_MM)) {
        log(`Conveyor distance must be 1 to ${CONV_MAX_MM} mm.`, 'error');
        return;
    }
    send(`CV ${dir} ${mm}`);
}

$('btn-conv-fwd').addEventListener('click', () => convJog('F'));
$('btn-conv-back').addEventListener('click', () => convJog('B'));
$('btn-conv-stop').addEventListener('click', () => send('CV STOP'));
$('in-conv').addEventListener('keydown', (e) => { if (e.key === 'Enter') convJog('F'); });

// ---------------- Engineering parameters ----------------

JOINT_NAMES.forEach((name, i) => {
    const row = document.createElement('div');
    row.className = 'row';
    row.innerHTML = `
        <span class="joint-name">${name}</span>
        <input id="prm-lmin-${i}" class="field num prm" type="number" step="1" aria-label="${name} min">
        <input id="prm-lmax-${i}" class="field num prm" type="number" step="1" aria-label="${name} max">
        <button class="btn btn-primary need-conn">Save</button>`;
    row.querySelector('button').addEventListener('click', () => {
        const lo = parseFloat($(`prm-lmin-${i}`).value);
        const hi = parseFloat($(`prm-lmax-${i}`).value);
        if (Number.isNaN(lo) || Number.isNaN(hi) || !(lo < hi)) { $('prm-hint').textContent = 'Min must be a number below max.'; return; }
        savePrm(`PRM LIMIT ${i + 1} ${lo} ${hi}`);
    });
    $('prm-limit-rows').appendChild(row);
});

document.addEventListener('input', (e) => { if (e.target.classList.contains('prm')) prmDirty = true; });
document.addEventListener('change', (e) => { if (e.target.classList.contains('prm')) prmDirty = true; });

async function savePrm(...cmds) {
    for (const c of cmds) await send(c);
    prmDirty = false;  // the next INFO shows what the board accepted
}

function num(id) { return parseFloat($(id).value); }

$('btn-prm-grip').addEventListener('click', () => {
    const o = num('prm-gopen'), c = num('prm-gclose');
    if (Number.isNaN(o) || Number.isNaN(c)) { $('prm-hint').textContent = 'Enter both angles.'; return; }
    savePrm(`PRM GRIP ${o} ${c}`);
});
$('btn-prm-home').addEventListener('click', () => {
    const q = [0, 1, 2, 3].map((i) => num(`prm-home-${i}`));
    if (q.some(Number.isNaN)) { $('prm-hint').textContent = 'Enter all four home angles.'; return; }
    savePrm(`PRM HOME ${q.join(' ')}`);
});
$('btn-prm-home-here').addEventListener('click', () => savePrm('PRM HOME HERE'));
$('btn-prm-approach').addEventListener('click', () => savePrm(`PRM APPROACH ${num('prm-approach')}`));
$('btn-prm-feed').addEventListener('click', () => savePrm(`PRM FEED ${num('prm-feed')}`));
$('btn-prm-vision').addEventListener('click', () => {
    const host = $('prm-vhost').value.trim(), path = $('prm-vpath').value.trim();
    if (!host) { $('prm-hint').textContent = 'Enter the vision host.'; return; }
    const err = checkPath(path, 'The vision path');
    if (err) { $('prm-hint').textContent = err; return; }
    savePrm(`PRM VHOST ${host}`, `PRM VPORT ${num('prm-vport')}`, `PRM VPATH ${path}`,
            `PRM VTIMEOUT ${num('prm-vtimeout')}`);
});
$('btn-prm-baud').addEventListener('click', () => {
    const b = $('prm-baud').value;
    if (!confirm(`Store baud rate ${b}? It is used after Reboot; then pick ${b} next to Connect and reconnect.`)) return;
    savePrm(`PRM BAUD ${b}`);
});
$('btn-prm-reload').addEventListener('click', () => { prmDirty = false; fillParams(); });
$('btn-prm-default').addEventListener('click', () => {
    if (confirm('Forget every stored engineering parameter (mechanics, vision, baud) and apply the firmware defaults now?')) savePrm('PRM DEFAULT');
});

// ---------------- Configuration ----------------

['cfg-ssid', 'cfg-pass'].forEach((id) => {
    $(id).addEventListener('input', () => { cfgDirty = true; });
});

$('btn-show-pass').addEventListener('click', () => {
    const field = $('cfg-pass');
    const show = field.type === 'password';
    field.type = show ? 'text' : 'password';
    $('btn-show-pass').textContent = show ? 'Hide' : 'Show';
});

$('btn-reload-cfg').addEventListener('click', () => {
    cfgDirty = false;
    fillConfig();
});

$('btn-save').addEventListener('click', async () => {
    const ssid = $('cfg-ssid').value.trim();
    const pass = $('cfg-pass').value;
    const hint = $('cfg-hint');

    if (!ssid) { hint.textContent = 'Enter the Wi-Fi name.'; return; }
    if (pass && (pass.length < 8 || pass.length > 63)) { hint.textContent = 'The Wi-Fi password must be 8 to 63 characters.'; return; }

    await send(`SET SSID ${ssid}`);
    if (pass) await send(`SET PASS ${pass}`);
    hint.textContent = 'Saved. The board reconnects to the new network now.';
    cfgDirty = false;
});

// ---------------- SCADA endpoints ----------------

['ep-status', 'ep-alarm', 'ep-result'].forEach((id) => {
    $(id).addEventListener('input', () => { epDirty = true; updateUrlPreview(); });
});
['cfg-gwhost', 'cfg-gwport'].forEach((id) => {
    $(id).addEventListener('input', () => { epDirty = true; updateUrlPreview(); });
});

function endpointsSupported() {
    if (info && typeof info.cfg.stpath === 'string') return true;
    $('ep-hint').textContent = 'This firmware has no endpoint settings. Flash a newer build.';
    return false;
}

$('btn-ep-reload').addEventListener('click', () => {
    epDirty = false;
    fillEndpoints();
    updateUrlPreview();
});

$('btn-ep-save').addEventListener('click', async () => {
    if (!endpointsSupported()) return;
    const host = $('cfg-gwhost').value.trim();
    const port = parseInt($('cfg-gwport').value, 10);
    if (!host) { $('ep-hint').textContent = 'Enter the receiver host (IP address of the Ignition PC).'; return; }
    if (!(port >= 1 && port <= 65535)) { $('ep-hint').textContent = 'The receiver port must be 1 to 65535.'; return; }
    const status = $('ep-status').value.trim();
    const alarm = $('ep-alarm').value.trim();
    const withResult = hasResultPath();
    const result = $('ep-result').value.trim();
    const error = checkPath(status, 'The status path') || checkPath(alarm, 'The alarm path') ||
        (withResult ? checkPath(result, 'The sorting result path') : null);
    if (error) { $('ep-hint').textContent = error; return; }

    await send(`SET GWHOST ${host}`);
    await send(`SET GWPORT ${port}`);
    await send(`SET STPATH ${status}`);
    await send(`SET ALPATH ${alarm}`);
    if (withResult) await send(`SET SRPATH ${result}`);
    $('ep-hint').textContent = 'Saved. Reports go to the new receiver now.';
    epDirty = false;
});

$('btn-ep-default').addEventListener('click', async () => {
    if (!endpointsSupported()) return;
    if (!confirm('Forget the stored paths and use the defaults built into the firmware?')) return;
    // An empty value removes the stored path.
    await send('SET STPATH');
    await send('SET ALPATH');
    if (hasResultPath()) await send('SET SRPATH');
    $('ep-hint').textContent = 'Stored paths cleared. The firmware defaults are in use now.';
    epDirty = false;
});

$('btn-ep-test').addEventListener('click', async () => {
    if (!hasResultPath()) return;
    const url = `http://${info.wifi.gwhost}:${info.wifi.gwport}${info.wifi.srpath}`;
    if (!confirm(`Send one sorting result with example values (part 10234, Repo3) to ${url}?\n\n` +
                 'The receiver records it like a real part. If the path is wrong, the board keeps ' +
                 'retrying it and later reports wait behind it until the next reboot.')) return;
    await send('SRTEST');
    $('ep-hint').textContent = `Test result queued for ${url}. Check the receiver and the serial log.`;
});

$('btn-reboot').addEventListener('click', () => {
    if (confirm('Reboot the ESP32? The arm returns to its home pose and the machine to "stop".')) send('REBOOT');
});

// ---------------- Terminal ----------------

function sendTerminal() {
    const input = $('terminal-input');
    if (input.value.trim()) send(input.value);
    input.value = '';
}
$('btn-send').addEventListener('click', sendTerminal);
$('terminal-input').addEventListener('keydown', (e) => { if (e.key === 'Enter') sendTerminal(); });
$('btn-clear').addEventListener('click', () => { $('terminal-output').textContent = ''; });

// ---------------- Start ----------------

setConnectedUi(false);
if (!serial.isSupported()) {
    log('This browser has no Web Serial. Use Google Chrome or Microsoft Edge.', 'error');
    $('btn-connect').disabled = true;
}
if (demo) serial.connect();
