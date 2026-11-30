'use strict';
// Operator HMI page. Everything goes through operator_hmi.py:
//   GET  /api/state?since=<seq>   status, alarms, results, link, new events
//   POST /api/command {action}    permit_on | permit_off | start | conveyor | download_config
//   GET/POST /api/config          position config (recipe) kept on the HMI PC

const POLL_MS = 500;
const RESET_WAIT_MS = 25000;
const STEPS = ['moving conveyor', 'read label', 'generate trajectory', 'pick up', 'place'];

// ------------------------------------------------------------------ texts

const TEXT = {
    en: {
        title: 'Automated Sorting System', subtitle: 'Operator station',
        serverDown: 'Connection to the HMI server lost. Check that operator_hmi.py is still running.',
        tabOperate: 'Operation', tabRecipe: 'Recipe', tabMaint: 'Maintenance', tabHistory: 'History',
        machine: 'Machine', btnReset: 'Reset', btnResetSub: 'run permit on, arm home',
        btnStart: 'Start', btnStartSub: 'automatic sorting', btnStop: 'STOP', btnStopSub: 'Esc key',
        production: 'Production (this shift)', newShift: 'New shift',
        kSorted: 'Sorted', kFailed: 'Not sorted', kUnread: 'Label unreadable', kRate: 'Parts / hour',
        byRepo: 'Parts per repository', lastPart: 'Last part', noParts: 'No parts yet', recent: 'Recent parts',
        colTime: 'Time', colPart: 'Part', colDest: 'Destination', colRepo: 'Repository', colResult: 'Result',
        colOrigin: 'Origin', colName: 'Name', colDestName: 'Destination on label',
        arm: 'Arm', obstacle: 'Obstacle',
        recipeTitle: 'Position config (recipe)',
        recipeNote: 'Positions are in mm in the arm frame. A destination read on the label goes to its repository; an unreadable or unknown destination goes to the repository of "none". The controller accepts a download only in IDLE.',
        dock: 'Part dock (pick position)', repos: 'Repositories', addRepo: '+ Repository',
        dests: 'Destinations', addDest: '+ Destination', discard: 'Discard changes', import: 'Import file',
        export: 'Export file', save: 'Save', saveDownload: 'Save and download to controller',
        conveyor: 'Conveyor', conveyorNote: 'Jog the belt to clear or feed parts. Only in IDLE (press Reset first).',
        distance: 'Distance', backward: '◀ Backward', forward: 'Forward ▶',
        conveyorStop: 'STOP on the Operation tab (or Esc) halts a running jog.',
        connection: 'Connection', ctlAddress: 'Controller address', apply: 'Apply',
        connNote: 'Machine status, alarms and results come only from the reports the controller sends to this PC. Its SCADA receiver (serial panel, Communication card) must point at this PC and port, with the same status, alarm and result paths as listed above.',
        jogNote: 'Arm and joint jogs, gripper and engineering parameters are on the commissioning panels (serial_hmi, http_hmi).',
        events: 'Event log', fAll: 'All', fAlarm: 'Alarms', fStatus: 'Status', fOperator: 'Operator', fResult: 'Parts',
        allResults: 'Sorting results', csv: 'Download CSV', cancel: 'Cancel',

        modeStop: 'STOP', modeIdle: 'READY', modeAuto: 'AUTO', modeManual: 'MANUAL', modeUnknown: 'UNKNOWN',
        detStop: 'Stopped, no run permit', detRecover: 'Recovering: gripper open, arm to home', detIdle: 'Idle, waiting for Start',
        detManual: 'Joystick control', detUnknown: 'No status report yet', lastKnown: 'last known state',
        since: 'since {0}',
        'step_moving conveyor': 'Feeding part', 'step_read label': 'Reading label', 'step_generate trajectory': 'Planning move',
        'step_pick up': 'Picking up', step_place: 'Placing',
        stepShort: ['Feed', 'Read label', 'Plan', 'Pick', 'Place'],

        hintUnknown: 'No status report received yet. Check that the controller is on and that its SCADA receiver points at this PC (Maintenance tab).',
        hintOffline: 'The controller does not answer. Check its power and Wi-Fi. Commands cannot be sent.',
        hintStopAlarm: 'Remove the cause of the alarm, then press Reset. Reset clears the alarms, opens the gripper and moves the arm home.',
        hintStopObstacle: 'Obstacle in front of the gripper: Reset is refused until the area is clear.',
        hintStop: 'Machine stopped. Press Reset: the gripper opens, the arm moves home, then the machine is ready.',
        hintRecover: 'Recovering. Keep clear of the arm.',
        hintIdle: 'Ready. Put parts on the belt and press Start. The machine returns to Ready by itself when the belt runs empty.',
        hintAuto: 'Automatic sorting is running. Press STOP to halt at once.',
        hintManual: 'Manual mode: the arm follows the joystick, a short click opens / closes the gripper. Interlocks are OFF, watch the arm. Long-press the joystick button to leave (the machine goes to STOP).',
        hintBusy: 'Waiting for the controller: {0}',

        linkOnline: 'Controller online', linkOffline: 'Controller offline', linkUnknown: 'Controller ?',
        reportNone: 'No reports yet', reportLast: 'Last report {0}',
        shiftSince: 'Shift started {0}', ok: 'Sorted', bad: 'Not sorted',
        lpPart: 'Part ID', lpDest: 'Destination', lpRepo: 'Repository', lpTime: 'Time',

        confirmResetT: 'Reset the machine?',
        confirmResetX: 'The alarms are cleared, the gripper opens (a part in it drops) and the arm moves to home.\nMake sure nobody is inside the arm\'s reach.',
        confirmShiftT: 'Start a new shift?', confirmShiftX: 'The production counters restart from zero. The result history is kept.',
        confirmDlT: 'Download the recipe?', confirmDlX: 'The controller replaces its position config with this one. It is used from the next part.',
        confirmCvT: 'Move the conveyor?', confirmCvX: 'Belt {0} {1} mm.',
        sent: 'Sent', failed: 'Failed: {0}', busy: 'Busy: {0}', serverError: 'HMI server error: {0}',
        resetSent: 'Reset sent. Recovering...', resetRefused: 'Reset did not bring the machine out of STOP. Is an obstacle alarm still active?',
        startSent: 'Start sent', stopSent: 'STOP sent', cvDone: 'Conveyor move done', dlDone: 'Recipe downloaded to the controller',
        saved: 'Saved on the HMI', recipeDirty: 'Unsaved changes', recipeSaved: 'Saved', recipeSent: 'downloaded {0}',
        recipeNotSent: 'not downloaded yet', recipeNone: 'No recipe saved yet',
        errDock: 'Part dock: X, Y and Z are required', errRepo: '{0}: X, Y and Z are required', errNoRepo: 'At least one repository is required',
        errDestName: 'Destination names must be 1 to 40 characters', errDestDup: 'Destination "{0}" is listed twice', errDestRepo: 'Destination "{0}": choose a repository',
        errNoFallback: 'Tip: no "none" destination, so an unreadable label stops the machine with an alarm.',
        importBad: 'This file is not a position config', cvRange: 'Distance must be 1 to 470 mm',
        kvUrl: 'Address', kvStatusPath: 'Status path', kvAlarmPath: 'Alarm path', kvResultPath: 'Result path', kvRtt: 'Round trip', kvLastOk: 'Last answer', kvError: 'Error', kvReport: 'Last report', kvRecipe: 'Recipe',
        fwd: 'forward', back: 'backward', alarmAck: 'Click to acknowledge',
    },
    zh: {
        title: '自动分拣系统', subtitle: '操作员站',
        serverDown: '与 HMI 服务器的连接已断开，请检查 operator_hmi.py 是否仍在运行。',
        tabOperate: '运行', tabRecipe: '配方', tabMaint: '维护', tabHistory: '记录',
        machine: '设备', btnReset: '复位', btnResetSub: '运行许可，机械臂回原点',
        btnStart: '启动', btnStartSub: '自动分拣', btnStop: '停止', btnStopSub: 'Esc 键',
        production: '产量（本班次）', newShift: '新班次',
        kSorted: '已分拣', kFailed: '未分拣', kUnread: '标签无法识别', kRate: '件 / 小时',
        byRepo: '各料仓件数', lastPart: '最近一件', noParts: '还没有工件', recent: '最近工件',
        colTime: '时间', colPart: '工件', colDest: '目的地', colRepo: '料仓', colResult: '结果',
        colOrigin: '来源地', colName: '名称', colDestName: '标签上的目的地',
        arm: '机械臂', obstacle: '障碍物',
        recipeTitle: '位置配置（配方）',
        recipeNote: '位置单位为 mm（机械臂坐标系）。标签上读到的目的地送往对应料仓；无法识别或未配置的目的地送往 "none" 对应的料仓。控制器只在就绪（IDLE）时接受下载。',
        dock: '取件位（料台）', repos: '料仓', addRepo: '+ 料仓',
        dests: '目的地', addDest: '+ 目的地', discard: '放弃修改', import: '导入文件',
        export: '导出文件', save: '保存', saveDownload: '保存并下载到控制器',
        conveyor: '传送带', conveyorNote: '点动传送带以清理或送料。仅在就绪状态可用（先按复位）。',
        distance: '距离', backward: '◀ 后退', forward: '前进 ▶',
        conveyorStop: '运行页的“停止”（或 Esc）可中止正在进行的点动。',
        connection: '连接', ctlAddress: '控制器地址', apply: '应用',
        connNote: '设备状态、报警和分拣结果只来自控制器发给本机的报告。控制器的 SCADA 接收端（串口面板 Communication 卡片）必须指向本机和此端口，且状态、报警、结果路径与上面列出的一致。',
        jogNote: '机械臂/关节点动、夹爪和工程参数在调试面板上（serial_hmi、http_hmi）。',
        events: '事件记录', fAll: '全部', fAlarm: '报警', fStatus: '状态', fOperator: '操作', fResult: '工件',
        allResults: '分拣结果', csv: '下载 CSV', cancel: '取消',

        modeStop: '停止', modeIdle: '就绪', modeAuto: '自动', modeManual: '手动', modeUnknown: '未知',
        detStop: '已停止，无运行许可', detRecover: '恢复中：夹爪张开，机械臂回原点', detIdle: '空闲，等待启动',
        detManual: '摇杆控制', detUnknown: '尚未收到状态报告', lastKnown: '最后已知状态',
        since: '自 {0}',
        'step_moving conveyor': '送料中', 'step_read label': '读取标签', 'step_generate trajectory': '规划轨迹',
        'step_pick up': '取件', step_place: '放件',
        stepShort: ['送料', '读标签', '规划', '取件', '放件'],

        hintUnknown: '尚未收到状态报告。请检查控制器是否上电，以及其 SCADA 接收端是否指向本机（维护页）。',
        hintOffline: '控制器无应答。请检查电源和 Wi-Fi。目前无法发送命令。',
        hintStopAlarm: '排除报警原因后按“复位”。复位会清除报警、张开夹爪并使机械臂回原点。',
        hintStopObstacle: '夹爪前方有障碍物：在区域清空之前复位会被拒绝。',
        hintStop: '设备已停止。按“复位”：夹爪张开，机械臂回原点，然后设备就绪。',
        hintRecover: '恢复中，请远离机械臂。',
        hintIdle: '就绪。将工件放到传送带上并按“启动”。传送带空了之后设备会自动回到就绪。',
        hintAuto: '自动分拣运行中。按“停止”可立即停机。',
        hintManual: '手动模式：机械臂跟随摇杆，短按切换夹爪开合。联锁已关闭，请注意机械臂。长按摇杆按钮退出（设备进入停止）。',
        hintBusy: '等待控制器应答：{0}',

        linkOnline: '控制器在线', linkOffline: '控制器离线', linkUnknown: '控制器 ?',
        reportNone: '尚无报告', reportLast: '最近报告 {0}',
        shiftSince: '班次开始于 {0}', ok: '已分拣', bad: '未分拣',
        lpPart: '工件号', lpDest: '目的地', lpRepo: '料仓', lpTime: '时间',

        confirmResetT: '复位设备？',
        confirmResetX: '报警将被清除，夹爪张开（夹着的工件会掉落），机械臂回到原点。\n请确认机械臂活动范围内无人。',
        confirmShiftT: '开始新班次？', confirmShiftX: '产量计数从零开始，历史记录保留。',
        confirmDlT: '下载配方？', confirmDlX: '控制器将用此配置替换当前位置配置，从下一件开始生效。',
        confirmCvT: '移动传送带？', confirmCvX: '传送带{0} {1} mm。',
        sent: '已发送', failed: '失败：{0}', busy: '忙：{0}', serverError: 'HMI 服务器错误：{0}',
        resetSent: '复位已发送，恢复中...', resetRefused: '复位后设备仍处于停止。障碍物报警是否仍然有效？',
        startSent: '启动已发送', stopSent: '停止已发送', cvDone: '传送带移动完成', dlDone: '配方已下载到控制器',
        saved: '已保存到 HMI', recipeDirty: '有未保存的修改', recipeSaved: '已保存', recipeSent: '于 {0} 下载',
        recipeNotSent: '尚未下载', recipeNone: '尚未保存配方',
        errDock: '取件位：需要填写 X、Y、Z', errRepo: '{0}：需要填写 X、Y、Z', errNoRepo: '至少需要一个料仓',
        errDestName: '目的地名称长度须为 1 到 40 个字符', errDestDup: '目的地 "{0}" 重复', errDestRepo: '目的地 "{0}"：请选择料仓',
        errNoFallback: '提示：没有 "none" 目的地，标签无法识别时设备会报警停机。',
        importBad: '该文件不是位置配置', cvRange: '距离须为 1 到 470 mm',
        kvUrl: '地址', kvStatusPath: '状态路径', kvAlarmPath: '报警路径', kvResultPath: '结果路径', kvRtt: '往返时间', kvLastOk: '最近应答', kvError: '错误', kvReport: '最近报告', kvRecipe: '配方',
        fwd: '前进', back: '后退', alarmAck: '点击确认报警',
    },
};

const ALARM_HELP = {
    en: {
        'Obstacle detected': 'Something is in front of the gripper sensor. Clear the area; the alarm clears itself. Then press Reset.',
        'Vision fault': 'No usable answer from the vision phone. Check the phone app and its Wi-Fi. Remove the part from the dock, then Reset.',
        'Part ID unreadable': 'The part ID on the label could not be read. Remove the part, check the label, then Reset.',
        'No repository for destination': 'The destination is not in the recipe and there is no "none" repository. Fix the recipe, Reset, then download it.',
        'Target unreachable': 'The dock or the repository in the recipe is out of the arm\'s reach. Check the recipe positions.',
        'Position config missing': 'The controller has no recipe. Press Reset, then download one from the Recipe tab.',
        'Sequence motion refused': 'The controller refused a move during the sequence. Reset and start again; call maintenance if it repeats.',
    },
    zh: {
        'Obstacle detected': '夹爪传感器前方有物体。清空该区域后报警会自动消除，然后按“复位”。',
        'Vision fault': '视觉手机没有有效应答。检查手机应用及其 Wi-Fi，从料台取走工件后按“复位”。',
        'Part ID unreadable': '标签上的工件号无法识别。取走工件并检查标签，然后按“复位”。',
        'No repository for destination': '目的地不在配方中，且没有 "none" 料仓。修改配方，复位后下载。',
        'Target unreachable': '配方中的料台或料仓位置超出机械臂范围。请检查配方位置。',
        'Position config missing': '控制器没有配方。按“复位”后在配方页下载。',
        'Sequence motion refused': '自动流程中控制器拒绝了一次运动。复位后重新启动；若反复出现请联系维护人员。',
    },
};
const ALARM_NAME_ZH = {
    'Obstacle detected': '检测到障碍物', 'Vision fault': '视觉故障', 'Part ID unreadable': '工件号无法识别',
    'No repository for destination': '目的地无对应料仓', 'Target unreachable': '目标不可达',
    'Position config missing': '缺少位置配置', 'Sequence motion refused': '流程运动被拒绝',
};

let lang = 'en';
try { lang = localStorage.getItem('hmi-lang') || (navigator.language.startsWith('zh') ? 'zh' : 'en'); } catch { /* no storage */ }

function T(key, ...args) {
    let s = TEXT[lang][key] ?? TEXT.en[key] ?? key;
    if (typeof s === 'string') args.forEach((a, i) => { s = s.replace(`{${i}}`, a); });
    return s;
}
function alarmName(m) { return lang === 'zh' && ALARM_NAME_ZH[m] ? `${ALARM_NAME_ZH[m]} (${m})` : m; }

function applyTexts() {
    document.documentElement.lang = lang === 'zh' ? 'zh-CN' : 'en';
    document.querySelectorAll('[data-i18n]').forEach(el => { el.textContent = T(el.dataset.i18n); });
    $('btn-lang').textContent = lang === 'zh' ? 'English' : '中文';
    $('steps').innerHTML = T('stepShort').map(s => `<li>${esc(s)}</li>`).join('');
    if (last) render(last);
    renderEvents();
    renderRecipe();
    if (currentTab === 'history') loadHistory();
}

// ------------------------------------------------------------------ helpers

const $ = id => document.getElementById(id);
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const timeOf = s => (s || '').slice(11, 19);
const parseTime = s => (s ? new Date(s.replace(' ', 'T')).getTime() : NaN);

let clockOffset = 0; // server clock - browser clock, ms
const serverNow = () => Date.now() + clockOffset;

function ago(s) {
    const ms = serverNow() - parseTime(s);
    if (!Number.isFinite(ms)) return '';
    const sec = Math.max(0, Math.round(ms / 1000));
    if (sec < 60) return lang === 'zh' ? `${sec} 秒前` : `${sec} s ago`;
    const min = Math.floor(sec / 60);
    if (min < 60) return lang === 'zh' ? `${min} 分钟前` : `${min} min ago`;
    const h = Math.floor(min / 60);
    return lang === 'zh' ? `${h} 小时 ${min % 60} 分前` : `${h} h ${min % 60} min ago`;
}
function duration(s) {
    const ms = serverNow() - parseTime(s);
    if (!Number.isFinite(ms) || ms < 0) return '';
    const t = Math.floor(ms / 1000);
    const h = Math.floor(t / 3600), m = Math.floor(t / 60) % 60, sec = t % 60;
    return (h ? `${h}:${String(m).padStart(2, '0')}` : `${m}`) + `:${String(sec).padStart(2, '0')}`;
}

async function api(path, body) {
    const opts = body === undefined ? {} : {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
    };
    const resp = await fetch(path, opts);
    const data = await resp.json().catch(() => ({}));
    if (!resp.ok) throw new Error(data.error || `HTTP ${resp.status}`);
    return data;
}

function feedback(id, text, kind = '') {
    const el = $(id);
    el.textContent = text;
    el.className = `cmd-feedback ${kind}`;
}

function confirmDialog(title, text, okLabel, danger = false) {
    return new Promise(resolve => {
        const dlg = $('confirm');
        $('confirm-title').textContent = title;
        $('confirm-text').textContent = text;
        $('confirm-ok').textContent = okLabel;
        $('confirm-ok').className = `btn ${danger ? 'btn-danger' : 'btn-primary'}`;
        dlg.returnValue = '';
        dlg.onclose = () => resolve(dlg.returnValue === 'ok');
        dlg.showModal();
        $('confirm-ok').focus();
    });
}

// ------------------------------------------------------------------ machine state

let last = null;
let seq = 0;
let events = [];
let serverFails = 0;
let resetPending = 0;  // time Reset was sent, until the machine leaves STOP
let ackedAlarms = new Set();

function modeOf(status) {
    if (status == null) return 'unknown';
    if (status === 'stop' || status === 'idle' || status === 'manual') return status;
    return 'auto';
}

function render(s) {
    const mode = modeOf(s.status);
    const online = s.link.online === true;
    const alarms = s.alarms || [];
    const obstacle = alarms.some(a => a.message === 'Obstacle detected');
    const recovering = mode === 'stop' && resetPending && Date.now() - resetPending < RESET_WAIT_MS;

    // ---- top bar
    const chip = $('chip-link');
    chip.className = `chip ${s.link.online === null ? '' : online ? 'ok' : 'bad'}`;
    $('chip-link-text').textContent = s.link.online === null ? T('linkUnknown')
        : online ? `${T('linkOnline')} · ${s.link.rtt_ms} ms` : T('linkOffline');
    chip.title = s.link.error || s.esp32_url;
    const rep = $('chip-report');
    rep.className = `chip ${s.last_report ? 'ok' : 'warn'}`;
    $('chip-report-text').textContent = s.last_report ? T('reportLast', timeOf(s.last_report)) : T('reportNone');

    // ---- alarms
    const banner = $('alarm-banner');
    banner.classList.toggle('hidden', alarms.length === 0);
    ackedAlarms = new Set([...ackedAlarms].filter(m => alarms.some(a => a.message === m)));
    banner.classList.toggle('acked', alarms.every(a => ackedAlarms.has(a.message)));
    banner.title = T('alarmAck');
    $('alarm-list').innerHTML = alarms.map(a => `<div class="alarm-item">
        <div class="alarm-msg">${esc(alarmName(a.message))}</div><div class="alarm-time">${esc(timeOf(a.since))}</div>
        <div class="alarm-help">${esc(ALARM_HELP[lang][a.message] || '')}</div></div>`).join('');

    // ---- mode tile
    const tile = $('mode-tile');
    tile.dataset.mode = mode;
    tile.classList.toggle('stale', !online && s.link.online !== null);
    $('mode-name').textContent = T({ stop: 'modeStop', idle: 'modeIdle', auto: 'modeAuto', manual: 'modeManual', unknown: 'modeUnknown' }[mode]);
    let detail = {
        stop: recovering ? T('detRecover') : T('detStop'), idle: T('detIdle'), manual: T('detManual'),
        unknown: T('detUnknown'), auto: T(`step_${s.status}`),
    }[mode];
    if (!online && s.link.online !== null && mode !== 'unknown') detail += ` (${T('lastKnown')})`;
    $('mode-detail').textContent = detail;
    $('mode-since').textContent = s.status_since && mode !== 'unknown'
        ? `${T('since', timeOf(s.status_since))} · ${duration(s.status_since)}` : '';

    // ---- sequence steps
    const idx = STEPS.indexOf(s.status);
    [...$('steps').children].forEach((li, i) => {
        li.className = idx < 0 ? '' : i < idx ? 'done' : i === idx ? 'now' : '';
    });

    // ---- hint
    let hint, attn = false;
    if (s.busy) hint = T('hintBusy', s.busy);
    else if (!online && s.link.online !== null) { hint = T('hintOffline'); attn = true; }
    else if (mode === 'unknown') { hint = T('hintUnknown'); attn = true; }
    else if (mode === 'stop' && recovering) hint = T('hintRecover');
    else if (mode === 'stop' && obstacle) { hint = T('hintStopObstacle'); attn = true; }
    else if (mode === 'stop' && alarms.length) { hint = T('hintStopAlarm'); attn = true; }
    else if (mode === 'manual') { hint = T('hintManual'); attn = true; }
    else hint = T({ stop: 'hintStop', idle: 'hintIdle', auto: 'hintAuto' }[mode]);
    $('hint').textContent = hint;
    $('hint').classList.toggle('attn', attn);

    // ---- buttons
    const free = online && !s.busy;
    $('btn-reset').disabled = !(free && (mode === 'stop' || mode === 'unknown') && !recovering);
    $('btn-start').disabled = !(free && mode === 'idle');
    $('btn-cv-fwd').disabled = $('btn-cv-back').disabled = !(free && mode === 'idle');
    $('btn-recipe-download').disabled = !(free && mode === 'idle');

    // Reset outcome: left STOP = done; still STOP after the wait = refused.
    if (resetPending && mode !== 'stop' && mode !== 'unknown') {
        resetPending = 0;
        feedback('cmd-feedback', '', '');
    } else if (resetPending && Date.now() - resetPending >= RESET_WAIT_MS) {
        resetPending = 0;
        feedback('cmd-feedback', T('resetRefused'), 'err');
    }

    // ---- production
    const sh = s.shift;
    $('k-sorted').textContent = sh.sorted;
    $('k-failed').textContent = sh.failed;
    $('k-failed').classList.toggle('nonzero', sh.failed > 0);
    $('k-unread').textContent = sh.unreadable;
    $('k-unread').classList.toggle('nonzero', sh.unreadable > 0);
    const hours = (serverNow() - parseTime(sh.start)) / 3600000;
    $('k-rate').textContent = hours > 0.02 ? Math.round(sh.sorted / hours) : '--';
    $('shift-since').textContent = T('shiftSince', sh.start);

    const repos = Object.entries(sh.by_repo).sort((a, b) =>
        parseInt(a[0].slice(4), 10) - parseInt(b[0].slice(4), 10) || a[0].localeCompare(b[0]));
    const max = Math.max(1, ...repos.map(r => r[1]));
    $('repo-bars').innerHTML = repos.length ? repos.map(([name, n]) => `<div class="bar">
        <div class="bar-name">${esc(name)}</div>
        <div class="bar-track"><div class="bar-fill" style="width:${(100 * n / max).toFixed(1)}%"></div></div>
        <div class="bar-num">${n}</div></div>`).join('') : `<div class="empty">${esc(T('noParts'))}</div>`;

    const lp = s.recent[0];
    $('last-part').innerHTML = lp ? `
        <div><span>${esc(T('lpPart'))}</span><b>${esc(lp.part_id)}</b></div>
        <div><span>${esc(T('lpTime'))}</span><b>${esc(timeOf(lp.time))}</b></div>
        <div><span>${esc(T('lpDest'))}</span><b>${esc(lp.destination)}</b></div>
        <div><span>${esc(T('lpRepo'))}</span><b>${esc(lp.repository)}</b> ${resultPill(lp.sorting_result)}</div>`
        : `<div class="empty">${esc(T('noParts'))}</div>`;

    $('recent-body').innerHTML = s.recent.map(r => `<tr>
        <td class="muted">${esc(timeOf(r.time))}</td><td>${esc(r.part_id)}</td><td>${esc(r.destination)}</td>
        <td>${esc(r.repository)}</td><td>${resultPill(r.sorting_result)}</td></tr>`).join('')
        || `<tr><td colspan="5" class="muted">${esc(T('noParts'))}</td></tr>`;

    // ---- arm
    const p = s.link.pose;
    $('r-x').textContent = p ? p.x.toFixed(1) : '--';
    $('r-y').textContent = p ? p.y.toFixed(1) : '--';
    $('r-z').textContent = p ? p.z.toFixed(1) : '--';
    $('r-dist').textContent = s.link.distance ?? '--';
    document.querySelector('.readouts').classList.toggle('stale', !online);

    // ---- maintenance
    if (document.activeElement !== $('esp-url') && !$('esp-url').dataset.edited) $('esp-url').value = s.esp32_url;
    const kv = [
        [T('kvUrl'), s.esp32_url],
        [T('kvRtt'), online ? `${s.link.rtt_ms} ms` : '--'],
        [T('kvLastOk'), s.link.last_ok ? `${s.link.last_ok} (${ago(s.link.last_ok)})` : '--'],
        [T('kvReport'), s.last_report ? `${s.last_report} (${ago(s.last_report)})` : T('reportNone')],
        [T('kvRecipe'), s.config_sent ? T('recipeSent', s.config_sent) : T('recipeNotSent')],
        [T('kvStatusPath'), s.report_paths.status],
        [T('kvAlarmPath'), s.report_paths.alarm],
        [T('kvResultPath'), s.report_paths.result],
    ];
    if (s.link.error) kv.push([T('kvError'), s.link.error]);
    $('link-kv').innerHTML = kv.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join('');
}

function resultPill(ok) {
    return ok ? `<span class="pill pill-ok">${esc(T('ok'))}</span>` : `<span class="pill pill-bad">${esc(T('bad'))}</span>`;
}

let historySeq = -1;

async function poll() {
    try {
        const s = await api(`/api/state?since=${seq}`);
        serverFails = 0;
        $('server-down').classList.add('hidden');
        clockOffset = parseTime(s.server_time) - Date.now();
        if (s.seq < seq) events = [];  // server restarted with a shorter log
        const fresh = s.events.filter(e => e.seq > seq || s.seq < seq);
        if (fresh.length) {
            events.push(...fresh);
            if (events.length > 1000) events = events.slice(-1000);
            renderEvents();
        }
        seq = s.seq;
        last = s;
        render(s);
        if (currentTab === 'history' && historySeq !== s.seq && fresh.some(e => e.kind === 'result')) loadHistory();
        if (!recipeLoaded) loadRecipe();
    } catch {
        if (++serverFails >= 3) $('server-down').classList.remove('hidden');
    } finally {
        setTimeout(poll, POLL_MS);
    }
}

// ------------------------------------------------------------------ commands

async function command(action, extra, feedbackId, btn) {
    btn?.classList.add('busy');
    try {
        const r = await api('/api/command', { action, ...extra });
        if (r.ok) return r;
        feedback(feedbackId, r.message.startsWith('busy:') ? T('busy', r.message.slice(6)) : T('failed', r.message), 'err');
        return null;
    } catch (e) {
        feedback(feedbackId, T('serverError', e.message), 'err');
        return null;
    } finally {
        btn?.classList.remove('busy');
    }
}

async function doStop() {
    resetPending = 0;
    const r = await command('permit_off', {}, 'cmd-feedback', $('btn-stop'));
    if (r) feedback('cmd-feedback', T('stopSent'), 'ok');
}

$('btn-stop').addEventListener('click', doStop);

$('btn-reset').addEventListener('click', async () => {
    if (!await confirmDialog(T('confirmResetT'), T('confirmResetX'), T('btnReset'))) return;
    const r = await command('permit_on', {}, 'cmd-feedback', $('btn-reset'));
    if (r) {
        resetPending = Date.now();
        feedback('cmd-feedback', T('resetSent'), 'ok');
    }
});

$('btn-start').addEventListener('click', async () => {
    const r = await command('start', {}, 'cmd-feedback', $('btn-start'));
    if (r) feedback('cmd-feedback', T('startSent'), 'ok');
});

document.addEventListener('keydown', e => {
    if (e.key === 'Escape' && !$('confirm').open) {
        e.preventDefault();
        doStop();
    }
});

$('alarm-banner').addEventListener('click', () => {
    (last?.alarms || []).forEach(a => ackedAlarms.add(a.message));
    $('alarm-banner').classList.add('acked');
});

$('btn-shift').addEventListener('click', async () => {
    if (!await confirmDialog(T('confirmShiftT'), T('confirmShiftX'), T('newShift'))) return;
    await api('/api/shift/reset', {}).catch(e => feedback('cmd-feedback', T('serverError', e.message), 'err'));
});

// ---- conveyor
document.querySelectorAll('.jog-presets [data-mm]').forEach(b =>
    b.addEventListener('click', () => { $('cv-dist').value = b.dataset.mm; }));

async function jog(forward) {
    const mm = Number($('cv-dist').value);
    if (!Number.isInteger(mm) || mm < 1 || mm > 470) {
        feedback('cv-feedback', T('cvRange'), 'err');
        return;
    }
    if (!await confirmDialog(T('confirmCvT'), T('confirmCvX', T(forward ? 'fwd' : 'back'), mm), forward ? T('forward') : T('backward'))) return;
    feedback('cv-feedback', T('hintBusy', `${mm} mm`), '');
    const btn = forward ? $('btn-cv-fwd') : $('btn-cv-back');
    const r = await command('conveyor', { forward, distance: mm }, 'cv-feedback', btn);
    if (r) feedback('cv-feedback', T('cvDone'), 'ok');
}
$('btn-cv-fwd').addEventListener('click', () => jog(true));
$('btn-cv-back').addEventListener('click', () => jog(false));

// ---- connection
$('esp-url').addEventListener('input', () => { $('esp-url').dataset.edited = '1'; });
$('btn-esp-url').addEventListener('click', async () => {
    try {
        await api('/api/settings', { esp32_url: $('esp-url').value.trim() });
        delete $('esp-url').dataset.edited;
        $('esp-url').classList.remove('invalid');
    } catch (e) {
        $('esp-url').classList.add('invalid');
        $('esp-url').title = e.message;
    }
});

// ------------------------------------------------------------------ recipe

let recipe = { dock: { x: '', y: '', z: '' }, repos: [], dests: [] };
let recipeLoaded = false;
let recipeDirty = false;
let recipeSaved = null;

function fromConfig(cfg) {
    if (!cfg) return { dock: { x: '', y: '', z: '' }, repos: [{ name: 'Repo1', x: '', y: '', z: '' }], dests: [{ name: 'none', repo: 'Repo1' }] };
    const repos = Object.entries(cfg.repositories || {}).map(([name, p]) => ({ name, x: p.x, y: p.y, z: p.z }))
        .sort((a, b) => parseInt(a.name.slice(4), 10) - parseInt(b.name.slice(4), 10));
    const dests = Object.entries(cfg.destinations || {}).map(([name, repo]) => ({ name, repo }));
    const d = cfg.part_dock || {};
    return { dock: { x: d.x ?? '', y: d.y ?? '', z: d.z ?? '' }, repos, dests };
}

function toConfig() {
    const n = v => (v === '' || v === null || !Number.isFinite(Number(v)) ? null : Number(v));
    const errors = [];
    const dock = { x: n(recipe.dock.x), y: n(recipe.dock.y), z: n(recipe.dock.z) };
    if (Object.values(dock).some(v => v === null)) errors.push(T('errDock'));
    if (!recipe.repos.length) errors.push(T('errNoRepo'));
    const repositories = {};
    recipe.repos.forEach(r => {
        const p = { x: n(r.x), y: n(r.y), z: n(r.z) };
        if (Object.values(p).some(v => v === null)) errors.push(T('errRepo', r.name));
        repositories[r.name] = p;
    });
    const destinations = {};
    recipe.dests.forEach(d => {
        const name = d.name.trim();
        if (!name || name.length > 40) errors.push(T('errDestName'));
        else if (name in destinations) errors.push(T('errDestDup', name));
        else if (!repositories[d.repo]) errors.push(T('errDestRepo', name));
        destinations[name] = d.repo;
    });
    return { errors, config: { repositories, destinations, part_dock: dock } };
}

async function loadRecipe() {
    try {
        const r = await api('/api/config');
        recipe = fromConfig(r.config);
        recipeSaved = r.config;
        recipeLoaded = true;
        recipeDirty = false;
        renderRecipe();
    } catch { /* retried by poll() */ }
}

function markDirty() {
    recipeDirty = true;
    renderRecipeState();
}

function renderRecipeState() {
    const el = $('recipe-state');
    el.className = `recipe-state ${recipeDirty ? 'dirty' : ''}`;
    const sent = last?.config_sent ? T('recipeSent', last.config_sent) : T('recipeNotSent');
    el.textContent = recipeDirty ? T('recipeDirty') : recipeSaved ? `${T('recipeSaved')} · ${sent}` : T('recipeNone');
}

function renderRecipe() {
    ['x', 'y', 'z'].forEach(k => { $(`dock-${k}`).value = recipe.dock[k]; });
    $('repo-body').innerHTML = recipe.repos.map((r, i) => `<tr>
        <td class="name">${esc(r.name)}</td>
        ${['x', 'y', 'z'].map(k => `<td><input type="number" step="0.1" data-repo="${i}" data-k="${k}" value="${esc(r[k])}"></td>`).join('')}
        <td><button class="icon-btn" data-del-repo="${i}" type="button" title="Remove">&times;</button></td></tr>`).join('');
    const opts = recipe.repos.map(r => r.name);
    $('dest-body').innerHTML = recipe.dests.map((d, i) => `<tr>
        <td><input type="text" maxlength="40" data-dest="${i}" value="${esc(d.name)}" spellcheck="false"></td>
        <td><select data-dest-repo="${i}">${['', ...opts].map(o =>
            `<option value="${esc(o)}" ${o === d.repo ? 'selected' : ''}>${esc(o || '--')}</option>`).join('')}</select></td>
        <td><button class="icon-btn" data-del-dest="${i}" type="button" title="Remove">&times;</button></td></tr>`).join('');
    renderRecipeState();
}

['x', 'y', 'z'].forEach(k => $(`dock-${k}`).addEventListener('input', e => { recipe.dock[k] = e.target.value; markDirty(); }));

$('repo-body').addEventListener('input', e => {
    const i = e.target.dataset.repo;
    if (i === undefined) return;
    recipe.repos[i][e.target.dataset.k] = e.target.value;
    markDirty();
});
$('repo-body').addEventListener('click', e => {
    const i = e.target.dataset.delRepo;
    if (i === undefined) return;
    const name = recipe.repos[i].name;
    recipe.repos.splice(i, 1);
    recipe.dests.forEach(d => { if (d.repo === name) d.repo = ''; });
    markDirty();
    renderRecipe();
});
$('btn-add-repo').addEventListener('click', () => {
    if (recipe.repos.length >= 16) return;
    const used = new Set(recipe.repos.map(r => r.name));
    let k = 1;
    while (used.has(`Repo${k}`)) k++;
    recipe.repos.push({ name: `Repo${k}`, x: '', y: '', z: '' });
    recipe.repos.sort((a, b) => parseInt(a.name.slice(4), 10) - parseInt(b.name.slice(4), 10));
    markDirty();
    renderRecipe();
});

$('dest-body').addEventListener('input', e => {
    if (e.target.dataset.dest !== undefined) recipe.dests[e.target.dataset.dest].name = e.target.value;
    else if (e.target.dataset.destRepo !== undefined) recipe.dests[e.target.dataset.destRepo].repo = e.target.value;
    else return;
    markDirty();
});
$('dest-body').addEventListener('click', e => {
    const i = e.target.dataset.delDest;
    if (i === undefined) return;
    recipe.dests.splice(i, 1);
    markDirty();
    renderRecipe();
});
$('btn-add-dest').addEventListener('click', () => {
    if (recipe.dests.length >= 64) return;
    recipe.dests.push({ name: '', repo: recipe.repos[0]?.name || '' });
    markDirty();
    renderRecipe();
    const inputs = $('dest-body').querySelectorAll('input');
    inputs[inputs.length - 1]?.focus();
});

$('btn-recipe-reload').addEventListener('click', () => {
    recipe = fromConfig(recipeSaved);
    recipeDirty = false;
    feedback('recipe-feedback', '');
    renderRecipe();
});

async function saveRecipe() {
    const { errors, config } = toConfig();
    if (errors.length) {
        feedback('recipe-feedback', [...new Set(errors)].join(' · '), 'err');
        return null;
    }
    try {
        await api('/api/config', { config });
    } catch (e) {
        feedback('recipe-feedback', T('serverError', e.message), 'err');
        return null;
    }
    recipeSaved = config;
    recipeDirty = false;
    renderRecipeState();
    const tip = 'none' in config.destinations ? '' : ` · ${T('errNoFallback')}`;
    feedback('recipe-feedback', T('saved') + tip, 'ok');
    return config;
}

$('btn-recipe-save').addEventListener('click', saveRecipe);
$('btn-recipe-download').addEventListener('click', async () => {
    if (!await confirmDialog(T('confirmDlT'), T('confirmDlX'), T('saveDownload'))) return;
    if (!await saveRecipe()) return;
    const r = await command('download_config', {}, 'recipe-feedback', $('btn-recipe-download'));
    if (r) feedback('recipe-feedback', T('dlDone'), 'ok');
});

$('btn-recipe-export').addEventListener('click', () => {
    const { config } = toConfig();
    const blob = new Blob([JSON.stringify(config, null, 2)], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = 'position_config.json';
    a.click();
    URL.revokeObjectURL(a.href);
});
$('btn-recipe-import').addEventListener('click', () => $('file-import').click());
$('file-import').addEventListener('change', async e => {
    const f = e.target.files[0];
    e.target.value = '';
    if (!f) return;
    try {
        const cfg = JSON.parse(await f.text());
        if (!cfg || typeof cfg.repositories !== 'object' || typeof cfg.part_dock !== 'object') throw new Error();
        recipe = fromConfig(cfg);
        markDirty();
        renderRecipe();
        feedback('recipe-feedback', '');
    } catch {
        feedback('recipe-feedback', T('importBad'), 'err');
    }
});

// ------------------------------------------------------------------ history

function eventText(e) {
    if (e.kind === 'status') {
        const m = modeOf(e.text);
        const name = T({ stop: 'modeStop', idle: 'modeIdle', auto: 'modeAuto', manual: 'modeManual' }[m]);
        return m === 'auto' ? `${name}: ${T(`step_${e.text}`)}` : name;
    }
    if (e.kind === 'alarm-on') return `▲ ${alarmName(e.text)}`;
    if (e.kind === 'alarm-off') return `▽ ${alarmName(e.text)}`;
    return e.text;
}

function renderEvents() {
    const f = $('ev-filter').value;
    const list = events.filter(e => f === 'all' || e.kind.startsWith(f) || (f === 'operator' && e.kind === 'refused'))
        .slice(-400).reverse();
    $('events').innerHTML = list.map(e => `<div class="ev ev-${esc(e.kind)}">
        <span class="ev-time">${esc(e.time)}</span><span class="ev-text">${esc(eventText(e))}</span></div>`).join('');
}
$('ev-filter').addEventListener('change', renderEvents);

async function loadHistory() {
    try {
        const r = await api('/api/results');
        historySeq = seq;
        $('hist-body').innerHTML = r.results.map(x => `<tr>
            <td class="muted">${esc(x.time)}</td><td>${esc(x.part_id)}</td><td>${esc(x.origin)}</td>
            <td>${esc(x.destination)}</td><td>${esc(x.repository)}</td><td>${resultPill(x.sorting_result)}</td></tr>`).join('')
            || `<tr><td colspan="6" class="muted">${esc(T('noParts'))}</td></tr>`;
    } catch { /* next result retries */ }
}

// ------------------------------------------------------------------ tabs, clock, start

let currentTab = 'operate';
document.querySelectorAll('.tab').forEach(t => t.addEventListener('click', () => {
    currentTab = t.dataset.tab;
    document.querySelectorAll('.tab').forEach(x => x.classList.toggle('active', x === t));
    document.querySelectorAll('.view').forEach(v => v.classList.toggle('hidden', v.id !== `view-${currentTab}`));
    if (currentTab === 'history') loadHistory();
}));

$('btn-lang').addEventListener('click', () => {
    lang = lang === 'zh' ? 'en' : 'zh';
    try { localStorage.setItem('hmi-lang', lang); } catch { /* ignore */ }
    applyTexts();
});

window.addEventListener('beforeunload', e => { if (recipeDirty) e.preventDefault(); });

setInterval(() => {
    $('clock').textContent = new Date(serverNow()).toLocaleTimeString(lang === 'zh' ? 'zh-CN' : 'en-GB', { hour12: false });
}, 250);

applyTexts();
poll();
