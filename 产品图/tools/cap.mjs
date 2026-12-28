// 截屏脚本：从真实程序（模拟器）截 5 张 1600×1000 界面图到 OUT 目录。
// 前置：根目录 node server.js（4173）+ 无头 Chrome --headless=new --remote-debugging-port=9333 --window-size=1600,1000
// 用法（根目录）：node 产品图/tools/cap.mjs 产品图/screens   （Node 22+，用到全局 fetch / WebSocket）
import fs from 'node:fs';
import path from 'node:path';

const PORT = 9333;
const OUT = process.argv[2];
const W = 1600, H = 1000;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function getWs() {
  for (let i = 0; i < 80; i++) {
    try {
      const list = await (await fetch(`http://127.0.0.1:${PORT}/json/list`)).json();
      const page = list.find((t) => t.type === 'page');
      if (page) return page.webSocketDebuggerUrl;
    } catch (e) {}
    await sleep(250);
  }
  throw new Error('chrome devtools not ready');
}

const ws = new WebSocket(await getWs());
await new Promise((res, rej) => { ws.onopen = res; ws.onerror = rej; });
let seq = 0; const pending = new Map();
ws.onmessage = (ev) => {
  const msg = JSON.parse(ev.data);
  if (msg.id && pending.has(msg.id)) {
    const p = pending.get(msg.id); pending.delete(msg.id);
    if (msg.error) p.rej(new Error(JSON.stringify(msg.error))); else p.res(msg.result);
  }
};
const send = (method, params = {}) => new Promise((res, rej) => { const id = ++seq; pending.set(id, { res, rej }); ws.send(JSON.stringify({ id, method, params })); });
const evalJs = async (expr) => {
  const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true });
  if (r.exceptionDetails) throw new Error('eval error: ' + JSON.stringify(r.exceptionDetails.exception?.description || r.exceptionDetails.text));
  return r.result.value;
};
const shot = async (name) => {
  const r = await send('Page.captureScreenshot', { format: 'png', captureBeyondViewport: false });
  fs.writeFileSync(path.join(OUT, name), Buffer.from(r.data, 'base64'));
  console.log('saved', name);
};
const waitFor = async (expr, tries = 200, gap = 150) => {
  for (let i = 0; i < tries; i++) {
    await sleep(gap);
    try { if (await evalJs(expr)) return true; } catch (e) {}
  }
  return false;
};

await send('Page.enable');
await send('Runtime.enable');
await send('Emulation.setDeviceMetricsOverride', { width: W, height: H, deviceScaleFactor: 1, mobile: false });
await send('Page.navigate', { url: 'http://localhost:4173/fc-factory-test/' });
await waitFor("typeof state !== 'undefined' && document.querySelector('#btnConnect') && !document.querySelector('#btnConnect').disabled", 100, 150);
await sleep(400);

// 干净的初始状态
await evalJs("(() => { localStorage.removeItem('fc_test_profiles_v1'); localStorage.removeItem('fc_esc_tol_v1'); localStorage.removeItem('fc_esc_baseline_v1'); localStorage.setItem('fc_lang','zh'); location.reload(); return 'ok'; })()");
await sleep(900);
await waitFor("typeof state !== 'undefined' && document.querySelector('#btnConnect') && !document.querySelector('#btnConnect').disabled", 100, 150);
await evalJs("(() => { if (I18N.lang !== 'zh') document.querySelector('#btnLang').click(); return I18N.lang; })()");
await sleep(200);

// 连接模拟器
await evalJs("document.querySelector('#btnConnect').click(); 'ok'");
await waitFor("state.connected === true", 80, 150);
await sleep(300);

// ---------- 1) 飞控测试 PASS 报告 ----------
await evalJs("document.querySelector('#btnStart').click(); 'ok'");
await waitFor("state.running === false && !!state.report", 500, 150);
await sleep(1000);
console.log('fc:', await evalJs("JSON.stringify({ verdict: state.report && state.report.verdict, summary: state.report && state.report.summary, y: Math.round(scrollY) })"));
await shot('shot_fc_pass.png');

// ---------- 2) 电机测试运行中（峰值保持） ----------
await evalJs("document.querySelector('.view-tab[data-view=\"motor\"]').click(); 'ok'");
await sleep(300);
await evalJs("document.querySelector('#btnMotorStart').click(); 'ok'");
await waitFor("motorTool.phase === 'hold' && motorTool.samples.some(s => s.length >= 4)", 200, 100);
await sleep(350);
console.log('motor hold:', await evalJs("JSON.stringify({ phase: motorTool.phase, rpm: motorTool.liveRpm.slice(0,4) })"));
await shot('shot_motor_running.png');
await waitFor("motorTool.running === false && motorTool.starting === false", 250, 150);
await sleep(400);
console.log('motor end:', await evalJs("JSON.stringify({ result: motorTool.result })"));
await shot('shot_motor_done.png');

// ---------- 3) 单电调测试：采集基准 → 测试并判定 ----------
await evalJs("document.querySelector('.view-tab[data-view=\"esc\"]').click(); 'ok'");
await sleep(300);
await evalJs("document.querySelector('#btnEscLearn').click(); 'ok'");
await waitFor("escTest.learnOk === true || escTest.learnFail === true || escTest.result !== null", 250, 150);
await sleep(400);
console.log('esc learn:', await evalJs("JSON.stringify({ learnOk: escTest.learnOk, learnFail: escTest.learnFail })"));
await shot('shot_esc_baseline.png');
await evalJs("document.querySelector('#btnEscTest').click(); 'ok'");
await waitFor("escTest.result !== null && escTest.running === false", 250, 150);
await sleep(500);
console.log('esc test:', await evalJs("JSON.stringify({ ok: escTest.result && escTest.result.ok, summary: escTest.result && escTest.result.summary && escTest.result.summary.slice(0,60) })"));
await shot('shot_esc_result.png');

// 回到飞控测试页并断开
await evalJs("document.querySelector('.view-tab[data-view=\"fc\"]').click(); 'ok'");
await sleep(200);
await evalJs("document.querySelector('#btnDisconnect').click(); 'ok'");
await sleep(300);
console.log('done');
ws.close();
process.exit(0);
