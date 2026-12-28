// 海报渲染：把 poster.html（1600×1000 固定画布）导出成 PNG。
// 前置：无头 Chrome --headless=new --remote-debugging-port=9333
// 用法（根目录）：node 产品图/tools/render.mjs 产品图/poster.html 产品图/产品主图_1600x1000.png 产品图/产品主图_3200x2000@2x.png
import fs from 'node:fs';
import path from 'node:path';
import { pathToFileURL } from 'node:url';

const PORT = 9333;
const htmlPath = process.argv[2];
const out1x = process.argv[3];
const out2x = process.argv[4];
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

await send('Page.enable');
await send('Runtime.enable');
await send('Emulation.setDeviceMetricsOverride', { width: W, height: H, deviceScaleFactor: 1, mobile: false });
await send('Page.navigate', { url: pathToFileURL(htmlPath).href });
await sleep(600);
for (let i = 0; i < 60; i++) {
  const ok = await evalJs("[...document.images].every(im => im.complete && im.naturalWidth > 0) && document.fonts.status === 'loaded'");
  if (ok) break;
  await sleep(150);
}
await sleep(300);
console.log('images:', await evalJs("JSON.stringify([...document.images].map(i => i.naturalWidth + 'x' + i.naturalHeight))"));
const shot = async (scale, out) => {
  await send('Emulation.setDeviceMetricsOverride', { width: W, height: H, deviceScaleFactor: scale, mobile: false });
  await sleep(250);
  const r = await send('Page.captureScreenshot', { format: 'png', clip: { x: 0, y: 0, width: W, height: H, scale: 1 } });
  fs.writeFileSync(out, Buffer.from(r.data, 'base64'));
  console.log('saved', out, fs.statSync(out).size);
};
await shot(1, out1x);
if (out2x) await shot(2, out2x);
ws.close();
process.exit(0);
