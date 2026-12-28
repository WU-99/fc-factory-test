// i18n 自检（同移交说明 5.10）：在 fc-factory-test/ 目录下运行：node ../产品图/tools/i18n-check.js
// 期望输出：EN keys: 568 dups: 0 placeholder mismatch: 0 EN CJK: 0 missing JS keys: 0 []
const fs = require('fs'), vm = require('vm');
const src = fs.readFileSync('i18n.js', 'utf8');
const ctx = {}; vm.createContext(ctx); vm.runInContext(src + '\nthis.__EN = I18N_EN;', ctx);
const EN = ctx.__EN, cjk = /[\u3000-\u303f\u4e00-\u9fff\uff00-\uffef]/;
let badPh = 0, enCjk = 0, dups = 0; const seen = new Set();
for (const [k, v] of Object.entries(EN)) {
  if ((k.match(/\u0001/g) || []).length !== (v.match(/\u0001/g) || []).length) badPh++;
  if (cjk.test(v)) enCjk++;
}
const lines = src.slice(0, src.indexOf('const I18N =')).split('\n');
const sq = (s) => s.replace(/\\'/g, "'").replace(/"/g, '\\"');
for (const l of lines) { const m = l.match(/^\s*'((?:[^'\\]|\\.)*)'\s*:/); if (m) { const k = JSON.parse('"' + sq(m[1]) + '"'); if (seen.has(k)) dups++; seen.add(k); } }
const app = fs.readFileSync('app.js', 'utf8');
const unesc = (s) => { let o = ''; for (let i = 0; i < s.length; i++) { if (s[i] === '\\') { const n = s[++i]; if (n === 'n') o += '\n'; else if (n === 't') o += '\t'; else if (n === 'u') { o += String.fromCharCode(parseInt(s.slice(i + 1, i + 5), 16)); i += 4; } else o += n; } else o += s[i]; } return o; };
const missing = new Set(); let m;
const reStr = /\bT\(\s*'((?:[^'\\]|\\.)*)'/g;
while ((m = reStr.exec(app))) { const k = unesc(m[1]); if (cjk.test(k) && !(k in EN)) missing.add(k); }
const reTpl = /\bT`((?:[^`\\]|\\.)*)`/g;
while ((m = reTpl.exec(app))) {
  let raw = m[1], key = '', j = 0;
  while (j < raw.length) {
    if (raw[j] === '$' && raw[j + 1] === '{') { let d = 1; j += 2; while (j < raw.length && d > 0) { if (raw[j] === '{') d++; else if (raw[j] === '}') d--; j++; } key += '\u0001'; }
    else if (raw[j] === '\\' && j + 1 < raw.length) { key += raw[j] + raw[j + 1]; j += 2; }
    else { key += raw[j]; j++; }
  }
  key = unesc(key); if (cjk.test(key) && !(key in EN)) missing.add(key);
}
console.log('EN keys:', Object.keys(EN).length, 'dups:', dups, 'placeholder mismatch:', badPh, 'EN CJK:', enCjk, 'missing JS keys:', missing.size, [...missing].slice(0, 5));
