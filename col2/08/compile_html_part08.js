const fs = require('fs');
const path = require('path');

const dir = __dirname;
const mdPath = path.join(dir, 'loop_bode_measurement_part08.md');
const outPath = path.join(dir, 'loop_bode_measurement_part08_readable.html');
const md = fs.readFileSync(mdPath, 'utf8');

function escapeHtml(s) {
  return s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}
function replaceFracBalanced(str) {
  let out = str, guard = 0;
  while (out.includes('\\frac{') && guard++ < 25) {
    const idx = out.indexOf('\\frac{');
    let p = idx + 6, depth = 1;
    while (p < out.length && depth > 0) { if (out[p] === '{') depth++; else if (out[p] === '}') depth--; p++; }
    const num = out.slice(idx + 6, p - 1);
    while (p < out.length && out[p] === ' ') p++;
    if (out[p] !== '{') break;
    const dStart = p + 1; p = dStart; depth = 1;
    while (p < out.length && depth > 0) { if (out[p] === '{') depth++; else if (out[p] === '}') depth--; p++; }
    const den = out.slice(dStart, p - 1);
    out = out.slice(0, idx) + `<span class="frac"><span class="num">${replaceFracBalanced(num)}</span><span class="den">${replaceFracBalanced(den)}</span></span>` + out.slice(p);
  }
  return out;
}
function replaceSqrtBalanced(str) {
  let out = str, guard = 0;
  while (out.includes('\\sqrt{') && guard++ < 20) {
    const idx = out.indexOf('\\sqrt{');
    let p = idx + 6, depth = 1;
    while (p < out.length && depth > 0) { if (out[p] === '{') depth++; else if (out[p] === '}') depth--; p++; }
    const inner = out.slice(idx + 6, p - 1);
    out = out.slice(0, idx) + `√(<span class="sqrt-in">${replaceSqrtBalanced(inner)}</span>)` + out.slice(p);
  }
  return out;
}
function latexToReadable(tex) {
  let s = tex.trim().replace(/\^\\circ/g, '°');
  const repls = [
    [/\\mathrm\{([^}]*)\}/g, '$1'], [/\\text\{([^}]*)\}/g, '$1'],
    [/\\left|\\right/g, ''], [/\\qquad/g, '&emsp;&emsp;'], [/\\quad/g, '&emsp;'],
    [/\\Delta/g, 'Δ'], [/\\omega/g, 'ω'], [/\\pi/g, 'π'], [/\\mu/g, 'μ'], [/\\eta/g, 'η'],
    [/\\angle/g, '∠'], [/\\ll/g, '≪'], [/\\gg/g, '≫'], [/\\parallel/g, '∥'],
    [/\\Omega/g, 'Ω'], [/\\cdot/g, '·'], [/\\times/g, '×'], [/\\approx/g, '≈'], [/\\sim/g, '～'],
    [/\\le/g, '≤'], [/\\ge/g, '≥'], [/\\propto/g, '∝'], [/\\to/g, '→'], [/\\,/g, ' ']
  ];
  for (const [re, rep] of repls) s = s.replace(re, rep);
  s = replaceSqrtBalanced(replaceFracBalanced(s));
  s = s.replace(/_\{([^}]*)\}/g, '<sub>$1</sub>').replace(/_([a-zA-Z0-9])/g, '<sub>$1</sub>');
  s = s.replace(/\^\{([^}]*)\}/g, '<sup>$1</sup>').replace(/\^([0-9])/g, '<sup>$1</sup>');
  return s.replace(/\{|\}|\\/g, '');
}
function inlineFormat(line) {
  const codes = [];
  line = line.replace(/`([^`]+)`/g, (_, c) => { codes.push(`<code>${escapeHtml(c)}</code>`); return `@@CODE${codes.length - 1}@@`; });
  const maths = [];
  line = line.replace(/\$([^$]+)\$/g, (_, m) => { maths.push(`<span class="math-inline">${latexToReadable(m)}</span>`); return `@@MATH${maths.length - 1}@@`; });
  line = line.replace(/\[([^\]]+)\]\(([^)]+)\)/g, '<a href="$2" target="_blank" rel="noopener">$1</a>');
  line = line.replace(/\*\*([^*]+)\*\*/g, '<strong>$1</strong>').replace(/\*([^*]+)\*/g, '<em>$1</em>');
  line = line.replace(/@@MATH(\d+)@@/g, (_, i) => maths[Number(i)]).replace(/@@CODE(\d+)@@/g, (_, i) => codes[Number(i)]);
  return line;
}

const lines = md.replace(/\r\n/g, '\n').split('\n');
const html = [];
let i = 0, embeddedCount = 0;
while (i < lines.length) {
  const line = lines[i];
  if (/^\s*$/.test(line)) { i++; continue; }
  if (/^---+$/.test(line.trim())) { html.push('<hr>'); i++; continue; }
  if (/^# /.test(line)) { html.push(`<h1>${inlineFormat(line.slice(2).trim())}</h1>`); i++; continue; }
  if (/^## /.test(line)) { html.push(`<h2>${inlineFormat(line.slice(3).trim())}</h2>`); i++; continue; }
  if (/^### /.test(line)) { html.push(`<h3>${inlineFormat(line.slice(4).trim())}</h3>`); i++; continue; }
  if (line.trim().startsWith('$$')) {
    let eq = line.trim();
    if (!eq.endsWith('$$') || eq === '$$') {
      eq = eq.slice(2); i++;
      while (i < lines.length && !lines[i].trim().endsWith('$$')) { eq += ' ' + lines[i].trim(); i++; }
      if (i < lines.length) eq += ' ' + lines[i].trim().slice(0, -2);
    } else eq = eq.slice(2, -2);
    html.push(`<div class="equation">${latexToReadable(eq)}</div>`);
    i++; continue;
  }
  const imgMatch = line.trim().match(/^!\[([^\]]*)\]\(([^)]+)\)$/);
  if (imgMatch) {
    const absPath = path.join(dir, imgMatch[2]);
    const b64 = fs.readFileSync(absPath).toString('base64');
    embeddedCount++;
    html.push(`<figure><img src="data:image/png;base64,${b64}" alt="${escapeHtml(imgMatch[1])}"><figcaption>${escapeHtml(imgMatch[1])}</figcaption></figure>`);
    i++; continue;
  }
  if (/^>\s?/.test(line.trim())) {
    const bq = [];
    while (i < lines.length && /^>\s?/.test(lines[i].trim())) { bq.push(lines[i].trim().replace(/^>\s?/, '')); i++; }
    html.push(`<blockquote>${bq.map(l => inlineFormat(l)).join('<br>')}</blockquote>`);
    continue;
  }
  if (line.trim().startsWith('|') && i + 1 < lines.length && /^\|[\s:|\-]+\|$/.test(lines[i + 1].trim())) {
    const headers = line.trim().slice(1, -1).split(/(?<!\\)\|/).map(s => s.trim().replace(/\\\|/g, '|'));
    i += 2;
    const rows = [];
    while (i < lines.length && lines[i].trim().startsWith('|')) { rows.push(lines[i].trim().slice(1, -1).split(/(?<!\\)\|/).map(s => s.trim().replace(/\\\|/g, '|'))); i++; }
    if (rows.some(row => row.length !== headers.length)) throw new Error('表格列数不一致');
    let tbl = '<table><thead><tr>' + headers.map(h => `<th>${inlineFormat(h)}</th>`).join('') + '</tr></thead><tbody>';
    for (const r of rows) tbl += '<tr>' + r.map(c => `<td>${inlineFormat(c)}</td>`).join('') + '</tr>';
    html.push(tbl + '</tbody></table>');
    continue;
  }
  if (/^- /.test(line)) {
    const items = [];
    while (i < lines.length && /^- /.test(lines[i])) { items.push(`<li>${inlineFormat(lines[i].slice(2).trim())}</li>`); i++; }
    html.push(`<ul>${items.join('')}</ul>`); continue;
  }
  if (/^\d+\. /.test(line)) {
    const items = [];
    while (i < lines.length && /^\d+\. /.test(lines[i])) { items.push(`<li>${inlineFormat(lines[i].replace(/^\d+\. /, '').trim())}</li>`); i++; }
    html.push(`<ol>${items.join('')}</ol>`); continue;
  }
  const pLines = [];
  while (i < lines.length && lines[i].trim() !== '' && !/^(#|>|\||- |\d+\. |---|\$\$|!\[)/.test(lines[i].trim())) { pLines.push(lines[i].trim()); i++; }
  html.push(`<p>${inlineFormat(pLines.join(' '))}</p>`);
}

const fullHtml = `<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>电源环路 Bode 图怎么测？注入点选错了，测出来的相位裕度可信吗？</title><style>
*{box-sizing:border-box}body{margin:0;background:#f3f5f8;color:#202a36;font-family:"Microsoft YaHei","Noto Sans CJK SC",Arial,sans-serif;font-size:17px;line-height:1.86}
main{max-width:940px;margin:26px auto;background:#fff;padding:38px 50px 56px;border-radius:8px;box-shadow:0 2px 14px rgba(17,27,40,.06)}
h1{font-size:29px;line-height:1.38;margin:0 0 16px;color:#111b28}h2{font-size:21px;margin:32px 0 14px;color:#111b28;border-left:4px solid #2166ac;padding-left:12px}
p{margin:0 0 15px}blockquote{margin:16px 0 20px;padding:12px 18px;background:#f5f8fc;border-left:4px solid #2166ac;color:#334155;font-size:15.5px}
ul,ol{margin:0 0 16px;padding-left:26px}li{margin:7px 0}figure{margin:24px 0 28px;text-align:center}
figure>img{display:block;width:100%;height:auto;border:1px solid #e5e9f0;border-radius:6px}figcaption{font-size:14px;color:#64748b;margin-top:8px}
table{display:block;overflow-x:auto;border-collapse:collapse;width:100%;margin:18px 0;font-size:15px}th,td{border:1px solid #d8dee8;padding:8px 11px;text-align:left}
th{background:#eef2f6;color:#111b28}tbody tr:nth-child(even){background:#fafbfd}a{color:#2166ac;text-decoration:none}
code{font-family:Consolas,monospace;font-size:.92em;background:#f1f5f9;padding:1px 5px;border-radius:4px}
.equation{display:block;text-align:center;margin:16px 0 20px;padding:12px 16px;background:#f8fafc;border:1px solid #e2e8f0;border-radius:6px;font-family:"Cambria Math","Times New Roman",serif;font-size:18.5px;overflow-x:auto}
.math-inline{font-family:"Cambria Math","Times New Roman",serif;font-size:1.03em}.frac{display:inline-flex;flex-direction:column;vertical-align:middle;text-align:center;margin:0 3px;line-height:1.2}
.frac .num{border-bottom:1.2px solid #202a36;padding:0 4px 2px;font-size:.9em}.frac .den{padding:2px 4px 0;font-size:.9em}
</style></head><body><main>${html.join('\n')}</main></body></html>`;
fs.writeFileSync(outPath, fullHtml, 'utf8');
console.log(`Compiled ${outPath}: ${embeddedCount} embedded images, ${(fullHtml.length / 1024 / 1024).toFixed(2)} MB`);
