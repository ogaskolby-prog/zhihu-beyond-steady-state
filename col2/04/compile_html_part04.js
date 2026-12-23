const fs = require('fs');
const path = require('path');

const dir = __dirname;
const mdPath = path.join(dir, 'pcmc_subharmonic_part04.md');
const outPath = path.join(dir, 'pcmc_subharmonic_part04_readable.html');

const md = fs.readFileSync(mdPath, 'utf8');

function escapeHtml(s) {
  return s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
}

function replaceFracBalanced(str) {
  let out = str;
  let guard = 0;
  while (out.includes('\\frac{') && guard++ < 25) {
    const idx = out.indexOf('\\frac{');
    let p = idx + 6;
    let depth = 1;
    while (p < out.length && depth > 0) {
      if (out[p] === '{') depth++;
      else if (out[p] === '}') depth--;
      p++;
    }
    const num = out.slice(idx + 6, p - 1);
    while (p < out.length && out[p] === ' ') p++;
    if (out[p] !== '{') break;
    const dStart = p + 1;
    p = dStart;
    depth = 1;
    while (p < out.length && depth > 0) {
      if (out[p] === '{') depth++;
      else if (out[p] === '}') depth--;
      p++;
    }
    const den = out.slice(dStart, p - 1);
    out = out.slice(0, idx) + `<span class="frac"><span class="num">${replaceFracBalanced(num)}</span><span class="den">${replaceFracBalanced(den)}</span></span>` + out.slice(p);
  }
  return out;
}

function latexToReadable(tex) {
  let s = tex.trim().replace(/\^\\circ/g, '°').replace(/\\sin\b/g, ' sin');
  const repls = [
    [/\\mathrm\{([^}]*)\}/g, '$1'],
    [/\\text\{([^}]*)\}/g, '$1'],
    [/\\min_\{([^}]*)\}/g, 'min<sub>$1</sub>'],
    [/\\max_\{([^}]*)\}/g, 'max<sub>$1</sub>'],
    [/\\left|\\right/g, ''],
    [/\\bigl|\\bigr|\\Bigl|\\Bigr/g, ''],
    [/\\qquad/g, '&emsp;&emsp;'],
    [/\\quad/g, '&emsp;'],
    [/\\infty/g, '∞'],
    [/\\approx/g, '≈'],
    [/\\propto/g, '∝'],
    [/\\in/g, '∈'],
    [/\\alpha/g, 'α'],
    [/\\Delta/g, 'Δ'],
    [/\\tau/g, 'τ'],
    [/\\mathrm/g, ''],
    [/\\omega/g, 'ω'],
    [/\\pi/g, 'π'],
    [/\\mu/g, 'μ'],
    [/\\Omega/g, 'Ω'],
    [/\\cdot/g, '·'],
    [/\\times/g, '×'],
    [/\\le/g, '≤'],
    [/\\ge/g, '≥'],
    [/\\sim/g, '~'],
    [/\\pm/g, '±'],
    [/\\to/g, '→'],
    [/\\,/g, ' ']
  ];
  for (const [re, rep] of repls) s = s.replace(re, rep);
  s = replaceFracBalanced(s);
  s = s.replace(/_\{([^}]*)\}/g, '<sub>$1</sub>');
  s = s.replace(/_([a-zA-Z0-9])/g, '<sub>$1</sub>');
  s = s.replace(/\^\{([^}]*)\}/g, '<sup>$1</sup>');
  s = s.replace(/\^([0-9])/g, '<sup>$1</sup>');
  s = s.replace(/\{|\}/g, '');
  s = s.replace(/\\/g, '');
  return s;
}

function inlineFormat(line) {
  const codes = [];
  line = line.replace(/`([^`]+)`/g, (_, c) => {
    codes.push(`<code>${escapeHtml(c)}</code>`);
    return `@@CODE${codes.length - 1}@@`;
  });
  const maths = [];
  line = line.replace(/\$([^$]+)\$/g, (_, m) => {
    maths.push(`<span class="math-inline">${latexToReadable(m)}</span>`);
    return `@@MATH${maths.length - 1}@@`;
  });
  line = line.replace(/\[([^\]]+)\]\(([^)]+)\)/g, '<a href="$2" target="_blank" rel="noopener">$1</a>');
  line = line.replace(/\*\*([^*]+)\*\*/g, '<strong>$1</strong>');
  line = line.replace(/\*([^*]+)\*/g, '<em>$1</em>');
  line = line.replace(/@@MATH(\d+)@@/g, (_, i) => maths[Number(i)]);
  line = line.replace(/@@CODE(\d+)@@/g, (_, i) => codes[Number(i)]);
  return line;
}

const lines = md.replace(/\r\n/g, '\n').split('\n');
const html = [];
let i = 0;
let embeddedCount = 0;

while (i < lines.length) {
  const line = lines[i];
  if (/^\s*$/.test(line)) { i++; continue; }
  if (line.trim().startsWith('```')) {
    const codeLines = [];
    i++;
    while (i < lines.length && !lines[i].trim().startsWith('```')) {
      codeLines.push(escapeHtml(lines[i])); i++;
    }
    i++;
    html.push(`<pre><code>${codeLines.join('\n')}</code></pre>`);
    continue;
  }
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
    } else {
      eq = eq.slice(2, -2);
    }
    html.push(`<div class="equation">${latexToReadable(eq)}</div>`);
    i++; continue;
  }
  const imgMatch = line.trim().match(/^!\[([^\]]*)\]\(([^)]+)\)$/);
  if (imgMatch) {
    const caption = imgMatch[1];
    const absPath = path.join(dir, imgMatch[2]);
    if (!fs.existsSync(absPath)) throw new Error(`Missing image: ${absPath}`);
    const b64 = fs.readFileSync(absPath).toString('base64');
    embeddedCount++;
    html.push(`<figure><img src="data:image/png;base64,${b64}" alt="${escapeHtml(caption)}"><figcaption>${escapeHtml(caption)}</figcaption></figure>`);
    i++; continue;
  }
  if (/^>\s?/.test(line.trim())) {
    const bq = [];
    while (i < lines.length && /^>\s?/.test(lines[i].trim())) { bq.push(lines[i].trim().replace(/^>\s?/, '')); i++; }
    html.push(`<blockquote>${bq.map(l => inlineFormat(l)).join('<br>')}</blockquote>`);
    continue;
  }
  if (line.trim().startsWith('|') && i + 1 < lines.length && /^\|[\s:|\-]+\|$/.test(lines[i + 1].trim())) {
    const headers = line.trim().slice(1, -1).split('|').map(s => s.trim());
    i += 2;
    const rows = [];
    while (i < lines.length && lines[i].trim().startsWith('|')) {
      rows.push(lines[i].trim().slice(1, -1).split('|').map(s => s.trim())); i++;
    }
    let tbl = '<table><thead><tr>' + headers.map(h => `<th>${inlineFormat(h)}</th>`).join('') + '</tr></thead><tbody>';
    for (const r of rows) tbl += '<tr>' + r.map(c => `<td>${inlineFormat(c)}</td>`).join('') + '</tr>';
    html.push(tbl + '</tbody></table>');
    continue;
  }
  if (/^- /.test(line)) {
    const items = [];
    while (i < lines.length && /^- /.test(lines[i])) { items.push(`<li>${inlineFormat(lines[i].slice(2).trim())}</li>`); i++; }
    html.push(`<ul>${items.join('')}</ul>`);
    continue;
  }
  if (/^\d+\. /.test(line)) {
    const items = [];
    while (i < lines.length && /^\d+\. /.test(lines[i])) { items.push(`<li>${inlineFormat(lines[i].replace(/^\d+\. /, '').trim())}</li>`); i++; }
    html.push(`<ol>${items.join('')}</ol>`);
    continue;
  }
  const pLines = [];
  while (i < lines.length && lines[i].trim() !== '' && !/^(#|>|\||- |\d+\. |---|\$\$|!\[|```)/.test(lines[i].trim())) {
    pLines.push(lines[i].trim()); i++;
  }
  if (pLines.length === 0) {
    html.push(`<p>${inlineFormat(lines[i].trim())}</p>`); i++;
  } else {
    html.push(`<p>${inlineFormat(pLines.join(' '))}</p>`);
  }
}

const fullHtml = `<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>占空比超过 50%，为什么峰值电流模式会冒出大小波？</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#f3f5f8;color:#202a36;font-family:"Microsoft YaHei","Noto Sans CJK SC","PingFang SC",Arial,sans-serif;font-size:17.5px;line-height:1.88}
main{max-width:960px;margin:26px auto;background:#fff;padding:38px 52px 60px;border-radius:8px;box-shadow:0 2px 14px rgba(17,27,40,.06)}
h1{font-size:30px;line-height:1.4;margin:0 0 18px;font-weight:700;color:#111b28}
h2{font-size:22px;line-height:1.45;margin:34px 0 14px;font-weight:700;color:#111b28;border-left:4px solid #2166ac;padding-left:12px}
h3{font-size:18.5px;margin:24px 0 10px;color:#1e293b}
p{margin:0 0 16px}
blockquote{margin:18px 0 22px;padding:14px 18px;background:#f5f8fc;border-left:4px solid #2166ac;border-radius:0 6px 6px 0;color:#334155;font-size:16px}
ul,ol{margin:0 0 18px;padding-left:26px}
li{margin:7px 0}
hr{border:none;border-top:1px solid #d8dee8;margin:30px 0}
figure{margin:26px 0 30px;text-align:center}
figure>img{display:block;width:100%;height:auto;margin:0 auto;border:1px solid #e5e9f0;border-radius:6px}
figcaption{font-size:14.5px;line-height:1.55;color:#64748b;margin-top:9px}
table{border-collapse:collapse;width:100%;margin:20px 0;font-size:15.5px}
th,td{border:1px solid #d8dee8;padding:9px 12px;text-align:left}
th{background:#eef2f6;font-weight:700;color:#111b28}
tbody tr:nth-child(even){background:#fafbfd}
a{color:#2166ac;text-decoration:none}
a:hover{text-decoration:underline}
code{font-family:Consolas,"Courier New",monospace;font-size:.92em;background:#f1f5f9;padding:1px 5px;border-radius:4px;color:#0f172a}
pre{background:#f8fafc;border:1px solid #d8dee8;border-radius:6px;padding:14px 16px;overflow-x:auto;margin:18px 0 22px;line-height:1.6}
pre>code{background:none;padding:0;font-size:14.5px}
.equation{display:block;text-align:center;margin:18px 0 22px;padding:12px 16px;background:#f8fafc;border:1px solid #e2e8f0;border-radius:6px;font-family:"Cambria Math","Times New Roman",serif;font-size:19px;overflow-x:auto}
.math-inline{font-family:"Cambria Math","Times New Roman",serif;font-size:1.03em}
.frac{display:inline-flex;flex-direction:column;vertical-align:middle;text-align:center;margin:0 3px;line-height:1.2}
.frac .num{border-bottom:1.2px solid #202a36;padding:0 4px 2px;font-size:.9em}
.frac .den{padding:2px 4px 0;font-size:.9em}
@media(max-width:720px){main{margin:0;padding:22px 18px;border-radius:0}h1{font-size:24px}table{display:block;overflow-x:auto}}
</style>
</head>
<body>
<main>
${html.join('\n')}
</main>
</body>
</html>`;

fs.writeFileSync(outPath, fullHtml, 'utf8');
console.log(`Compiled ${outPath}: ${embeddedCount} embedded images, ${(fullHtml.length / 1024 / 1024).toFixed(2)} MB`);
