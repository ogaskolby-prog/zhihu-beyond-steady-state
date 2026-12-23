const fs = require('fs');
const path = require('path');

const navy = '#172e42', blue = '#1164a6', red = '#b93320', green = '#006751', orange = '#c76208', gray = '#52687d';
let s = '<svg xmlns="http://www.w3.org/2000/svg" width="1380" height="860" viewBox="0 0 1380 860"><rect width="1380" height="860" fill="white"/><g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="' + navy + '">';

function text(x, y, a, f = 19, c = navy, w = 500, align = 'middle') {
  s += `<text x="${x}" y="${y}" font-size="${f}" font-weight="${w}" text-anchor="${align}" fill="${c}">${a}</text>`;
}
function line(d, c = navy, th = 2.8, dash = '', fill = 'none') {
  s += `<path d="${d}" fill="${fill}" stroke="${c}" stroke-width="${th}" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="${dash || 'none'}"/>`;
}
function box(x, y, w, h, b = 'white', c = navy, r = 0, d = '', sw = 2.6) {
  s += `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${r}" fill="${b}" stroke="${c}" stroke-width="${sw}" stroke-dasharray="${d || 'none'}"/>`;
}
function dot(x, y, c = navy, open = false, r = 5.0) {
  s += `<circle cx="${x}" cy="${y}" r="${r}" stroke="${c}" stroke-width="2.5" fill="${open ? 'white' : c}"/>`;
}
function gnd(x, y, c = navy) {
  line(`M${x - 22} ${y}h44m-35 9h26m-17 9h8`, c, 2.6);
}
function arrow(x1, y1, x2, y2, c = blue, th = 2.6) {
  const ang = Math.atan2(y2 - y1, x2 - x1);
  const hl = 11, ha = 0.42;
  const ax1 = x2 - hl * Math.cos(ang - ha), ay1 = y2 - hl * Math.sin(ang - ha);
  const ax2 = x2 - hl * Math.cos(ang + ha), ay2 = y2 - hl * Math.sin(ang + ha);
  line(`M${x1} ${y1}L${x2} ${y2}M${x2} ${y2}L${ax1.toFixed(1)} ${ay1.toFixed(1)}M${x2} ${y2}L${ax2.toFixed(1)} ${ay2.toFixed(1)}`, c, th);
}
function injTransformer(cx, yTop, yRail, xVy, xVx) {
  // 1:1 Isolation Transformer centered at cx
  box(cx - 52, yTop - 2, 104, 58, '#f8fbff', blue, 8, '', 2.0);
  // Primary coil (top, 3 arcs)
  let dp = `M${cx - 30} ${yTop + 14}`;
  for (let i = 0; i < 3; i++) dp += ` a 10 8 0 0 0 20 0`;
  line(dp, blue, 2.3);
  // Core bars
  line(`M${cx - 30} ${yTop + 27}h60M${cx - 30} ${yTop + 32}h60`, gray, 1.9);
  // Secondary coil (bottom, 3 arcs)
  let ds = `M${cx - 30} ${yTop + 45}`;
  for (let i = 0; i < 3; i++) ds += ` a 10 8 0 0 1 20 0`;
  line(ds, green, 2.3);
  // Leads down to v_y and v_x
  line(`M${cx - 30} ${yTop + 45}V${yTop + 66}H${xVy}V${yRail}`, green, 2.2);
  line(`M${cx + 30} ${yTop + 45}V${yTop + 66}H${xVx}V${yRail}`, green, 2.2);
  // OSC box on top-left
  box(cx - 134, yTop + 4, 66, 30, '#eef6ff', blue, 6, '', 2.2);
  text(cx - 101, yTop + 24, 'OSC', 15, blue, 700);
  line(`M${cx - 68} ${yTop + 24}H${cx - 44}V${yTop + 14}H${cx - 30}`, blue, 2.2);
  line(`M${cx - 68} ${yTop + 14}H${cx - 59}V${yTop - 9}H${cx + 30}V${yTop + 14}`, blue, 2.2);
  // Label cleanly to the right of box with daylight
  text(cx + 62, yTop + 21, '1:1 隔离', 13.5, gray, 600, 'start');
  text(cx + 62, yTop + 40, '注入变压器', 13.5, gray, 600, 'start');
}

// Title
text(28, 44, '图 1   电源环路 Bode 扫频接线原理图：注入电阻、隔离变压器、双通道测量与常见误注点', 27, navy, 700, 'start');

// Zone cards
box(24, 72, 650, 666, '#f8fafc', '#dce4ec', 14, '', 1.8);
box(704, 72, 652, 666, '#f5f9fc', '#dce4ec', 14, '', 1.8);
text(44, 104, '同步 Buck（第 01 篇）   上臂的两条支路都接在 x 端', 19.5, blue, 700, 'start');
text(724, 104, '隔离反激（第 06 篇）   LED 供电和分压上臂都接在 x 端', 19.5, red, 700, 'start');

// =========================================================================
// PANEL A: NON-ISOLATED BUCK (x = 24..674)
// =========================================================================
const yRailA = 236, yGndA = 656;

// Buck power stage box (x = 44..184)
box(44, 198, 140, 76, '#fff7f5', red, 8, '', 2.8);
text(114, 228, 'Buck 功率级', 17.5, red, 700);
text(114, 254, '24V→5V / 3A', 14.5, navy, 600);

// Output rail Vo -> Main Load (x=222) -> Point A R_inj (x=354..426) -> Feedback (x=572)
line(`M184 ${yRailA}H354`);
dot(222, yRailA);
text(222, yRailA - 18, 'Vo', 16.5, navy, 700);

// Main Load cleanly at x = 222 (completely left of Type III Op-Amp at x = 278!)
line(`M222 ${yRailA}V328`);
box(209, 328, 26, 74, 'white', navy);
line(`M222 402V${yGndA}`);
dot(222, yGndA);
text(198, 358, '主负载', 14.5, gray, 600, 'end');
text(198, 380, '1.67 Ω', 14.5, gray, 500, 'end');
text(198, 400, '(上游)', 13, gray, 500, 'end');

// Correct Injection Point A: v_y at x=306, R_inj at x=354..426, v_x at x=474
box(292, 204, 196, 86, '#edf9f2', green, 8, '6 4', 2.0);
line('M292 236H354');
box(354, 223, 72, 26, 'white', green, 3, '', 2.6);
text(390, 241, '20 Ω', 14.5, green, 700);
text(390, 278, 'A 正确注入点', 14, green, 700);
line(`M426 ${yRailA}H572`);

dot(306, yRailA, green);
dot(474, yRailA, blue);
// Labels cleanly outside the vertical drop lines (zero crossing!)
text(286, 224, 'v_y', 15.5, green, 700, 'end');
text(494, 224, 'v_x', 15.5, blue, 700, 'start');

// Isolation transformer & OSC above R_inj
injTransformer(390, 126, yRailA, 306, 474);

// Measurement Probes CH_B & CH_A cleanly below green box (wires at x=306 and x=474 clear of all text!)
line(`M306 ${yRailA}V322`, green, 2.1, '4 3');
box(262, 322, 92, 30, '#e8f7ee', green, 6, '', 2.0);
text(308, 342, 'CH_B (v_y)', 13.5, green, 700);

line(`M474 ${yRailA}V322`, blue, 2.1, '4 3');
box(428, 322, 92, 30, '#eaf3fc', blue, 6, '', 2.0);
text(474, 342, 'CH_A (v_x)', 13.5, blue, 700);

// Impedance callout cleanly below probes
text(308, 376, '← 0.21 Ω', 13.5, green, 700);
text(474, 376, '2.28 kΩ →', 13.5, blue, 700);

text(390,402,'A 点端口阻抗幅值（8 kHz）',13.5,gray,500);
// Feedback upper network at x = 572
dot(572, yRailA);
line(`M572 ${yRailA}V292`);
box(538, 292, 68, 92, 'white', navy, 6, '', 2.4);
text(572, 324, 'R1 10 kΩ', 13.5, navy, 600);
text(572, 346, '||', 13, gray, 600);
text(572, 368, 'R3 + C3', 13.5, navy, 600);
line(`M572 384V476`);

// FB Node at (572, 476) -> Rbot to GND
dot(572, 476);
text(594, 472, '分压', 15, red, 700, 'start');
line(`M572 476V522`);
box(559, 522, 26, 68, 'white', navy);
text(594, 550, 'Rbot', 14.5, gray, 600, 'start');
text(594, 572, '10 kΩ', 14.5, gray, 500, 'start');
line(`M572 590V${yGndA}`);
dot(572, yGndA);

// Divider side to amplifier summing node. B is a wire in this drawing.
line('M572 476H402');
dot(462,476,red);
text(472,454,'B  分压侧与求和点之间',13,red,700);
line('M320 504L402 458V550Z',blue,2.5,'','#f0f6fc');
text(389,483,'−',17,blue,700);
text(389,537,'+',17,blue,700);
text(369,510,'EA',14,blue,700);
line('M402 532H413 a 8 8 0 0 0 16 0 H438');text(448,537,'2.5 V',13,navy,600,'start');
line('M320 504H232 a 10 10 0 0 0 -20 0 H114 V278', blue,2.8);
arrow(114,294,114,276,blue,2.8);
text(74,369,'PWM',15,blue,700);
dot(421,476); dot(294,504);
line('M421 476V589H400 M312 589H294V504 M421 589V628H366M348 628H294V589 M348 616V640 M366 616V640');
dot(421,589);dot(294,589);
box(312,576,88,26,'white',navy,2);text(356,594,'R2 + C1',14,navy,600);
text(385,646,'C2',13,navy,600);
text(260,557,'补偿',13,gray,600);
// Ground bus Panel A
line(`M110 ${yGndA}H634`);
gnd(380, yGndA);
text(380, yGndA + 44, 'Buck 参考地 GND', 14.5, gray, 600);

// =========================================================================
// PANEL B: ISOLATED FLYBACK TL431 + OPTOCOUPLER (x = 704..1356)
// =========================================================================
const yRailB = 236, yGndB = 656;

// Flyback secondary box (x = 722..858)
box(722, 198, 136, 76, '#fff7f5', red, 8, '', 2.8);
text(790, 228, '反激副边输出', 16.5, red, 700);
text(790, 254, '12 V / 3 A', 14.5, navy, 600);

// Rail Vo -> Load (x=894) -> R_inj (x=966..1034) -> Split (x=1144) -> Slow (x=1278)
line(`M858 ${yRailB}H966`);
dot(894, yRailB);
text(886, yRailB - 18, 'Vo', 16.5, navy, 700, 'end');

// Main Load (4 Ohm, upstream of R_inj!) at x = 894
line(`M894 ${yRailB}V328`);
box(881, 328, 26, 74, 'white', navy);
line(`M894 402V${yGndB}`);
dot(894, yGndB);
text(872, 358, '主负载', 14.5, gray, 600, 'end');
text(872, 380, '4 Ω', 14.5, gray, 500, 'end');
text(872, 400, '(上游)', 13, gray, 500, 'end');

// Correct Injection Point A (before split!): v_y at x=934, R_inj at x=966..1034, v_x at x=1066
box(922, 204, 158, 86, '#edf9f2', green, 8, '6 4', 2.0);
line('M922 236H966');
box(966, 223, 68, 26, 'white', green, 3, '', 2.6);
text(1000, 241, '10 Ω', 14.5, green, 700);
text(1000, 278, 'A 分叉前注入', 13.0, green, 700);
line(`M1034 ${yRailB}H1278`);

dot(934, yRailB, green);
dot(1066, yRailB, blue);
text(947, 221, 'y', 15, green, 700, 'start');
text(1052, 221, 'x', 15, blue, 700, 'end');

// Isolation transformer & OSC above R_inj
injTransformer(1000, 126, yRailB, 934, 1066);

// Probes CH_B & CH_A cleanly below green box (ZERO overlap with Rled at x=1144!)
line(`M934 ${yRailB}V322`, green, 2.1, '4 3');
box(916, 322, 66, 30, '#e8f7ee', green, 6, '', 2.0);
text(949, 342, 'CH_B (y)', 12.5, green, 700);

line(`M1066 ${yRailB}V322`, blue, 2.1, '4 3');
box(1024, 322, 68, 30, '#eaf3fc', blue, 6, '', 2.0);
text(1058, 342, 'CH_A (x)', 12.5, blue, 700);

// Split node at x = 1144: Fast Lane down, Slow Lane right to x = 1278
dot(1144, yRailB, navy);
text(1144, yRailB - 18, '分叉点', 14, navy, 700);

// FAST LANE (x = 1144): Rled 750 Ohm -> Opto LED -> TL431 K -> GND
line(`M1144 ${yRailB}V286`, orange, 2.8);
box(1131, 286, 26, 62, '#fff9f0', orange, 2, '', 2.4);
// Put Rled label cleanly to the RIGHT of resistor (open daylight x=1164..1225!)
text(1165, 308, 'Rled', 13.5, orange, 700, 'start');
text(1165, 326, '750 Ω', 13.5, orange, 600, 'start');
text(1165, 344, '快通道', 12.5, orange, 700, 'start');

// Opto LED box at x = 1144, y = 376..430
line(`M1144 348V376`, orange, 2.8);
box(1112, 376, 64, 54, '#fff8ed', orange, 6, '', 2.4);
text(1144, 399, '光耦', 14.5, orange, 700);
text(1144, 419, 'LED', 13.5, orange, 600);

// Isolation optical link arrow from Opto LED left to Primary PWM box
box(722, 496, 136, 74, '#f0f6fc', blue, 8, '', 2.6);
text(790, 526, '原边光耦/PWM', 15.5, blue, 700);
text(790, 552, 'Rpull 2.2 kΩ', 13.5, gray, 600);
line(`M1112 403H968V532H904 a 10 10 0 0 0 -20 0 H860`, blue, 2.2, '6 5');
arrow(878, 532, 860, 532, blue, 2.4);
text(982, 504, '光隔离', 13.5, blue, 600, 'start');
// Return arrow from Primary PWM up to Flyback power stage
line(`M790 496V278`, blue, 2.6);
arrow(790, 294, 790, 276, blue, 2.6);

// TL431 block at x = 1144, y = 488..554
line(`M1144 430V488`, navy, 2.6);
dot(1144, 460, navy);
text(1130, 464, 'K', 14, navy, 700, 'end');
box(1110, 488, 68, 66, '#f4f8fc', navy, 6, '', 2.5);
text(1130, 573,'A',14,navy,700,'end');
text(1144, 526, 'TL431', 15.5, navy, 700);
line(`M1144 554V${yGndB}`, navy, 2.6);
dot(1144, yGndB, navy);

// SLOW LANE (x = 1278): WRONG POINT B box above Rtop 38 kOhm -> REF -> Rbot 10 kOhm -> GND
line(`M1278 ${yRailB}V252`, navy, 2.6);
line('M1278 252V336');dot(1278,273,red);text(1265,278,'B',16,red,700,'end');text(1265,301,'仅分压支路',12.5,red,600,'end');
box(1265, 336, 26, 70, 'white', navy);
text(1299, 366, 'Rtop', 13.5, navy, 600, 'start');
text(1299, 385, '38 kΩ', 13.5, navy, 600, 'start');
text(1299, 404, '慢通道', 12.5, gray, 600, 'start');
line(`M1278 406V522`, navy, 2.6);

// REF node at (1278, 522) connected cleanly into right edge of TL431 box (x = 1178)!
dot(1278, 522, navy);
line(`M1278 522H1178`, navy, 2.6);
text(1214, 542, 'REF', 13.5, navy, 700);

// Cc 22 nF between K (1144, 460) and REF (1278, 522)
line(`M1144 460H1204M1204 444V476M1218 444V476M1218 460H1250V522`, navy, 2.4);
dot(1250, 522, navy);
text(1212, 434, 'Cc 22 nF', 13.5, navy, 600);

// Rbot 10 kOhm below REF
line(`M1278 522V554`, navy, 2.6);
box(1265, 554, 26, 62, 'white', navy);
text(1299, 580, 'Rbot', 13.5, gray, 600, 'start');
text(1299, 599, '10 kΩ', 13.5, gray, 500, 'start');
line(`M1278 616V${yGndB}`, navy, 2.6);
dot(1278, yGndB, navy);

// Secondary Ground bus Panel B
line(`M866 ${yGndB}H1324`);
gnd(1060, yGndB);
text(1060, yGndB + 44, '反激副边参考地 GND_S', 14.5, gray, 600);

// =========================================================================
// BOTTOM SUMMARY BANNER
// =========================================================================
box(24, 756, 1332, 86, '#fff8f5', '#e4cfc6', 10, '', 2.0);
text(46, 788, 'A 点接法   变压器次级跨接注入电阻，主负载留在左边。红点 B 标出另一种切入位置，图中保持直连。', 18, red, 700, 'start');
text(46, 822, '通道约定   CH_B 取 y，CH_A 取 x。本文绘制 −Vy / Vx。共地探头仅用于已确认可安全接地的同一参考点。', 16.5, navy, 500, 'start');

s += '</g></svg>';
fs.mkdirSync(path.join(__dirname,'figures'),{recursive:true});
const outSvg = path.join(__dirname, 'figures', 'fig01_loop_sweep_test_schematic.svg');
fs.writeFileSync(outSvg, s, 'utf8');
console.log('Generated ' + outSvg + ' (' + s.length + ' bytes)');
