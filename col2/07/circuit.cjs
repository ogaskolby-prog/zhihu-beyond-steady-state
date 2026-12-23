const fs = require('fs');
const navy = '#172e42', blue = '#1164a6', red = '#b93320', green = '#006751', gray = '#52687d';
let s = '<svg xmlns="http://www.w3.org/2000/svg" width="1340" height="840" viewBox="0 0 1340 840"><rect width="1340" height="840" fill="white"/><g font-family="Microsoft YaHei, Noto Sans CJK SC, sans-serif" fill="' + navy + '">';
function text(x, y, a, f = 22, c = navy, w = 500, align = 'middle') {
  s += '<text x="' + x + '" y="' + y + '" font-size="' + f + '" font-weight="' + w + '" text-anchor="' + align + '" fill="' + c + '">' + a + '</text>';
}
function line(d, c = navy, th = 3, dash = '', fill = 'none') {
  s += '<path d="' + d + '" fill="' + fill + '" stroke="' + c + '" stroke-width="' + th + '" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="' + (dash || 'none') + '"/>';
}
function box(x, y, w, h, b = 'white', c = navy, r = 0, d = '') {
  s += '<rect x="' + x + '" y="' + y + '" width="' + w + '" height="' + h + '" rx="' + r + '" fill="' + b + '" stroke="' + c + '" stroke-width="3" stroke-dasharray="' + (d || 'none') + '"/>';
}
function dot(x, y, c = navy, open = false) {
  s += '<circle cx="' + x + '" cy="' + y + '" r="6" stroke="' + c + '" stroke-width="3" fill="' + (open ? 'white' : c) + '"/>';
}
function gnd(x, y) {
  line('M' + (x - 26) + ' ' + y + 'h52m-42 10h32m-22 10h12');
}
function inductorH(x0, y0, n = 4, rad = 13) {
  let d = 'M' + x0 + ' ' + y0;
  for (let i = 0; i < n; i++) d += ' a ' + rad + ' ' + rad + ' 0 0 1 ' + (2 * rad) + ' 0';
  line(d, navy, 3.2);
}

// Title
text(36, 46, '图 1    级联系统原理图：输入 LC EMI 滤波器 + 60 W 闭环 Buck 变换器', 30, navy, 700, 'start');

// Zone backgrounds
box(24, 76, 636, 620, '#f8fafc', 'none', 14);
box(686, 76, 630, 620, '#f0f6fa', 'none', 14);
line('M673 88V686', '#8095a5', 2.4, '8 8');
text(50, 118, '前级：输入 LC 滤波器与并联阻尼', 23, blue, 700, 'start');
text(712, 118, '后级：12 V / 5 A 闭环 Buck（母线 18 或 24 V）', 23, red, 700, 'start');

// --- LEFT ZONE: Vin -> Lf + RLf -> Cf + RCf -> Switchable Cd + Rd -> Interface ---
dot(58, 232, navy, true);
text(58, 196, 'Vs', 23, navy, 700);
text(58, 272, '滤波前', 19, gray);
text(58, 298, '直流源', 17, gray);
line('M64 232H106');

// Lf (x=106..210) + RLf (x=226..294)
inductorH(106, 232, 4, 13);
text(158, 194, 'Lf 100 μH', 20, navy, 600);
line('M210 232H226');
box(226, 218, 68, 28, 'white', navy);
text(267, 194, 'RLf 50 mΩ', 19, gray);
line('M294 232H673');

// Cf + RCf branch at x = 352
dot(352, 232);
line('M352 232V345M326 345H378M326 361H378M352 361V436');
box(338, 436, 28, 76, 'white', navy);
line('M352 512V606');
dot(352, 606);
text(314, 356, 'Cf', 20, navy, 600, 'end');
text(314, 384, '100 μF', 19, navy, 500, 'end');
text(314, 472, 'RCf', 18, gray, 500, 'end');
text(314, 496, '10 mΩ', 17, gray, 500, 'end');

// Switchable Parallel RC Damping Branch at x = 472 (inside dashed green box x = 408..582)
box(408, 280, 174, 292, '#edf9f2', green, 10, '6 5');
text(524, 315, '可选阻尼', 18, green, 700);
dot(472, 232, green);
line('M472 232V352', green, 3);
line('M446 352H498M446 368H498', green, 3.4);
line('M472 368V436', green, 3);
box(458, 436, 28, 76, 'white', green);
line('M472 512V606', green, 3);
dot(472, 606, green);
text(502, 360, 'Cd', 20, green, 700, 'start');
text(502, 386, '470 μF', 18, green, 500, 'start');
text(502, 468, 'Rd 总值', 17, green, 700, 'start');
text(502, 494, '0.56 Ω', 18, green, 500, 'start');
text(518, 552, '含 ESR', 16, green, 500);

// Left GND bus
line('M112 606H673');
gnd(240, 606);
text(240, 656, 'GND', 20, gray);

// --- INTERFACE PORT (x = 673) — wide clean daylight! ---
dot(673, 232, navy, true);
box(636, 166, 74, 34, 'white', 'none', 4);
text(673, 190, 'v_bus', 22, navy, 700);

// Opposing impedance arrows cleanly outside both boxes
line('M656 264H598M598 264L614 256M598 264L614 272', blue, 3.5);
text(628, 298, 'Zo(s)', 21, blue, 700);
line('M690 264H748M748 264L732 256M748 264L732 272', red, 3.5);
text(720, 298, 'Zi(s)', 21, red, 700);

// i_in arrow clearly right of v_bus
line('M702 212H762M762 212L746 205M762 212L746 219', red, 3.0);
text(748, 192, 'i_in', 20, red, 700);

// --- RIGHT ZONE: Regulated CCM Buck + Type III Feedback ---
line('M679 232H786');
box(786, 196, 114, 72, '#fff5f2', red, 8);
text(843, 226, '同步半桥', 20, red, 700);
text(843, 254, '占空比 d', 18, red, 600);
line('M843 268V346', navy, 2.5);
dot(843, 606);
line('M843 346V606', navy, 2.5);

// Buck output inductor L + RL
line('M900 232H924');
inductorH(924, 232, 4, 12);
text(972, 194, 'L 33 μH', 20, navy, 600);
line('M1020 232H1036');
box(1036, 218, 62, 28, 'white', navy);
text(1067, 194, 'RL 120 mΩ', 18, gray);
line('M1098 232H1276');

// Output capacitor Co + Re at x = 1138
dot(1138, 232);
line('M1138 232V345M1112 345H1164M1112 361H1164M1138 361V432');
box(1124, 432, 28, 70, 'white', navy);
line('M1138 502V606');
dot(1138, 606);
text(1106, 356, 'Co', 19, navy, 600, 'end');
text(1106, 382, '220 μF', 18, navy, 500, 'end');
text(1106, 466, 'Re', 18, gray, 500, 'end');
text(1106, 490, '10 mΩ', 17, gray, 500, 'end');

// Load at x = 1222, label cleanly to the right (no wire crossing!)
dot(1222, 232);
line('M1222 232V355');
box(1206, 355, 32, 110, 'white', navy);
line('M1222 465V606');
dot(1222, 606);
dot(1276, 232, navy, true);
text(1276, 194, 'Vo 12 V', 21, navy, 700);
text(1248, 396, '负载', 19, navy, 600, 'start');
text(1248, 422, '2.4 Ω', 17, navy, 600, 'start');
text(1248, 448, '5 A', 18, gray, 500, 'start');

// Right GND bus
line('M673 606H1222');
gnd(1010, 606);

// Voltage feedback loop (Type III -> PWM -> d)
line('M1182 232V562H1149 Q1138 540 1127 562 H1046 M1046 562L1059 555 M1046 562L1059 569', blue, 2.8);
dot(1182, 232, blue);
box(886, 534, 160, 56, '#e8f3fd', blue, 8);
text(966, 558, 'Type III 负反馈', 18, blue, 700);
text(966, 581, '24 V 时 12 kHz', 16, blue, 500);
line('M886 562H854 M832 562H807V268', blue, 2.8);
line('M854 562Q843 540 832 562',blue,2.8);
line('M807 268L799 284M807 268L815 284', blue, 3.0);
text(790, 420, 'PWM', 19, blue, 700, 'end');
text(790, 446, '调 d', 18, blue, 600, 'end');

// Bottom summary banner
box(24, 718, 1292, 96, '#fff8f5', '#e4c2b8', 10);
text(48, 756, '物理机制：低频稳压时，v_bus 升高 → 闭环自动减小占空比 d 稳住 Vo → 输入电流 i_in = P_in / v_bus 反而减小', 22, red, 700, 'start');
text(48, 794, '因此 Buck 在低频段表现为负增量输入电阻  R_in,inc = −η·Vbus² / Po（24 V 时约 −9.1 Ω，18 V 时缩至 −5.1 Ω）', 21, navy, 600, 'start');

fs.writeFileSync(__dirname + '/figures/fig01_input_filter_buck_schematic.svg', s + '</g></svg>');
console.log('Regenerated fig01_input_filter_buck_schematic.svg');
