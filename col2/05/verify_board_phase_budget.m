function results = verify_board_phase_budget()
%VERIFY_BOARD_PHASE_BUDGET Column 2 Article 05 analytical verification & figures 1..5
%   Non-isolated Synchronous CCM Buck (VMC + Type III), Vin=24 V, Vo=5 V, Io=3 A, fsw=100 kHz.
%   Stacks 4 realistic board-level degradations on the SAME fixed compensator:
%     L0: Nominal (L=47 uH, C=100 uF, no RC, no op-amp pole, no delay)
%     L1: + MLCC DC-bias derating (C: 100 -> 60 uF, -40%)
%     L2: + Inductor roll-off (L: 47 -> 33 uH, -30%)
%     L3: + Voltage-sense RC filter (Rf=1 kOhm, Cf=6.8 nF -> frc=23.40 kHz)
%     L4: + Op-amp/driver pole (fop=100 kHz) + propagation delay (td=1.0 us) [Worst-Case]
%   Then scans (L,C) corners and redesigns ("Fix"):
%     Cf=1.5 nF (frc=106.1 kHz), upgraded MLCC (Cmin=80 uF), fc_nom=6.5 kHz Type III.
%   Note: Uses exact exp(-j*w*td) on dense log grid (no Pade artifact) for PM/GM/Ms.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Locked Parameters & Exact Delay Frequency Grid
p = struct();
p.Vin = 24.0; p.Vo = 5.0; p.Io = 3.0;
p.Rload = p.Vo / p.Io;       % 5/3 Ohm
p.RL = 0.020;                % 20 mOhm DCR
p.Resr = 0.005;              % 5 mOhm MLCC
p.fsw = 100e3; p.Tsw = 1/p.fsw;
p.Vm = 1.0;

% Nominal vs worst-case vs redesigned hardware
p.L_nom = 47e-6;  p.L_wc = 33e-6;  p.L_hi = 52e-6;
p.C_nom = 100e-6; p.C_wc = 60e-6;  p.C_fix_min = 80e-6; p.C_hi = 110e-6;
p.Rf = 1000.0;
p.Cf_bad = 6.8e-9;   p.frc_bad = 1/(2*pi*p.Rf*p.Cf_bad);   % 23.405 kHz
p.Cf_fix = 1.5e-9;   p.frc_fix = 1/(2*pi*p.Rf*p.Cf_fix);   % 106.103 kHz
p.fop = 100e3;       p.td = 1.0e-6;                        % 1.0 us prop delay

f = logspace(2, 5.4, 40000);
w = 2 * pi * f;
s = tf('s');

%% 2. Design Nominal Type III (fc = 10 kHz) & Redesigned Fix Type III (fc approx 6.5 kHz)
% Nominal plant (L0)
Gvd_nom = buckGvd(p.Vin, p.L_nom, p.RL, p.C_nom, p.Resr, p.Rload, p.Vm, s);
fz1_n = 1.2e3; fz2_n = 1.8e3; fp1_n = 55e3; fp2_n = 95e3; fc_nom_tgt = 10.0e3;
Gc_nom_u = (1 + s/(2*pi*fz1_n)) * (1 + s/(2*pi*fz2_n)) / (s * (1 + s/(2*pi*fp1_n)) * (1 + s/(2*pi*fp2_n)));
% Retain the controller used by the original switching simulations.
assert(abs(dcgain(Gvd_nom)-p.Vin/p.Vm/(1+p.RL/p.Rload))<1e-9);
K_nom = 999.9945588200926;
fprintf('K for exact 10k crossover (not applied) %.9f\n',1/abs(evalfr(Gc_nom_u*Gvd_nom,1j*2*pi*fc_nom_tgt)));
Gc_nom = K_nom * Gc_nom_u;

% Redesigned Fix Type III (designed with frc_fix, fop, td included at nominal L/C)
fz1_f = 1.0e3; fz2_f = 1.5e3; fp1_f = 65e3; fp2_f = 110e3; fc_fix_tgt = 6.5e3;
Gc_fix_u = (1 + s/(2*pi*fz1_f)) * (1 + s/(2*pi*fz2_f)) / (s * (1 + s/(2*pi*fp1_f)) * (1 + s/(2*pi*fp2_f)));
H_fix_nom = evalLoop(p.Vin, p.L_nom, p.RL, p.C_nom, p.Resr, p.Rload, p.Vm, Gc_fix_u, p.frc_fix, p.fop, p.td, 2*pi*fc_fix_tgt);
K_fix = 410.20291218743415;
fprintf('K for exact 6.5k crossover (not applied) %.9f\n',1/abs(H_fix_nom));
Gc_fix = K_fix * Gc_fix_u;

%% 3. Waterfall Layer Audit (Fixed Gc_nom across L0..L4 + Fix Nominal)
layers = { ...
    struct('name','L0: 标称理想',       'L',p.L_nom, 'C',p.C_nom, 'frc',Inf,       'fop',Inf,   'td',0,    'Gc',Gc_nom), ...
    struct('name','L1: +MLCC偏压(-40%)','L',p.L_nom, 'C',p.C_wc,  'frc',Inf,       'fop',Inf,   'td',0,    'Gc',Gc_nom), ...
    struct('name','L2: +电感跌落(-30%)','L',p.L_wc,  'C',p.C_wc,  'frc',Inf,       'fop',Inf,   'td',0,    'Gc',Gc_nom), ...
    struct('name','L3: +RC滤波(23.4k)', 'L',p.L_wc,  'C',p.C_wc,  'frc',p.frc_bad, 'fop',Inf,   'td',0,    'Gc',Gc_nom), ...
    struct('name','L4: +运放/延迟(最坏)','L',p.L_wc, 'C',p.C_wc,  'frc',p.frc_bad, 'fop',p.fop, 'td',p.td, 'Gc',Gc_nom), ...
    struct('name','Fix: 标称板级',       'L',p.L_nom, 'C',p.C_nom, 'frc',p.frc_fix, 'fop',p.fop, 'td',p.td, 'Gc',Gc_fix), ...
    struct('name','Fix: 最小 PM(33u/80u)','L',p.L_wc,'C',p.C_fix_min,'frc',p.frc_fix,'fop',p.fop,'td',p.td,'Gc',Gc_fix) ...
};

fprintf('=== Article 05 Waterfall Phase Budget (24V->5V/3A, 100kHz VMC + Type III) ===\n');
fprintf('LC f0: nom=%.2f kHz | L1(60uF)=%.2f kHz | L2(33uH,60uF)=%.2f kHz\n', ...
    1/(2*pi*sqrt(p.L_nom*p.C_nom))/1e3, 1/(2*pi*sqrt(p.L_nom*p.C_wc))/1e3, 1/(2*pi*sqrt(p.L_wc*p.C_wc))/1e3);
fprintf('frc_bad = %.2f kHz (6.8nF/1k) | frc_fix = %.2f kHz (1.5nF/1k)\n\n', p.frc_bad/1e3, p.frc_fix/1e3);

Lstats = struct([]);
Lresp = cell(1, numel(layers));
for k = 1:numel(layers)
    ly = layers{k};
    H = evalLoop(p.Vin, ly.L, p.RL, ly.C, p.Resr, p.Rload, p.Vm, ly.Gc, ly.frc, ly.fop, ly.td, w);
    st = calcMarginsExact(f, H);
    Lresp{k} = H;
    Lstats(k).name = ly.name;
    Lstats(k).fc_kHz = st.fc_kHz; Lstats(k).PM = st.PM;
    Lstats(k).GM_dB = st.GM_dB;  Lstats(k).Ms = st.Ms;
    Lstats(k).nCross = st.nCross; Lstats(k).f180_kHz = st.f180_kHz;
    Lstats(k).stable = (st.PM > 0 && st.GM_dB > 0 && st.nCross == 1);
    % Phase losses at this layer's own crossover frequency
    f_eval = st.fc_kHz * 1e3;
    Lstats(k).loss_rc_deg = atan(f_eval / ly.frc) * 180 / pi;
    Lstats(k).loss_op_deg = atan(f_eval / ly.fop) * 180 / pi;
    Lstats(k).loss_td_deg = 360 * f_eval * ly.td;
    fprintf('  %-20s | fc=%5.2f kHz | PM=%6.2f deg | GM=%6.2f dB | Ms=%5.2f | RC=-%4.1f OP=-%4.1f TD=-%4.1f | nCross=%d\n', ...
        ly.name, st.fc_kHz, st.PM, st.GM_dB, st.Ms, Lstats(k).loss_rc_deg, Lstats(k).loss_op_deg, Lstats(k).loss_td_deg, st.nCross);
end

% Headline sanity assertions
assert(Lstats(1).PM > 55 && Lstats(1).Ms < 1.38, 'Nominal should be clean (~60 deg, Ms<1.38)');
assert(Lstats(5).PM < 20 && Lstats(5).Ms > 3.0, 'Worst-case L4 should severely collapse');
assert(Lstats(7).PM >= 55 && Lstats(7).GM_dB >= 10 && Lstats(7).Ms <= 1.52, 'Fix worst-case must meet targets');

%% 4. (L, C) Corner Grid Audit: Original vs Fix
Lgrid = [33e-6, 47e-6, 52e-6];
Cgrid_orig = [60e-6, 100e-6, 110e-6];
Cgrid_fix  = [80e-6, 100e-6, 110e-6];

PM_orig = zeros(3,3); Ms_orig = zeros(3,3); GM_orig = zeros(3,3);
PM_fix  = zeros(3,3); Ms_fix  = zeros(3,3); GM_fix  = zeros(3,3);
for i = 1:3
    for j = 1:3
        Ho = evalLoop(p.Vin, Lgrid(i), p.RL, Cgrid_orig(j), p.Resr, p.Rload, p.Vm, Gc_nom, p.frc_bad, p.fop, p.td, w);
        so = calcMarginsExact(f, Ho);
        PM_orig(i,j) = so.PM; Ms_orig(i,j) = so.Ms; GM_orig(i,j) = so.GM_dB;

        Hf = evalLoop(p.Vin, Lgrid(i), p.RL, Cgrid_fix(j), p.Resr, p.Rload, p.Vm, Gc_fix, p.frc_fix, p.fop, p.td, w);
        sf = calcMarginsExact(f, Hf);
        PM_fix(i,j) = sf.PM; Ms_fix(i,j) = sf.Ms; GM_fix(i,j) = sf.GM_dB;
    end
end
fprintf('\n=== Corner Grid Audit (Orig: 33/47/52 uH x 60/100/110 uF) ===\n');
fprintf('  Orig PM min=%.2f deg, max=%.2f deg | GM min=%.2f dB | Ms max=%.2f\n', min(PM_orig(:)), max(PM_orig(:)), min(GM_orig(:)), max(Ms_orig(:)));
fprintf('  Fix  PM min=%.2f deg, max=%.2f deg | GM min=%.2f dB | Ms max=%.2f\n', min(PM_fix(:)), max(PM_fix(:)), min(GM_fix(:)), max(Ms_fix(:)));
assert(min(PM_fix(:)) >= 55 && min(GM_fix(:)) >= 10 && max(Ms_fix(:)) <= 1.52, 'Every Fix corner must pass targets!');

%% 5. RC Cutoff Sweep & Analog vs Digital Delay Phase Loss
frc_sw = logspace(log10(15e3), log10(200e3), 120);
pm_rc = zeros(size(frc_sw)); ms_rc = zeros(size(frc_sw));
for k = 1:numel(frc_sw)
    Hk = evalLoop(p.Vin, p.L_wc, p.RL, p.C_wc, p.Resr, p.Rload, p.Vm, Gc_nom, frc_sw(k), p.fop, p.td, w);
    sk = calcMarginsExact(f, Hk);
    pm_rc(k) = sk.PM; ms_rc(k) = sk.Ms;
end

% Controlled comparison. Only one parameter group changes per row.
cases = [p.frc_bad,0,p.C_wc; p.frc_fix,0,p.C_wc; p.frc_fix,1,p.C_wc; p.frc_fix,1,p.C_fix_min];
isolation = nan(4,4);
for k=1:4
    cc=Gc_nom;
    if cases(k,2)==1, cc=Gc_fix; end
    t=calcMarginsExact(f,evalLoop(p.Vin,p.L_wc,p.RL,cases(k,3),p.Resr,p.Rload,p.Vm,cc,cases(k,1),p.fop,p.td,w));
    isolation(k,:)=[t.fc_kHz t.PM t.GM_dB t.Ms];
end
disp('fc/kHz PM/deg GM/dB Ms: L4, RC only, RC+Gc, RC+Gc+C'); disp(isolation);
assert(abs(Lstats(5).PM-6.89944)<0.002 && abs(Lstats(7).Ms-1.51488)<.0001);
%% 6. Save MAT
results = struct('isolation',isolation,'p', p, 'Lstats', Lstats, 'Lgrid', Lgrid, 'Cgrid_orig', Cgrid_orig, 'Cgrid_fix', Cgrid_fix, ...
    'PM_orig', PM_orig, 'GM_orig', GM_orig, 'Ms_orig', Ms_orig, ...
    'PM_fix', PM_fix, 'GM_fix', GM_fix, 'Ms_fix', Ms_fix, ...
    'frc_sw', frc_sw, 'pm_rc', pm_rc, 'ms_rc', ms_rc, ...
    'type3_nom', [fz1_n, fz2_n, fp1_n, fp2_n, K_nom], ...
    'type3_fix', [fz1_f, fz2_f, fp1_f, fp2_f, K_fix]);
save(fullfile(root, 'part05_analytical_data.mat'), 'results', 'Gc_nom', 'Gc_fix');
fprintf('Saved %s\n', fullfile(root, 'part05_analytical_data.mat'));

%% 7. Export Figures 1..5 (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 50 148] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig01Waterfall(fullfile(figDir, 'fig01_phase_budget_waterfall_and_bode.png'), f, Lresp, Lstats, fn, cBlue, cOrange, cPurple, cRed, cGreen, cGray);
drawFig02Corners(fullfile(figDir, 'fig02_LC_corner_PM_Ms_heatmap.png'), PM_orig, Ms_orig, PM_fix, Ms_fix, fn);
drawFig03RcSweep(fullfile(figDir, 'fig03_rc_cutoff_and_phase_loss.png'), frc_sw, pm_rc, ms_rc, p, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFig04Nyquist(fullfile(figDir, 'fig04_nominal_worst_fix_nyquist.png'), f, Lresp, Lstats, fn, cBlue, cRed, cGreen, cGray, cBorder);
drawFig05AnalogDigital(fullfile(figDir, 'fig05_analog_vs_digital_delay_budget.png'), p, fn, cBlue, cRed, cOrange, cGreen, cGray, cBorder);
fprintf('Saved figures fig01..fig05 to %s\n', figDir);
end

%% ===== Helpers =====
function G = buckGvd(Vin, L, RL, C, Resr, Rload, Vm, s)
num = (Vin / Vm) * (1 + s * C * Resr);
den = 1 + RL/Rload + (L/Rload + C*(RL + Resr*(1 + RL/Rload)))*s + L*C*(1 + Resr/Rload)*s^2;
G = num / den;
end

function H = evalLoop(Vin, L, RL, C, Resr, Rload, Vm, Gc, frc, fop, td, w)
sw = 1j * w;
Gvd = (Vin / Vm) * (1 + sw * C * Resr) ./ (1 + RL/Rload + (L/Rload + C*(RL + Resr*(1 + RL/Rload))).*sw + L*C*(1 + Resr/Rload).*sw.^2);
Gc_fr = squeeze(freqresp(Gc, w)).';
if isrow(w), Gc_fr = reshape(Gc_fr, size(w)); end
Hrc = 1; if isfinite(frc), Hrc = 1 ./ (1 + sw / (2*pi*frc)); end
Hop = 1; if isfinite(fop), Hop = 1 ./ (1 + sw / (2*pi*fop)); end
Htd = 1; if td > 0, Htd = exp(-sw * td); end
H = Gc_fr .* Gvd .* Hrc .* Hop .* Htd;
end

function st = calcMarginsExact(f, H)
mag = abs(H);
ph_u = unwrap(angle(H)) * 180 / pi;
if ph_u(1) > 0, ph_u = ph_u - 360; end

% Gain crossovers (|H| = 1)
dmag = mag - 1;
idx_c = find(dmag(1:end-1) .* dmag(2:end) <= 0);
fc_list = []; pm_list = [];
for m = 1:numel(idx_c)
    k = idx_c(m);
    t = -dmag(k) / (dmag(k+1) - dmag(k) + eps);
    fc_m = f(k) + t * (f(k+1) - f(k));
    ph_m = ph_u(k) + t * (ph_u(k+1) - ph_u(k));
    fc_list(end+1) = fc_m; %#ok<AGROW>
    pm_list(end+1) = 180 + ph_m; %#ok<AGROW>
end
% Phase crossovers (angle = -180 deg)
dph = ph_u + 180;
idx_p = find(dph(1:end-1) .* dph(2:end) <= 0);
gm_list = []; f180_list = [];
for m = 1:numel(idx_p)
    k = idx_p(m);
    t = -dph(k) / (dph(k+1) - dph(k) + eps);
    fp_m = f(k) + t * (f(k+1) - f(k));
    mg_m = mag(k) + t * (mag(k+1) - mag(k));
    f180_list(end+1) = fp_m; %#ok<AGROW>
    gm_list(end+1) = -20 * log10(mg_m); %#ok<AGROW>
end
if isempty(fc_list), fc_kHz = NaN; PM = NaN;
else, [PM, im] = min(pm_list); fc_kHz = fc_list(im) / 1e3; end
if isempty(gm_list), GM_dB = Inf; f180_kHz = NaN;
else, [GM_dB, ig] = min(gm_list); f180_kHz = f180_list(ig) / 1e3; end
Ms = max(abs(1 ./ (1 + H)));
st = struct('fc_kHz', fc_kHz, 'PM', PM, 'GM_dB', GM_dB, 'Ms', Ms, 'nCross', numel(fc_list), 'f180_kHz', f180_kHz);
end

function drawFig01Waterfall(outPath, f, Lresp, Lstats, fn, cBlue, cOrange, cPurple, cRed, cGreen, cGray)
fig = figure('Color', 'w', 'Position', [80 80 1320 530], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Phase Margin Waterfall Bars (L0..L4 + Fix WC)
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
idxs = [1, 2, 3, 4, 5, 7];
lbls = {'L0 标称', 'L1 +偏压C', 'L2 +跌落L', 'L3 +RC滤波', 'L4 +运放/延迟', 'Fix 最小 PM'};
pms = [Lstats(idxs).PM];
cols = [cBlue; cOrange; cPurple; [210 70 40]/255; cRed; cGreen];
b = bar(ax1, 1:numel(idxs), pms, 0.62, 'FaceColor', 'flat', 'EdgeColor', 'none', 'HandleVisibility', 'off');
b.CData = cols;
yline(ax1, 45, '--', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', '45° 常见参考线');
for k = 1:numel(idxs)
    text(ax1, k, pms(k) + 2.2, sprintf('%.1f°\n(f_c=%.1fk)', pms(k), Lstats(idxs(k)).fc_kHz), ...
        'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 7.9, 'FontWeight', 'bold', 'Color', cols(k,:));
end
xticks(ax1, 1:numel(idxs)); xticklabels(ax1, lbls);
ylim(ax1, [0 78]); ylabel(ax1, '相位裕度 PM (°)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 逐项叠加板级损耗：PM 从 64.7° 跌到 6.9°', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 8.8);
legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8.2);

% Panel B: Open-Loop Phase Comparison (L0, L3, L4, Fix WC)
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
sel = [1, 4, 5, 7]; pcols = {cBlue, cOrange, cRed, cGreen}; pls = {'-', '--', '-', '-.'};
for m = 1:numel(sel)
    k = sel(m);
    ph = unwrap(angle(Lresp{k})) * 180 / pi;
    if ph(1) > 0, ph = ph - 360; end
    semilogx(ax2, f/1e3, ph, pls{m}, 'Color', pcols{m}, 'LineWidth', 1.9, ...
        'DisplayName', sprintf('%s (PM=%.1f°)', Lstats(k).name, Lstats(k).PM));
end
yline(ax2, -180, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax2, -135, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax2, [1 120]); ylim(ax2, [-480 0]); yticks(ax2, -450:90:0);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '开环相位 ∠T (°)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 平均模型相位局部（50 kHz 以上仅示外推）', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.8);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig02Corners(outPath, PM_orig, Ms_orig, PM_fix, Ms_fix, fn)
fig = figure('Color', 'w', 'Position', [80 80 1280 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Original Corners PM (with Ms in cell text)
ax1 = nexttile(tl, 1);
imagesc(ax1, PM_orig, [0 70]); colormap(ax1, flipud(hot(256)));
% Better readable blue-green-amber-red map manually built
cmap = [linspace(0.78,0.95,85)' linspace(0.18,0.58,85)' linspace(0.18,0.18,85)'; ...
        linspace(0.95,0.98,85)' linspace(0.58,0.88,85)' linspace(0.18,0.45,85)'; ...
        linspace(0.98,0.16,86)' linspace(0.88,0.56,86)' linspace(0.45,0.38,86)'];
colormap(ax1, cmap); cb1 = colorbar(ax1); cb1.Label.String = 'PM (°)'; cb1.Label.FontName = fn;
xticks(ax1, 1:3); xticklabels(ax1, {'60 μF','100 μF','110 μF'});
yticks(ax1, 1:3); yticklabels(ax1, {'33 μH','47 μH','52 μH'});
xlabel(ax1, '有效电容 C', 'FontName', fn, 'FontSize', 10);
ylabel(ax1, '有效电感 L', 'FontName', fn, 'FontSize', 10);
title(ax1, 'A. 原方案角点体检 (f_{rc}=23.4 kHz, 偏压Cmin=60 μF)', 'FontName', fn, 'FontSize', 10.4, 'FontWeight', 'bold');
for i = 1:3
    for j = 1:3
        tc = 'k'; if PM_orig(i,j) < 28, tc = 'w'; end
        text(ax1, j, i, sprintf('PM %.1f°\nMs %.3f', PM_orig(i,j), Ms_orig(i,j)), ...
            'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 9.2, 'FontWeight', 'bold', 'Color', tc);
    end
end
set(ax1, 'FontName', fn, 'FontSize', 9.2);

% Panel B: Fix Corners PM
ax2 = nexttile(tl, 2);
imagesc(ax2, PM_fix, [0 70]); colormap(ax2, cmap);
cb2 = colorbar(ax2); cb2.Label.String = 'PM (°)'; cb2.Label.FontName = fn;
xticks(ax2, 1:3); xticklabels(ax2, {'80 μF','100 μF','110 μF'});
yticks(ax2, 1:3); yticklabels(ax2, {'33 μH','47 μH','52 μH'});
xlabel(ax2, '有效电容 C', 'FontName', fn, 'FontSize', 10);
title(ax2, 'B. 整改后角点体检 (f_{rc}=106.1 kHz, 升级Cmin=80 μF, f_c=6.5k)', 'FontName', fn, 'FontSize', 10.0, 'FontWeight', 'bold');
for i = 1:3
    for j = 1:3
        text(ax2, j, i, sprintf('PM %.1f°\nMs %.3f', PM_fix(i,j), Ms_fix(i,j)), ...
            'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 9.2, 'FontWeight', 'bold', 'Color', 'k');
    end
end
set(ax2, 'FontName', fn, 'FontSize', 9.2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03RcSweep(outPath, frc_sw, pm_rc, ms_rc, p, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1240 460], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yyaxis(ax1, 'left');
semilogx(ax1, frc_sw/1e3, pm_rc, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '最坏角点 PM (°)');
ylabel(ax1, 'PM (°)', 'FontName', fn, 'FontSize', 10); ylim(ax1, [0 55]); ax1.YColor = cBlue;
yyaxis(ax1, 'right');
semilogx(ax1, frc_sw/1e3, ms_rc, '--', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', '最坏角点 M_s');
ylabel(ax1, 'M_s', 'FontName', fn, 'FontSize', 10); set(ax1,'YScale','log'); ylim(ax1, [1 60]); yticks(ax1,[1 2 5 10 20 50]); ax1.YColor = cRed;
xline(ax1, p.frc_bad/1e3, ':', 'Color', cOrange, 'LineWidth', 1.4, 'HandleVisibility', 'off');
xline(ax1, p.frc_fix/1e3, ':', 'Color', cGreen, 'LineWidth', 1.4, 'HandleVisibility', 'off');
text(ax1, p.frc_bad/1e3 * 1.08, 37, sprintf('6.8 nF\n23.4 kHz'), 'FontName', fn, 'FontSize', 7.8, 'Color', cOrange, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax1, p.frc_fix/1e3 * 0.92, 37, sprintf('1.5 nF\n106.1 kHz'), 'FontName', fn, 'FontSize', 7.8, 'Color', cGreen, 'HorizontalAlignment', 'right', 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax1, [15 200]);
xlabel(ax1, '采样 RC 截止频率 f_{rc} (kHz)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 最坏角点 (33 μH, 60 μF) 随 f_{rc} 的裕度恢复', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.2);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
r_f = logspace(log10(0.05), log10(1.0), 200); % fc / frc
ph_loss = atan(r_f) * 180 / pi;
semilogx(ax2, 1./r_f, ph_loss, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '一阶 RC 滞后 −arctan(f_c/f_{rc})');
xline(ax2, 10, '--', 'Color', cGreen, 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax2, 5.71, ':', 'Color', cGreen, 'LineWidth', 1.1, 'HandleVisibility', 'off');
plot(ax2, 10, atan(0.1)*180/pi, 'o', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax2, 10.5, 9.0, sprintf('f_{rc} = 10·f_c\n仅损耗 5.7°'), 'FontName', fn, 'FontSize', 8.2, 'Color', cGreen, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
plot(ax2, 2.34, atan(1/2.34)*180/pi, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax2, 2.5, 25.5, sprintf('23.4 kHz @ 10 kHz\n损耗 23.1°!'), 'FontName', fn, 'FontSize', 8.0, 'Color', cRed, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax2, [1 20]); ylim(ax2, [0 48]);
xlabel(ax2, '频率比 f_{rc} / f_c', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '附加相位滞后 (°)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. RC 相移预算 6° 时，f_{rc}/f_c 至少约 9.52', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'Box', 'off', 'FontSize', 8.2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04Nyquist(outPath, f, Lresp, Lstats, fn, cBlue, cRed, cGreen, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1240 490], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

sel = [1, 5, 7]; cols = {cBlue, cRed, cGreen}; lss = {'--', '-', '-'};
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
for m = 1:numel(sel)
    k = sel(m);
    semilogx(ax1, f/1e3, 20*log10(abs(Lresp{k})), lss{m}, 'Color', cols{m}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (f_c=%.1fk, GM=%.1f dB)', Lstats(k).name, Lstats(k).fc_kHz, Lstats(k).GM_dB));
end
yline(ax1, 0, '--', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [1 120]); ylim(ax1, [-48 32]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 标称 vs 最坏角点 L4 vs 整改 Fix 开环幅频', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on'); axis(ax2, 'equal');
th = linspace(0, 2*pi, 360);
plot(ax2, -1 + (1/1.6)*cos(th), (1/1.6)*sin(th), ':', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', 'M_s = 1.6 目标圆');
m_w = f >= 2e3 & f <= 120e3;
for m = 1:numel(sel)
    k = sel(m);
    h = Lresp{k}(m_w);
    plot(ax2, real(h), imag(h), lss{m}, 'Color', cols{m}, 'LineWidth', 2.1, ...
        'DisplayName', sprintf('%s (M_s=%.2f)', Lstats(k).name, Lstats(k).Ms));
end
plot(ax2, -1, 0, 'kx', 'MarkerSize', 10, 'LineWidth', 2.2, 'HandleVisibility', 'off');
text(ax2, -1.0, 0.22, '(−1, 0)', 'FontName', fn, 'FontSize', 8.2, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax2, [-1.95 0.35]); ylim(ax2, [-1.55 0.80]);
xlabel(ax2, 'Re[T(jω)]', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, 'Im[T(jω)]', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 正频率局部轨迹与 M_s = 1.6 圆', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 7.8);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05AnalogDigital(outPath, p, fn, cBlue, cRed, cOrange, cGreen, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1200 460], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

fg = linspace(1, 20, 200); % kHz
ph_analog = atan(fg*1e3/p.frc_fix)*180/pi + atan(fg*1e3/p.fop)*180/pi + 360*fg*1e3*p.td;
ph_d200 = 360 * fg * 1e3 * (1.5 / 200e3); % 7.5 us
ph_d100 = 360 * fg * 1e3 * (1.5 / 100e3); % 15 us

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
plot(ax1, fg, ph_analog, '-', 'Color', cGreen, 'LineWidth', 2.2, 'DisplayName', '模拟整改链路 (RC 106k + 运放 100k + 1 μs)');
plot(ax1, fg, ph_d200, '--', 'Color', cOrange, 'LineWidth', 2.0, 'DisplayName', '数字 200 kHz (1.5 T_s = 7.5 μs)');
plot(ax1, fg, ph_d100, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '数字 100 kHz (1.5 T_s = 15.0 μs)');
yline(ax1, 30, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
text(ax1, 1.4, 32.5, '30° 预算红线', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray);
xlim(ax1, [1 20]); ylim(ax1, [0 115]);
xlabel(ax1, '目标交越频率 f_c (kHz)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '控制外环附加相位滞后 (°)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 固定时序下的附加相位滞后', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northwest', 'Box', 'on', 'FontSize', 7.8);

% Panel B: Phase breakdown at fc = 10 kHz bar chart
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
cats = {'模拟 L4(23.4k)', '模拟 Fix(106k)', '数字 200k(1.5Ts)', '数字 100k(1.5Ts)'};
vals = [atan(10e3/p.frc_bad)*180/pi, atan(10e3/p.frc_fix)*180/pi, 0, 0; ...
        atan(10e3/p.fop)*180/pi,     atan(10e3/p.fop)*180/pi,     0, 0; ...
        360*10e3*p.td,               360*10e3*p.td,               360*10e3*7.5e-6, 360*10e3*15e-6]';
bh = bar(ax2, 1:4, vals, 'stacked', 'BarWidth', 0.56);
bh(1).FaceColor = cOrange; bh(1).DisplayName = 'RC 滤波';
bh(2).FaceColor = cBlue;   bh(2).DisplayName = '运放/驱动极点';
bh(3).FaceColor = cRed;    bh(3).DisplayName = '纯延迟';
tot = sum(vals, 2);
for k = 1:4
    text(ax2, k, tot(k) + 2.0, sprintf('%.1f°', tot(k)), 'HorizontalAlignment', 'center', ...
        'FontName', fn, 'FontSize', 9.0, 'FontWeight', 'bold', 'Color', [32 42 54]/255);
end
xticks(ax2, 1:4); xticklabels(ax2, cats);
ylim(ax2, [0 66]); ylabel(ax2, '10 kHz 处所列环节滞后 (°)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 固定在 f_c = 10 kHz 处的板级附加相移拆解', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 8.6);
legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 8.0);
text(ax2, 2.82, 49, sprintf('注：数字未计\n外部 RC 滤波'), 'FontName', fn, 'FontSize', 7.6, 'Color', cGray, ...
    'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
