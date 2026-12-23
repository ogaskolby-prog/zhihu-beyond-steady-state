function simResults = verify_col2_02_simulink()
%VERIFY_COL2_02_SIMULINK Simulink R2024a switching & averaged checks for Article 02
%   Runs 14 simulations:
%     - Load step (3 A -> 4 A) for A, B, D1, D2: 4 switching (50 ns) + 4 averaged = 8 runs
%     - Ref step (5.0 -> 5.1 V) for A, B: 2 switching (50 ns) + 2 averaged = 4 runs
%     - Step-size convergence check (25 ns, 10 ns) on System B load step = 2 runs
%   Exports fig06..fig08 (250 dpi PNG) and saves part02_simulink_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
mdl = 'bss_col2_02_pm_ms';
modelPath = fullfile(root, [mdl '.slx']);

if ~isfile(fullfile(root, 'part02_analytical_data.mat'))
    verify_pm_vs_ms_stability();
end
data = load(fullfile(root, 'part02_analytical_data.mat'));
p = data.results.p;

if ~isfile(modelPath)
    build_col2_02_pm_ms(false);
end
wasLoaded = bdIsLoaded(mdl);
if ~wasLoaded
    load_system(modelPath);
    cleanupMdl = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>
end

% Export R2024a diagram screenshot
set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig06_simulink_model_part02.png'));

%% 1. Load-Step Runs (Rload=5/3 Ohm + parallel 1 A step at t=0.5 ms)
cfgA  = makeCfg(p, 1, 0, data.GcA,  0);
cfgB  = makeCfg(p, 2, p.R2_B, data.GcB,  0);
cfgD1 = makeCfg(p, 2, p.R2_B, data.GcD1, 0);
cfgD2 = makeCfg(p, 2, p.R2_B, data.GcD2, 1);

swA_ld   = runSim(mdl, cfgA,  1, 50e-9, 1.0, 0.0, 2.0e-3);
avgA_ld  = runSim(mdl, cfgA,  0, 50e-9, 1.0, 0.0, 2.0e-3);
swB_ld   = runSim(mdl, cfgB,  1, 50e-9, 1.0, 0.0, 2.0e-3);
avgB_ld  = runSim(mdl, cfgB,  0, 50e-9, 1.0, 0.0, 2.0e-3);
swD1_ld  = runSim(mdl, cfgD1, 1, 50e-9, 1.0, 0.0, 2.0e-3);
avgD1_ld = runSim(mdl, cfgD1, 0, 50e-9, 1.0, 0.0, 2.0e-3);
swD2_ld  = runSim(mdl, cfgD2, 1, 50e-9, 1.0, 0.0, 2.0e-3);
avgD2_ld = runSim(mdl, cfgD2, 0, 50e-9, 1.0, 0.0, 2.0e-3);

%% 2. Reference-Step Runs (5.0 -> 5.1 V at t=0.5 ms) for A and B
swA_rf  = runSim(mdl, cfgA, 1, 50e-9, 0.0, 0.1, 2.0e-3);
avgA_rf = runSim(mdl, cfgA, 0, 50e-9, 0.0, 0.1, 2.0e-3);
swB_rf  = runSim(mdl, cfgB, 1, 50e-9, 0.0, 0.1, 2.0e-3);
avgB_rf = runSim(mdl, cfgB, 0, 50e-9, 0.0, 0.1, 2.0e-3);

%% 3. Step-size Convergence Check on System B Load Step (25 ns, 10 ns)
swB_25 = runSim(mdl, cfgB, 1, 25e-9, 1.0, 0.0, 2.0e-3);
swB_10 = runSim(mdl, cfgB, 1, 10e-9, 1.0, 0.0, 2.0e-3);

%% 3b. Carrier-Phase Reference-Step Sweep on System B (5.0 -> 5.1 V)
offsets_us = [0, 1.0, 2.5, 5.0, 7.5];
phaseRows = zeros(numel(offsets_us), 3);
for ip = 1:numel(offsets_us)
    off_s = offsets_us(ip) * 1e-6;
    sw_ph = runSimPhase(mdl, cfgB, 10e-9, 0.1, 0.5e-3 + off_s, 2.0e-3);
    n_cyc = round(p.Tsw / 10e-9);
    ep = (sw_ph.vo - p.Vo - 0.1) * 1000; % mV numerically == % of 100 mV step
    pk_pct = max(ep(sw_ph.t >= 0.5e-3 + off_s - 1e-9));
    cyc_mean = mean(reshape(ep(50*n_cyc+1:200*n_cyc), n_cyc, []), 1);
    phaseRows(ip, :) = [offsets_us(ip), pk_pct, max(cyc_mean)];
end
phaseTbl = array2table(phaseRows, 'VariableNames', {'offset_us', 'peak_pct', 'cycleMeanPeak_pct'});

%% 4. Extract Quantitative Metrics
mA  = measureLoadStep(avgA_ld,  swA_ld,  p.Vo, 0.5e-3);
mB  = measureLoadStep(avgB_ld,  swB_ld,  p.Vo, 0.5e-3);
mD1 = measureLoadStep(avgD1_ld, swD1_ld, p.Vo, 0.5e-3);
mD2 = measureLoadStep(avgD2_ld, swD2_ld, p.Vo, 0.5e-3);

mB25 = measureLoadStep(avgB_ld, swB_25, p.Vo, 0.5e-3);
mB10 = measureLoadStep(avgB_ld, swB_10, p.Vo, 0.5e-3);

refOvA_avg = (max(avgA_rf.vo(avgA_rf.t >= 0.5e-3)) - (p.Vo + 0.1)) / 0.1 * 100;
refOvB_avg = (max(avgB_rf.vo(avgB_rf.t >= 0.5e-3)) - (p.Vo + 0.1)) / 0.1 * 100;
refOvA_sw  = (max(swA_rf.vo(swA_rf.t >= 0.5e-3)) - (p.Vo + 0.1)) / 0.1 * 100;
refOvB_sw  = (max(swB_rf.vo(swB_rf.t >= 0.5e-3)) - (p.Vo + 0.1)) / 0.1 * 100;

% Estimate System B ringing frequency from averaged load-step post-peak [0.6..1.6 ms]
fRingB_kHz = estRingFreqKHz(avgB_ld.t, avgB_ld.vo - p.Vo, 0.6e-3, 1.6e-3);

% Strict assertions
assert(abs(mA.drop_avg - data.results.sysA.drop_mV) < 1.5, 'System A avg drop mismatch!');
assert(abs(mB.drop_avg - data.results.sysB.drop_mV) < 1.5, 'System B avg drop mismatch!');
assert(abs(mD1.drop_avg - data.results.sysD1.drop_mV) < 2.0, 'Fix D1 avg drop mismatch!');
assert(abs(mD2.drop_avg - data.results.sysD2.drop_mV) < 2.0, 'Fix D2 avg drop mismatch!');
assert(refOvB_avg > 2.0 * refOvA_avg, 'Expected System B ref overshoot > 2x System A!');
assert(mB.over_avg > 1.7 * mA.over_avg, 'Expected System B load overshoot > 1.7x System A!');
assert(fRingB_kHz > 15.0 && fRingB_kHz < 20.0, 'Unexpected System B ringing freq: %.2f kHz', fRingB_kHz);
assert(abs(mB.drop_sw - mB10.drop_sw) < 12.0, 'Step-size convergence check failed!');

%% 5. Save & Print Summary
simResults = struct('mA', mA, 'mB', mB, 'mD1', mD1, 'mD2', mD2, ...
    'mB25', mB25, 'mB10', mB10, 'phaseTbl', phaseTbl, ...
    'refOvA_avg', refOvA_avg, 'refOvB_avg', refOvB_avg, ...
    'refOvA_sw', refOvA_sw, 'refOvB_sw', refOvB_sw, ...
    'fRingB_kHz', fRingB_kHz);
save(fullfile(root, 'part02_simulink_data.mat'), 'simResults', ...
    'swA_ld', 'avgA_ld', 'swB_ld', 'avgB_ld', 'swD1_ld', 'avgD1_ld', ...
    'swD2_ld', 'avgD2_ld', 'swA_rf', 'avgA_rf', 'swB_rf', 'avgB_rf');

fprintf('=== Simulink R2024a V2 Verification Summary (19 runs) ===\n');
fprintf('Load step A  (50 ns): avg drop=%.1f mV, over=%.1f mV | sw drop=%.1f mV, over=%.1f mV | ts10=%.3f ms\n', ...
    mA.drop_avg, mA.over_avg, mA.drop_sw, mA.over_sw, mA.ts10_avg);
fprintf('Load step B  (50 ns): avg drop=%.1f mV, over=%.1f mV | sw drop=%.1f mV, over=%.1f mV | ts10=%.3f ms | f_ring=%.2f kHz\n', ...
    mB.drop_avg, mB.over_avg, mB.drop_sw, mB.over_sw, mB.ts10_avg, fRingB_kHz);
fprintf('Load step D1 (50 ns): avg drop=%.1f mV, over=%.1f mV | sw drop=%.1f mV, over=%.1f mV | ts10=%.3f ms\n', ...
    mD1.drop_avg, mD1.over_avg, mD1.drop_sw, mD1.over_sw, mD1.ts10_avg);
fprintf('Load step D2 (50 ns): avg drop=%.1f mV, over=%.1f mV | sw drop=%.1f mV, over=%.1f mV | ts10=%.3f ms\n', ...
    mD2.drop_avg, mD2.over_avg, mD2.drop_sw, mD2.over_sw, mD2.ts10_avg);
fprintf('Step-size check B load step (sw): 50ns=[drop %.1f, over %.1f] | 25ns=[%.1f, %.1f] | 10ns=[%.1f, %.1f] mV\n', ...
    mB.drop_sw, mB.over_sw, mB25.drop_sw, mB25.over_sw, mB10.drop_sw, mB10.over_sw);
fprintf('Ref step 5.0->5.1 V: A overshoot=%.1f%% (sw %.1f%%) | B overshoot=%.1f%% (sw %.1f%%)\n', ...
    refOvA_avg, refOvA_sw, refOvB_avg, refOvB_sw);
fprintf('Carrier-phase sweep on B (dt=10 ns):\n');
disp(phaseTbl);
fprintf('All Simulink R2024a assertions PASSED.\n');

%% 6. Export Figures 7 & 8 (250 dpi PNG)
fontName = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig07Ringing(fullfile(figDir, 'fig07_switching_load_step_ringing_A_vs_B.png'), ...
    swA_ld, avgA_ld, swB_ld, avgB_ld, swA_rf, avgA_rf, swB_rf, avgB_rf, ...
    mA, mB, refOvA_avg, refOvB_avg, fRingB_kHz, fontName, cBlue, cRed, cGray, cBorder);

LD2_eq = data.Gvd2_split * data.GcD2;
drawFig08Fixes(fullfile(figDir, 'fig08_fix_comparison_D1_vs_D2.png'), ...
    data.Gvd2_vo2*data.GcB, data.Gvd2_vo2*data.GcD1, LD2_eq, ...
    data.results.sysB, data.results.sysD1, data.results.sysD2, ...
    swB_ld, swD1_ld, swD2_ld, mB, mD1, mD2, fontName, cRed, cOrange, cGreen, cGray, cBorder);

fprintf('Saved figures fig06..fig08 to %s.\n', figDir);
end

%% ===== Helper Functions =====
function cfg = makeCfg(p, nStage, R2, Gc, split_en)
if nStage == 1
    a1 = p.Rload / (p.Rload + p.Resr);
    Ap = [-a1*p.Resr/p.L, -a1/p.L; a1/p.C, -a1/(p.Rload*p.C)];
    Bp = [1/p.L, a1*p.Resr/p.L; 0, -a1/p.C];
    Cp = [1, 0; a1*p.Resr, a1; a1*p.Resr, a1];
    Dp = [0, 0; 0, -a1*p.Resr; 0, -a1*p.Resr];
    x0_p = [p.Vo/p.Rload; p.Vo];
else
    a2 = p.Rload / (p.Rload + R2);
    Ap = [-p.Resr/p.L, -1/p.L, p.Resr/p.L, 0;
           1/p.C, 0, -1/p.C, 0;
           p.Resr/p.L2, 1/p.L2, -(p.Resr+a2*R2)/p.L2, -a2/p.L2;
           0, 0, a2/p.C2, -a2/(p.Rload*p.C2)];
    Bp = [1/p.L, 0; 0, 0; 0, a2*R2/p.L2; 0, -a2/p.C2];
    Cp = [1, 0, 0, 0; p.Resr, 1, -p.Resr, 0; 0, 0, a2*R2, a2];
    Dp = [0, 0; 0, 0; 0, -a2*R2];
    x0_p = [p.Vo/p.Rload; p.Vo; p.Vo/p.Rload; p.Vo];
end
sys = ss(minreal(Gc));
v0 = null(sys.A);
x0_c = v0 * (p.D / (sys.C * v0));
cfg = struct('Ap', Ap, 'Bp', Bp, 'Cp', Cp, 'Dp', Dp, 'x0_p', x0_p, ...
    'Ac', sys.A, 'Bc', sys.B, 'Cc', sys.C, 'Dc', sys.D, 'x0_c', x0_c, ...
    'split_en', split_en, 'Vin', p.Vin, 'Vref', p.Vo, 'Tsw', p.Tsw, ...
    'Af', -1/p.tau_split, 'Bf', [1/p.tau_split, -1/p.tau_split], ...
    'Cf', 1, 'Df', [0, 1], 'x0_f', 0);
end

function out = runSim(mdl, cfg, sim_mode, dt, i_step, vref_step, stopTime)
si = Simulink.SimulationInput(mdl);
si = si.setModelParameter('StopTime', sprintf('%.8g', stopTime), ...
    'FixedStep', sprintf('%.8g', dt));
si = si.setVariable('dt_sim', dt, 'Workspace', mdl);
si = si.setVariable('sim_mode', sim_mode, 'Workspace', mdl);
si = si.setVariable('i_step_amp', i_step, 'Workspace', mdl);
si = si.setVariable('vref_step_amp', vref_step, 'Workspace', mdl);
si = si.setVariable('t_vref_step', 0.5e-3, 'Workspace', mdl);
fields = fieldnames(cfg);
for k = 1:numel(fields)
    si = si.setVariable(fields{k}, cfg.(fields{k}), 'Workspace', mdl);
end
y = sim(si);
out = struct('t', y.tout, 'vo', y.vo_log, 'vo1', y.vo1_log, 'iL1', y.iL1_log, 'd', y.d_log);
end

function out = runSimPhase(mdl, cfg, dt, vref_step, t_vref_step, stopTime)
si = Simulink.SimulationInput(mdl);
si = si.setModelParameter('StopTime', sprintf('%.8g', stopTime), ...
    'FixedStep', sprintf('%.12g', dt));
si = si.setVariable('dt_sim', dt, 'Workspace', mdl);
si = si.setVariable('sim_mode', 1, 'Workspace', mdl);
si = si.setVariable('i_step_amp', 0.0, 'Workspace', mdl);
si = si.setVariable('vref_step_amp', vref_step, 'Workspace', mdl);
si = si.setVariable('t_vref_step', t_vref_step, 'Workspace', mdl);
fields = fieldnames(cfg);
for k = 1:numel(fields)
    si = si.setVariable(fields{k}, cfg.(fields{k}), 'Workspace', mdl);
end
y = sim(si);
out = struct('t', y.tout, 'vo', y.vo_log);
end

function m = measureLoadStep(avgS, swS, Vo, t0)
ia = avgS.t >= t0;
is = swS.t >= t0;
ea = avgS.vo(ia) - Vo;
idx = find(abs(ea) > 0.010, 1, 'last');
if isempty(idx)
    ts10 = 0;
elseif idx >= numel(ea)
    ts10 = NaN;
else
    ts10 = avgS.t(find(ia, 1, 'first') + idx) - t0;
end
m = struct('drop_avg', -min(ea)*1e3, 'over_avg', max(ea)*1e3, ...
    'drop_sw', (Vo - min(swS.vo(is)))*1e3, 'over_sw', (max(swS.vo(is)) - Vo)*1e3, ...
    'ts10_avg', ts10 * 1e3);
end

function fkHz = estRingFreqKHz(t, err, t1, t2)
idx = (t >= t1) & (t <= t2);
y = err(idx) - mean(err(idx));
dt = median(diff(t(idx)));
N = numel(y);
nf = 2^nextpow2(max(N, 65536));
win = 0.5 * (1 - cos(2*pi*(0:N-1)' / max(N-1, 1)));
sp = abs(fft(y .* win, nf));
f = (0:nf/2) / (nf * dt);
sp = sp(1:nf/2+1);
mask = (f >= 5000) & (f <= 30000);
[~, k] = max(sp(mask));
fm = f(mask);
fkHz = fm(k) / 1e3;
end

function drawFig07Ringing(outPath, swA, avgA, swB, avgB, swAr, avgAr, swBr, avgBr, mA, mB, ovA, ovB, fRing, fontName, cBlue, cRed, cGray, cBorder)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1320 790]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图7  100 kHz 开关级仿真对照（dt = 50 ns）：同为 fc = 8 kHz、PM = 55° 的动态反差', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

ax1 = nexttile(tl);
m1 = (swA.t >= 0.4e-3) & (swA.t <= 1.6e-3);
m1a = (avgA.t >= 0.4e-3) & (avgA.t <= 1.6e-3);
plot(ax1, swA.t(m1)*1e3, swA.vo(m1), '-', 'Color', [150 190 228]/255, 'LineWidth', 0.85, 'HandleVisibility', 'off');
hold(ax1, 'on');
plot(ax1, swB.t(m1)*1e3, swB.vo(m1), '-', 'Color', [238 158 158]/255, 'LineWidth', 0.85, 'HandleVisibility', 'off');
plot(ax1, avgA.t(m1a)*1e3, avgA.vo(m1a), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 A 平均模型 (Ms=1.28): 跌落 %.1f mV, 回弹 %.1f mV', mA.drop_avg, mA.over_avg));
plot(ax1, avgB.t(m1a)*1e3, avgB.vo(m1a), '-', 'Color', cRed, 'LineWidth', 2.1, ...
    'DisplayName', sprintf('系统 B 平均模型 (Ms=3.79): 跌落 %.1f mV, 回弹 %.1f mV, ≈%.1f kHz', mB.drop_avg, mB.over_avg, fRing));
xline(ax1, 0.5, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax1, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel(ax1, '输出电压 Vo (V)', 'FontName', fontName, 'FontSize', 11.5);
title(ax1, 'A. 额定点并接 1 A 恒流源：浅色为 100 kHz 开关波形，深色为单独计算的平均模型', ...
    'FontName', fontName, 'FontSize', 10.9, 'FontWeight', 'bold');
xlim(ax1, [0.4 1.6]); ylim(ax1, [4.78 5.13]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 10.5);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.0);

ax2 = nexttile(tl);
plot(ax2, swAr.t(m1)*1e3, swAr.vo(m1), '-', 'Color', [150 190 228]/255, 'LineWidth', 0.85, 'HandleVisibility', 'off');
hold(ax2, 'on');
plot(ax2, swBr.t(m1)*1e3, swBr.vo(m1), '-', 'Color', [238 158 158]/255, 'LineWidth', 0.85, 'HandleVisibility', 'off');
plot(ax2, avgAr.t(m1a)*1e3, avgAr.vo(m1a), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 A 平均模型 (Ms=1.28): 过冲 %.1f%%', ovA));
plot(ax2, avgBr.t(m1a)*1e3, avgBr.vo(m1a), '-', 'Color', cRed, 'LineWidth', 2.1, ...
    'DisplayName', sprintf('系统 B 平均模型 (Ms=3.79): 过冲 %.1f%%', ovB));
xline(ax2, 0.5, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax2, 5.1, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel(ax2, '时间 (ms)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '输出电压 Vo (V)', 'FontName', fontName, 'FontSize', 11.5);
title(ax2, 'B. 参考阶跃 (5.0 → 5.1 V, 载波复位时刻)：开关瞬时值受阶跃相位影响明显', ...
    'FontName', fontName, 'FontSize', 10.9, 'FontWeight', 'bold');
xlim(ax2, [0.4 1.6]); ylim(ax2, [4.97 5.19]);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 10.5);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.3);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig08Fixes(outPath, LB, LD1, LD2, sB, sD1, sD2, swB, swD1, swD2, mB, mD1, mD2, fontName, cRed, cOrange, cGreen, cGray, cBorder)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1340 610]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图8  同一二级 LC 硬件下两种工程修正方案对比（B → D1 降带宽 / D2 分频采样）', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

th = linspace(0, 2*pi, 360);
w = 2*pi*logspace(2.5, 5.2, 2400);
hB = squeeze(freqresp(LB, w));
hD1 = squeeze(freqresp(LD1, w));
hD2 = squeeze(freqresp(LD2, w));

ax1 = nexttile(tl);
plot(ax1, -1 + 0.625*cos(th), 0.625*sin(th), '--', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', 'Ms = 1.6 圆');
hold(ax1, 'on');
plot(ax1, real(hB), imag(hB), '-', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', sprintf('原系统 B (Ms=%.2f)', sB.Ms));
plot(ax1, real(hD1), imag(hD1), '-', 'Color', cOrange, 'LineWidth', 2.1, 'DisplayName', sprintf('方案 D1 降带宽 (Ms=%.2f)', sD1.Ms));
plot(ax1, real(hD2), imag(hD2), '-', 'Color', cGreen, 'LineWidth', 2.1, 'DisplayName', sprintf('方案 D2 分频采样 (Ms=%.2f)', sD2.Ms));
plot(ax1, -1, 0, 'kx', 'MarkerSize', 11, 'LineWidth', 2.3, 'HandleVisibility', 'off');
xlabel(ax1, '实部 Re{T(jω)}', 'FontName', fontName, 'FontSize', 12);
ylabel(ax1, '虚部 Im{T(jω)}', 'FontName', fontName, 'FontSize', 12);
title(ax1, 'A. D1、D2 移到目标圆外（B 仍在圆内）', 'FontName', fontName, 'FontSize', 11.5, 'FontWeight', 'bold');
axis(ax1, 'equal'); xlim(ax1, [-1.55 0.15]); ylim(ax1, [-1.35 0.55]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 10.5);
legend(ax1, 'Location', 'southoutside', 'NumColumns', 2, 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.0);

ax2 = nexttile(tl);
m = (swB.t >= 0.4e-3) & (swB.t <= 1.5e-3);
ds = 4;
plot(ax2, swB.t(m)*1e3, swB.vo(m), '-', 'Color', cRed, 'LineWidth', 1.0, ...
    'DisplayName', sprintf('原系统 B (跌落 %.0f, 过冲 %.0f mV)', mB.drop_sw, mB.over_sw));
hold(ax2, 'on');
plot(ax2, swD1.t(1:ds:end)*1e3, swD1.vo(1:ds:end), '-', 'Color', cOrange, 'LineWidth', 1.15, ...
    'DisplayName', sprintf('D1 降到 4 kHz (跌落 %.0f, 过冲 %.0f mV)', mD1.drop_sw, mD1.over_sw));
plot(ax2, swD2.t(1:ds:end)*1e3, swD2.vo(1:ds:end), '-', 'Color', cGreen, 'LineWidth', 1.25, ...
    'DisplayName', sprintf('D2 分频采样 8 kHz (跌落 %.0f, 过冲 %.0f mV)', mD2.drop_sw, mD2.over_sw));
xline(ax2, 0.5, '--', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax2, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel(ax2, '时间 (ms)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '后级输出 Vo2 (V)', 'FontName', fontName, 'FontSize', 12);
title(ax2, 'B. 100 kHz 开关级 1 A 阶跃对比（dt = 50 ns）', 'FontName', fontName, 'FontSize', 11.5, 'FontWeight', 'bold');
xlim(ax2, [0.4 1.5]); ylim(ax2, [4.72 5.13]);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 10.5);
legend(ax2, 'Location', 'southoutside', 'NumColumns', 1, 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
