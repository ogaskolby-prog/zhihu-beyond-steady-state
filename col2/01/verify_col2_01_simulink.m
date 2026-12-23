function simResults = verify_col2_01_simulink()
%VERIFY_COL2_01_SIMULINK Verify Simulink R2024a switching & averaged VMC Buck
%   Runs Cases A, B, C in both sim_mode=1 (100 kHz PWM switching) and sim_mode=0
%   (averaged duty), asserts ripple/instability/load-step consistency, and exports
%   fig06 (model screenshot), fig07 (switching ripple & oscillation), and fig08
%   (3A->4A load-step transient overlay).

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
mdl = 'bss_col2_01_buck_esr';
modelPath = fullfile(root, [mdl '.slx']);

if ~isfile(fullfile(root, 'part01_analytical_data.mat'))
    verify_buck_esr_stability();
end
data = load(fullfile(root, 'part01_analytical_data.mat'));
p = data.results.p;
Gc2 = data.Gc2;
Gc3 = data.Gc3;

if ~isfile(modelPath)
    build_col2_01_buck_esr();
end
if ~bdIsLoaded(mdl)
    load_system(modelPath);
end

% Export clean top-level Simulink R2024a diagram screenshot
set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig06_simulink_model.png'));

%% Run 8 simulations (6 switching + 2 averaged; Case B has no averaged step)
% Steady-state ripple / instability run (i_step_amp = 0, average operating-point startup)
swA_ss = runCase(mdl, p, p.Resr_old, Gc2, 1, 0.0, 4.0e-3);
swB_ss = runCase(mdl, p, p.Resr_new, Gc2, 1, 0.0, 20.0e-3);
swC_ss = runCase(mdl, p, p.Resr_new, Gc3, 1, 0.0, 4.0e-3);

% Load-step transient run: Rload=5/3 Ohm + parallel 1 A step at t = 1.0 ms (StopTime = 3.5 ms)
swA_ld  = runCase(mdl, p, p.Resr_old, Gc2, 1, 1.0, 3.5e-3);
avgA_ld = runCase(mdl, p, p.Resr_old, Gc2, 0, 1.0, 3.5e-3);
swC_ld  = runCase(mdl, p, p.Resr_new, Gc3, 1, 1.0, 3.5e-3);
avgC_ld = runCase(mdl, p, p.Resr_new, Gc3, 0, 1.0, 3.5e-3);

% Case B with 1 A step (switching)
swB_ld  = runCase(mdl, p, p.Resr_new, Gc2, 1, 1.0, 3.5e-3);

%% Measure steady-state ripple (last 10 switching cycles = 100 us)
idxA = swA_ss.t >= 3.9e-3;
idxC = swC_ss.t >= 3.9e-3;
rippleA_mV = (max(swA_ss.vo(idxA)) - min(swA_ss.vo(idxA))) * 1e3;
rippleC_mV = (max(swC_ss.vo(idxC)) - min(swC_ss.vo(idxC))) * 1e3;
rippleRatio = rippleA_mV / rippleC_mV;

% Measure Case B oscillation across 2..4 ms (growth) and 10..20 ms (long window)
dt_sim = median(diff(swB_ss.t));
winB_24 = measureWindowB(swB_ss, p, dt_sim, 2.0e-3, 4.0e-3);
winB_1020 = measureWindowB(swB_ss, p, dt_sim, 10.0e-3, 20.0e-3);
oscB_ss_pp_V = winB_24.Vpp;
oscB_long_pp_V = winB_1020.Vpp;
f_osc_B_24_kHz = winB_24.f_peak_kHz;
f_osc_B_long_kHz = winB_1020.f_peak_kHz;
oscB_ld_pp_V = max(swB_ld.vo(swB_ld.t >= 1.0e-3)) - min(swB_ld.vo(swB_ld.t >= 1.0e-3));

% Measure load-step undershoot & settling (+-10 mV band for avg, +ripple for sw)
idx_post_A = avgA_ld.t >= 1.0e-3;
idx_post_C = avgC_ld.t >= 1.0e-3;
underA_avg_mV = (p.Vo - min(avgA_ld.vo(idx_post_A))) * 1e3;
underC_avg_mV = (p.Vo - min(avgC_ld.vo(idx_post_C))) * 1e3;
underA_sw_mV  = (p.Vo - min(swA_ld.vo(swA_ld.t >= 1.0e-3))) * 1e3;
underC_sw_mV  = (p.Vo - min(swC_ld.vo(swC_ld.t >= 1.0e-3))) * 1e3;

settleA_avg_ms = calcSettleMs(avgA_ld.t(idx_post_A) - 1.0e-3, avgA_ld.vo(idx_post_A) - p.Vo, 0.010);
settleC_avg_ms = calcSettleMs(avgC_ld.t(idx_post_C) - 1.0e-3, avgC_ld.vo(idx_post_C) - p.Vo, 0.010);

% Averaged-vs-Analytical consistency check
ana_underA = data.results.step_avg.undershoot_A_mV;
ana_underC = data.results.step_avg.undershoot_C_mV;
err_underA = abs(underA_avg_mV - ana_underA);
err_underC = abs(underC_avg_mV - ana_underC);

% Cycle-averaged switching vs averaged envelope RMS error
envErrA_mV = computeCycleAvgErrorMv(swA_ld.t, swA_ld.vo, avgA_ld.t, avgA_ld.vo, p.Tsw);
envErrC_mV = computeCycleAvgErrorMv(swC_ld.t, swC_ld.vo, avgC_ld.t, avgC_ld.vo, p.Tsw);

%% Strict Assertions
assert(rippleA_mV > 200 && rippleA_mV < 245, ...
    'Case A switching ripple out of expected ~214..220 mVpp (ESR||Rload) range: %.2f mVpp', rippleA_mV);
assert(rippleC_mV > 8 && rippleC_mV < 18, ...
    'Case C switching ripple out of expected ~11.3 mVpp range: %.2f mVpp', rippleC_mV);
assert(rippleRatio > 15, ...
    'Expected >15x ripple reduction from 300 mOhm to 5 mOhm, got %.1fx', rippleRatio);
assert(oscB_ss_pp_V > 0.30 && oscB_long_pp_V > 0.30, ...
    'Case B switching did not sustain oscillation!');
assert(f_osc_B_long_kHz > 3.0 && f_osc_B_long_kHz < 10.5, ...
    'Case B long-window oscillation frequency out of expected band: %.2f kHz', f_osc_B_long_kHz);
assert(err_underA < 5.0 && err_underC < 5.0, ...
    'Simulink averaged undershoot deviates from analytical model!');
assert(envErrA_mV < 25.0 && envErrC_mV < 10.0, ...
    'Switching cycle-average envelope deviates too much from averaged model!');

%% Save & Print Summary
simResults = struct( ...
    'rippleA_mV', rippleA_mV, 'rippleC_mV', rippleC_mV, 'rippleRatio', rippleRatio, ...
    'oscB_24_pp_V', oscB_ss_pp_V, 'oscB_long_pp_V', oscB_long_pp_V, ...
    'oscB_ld_pp_V', oscB_ld_pp_V, 'f_osc_B_24_kHz', f_osc_B_24_kHz, ...
    'f_osc_B_long_kHz', f_osc_B_long_kHz, ...
    'winB_24', winB_24, 'winB_1020', winB_1020, ...
    'underA_avg_mV', underA_avg_mV, 'underC_avg_mV', underC_avg_mV, ...
    'underA_sw_mV', underA_sw_mV, 'underC_sw_mV', underC_sw_mV, ...
    'settleA_avg_ms', settleA_avg_ms, 'settleC_avg_ms', settleC_avg_ms, ...
    'ana_underA_mV', ana_underA, 'ana_underC_mV', ana_underC, ...
    'dv_inst_A_mV', data.results.step_avg.dv_inst_A_mV, ...
    'dv_inst_C_mV', data.results.step_avg.dv_inst_C_mV, ...
    'envErrA_mV', envErrA_mV, 'envErrC_mV', envErrC_mV);
save(fullfile(root, 'part01_simulink_data.mat'), 'simResults', ...
    'swA_ss', 'swB_ss', 'swC_ss', 'swA_ld', 'avgA_ld', 'swC_ld', 'avgC_ld', 'swB_ld');

fprintf('=== Simulink R2024a Verification Summary (V2, dt = 50 ns, 8 runs) ===\n');
fprintf('Case A steady-state ripple (300 mOhm + Type II): %.2f mVpp (exact periodic %.2f mVpp; ESR||Rload %.2f mVpp)\n', ...
    rippleA_mV, p.dv_per_old*1e3, p.dv_esr_old_par*1e3);
fprintf('Case C steady-state ripple (  5 mOhm + Type III): %.2f mVpp (exact periodic %.2f mVpp; Tri(D=5/24) %.2f mVpp) [%.1fx]\n', ...
    rippleC_mV, p.dv_per_new*1e3, p.dv_tri_new*1e3, rippleRatio);
fprintf('Case B [2..4 ms]   : Vpp=%.3f V, f_peak=%.2f kHz, iL=[%.2f, +%.2f] A, u<=0: %.1f%%, u>=1: %.1f%%\n', ...
    winB_24.Vpp, winB_24.f_peak_kHz, winB_24.Imin_A, winB_24.Imax_A, winB_24.cmdLowFrac*100, winB_24.cmdHighFrac*100);
fprintf('Case B [10..20 ms] : Vpp=%.3f V, f_peak=%.2f kHz, iL=[%.2f, +%.2f] A, u<=0: %.1f%%, u>=1: %.1f%%, duty=[%.3f, %.3f]\n', ...
    winB_1020.Vpp, winB_1020.f_peak_kHz, winB_1020.Imin_A, winB_1020.Imax_A, ...
    winB_1020.cmdLowFrac*100, winB_1020.cmdHighFrac*100, winB_1020.minDuty, winB_1020.maxDuty);
fprintf('Case B load-step (3->4 A) peak-to-peak swing:    %.3f Vpp\n', oscB_ld_pp_V);
fprintf('Load-step 3->4 A (Case A): inst=%.2f mV, avg=%.1f mV (ana=%.1f mV), sw=%.1f mV, settle=%.3f ms, envErr=%.2f mV\n', ...
    data.results.step_avg.dv_inst_A_mV, underA_avg_mV, ana_underA, underA_sw_mV, settleA_avg_ms, envErrA_mV);
fprintf('Load-step 3->4 A (Case C): inst=%.2f mV, avg=%.1f mV (ana=%.1f mV), sw=%.1f mV, settle=%.3f ms, envErr=%.2f mV\n', ...
    data.results.step_avg.dv_inst_C_mV, underC_avg_mV, ana_underC, underC_sw_mV, settleC_avg_ms, envErrC_mV);
fprintf('All Simulink R2024a V2 assertions PASSED.\n');

%% Export Figures 7 & 8 (250 dpi PNG)
fontName = 'Microsoft YaHei';
cBlue  = [33 102 172] / 255;
cRed   = [198 40 40] / 255;
cGreen = [27 125 77] / 255;
cGray  = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig07SwitchingRipple(fullfile(figDir, 'fig07_switching_ripple_and_oscillation.png'), ...
    swA_ss, swB_ss, swC_ss, rippleA_mV, rippleC_mV, winB_24, winB_1020, ...
    fontName, cBlue, cRed, cGreen, cGray, cBorder);
drawFig08LoadStep(fullfile(figDir, 'fig08_switching_load_step_comparison.png'), ...
    swA_ld, avgA_ld, swC_ld, avgC_ld, underA_sw_mV, underC_sw_mV, underA_avg_mV, underC_avg_mV, ...
    data.results.step_avg.dv_inst_A_mV, data.results.step_avg.dv_inst_C_mV, ...
    settleA_avg_ms, settleC_avg_ms, fontName, cBlue, cGreen, cGray, cBorder);

fprintf('Saved figures fig06..fig08 to %s\n', figDir);
end

%% ===== Helper Functions =====
function sOut = runCase(mdl, p, Resr, Gc, sim_mode, i_step_amp, stopTime)
alpha = p.Rload / (p.Rload + Resr);
Ap = [-alpha * Resr / p.L, -alpha / p.L; ...
       alpha / p.C,        -alpha / (p.Rload * p.C)];
Bp = [1 / p.L, alpha * Resr / p.L; ...
      0,      -alpha / p.C];
Cp = [1, 0; alpha * Resr, alpha];
Dp = [0, 0; 0, -alpha * Resr];
x0_p = [p.Vo / p.Rload; p.Vo];

sys = ss(minreal(Gc));
Ac = sys.A; Bc = sys.B; Cc = sys.C; Dc = sys.D;
v0 = null(Ac);
x0_c = v0 * (p.D / (Cc * v0));

si = Simulink.SimulationInput(mdl);
si = si.setModelParameter('StopTime', num2str(stopTime, '%.6g'));
si = si.setVariable('sim_mode', sim_mode, 'Workspace', mdl);
si = si.setVariable('i_step_amp', i_step_amp, 'Workspace', mdl);
si = si.setVariable('Ap', Ap, 'Workspace', mdl);
si = si.setVariable('Bp', Bp, 'Workspace', mdl);
si = si.setVariable('Cp', Cp, 'Workspace', mdl);
si = si.setVariable('Dp', Dp, 'Workspace', mdl);
si = si.setVariable('x0_p', x0_p, 'Workspace', mdl);
si = si.setVariable('Ac', Ac, 'Workspace', mdl);
si = si.setVariable('Bc', Bc, 'Workspace', mdl);
si = si.setVariable('Cc', Cc, 'Workspace', mdl);
si = si.setVariable('Dc', Dc, 'Workspace', mdl);
si = si.setVariable('x0_c', x0_c, 'Workspace', mdl);

simOut = sim(si);
sOut = struct('t', simOut.tout, 'vo', simOut.vo_log, 'iL', simOut.iL_log, ...
    'd', simOut.d_log, 'vsw', simOut.vsw_log);
end

function wOut = measureWindowB(swB, p, dt, t0, t1)
lim = round([t0, t1] / dt);
ix = (lim(1) + 1):lim(2);
m = round(p.Tsw / dt);
vo = swB.vo(ix); vo = vo(:);
iL = swB.iL(ix);
u = swB.d(ix);
duty = mean(reshape(swB.vsw(ix) / p.Vin, m, []), 1);
q = mean(reshape(vo, m, []), 1).';
N = numel(q);
h = 0.5 - 0.5 * cos(2 * pi * (0:N-1)' / (N - 1));
nf = 2^nextpow2(32 * N);
sp = abs(fft((q - mean(q)) .* h, nf));
f = (0:nf-1)' / (nf * p.Tsw);
band = find(f >= 500 & f <= 25000);
[~, idx] = max(sp(band));
wOut = struct('Vpp', max(vo) - min(vo), 'f_peak_kHz', f(band(idx)) / 1e3, ...
    'Imin_A', min(iL), 'Imax_A', max(iL), ...
    'cmdLowFrac', mean(u <= 0), 'cmdHighFrac', mean(u >= 1), ...
    'minDuty', min(duty), 'maxDuty', max(duty));
end

function ts_ms = calcSettleMs(t_rel, err, band)
idx = find(abs(err) > band, 1, 'last');
if isempty(idx)
    ts_ms = 0;
elseif idx == numel(t_rel)
    ts_ms = NaN;
else
    ts_ms = t_rel(idx + 1) * 1e3;
end
end

function err_mV = computeCycleAvgErrorMv(tsw, vosw, tavg, voavg, Tsw)
nCyc = floor(tsw(end) / Tsw);
tc = ((1:nCyc)' - 0.5) * Tsw;
v_cyc = zeros(nCyc, 1);
for k = 1:nCyc
    idx = (tsw >= (k-1)*Tsw) & (tsw < k*Tsw);
    v_cyc(k) = mean(vosw(idx));
end
v_ref = interp1(tavg, voavg, tc);
err_mV = sqrt(mean((v_cyc - v_ref).^2)) * 1e3;
end

function drawFig07SwitchingRipple(outPath, swA, swB, swC, ripA, ripC, w24, wLong, fontName, cBlue, cRed, cGreen, cGray, cBorder)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1340 1000]);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图7  100 kHz 开关级仿真对比（dt = 50 ns，无附加阶跃，平均工作点启动）', ...
    'FontName', fontName, 'FontSize', 16, 'FontWeight', 'bold');

% Row 1: Case A (300 mOhm + Type II)
ax1 = nexttile(tl);
mA = (swA.t >= 3.8e-3) & (swA.t <= 4.0e-3);
plot(ax1, swA.t(mA)*1e3, swA.vo(mA), '-', 'Color', cBlue, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('工况 A: 300 mΩ + Type II  |  稳态纹波 %.1f mVpp (50 ns)', ripA));
hold(ax1, 'on');
yline(ax1, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel(ax1, 'Vo (V)', 'FontName', fontName, 'FontSize', 11);
title(ax1, 'A. 原电解电容方案：环路稳定，但输出纹波约 216 mVpp（换 MLCC 的动机）', ...
    'FontName', fontName, 'FontSize', 11.2, 'FontWeight', 'bold', 'Color', cBlue);
ylim(ax1, [4.80 5.20]);
xlim(ax1, [3.8 4.0]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 10.2);
legend(ax1, 'Location', 'northeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.8);

% Row 2: Case B Vo (0..20 ms showing buildup + bounded large-amplitude oscillation)
ax2 = nexttile(tl);
ds = 40;
plot(ax2, swB.t(1:ds:end)*1e3, swB.vo(1:ds:end), '-', 'Color', cRed, 'LineWidth', 0.9, ...
    'DisplayName', sprintf('工况 B 输出电压  |  2~4 ms: %.2f Vpp, ≈%.2f kHz  |  10~20 ms: %.2f Vpp, ≈%.2f kHz', ...
    w24.Vpp, w24.f_peak_kHz, wLong.Vpp, wLong.f_peak_kHz));
hold(ax2, 'on');
yline(ax2, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax2, 4.0, '--', 'Color', [120 120 120]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax2, 10.0, '--', 'Color', [120 120 120]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');
ylabel(ax2, 'Vo (V)', 'FontName', fontName, 'FontSize', 11);
title(ax2, 'B1. 换 5 mΩ 陶瓷电容（不改补偿，无附加阶跃，平均工作点启动）：输出电压振荡逐渐放大，随后维持大幅振荡', ...
    'FontName', fontName, 'FontSize', 10.8, 'FontWeight', 'bold', 'Color', cRed);
xlim(ax2, [0 20.0]);
ylim(ax2, [min(swB.vo)-0.5, max(swB.vo)+0.6]);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 10.2);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.4);

% Row 3: Case B Inductor Current iL (0..20 ms)
ax3 = nexttile(tl);
plot(ax3, swB.t(1:ds:end)*1e3, swB.iL(1:ds:end), '-', 'Color', [215 110 20]/255, 'LineWidth', 0.85, ...
    'DisplayName', sprintf('工况 B 电感电流  |  10~20 ms 极值: %.2f A 至 +%.2f A (额定仅 3 A)', wLong.Imin_A, wLong.Imax_A));
hold(ax3, 'on');
yline(ax3, 3.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax3, 0.0, '--', 'Color', [100 100 100]/255, 'LineWidth', 0.9, 'HandleVisibility', 'off');
ylabel(ax3, 'iL (A)', 'FontName', fontName, 'FontSize', 11);
title(ax3, 'B2. 对应电感电流冲击：理想同步桥允许反向导通（未含限流 / 磁饱和 / 反向截止）', ...
    'FontName', fontName, 'FontSize', 10.8, 'FontWeight', 'bold', 'Color', [185 88 12]/255);
xlim(ax3, [0 20.0]);
ylim(ax3, [min(swB.iL)-1.5, max(swB.iL)+2.0]);
grid(ax3, 'on');
set(ax3, 'FontName', fontName, 'FontSize', 10.2);
legend(ax3, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.4);

% Row 4: Case C (5 mOhm + Type III)
ax4 = nexttile(tl);
mC = (swC.t >= 3.8e-3) & (swC.t <= 4.0e-3);
plot(ax4, swC.t(mC)*1e3, swC.vo(mC), '-', 'Color', cGreen, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('工况 C: 5 mΩ + Type III  |  稳态纹波 %.1f mVpp (50 ns, 降幅约 94%%)', ripC));
hold(ax4, 'on');
yline(ax4, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel(ax4, '时间 (ms)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax4, 'Vo (V)', 'FontName', fontName, 'FontSize', 11);
title(ax4, 'C. 重设计 Type III 补偿器：恢复稳定且输出纹波降至约 12 mVpp', ...
    'FontName', fontName, 'FontSize', 11.2, 'FontWeight', 'bold', 'Color', cGreen);
ylim(ax4, [4.66 5.14]);
xlim(ax4, [3.8 4.0]);
grid(ax4, 'on');
set(ax4, 'FontName', fontName, 'FontSize', 10.2);
legend(ax4, 'Location', 'northeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.8);

% Clean inset box tucked cleanly between 5.0 V trace and x-axis (zero overlap!)
axIn = axes(fig, 'Position', [0.14 0.072 0.28 0.056]);
mCi = (swC.t >= 3.90e-3) & (swC.t <= 3.95e-3);
plot(axIn, swC.t(mCi)*1e3, (swC.vo(mCi)-5.0)*1e3, '-', 'Color', cGreen, 'LineWidth', 1.5);
title(axIn, '局部放大 50 μs (相对于 5.0 V, 单位 mV)', 'FontName', fontName, 'FontSize', 7.8, 'Color', cGreen);
ylim(axIn, [-10 10]);
xlim(axIn, [3.90 3.95]);
xticks(axIn, [3.90 3.925 3.95]);
grid(axIn, 'on');
set(axIn, 'FontName', fontName, 'FontSize', 7.8, 'Color', 'w', 'Box', 'on');

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig08LoadStep(outPath, swA, avgA, swC, avgC, uA_sw, uC_sw, uA_avg, uC_avg, instA, instC, tsA, tsC, fontName, cBlue, cGreen, cGray, cBorder)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1320 750]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图8  并接 1 A 阶跃负载 (3 A → 4 A 额定总电流)：开关波形叠加平均模型包络', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

mA = (swA.t >= 0.8e-3) & (swA.t <= 2.2e-3);
mAa = (avgA.t >= 0.8e-3) & (avgA.t <= 2.2e-3);
ax1 = nexttile(tl);
plot(ax1, swA.t(mA)*1e3, swA.vo(mA), '-', 'Color', [145 186 226]/255, 'LineWidth', 0.9, ...
    'DisplayName', sprintf('工况 A 开关级 (相对 5 V 跌落 %.1f mV)', uA_sw));
hold(ax1, 'on');
plot(ax1, avgA.t(mAa)*1e3, avgA.vo(mAa), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('工况 A 平均包络 (跌落 %.1f mV, ±10 mV 整定 %.3f ms)', uA_avg, tsA));
xline(ax1, 1.0, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax1, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax1, 1.03, 4.66, sprintf('瞬时压降 %.1f mV\n(ESR∥Rload 主导)', instA), ...
    'FontName', fontName, 'FontSize', 9.0, 'Color', cBlue, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
ylabel(ax1, '输出电压 Vo (V)', 'FontName', fontName, 'FontSize', 11.5);
title(ax1, 'A. 工况 A：300 mΩ + Type II（纹波厚重、瞬间压降深，但小误差带整定更快）', ...
    'FontName', fontName, 'FontSize', 11.3, 'FontWeight', 'bold', 'Color', cBlue);
xlim(ax1, [0.8 2.2]);
ylim(ax1, [4.58 5.22]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 10.5);
legend(ax1, 'Location', 'southeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.6);

mC = (swC.t >= 0.8e-3) & (swC.t <= 2.2e-3);
mCa = (avgC.t >= 0.8e-3) & (avgC.t <= 2.2e-3);
ax2 = nexttile(tl);
plot(ax2, swC.t(mC)*1e3, swC.vo(mC), '-', 'Color', [132 204 166]/255, 'LineWidth', 1.0, ...
    'DisplayName', sprintf('工况 C 开关级 (相对 5 V 跌落 %.1f mV)', uC_sw));
hold(ax2, 'on');
plot(ax2, avgC.t(mCa)*1e3, avgC.vo(mCa), '-', 'Color', cGreen, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('工况 C 平均包络 (跌落 %.1f mV, ±10 mV 整定 %.3f ms)', uC_avg, tsC));
xline(ax2, 1.0, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax2, 5.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax2, 1.03, 4.70, sprintf('瞬时压降仅 %.1f mV\n但电容放电仍跌至 %.1f mV', instC, uC_avg), ...
    'FontName', fontName, 'FontSize', 9.0, 'Color', cGreen, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
xlabel(ax2, '时间 (ms)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '输出电压 Vo (V)', 'FontName', fontName, 'FontSize', 11.5);
title(ax2, 'C. 工况 C：5 mΩ + Type III（跌落更浅，但小误差带内收敛更慢）', ...
    'FontName', fontName, 'FontSize', 11.3, 'FontWeight', 'bold', 'Color', cGreen);
xlim(ax2, [0.8 2.2]);
ylim(ax2, [4.58 5.22]);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 10.5);
legend(ax2, 'Location', 'southeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.6);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
