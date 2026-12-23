function simRes = verify_col2_04_simulink()
%VERIFY_COL2_04_SIMULINK Column 2 Article 04 Simulink R2024a verification & figures 6..8
%   Runs 13 simulations (7 + 2 + 4 = 13):
%     - Inner-loop perturbation (ol_mode=1, +0.10 A initial error):
%         D=33.6% (8 V, ma=0) + D=66.9% (16 V, ma=0/0.20/0.35/0.50/0.75/1.00*m2) = 7 runs
%     - Step-size check on ma=0 (25 ns, 10 ns) = 2 runs
%     - Outer closed-loop +1 A parallel CC load step (ol_mode=0, 16 V): ma=0.35/0.50/0.75/1.00*m2 = 4 runs
%   Reports adjacent mean |diff|, even-odd mean diff, lag-2 mean |diff|, 46-54 kHz band peak & exact 50 kHz amp.
%   Exports fig06..fig08 (250 dpi PNG), saves part04_simulink_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'bss_col2_04_pcmc_buck';
modelPath = fullfile(root, [mdl '.slx']);
if ~isfile(modelPath)
    build_col2_04_pcmc_buck(false);
end
data = load(fullfile(root, 'part04_analytical_data.mat'));
p = data.results.p;
reg = data.results.reg;

wasLoaded = bdIsLoaded(mdl);
if ~wasLoaded
    load_system(modelPath);
    cleanupMdl = onCleanup(@() close_system(mdl, 0));
end
mw = get_param(mdl, 'ModelWorkspace');

set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig06_simulink_model_part04.png'));

%% 1. Inner-Loop Perturbation Runs (ol_mode = 1, +0.10 A initial error, 0.5 ms = 50 cycles)
ol_low = runSim(mdl, mw, p, p.Vo_low, p.Rload_low, p.Ipk_low - p.dIL_low + 0.10, p.Ipk_low, 0, data.Gcvs{5}, 1, 50e-9, 0.5e-3, 0.0);

ratios = [0.00, 0.20, 0.35, 0.50, 0.75, 1.00];
ol_runs = cell(1, numel(ratios));
% [ratio, dD_adj_pct, dD_eo_pct, dD_lag2_pct, band_amp_A, band_freq_kHz, exact50_amp_A]
ol_metrics = zeros(numel(ratios), 7);
fprintf('=== Inner-Loop Perturbation (D=66.92%%, dIL0=+0.10 A, 50 cycles, dt=50 ns) ===\n');
for k = 1:numel(ratios)
    ma = ratios(k) * p.m2;
    Icmd = p.Ipk_ss + ma * p.D * p.Tsw;
    ol_runs{k} = runSim(mdl, mw, p, p.Vo, p.Rload, p.Ival_ss + 0.10, Icmd, ma, data.Gcvs{5}, 1, 50e-9, 0.5e-3, 0.0);
    st = analyzeTailSubharm(ol_runs{k}, p.Tsw, 0.30e-3, 0.50e-3);
    ol_metrics(k, :) = [ratios(k), st.adj_pct, st.eo_pct, st.lag2_pct, st.band_amp, st.band_freq_kHz, st.exact50_amp];
    fprintf('  r=%.2f: adj=%5.2f%% | eo=%5.2f%% | lag2=%5.2f%% | band=%.4f A @ %.2f kHz | 50kHz=%.4f A\n', ...
        ratios(k), st.adj_pct, st.eo_pct, st.lag2_pct, st.band_amp, st.band_freq_kHz, st.exact50_amp);
end
st_low = analyzeTailSubharm(ol_low, p.Tsw, 0.30e-3, 0.50e-3);
fprintf('  D=33.58%% (r=0): adj=%5.2f%% | eo=%5.2f%% | lag2=%5.2f%% | band=%.4f A @ %.2f kHz | 50kHz=%.4f A\n', ...
    st_low.adj_pct, st_low.eo_pct, st_low.lag2_pct, st_low.band_amp, st_low.band_freq_kHz, st_low.exact50_amp);

% Assert clear fluctuation at r=0 and r=0.20, clean damping at r=0.75 and D=33.58%
assert(ol_metrics(1, 2) > 20.0 && ol_metrics(1, 5) > 0.3, 'Expected big/small pulses at ma=0');
assert(ol_metrics(2, 3) > 20.0 && ol_metrics(2, 5) > 0.2, 'Expected period-2 oscillation at ma=0.20*m2');
assert(ol_metrics(5, 5) < 0.015 && st_low.band_amp < 0.015 && ol_metrics(5, 2) < 1.5 && st_low.adj_pct < 1.5, ...
    'Expected clean damping at ma=0.75*m2 and D=33.58%');

%% 2. Step-Size Check on ma = 0 (25 ns, 10 ns)
ma0_25 = runSim(mdl, mw, p, p.Vo, p.Rload, p.Ival_ss + 0.10, p.Ipk_ss, 0, data.Gcvs{5}, 1, 25e-9, 0.5e-3, 0.0);
ma0_10 = runSim(mdl, mw, p, p.Vo, p.Rload, p.Ival_ss + 0.10, p.Ipk_ss, 0, data.Gcvs{5}, 1, 10e-9, 0.5e-3, 0.0);
st25 = analyzeTailSubharm(ma0_25, p.Tsw, 0.30e-3, 0.50e-3);
st10 = analyzeTailSubharm(ma0_10, p.Tsw, 0.30e-3, 0.50e-3);
fprintf('Step-size check (r=0):\n');
fprintf('  50ns: adj=%5.2f%% | eo=%5.2f%% | lag2=%5.2f%% | band=%.4f A @ %.2f kHz | 50kHz=%.4f A\n', ...
    ol_metrics(1,2), ol_metrics(1,3), ol_metrics(1,4), ol_metrics(1,5), ol_metrics(1,6), ol_metrics(1,7));
fprintf('  25ns: adj=%5.2f%% | eo=%5.2f%% | lag2=%5.2f%% | band=%.4f A @ %.2f kHz | 50kHz=%.4f A\n', ...
    st25.adj_pct, st25.eo_pct, st25.lag2_pct, st25.band_amp, st25.band_freq_kHz, st25.exact50_amp);
fprintf('  10ns: adj=%5.2f%% | eo=%5.2f%% | lag2=%5.2f%% | band=%.4f A @ %.2f kHz | 50kHz=%.4f A\n', ...
    st10.adj_pct, st10.eo_pct, st10.lag2_pct, st10.band_amp, st10.band_freq_kHz, st10.exact50_amp);

%% 3. Closed Outer-Loop +1 A Parallel Constant-Current Load Step (ol_mode = 0)
cl_idxs = [3, 4, 5, 6];
cl_runs = cell(1, 4);
cl_metrics = zeros(4, 6); % [ratio, drop_mV, over_mV, adj_pct, eo_pct, lag2_pct]
cl_duties = cell(1, 4);
fprintf('\n=== Closed Outer-Loop +1 A Load Step (fc=8 kHz Type II, dt=50 ns) ===\n');
for m = 1:4
    k = cl_idxs(m);
    ma = reg(k).ma;
    Icmd0 = p.Ipk_ss + ma * p.D * p.Tsw;
    cl_runs{m} = runSim(mdl, mw, p, p.Vo, p.Rload, p.Ival_ss, Icmd0, ma, data.Gcvs{k}, 0, 50e-9, 1.4e-3, 1.0);
    msk = cl_runs{m}.t >= 0.5e-3;
    drop_mV = (p.Vo - min(cl_runs{m}.vo(msk))) * 1e3;
    over_mV = max(0, max(cl_runs{m}.vo(msk)) - p.Vo) * 1e3;
    stc = analyzeTailSubharm(cl_runs{m}, p.Tsw, 1.1e-3, 1.4e-3);
    cl_metrics(m, :) = [reg(k).ratio, drop_mV, over_mV, stc.adj_pct, stc.eo_pct, stc.lag2_pct];
    cl_duties{m} = cycleDuties(cl_runs{m}, p.Tsw, 0.45e-3, 0.70e-3);
    fprintf('  r=%.2f (Qp=%.2f): drop=%5.1f mV, over=%5.1f mV | tail adj=%.2f%%, eo=%.2f%%, lag2=%.2f%%\n', ...
        reg(k).ratio, reg(k).Qp, drop_mV, over_mV, stc.adj_pct, stc.eo_pct, stc.lag2_pct);
end
% Print cycle-3 mean iL and Vo for r=0.75 (step at t=0.50 ms -> cycle 3 is 0.52..0.53 ms)
r75 = cl_runs{3};
m3 = r75.t >= 0.52e-3 & r75.t < 0.53e-3;
fprintf('  r=0.75 cycle 3 (0.52..0.53 ms) mean: iL = %.3f A, Vo = %.3f V\n', mean(r75.iL(m3)), mean(r75.vo(m3)));

%% 4. Export Figures 7 & 8 (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig07(fullfile(figDir, 'fig07_switching_subharmonic_big_small_pulses.png'), ...
    ol_low, st_low, ol_runs, ol_metrics, p, fn, cBlue, cRed, cOrange, cGreen, cGray, cBorder);
drawFig08(fullfile(figDir, 'fig08_closed_loop_slope_comparison.png'), ...
    cl_runs, cl_metrics, cl_duties, reg(cl_idxs), p, fn, cRed, cOrange, cGreen, cBlue, cGray);

%% 5. Save Summary
simRes = struct('ol_metrics', ol_metrics, 'low_stats', st_low, ...
    'conv_ma0', [ol_metrics(1,2:7); ...
                 st25.adj_pct, st25.eo_pct, st25.lag2_pct, st25.band_amp, st25.band_freq_kHz, st25.exact50_amp; ...
                 st10.adj_pct, st10.eo_pct, st10.lag2_pct, st10.band_amp, st10.band_freq_kHz, st10.exact50_amp], ...
    'cl_metrics', cl_metrics, 'runCount', 13);
save(fullfile(root, 'part04_simulink_data.mat'), 'simRes');
fprintf('Saved %s (13 simulations complete).\n', fullfile(root, 'part04_simulink_data.mat'));
end

%% ===== Helpers =====
function r = runSim(mdl, mw, p, Vo, Rload, iL0, Icmd, ma, Gc, olMode, dt, tStop, iStep)
sys = ss(minreal(Gc));
v0 = null(sys.A);
x0_v = v0 * (Icmd / (sys.C * v0));
alpha = Rload / (Rload + p.Resr);

assignin(mw, 'Vin', p.Vin); assignin(mw, 'Vref', Vo); assignin(mw, 'Tsw', p.Tsw);
assignin(mw, 'dt_sim', dt); assignin(mw, 'L', p.L); assignin(mw, 'RL', p.RL);
assignin(mw, 'C', p.C); assignin(mw, 'Resr', p.Resr); assignin(mw, 'Rload', Rload);
assignin(mw, 'alpha_r', alpha); assignin(mw, 'IL0', iL0); assignin(mw, 'VC0', Vo);
assignin(mw, 'ma_slope', ma); assignin(mw, 'I_cmd_ol', Icmd); assignin(mw, 'ol_mode', olMode);
assignin(mw, 'i_step_amp', iStep); assignin(mw, 't_step', 0.5e-3);
assignin(mw, 'Av', sys.A); assignin(mw, 'Bv', sys.B); assignin(mw, 'Cv', sys.C);
assignin(mw, 'Dv', sys.D); assignin(mw, 'x0_v', x0_v);

set_param(mdl, 'StopTime', sprintf('%.8g', tStop), 'FixedStep', sprintf('%.12g', dt));
out = sim(mdl);
r = struct('t', out.tout, 'vo', out.vo_log, 'iL', out.iL_log, 'u', out.u_log);
end

function st = analyzeTailSubharm(r, Tsw, t1, t2)
% Measure three distinct duty metrics (in percentage points) + 46-54 kHz band peak & exact 50 kHz amp
m = r.t >= t1 & r.t <= t2;
tt = r.t(m); uu = double(r.u(m)); ii = r.iL(m);
k0 = ceil(t1 / Tsw); k1 = floor(t2 / Tsw) - 1;
dt_s = median(diff(tt));
ds = nan(1, max(0, k1 - k0 + 1));
for idx = 1:numel(ds)
    kc = k0 + idx - 1;
    mc = tt >= (kc*Tsw - 0.1*dt_s) & tt < ((kc+1)*Tsw - 0.1*dt_s);
    if any(mc)
        ds(idx) = mean(uu(mc));
    end
end
ds = ds(~isnan(ds));
if numel(ds) >= 4
    dD_adj  = mean(abs(diff(ds)));                      % 相邻拍绝对差均值
    dD_eo   = abs(mean(ds(1:2:end)) - mean(ds(2:2:end))); % 奇偶周期均值差
    dD_lag2 = mean(abs(ds(3:end) - ds(1:end-2)));       % 隔两拍绝对差均值
else
    dD_adj = 0; dD_eo = 0; dD_lag2 = 0;
end
% Hand-written Hann window FFT for 46-54 kHz band peak and exact 50 kHz amplitude
yc = ii - mean(ii);
N = numel(yc);
win = 0.5 * (1 - cos(2*pi*(0:N-1)' / max(N-1, 1)));
nf = 2^nextpow2(N * 4);
Y = abs(fft(yc .* win, nf)) * 2 / sum(win);
Y = Y(1:nf/2+1);
f = (0:nf/2) / (nf * dt_s);
fm = f >= 46e3 & f <= 54e3;
f_sub = f(fm); Y_sub = Y(fm);
[band_amp, i_max] = max(Y_sub);
band_freq_kHz = f_sub(i_max) / 1e3;
% Exact 50 kHz DFT amplitude (with same Hann window)
idx_t = (0:N-1)';
exact50_amp = abs(sum(yc .* win .* exp(-1j*2*pi*50e3*idx_t*dt_s))) * 2 / sum(win);
st = struct('adj_pct', dD_adj*100, 'eo_pct', dD_eo*100, 'lag2_pct', dD_lag2*100, ...
    'band_amp', band_amp, 'band_freq_kHz', band_freq_kHz, 'exact50_amp', exact50_amp);
end

function cd = cycleDuties(r, Tsw, t1, t2)
k0 = ceil(t1 / Tsw); k1 = floor(t2 / Tsw) - 1;
dt_s = median(diff(r.t));
kc = k0:k1;
dvals = nan(size(kc));
for idx = 1:numel(kc)
    mc = r.t >= (kc(idx)*Tsw - 0.1*dt_s) & r.t < ((kc(idx)+1)*Tsw - 0.1*dt_s);
    if any(mc)
        dvals(idx) = mean(double(r.u(mc))) * 100;
    end
end
cd = struct('t_us', (kc + 0.5)*Tsw*1e6 - 500, 'd_pct', dvals);
end

function drawFig07(outPath, ol_low, st_low, ol_runs, ol_metrics, p, fn, cBlue, cRed, cOrange, cGreen, ~, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1320 620], 'Visible', 'off');
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'loose', 'Padding', 'compact');

% A: D = 33.58% (converges)
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
ml = ol_low.t >= 0.30e-3 & ol_low.t <= 0.42e-3;
plot(ax1, ol_low.t(ml)*1e6, ol_low.iL(ml), '-', 'Color', cBlue, 'LineWidth', 1.6);
xlim(ax1, [300 420]); ylabel(ax1, 'i_L (A)', 'FontName', fn, 'FontSize', 10);
xlabel(ax1, '时间 (μs)', 'FontName', fn, 'FontSize', 9.5);
title(ax1, sprintf('A. D=%.2f%%, r=0：相邻差 %.2f%%, 奇偶差 %.2f%%', p.D_low*100, st_low.adj_pct, st_low.eo_pct), 'FontName', fn, 'FontSize', 9.8, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9);

% B: D = 66.92%, r = 0
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
r0 = ol_runs{1}; m0 = r0.t >= 0.30e-3 & r0.t <= 0.42e-3;
plot(ax2, r0.t(m0)*1e6, r0.iL(m0), '-', 'Color', cRed, 'LineWidth', 1.6);
xlim(ax2, [300 420]);
xlabel(ax2, '时间 (μs)', 'FontName', fn, 'FontSize', 9.5);
title(ax2, sprintf('B. D=%.2f%%, r=0：相邻差 %.1f%%, 奇偶差 %.1f%%', p.D*100, ol_metrics(1,2), ol_metrics(1,3)), 'FontName', fn, 'FontSize', 9.8, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9);

% C: D = 66.92%, r = 0.20 vs r = 0.75
ax3 = nexttile(tl, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
r2 = ol_runs{2}; r5 = ol_runs{5};
plot(ax3, r2.t(m0)*1e6, r2.iL(m0), '-', 'Color', cOrange, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('r=0.20 (相邻 %.1f%% / 奇偶 %.1f%%)', ol_metrics(2,2), ol_metrics(2,3)));
plot(ax3, r5.t(m0)*1e6, r5.iL(m0), '-', 'Color', cGreen, 'LineWidth', 1.7, ...
    'DisplayName', sprintf('r=0.75 (相邻 %.2f%% / 奇偶 %.2f%%)', ol_metrics(5,2), ol_metrics(5,3)));
xlim(ax3, [300 420]); ylim(ax3, [1.5 4.45]);
xlabel(ax3, '时间 (μs)', 'FontName', fn, 'FontSize', 10);
ylabel(ax3, 'i_L (A)', 'FontName', fn, 'FontSize', 10);
title(ax3, 'C. 斜坡 r=0.20 与 r=0.75 的电感电流对比', 'FontName', fn, 'FontSize', 10.0, 'FontWeight', 'bold');
set(ax3, 'FontName', fn, 'FontSize', 9);
legend(ax3, 'Location', 'northwest', 'Box', 'on', 'Color', [1 1 1 0.9], 'EdgeColor', cBorder, 'FontSize', 7.8);

% D: FFT spectrum with pure parameter labels
ax4 = nexttile(tl, 4); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
[f0, Y0] = calcSpec(r0, 0.30e-3, 0.50e-3);
[f2, Y2] = calcSpec(r2, 0.30e-3, 0.50e-3);
[f5, Y5] = calcSpec(r5, 0.30e-3, 0.50e-3);
plot(ax4, f0/1e3, Y0, '-', 'Color', cRed, 'LineWidth', 1.6, 'DisplayName', 'm_a = 0');
plot(ax4, f2/1e3, Y2, '--', 'Color', cOrange, 'LineWidth', 1.7, 'DisplayName', 'm_a = 0.20 m_2');
plot(ax4, f5/1e3, Y5, '-', 'Color', cGreen, 'LineWidth', 1.8, 'DisplayName', 'm_a = 0.75 m_2');
xlim(ax4, [20 130]); ylim(ax4, [0 1.25]);
xlabel(ax4, '频率 (kHz)', 'FontName', fn, 'FontSize', 10);
ylabel(ax4, 'i_L 频谱幅值 (A)', 'FontName', fn, 'FontSize', 10);
title(ax4, 'D. 电感电流频谱（0.30–0.50 ms 短窗）', 'FontName', fn, 'FontSize', 10.0, 'FontWeight', 'bold');
set(ax4, 'FontName', fn, 'FontSize', 9);
legend(ax4, 'Location', 'northeast', 'Box', 'on', 'Color', [1 1 1 0.9], 'EdgeColor', cBorder, 'FontSize', 8.2);
text(ax4, 53, ol_metrics(2,5) + 0.06, sprintf('r=0.20: %.2f A', ol_metrics(2,5)), ...
    'FontName', fn, 'FontSize', 7.8, 'Color', cOrange, 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax4, 24, ol_metrics(1,5) + 0.08, sprintf('r=0: %.2f A @ %.1f kHz', ol_metrics(1,5), ol_metrics(1,6)), ...
    'FontName', fn, 'FontSize', 7.8, 'Color', cRed, 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function [f, Y] = calcSpec(r, t1, t2)
m = r.t >= t1 & r.t <= t2;
tt = r.t(m); ii = r.iL(m) - mean(r.iL(m));
dt = median(diff(tt)); N = numel(ii);
win = 0.5 * (1 - cos(2*pi*(0:N-1)' / max(N-1, 1)));
nf = 2^nextpow2(N * 4);
Y = abs(fft(ii .* win, nf)) * 2 / sum(win);
f = (0:nf/2) / (nf * dt);
Y = Y(1:nf/2+1);
end

function drawFig08(outPath, cl_runs, cl_metrics, cl_duties, regs, p, fn, cRed, cOrange, cGreen, cBlue, cGray)
fig = figure('Color', 'w', 'Position', [80 80 1380 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
cols = {cRed, cOrange, cGreen, cBlue};
lss = {'-', '--', '-', ':'};

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
for m = 1:4
    r = cl_runs{m};
    msk = r.t >= 0.42e-3 & r.t <= 1.25e-3;
    ds = 1:4:sum(msk);
    tt = r.t(msk); vv = r.vo(msk);
    plot(ax1, (tt(ds) - 0.5e-3)*1e3, vv(ds), lss{m}, 'Color', cols{m}, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('%.2f m_2 (跌 %.0f, 过 %.0f mV)', regs(m).ratio, cl_metrics(m,2), cl_metrics(m,3)));
end
yline(ax1, p.Vo, '-.', 'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlim(ax1, [-0.08 0.72]);
xlabel(ax1, '阶跃后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10);
ylabel(ax1, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10);
title(ax1, 'A. 闭环 +1 A 并联恒流阶跃 (f_c = 8 kHz)', 'FontName', fn, 'FontSize', 10.4, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 7.6);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
for m = [1, 3]
    r = cl_runs{m};
    msk = r.t >= 0.48e-3 & r.t <= 0.62e-3;
    plot(ax2, (r.t(msk) - 0.5e-3)*1e6, r.iL(msk), '-', 'Color', cols{m}, 'LineWidth', 1.4, ...
        'DisplayName', sprintf('r = %.2f (Q_p = %.2f)', regs(m).ratio, regs(m).Qp));
end
xlim(ax2, [-20 120]);
xlabel(ax2, '阶跃后时间 (μs)', 'FontName', fn, 'FontSize', 10);
ylabel(ax2, '电感电流 i_L (A)', 'FontName', fn, 'FontSize', 10);
title(ax2, 'B. 负载阶跃后前 120 μs 的电感电流', 'FontName', fn, 'FontSize', 10.4, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.0);

ax3 = nexttile(tl, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
for m = [1, 3]
    cd = cl_duties{m};
    plot(ax3, cd.t_us, cd.d_pct, 'o-', 'Color', cols{m}, 'LineWidth', 1.4, 'MarkerSize', 4.5, ...
        'MarkerFaceColor', cols{m}, 'DisplayName', sprintf('r = %.2f', regs(m).ratio));
end
xline(ax3, 0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax3, [-50 200]); ylim(ax3, [55 82]);
xlabel(ax3, '阶跃后时间 (μs)', 'FontName', fn, 'FontSize', 10);
ylabel(ax3, '逐拍占空比 (%)', 'FontName', fn, 'FontSize', 10);
title(ax3, 'C. 逐拍占空比点列：0.35 m_2 交替更明显', 'FontName', fn, 'FontSize', 10.4, 'FontWeight', 'bold');
set(ax3, 'FontName', fn, 'FontSize', 9.0);
legend(ax3, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
