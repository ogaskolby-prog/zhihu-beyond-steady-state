function simRes = verify_col2_05_simulink(extra)
if nargin < 1, extra = false; end
%VERIFY_COL2_05_SIMULINK Column 2 Article 05 Simulink R2024a verification & figures 6..8
%   Runs 9 simulations (7 layer/fix runs @ 50 ns + 2 step-size checks on L4 @ 25 ns, 10 ns):
%     +2 A parallel constant-current load step at t = 1.0 ms (3 A -> 5 A), StopTime = 2.0 ms.
%   Exports fig06..fig08 (250 dpi PNG), saves part05_simulink_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'bss_col2_05_board_phase_budget';
modelPath = fullfile(root, [mdl '.slx']);
if ~isfile(modelPath)
    build_col2_05_board_phase_budget(false);
    if bdIsLoaded(mdl), close_system(mdl,0); end
end
data = load(fullfile(root, 'part05_analytical_data.mat'));
p = data.results.p;

assert(~bdIsLoaded(mdl),'Close the model before running these tests.');
wasLoaded = bdIsLoaded(mdl);
if ~wasLoaded
    load_system(modelPath);
    cleanupMdl = onCleanup(@() close_system(mdl, 0));
end
mw = get_param(mdl, 'ModelWorkspace');

set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig06_simulink_model_part05.png'));

%% 1. Seven Layer & Redesign Runs (+2 A parallel CC step at t=1.0 ms, dt=50 ns)
cfgs = { ...
    struct('tag','L0_nom',  'lbl','L0 标称理想',        'L',p.L_nom,'C',p.C_nom,    'frc',p.frc_bad,'rc',0,'op',0,'td',0,'Gc',data.Gc_nom), ...
    struct('tag','L1_C',    'lbl','L1 +偏压C(60μF)',   'L',p.L_nom,'C',p.C_wc,     'frc',p.frc_bad,'rc',0,'op',0,'td',0,'Gc',data.Gc_nom), ...
    struct('tag','L2_LC',   'lbl','L2 +跌落L(33μH)',   'L',p.L_wc, 'C',p.C_wc,     'frc',p.frc_bad,'rc',0,'op',0,'td',0,'Gc',data.Gc_nom), ...
    struct('tag','L3_RC',   'lbl','L3 +RC滤波(23.4k)', 'L',p.L_wc, 'C',p.C_wc,     'frc',p.frc_bad,'rc',1,'op',0,'td',0,'Gc',data.Gc_nom), ...
    struct('tag','L4_WC',   'lbl','L4 最坏板级',        'L',p.L_wc, 'C',p.C_wc,     'frc',p.frc_bad,'rc',1,'op',1,'td',1,'Gc',data.Gc_nom), ...
    struct('tag','Fix_nom', 'lbl','Fix 标称板级',       'L',p.L_nom,'C',p.C_nom,    'frc',p.frc_fix,'rc',1,'op',1,'td',1,'Gc',data.Gc_fix), ...
    struct('tag','Fix_wc',  'lbl','Fix 最小 PM(33u/80u)', 'L',p.L_wc, 'C',p.C_fix_min,'frc',p.frc_fix,'rc',1,'op',1,'td',1,'Gc',data.Gc_fix) ...
};

runs = cell(1, numel(cfgs));
metrics = zeros(numel(cfgs), 5); % [drop_mV, over_mV, ring_f_kHz, ring_pk_A, settle_ms]
fprintf('=== Simulink R2024a +2 A Parallel CC Load Step (dt = 50 ns) ===\n');
for k = 1:numel(cfgs)
    c = cfgs{k};
    runs{k} = runSim(mdl, mw, p, c.L, c.C, c.frc, c.rc, c.op, c.td, c.Gc, 50e-9, 2.0e-3);
    [dr, ov, fpk, ipk, tst] = calcStepMetrics(runs{k}, p.Vo, 1.0e-3, 0.030);
    metrics(k, :) = [dr, ov, fpk, ipk, tst];
    fprintf('  %-18s | drop=%6.1f mV | over=%6.1f mV | iL_pk=%5.2f A | f_band=%5.2f kHz | settle(±30mV)=%.3f ms\n', ...
        c.lbl, dr, ov, ipk, fpk, tst);
end

% Assert clear degradation from L0 to L4 and clean recovery in Fix_wc
assert(metrics(5, 1) > metrics(1, 1) * 1.4 || metrics(5, 2) > metrics(1, 2) * 3.0, 'L4 must ring much harder than L0');
assert(metrics(7, 2) < metrics(5, 2) * 0.35, 'Fix_wc must cut overshoot sharply vs L4');

%% 2. Step-Size Convergence on L4 Worst-Case (50 ns, 25 ns, 10 ns)
c4 = cfgs{5};
r4_25 = runSim(mdl, mw, p, c4.L, c4.C, c4.frc, c4.rc, c4.op, c4.td, c4.Gc, 25e-9, 2.0e-3);
r4_10 = runSim(mdl, mw, p, c4.L, c4.C, c4.frc, c4.rc, c4.op, c4.td, c4.Gc, 10e-9, 2.0e-3);
[dr25, ov25, f25, ip25, ~] = calcStepMetrics(r4_25, p.Vo, 1.0e-3, 0.030);
[dr10, ov10, f10, ip10, ~] = calcStepMetrics(r4_10, p.Vo, 1.0e-3, 0.030);
fprintf('\nStep-size conv (L4 worst-case):\n');
fprintf('  50 ns: drop=%6.1f mV, over=%6.1f mV, f_band=%.2f kHz, iL_pk=%.2f A\n', metrics(5,1), metrics(5,2), metrics(5,3), metrics(5,4));
fprintf('  25 ns: drop=%6.1f mV, over=%6.1f mV, f_band=%.2f kHz, iL_pk=%.2f A\n', dr25, ov25, f25, ip25);
fprintf('  10 ns: drop=%6.1f mV, over=%6.1f mV, f_band=%.2f kHz, iL_pk=%.2f A\n', dr10, ov10, f10, ip10);

%% 3. Export Figures 7 & 8 (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig07(fullfile(figDir, 'fig07_switching_layer_ringing.png'), runs, metrics, p, fn, cBlue, cOrange, cRed, cGray, cBorder);
drawFig08(fullfile(figDir, 'fig08_switching_fix_recovery.png'), runs, metrics, p, fn, cRed, cGreen, cBlue, cGray);

%% 4. Save Summary
simRes = struct('labels', {cellfun(@(x) x.lbl, cfgs, 'UniformOutput', false)}, ...
    'metrics', metrics, 'conv_L4', [metrics(5,1:4); dr25, ov25, f25, ip25; dr10, ov10, f10, ip10], 'runCount', 9);
% Preserve source traces to independently evaluate peaks and windows.
save(fullfile(root,'runs05.mat'),'runs','r4_25','r4_10','-v7');
if extra
    sweep=nan(9,7); j=0;
    for l_uH=[33 47 52]
        for c_uF=[80 100 110]
            j=j+1;
            rt=runSim(mdl,mw,p,l_uH*1e-6,c_uF*1e-6,p.frc_fix,1,1,1,data.Gc_fix,10e-9,2e-3);
            [dr,ov,ff,ip,ts]=calcStepMetrics(rt,p.Vo,1e-3,.030);
            sweep(j,:)=[l_uH c_uF dr ov ff ip ts];
        end
    end
    simRes.fix10ns=sweep; simRes.runCount=18;
    writematrix(sweep,fullfile(root,'fix_grid_10ns.csv'));
end
save(fullfile(root, 'part05_simulink_data.mat'), 'simRes');
fprintf('Saved %s (base 9 runs plus any optional grid).\n', fullfile(root, 'part05_simulink_data.mat'));
end

%% ===== Helpers =====
function r = runSim(mdl, mw, p, L, C, frc, rcEn, opEn, tdEn, Gc, dt, tStop)
sys = ss(minreal(Gc));
v0 = null(sys.A);
D0 = (p.Vo + p.RL * p.Io) / p.Vin;
x0_c = v0 * (D0 / (sys.C * v0));
alpha = p.Rload / (p.Rload + p.Resr);

assignin(mw, 'Vin', p.Vin); assignin(mw, 'Vref', p.Vo); assignin(mw, 'Tsw', p.Tsw);
assignin(mw, 'dt_sim', dt); assignin(mw, 'L', L); assignin(mw, 'RL', p.RL);
assignin(mw, 'C', C); assignin(mw, 'Resr', p.Resr); assignin(mw, 'Rload', p.Rload);
assignin(mw, 'alpha_r', alpha); assignin(mw, 'IL0', p.Io); assignin(mw, 'VC0', p.Vo);
assignin(mw, 'Vo0_D', D0);
assignin(mw, 'tau_rc', 1/(2*pi*frc)); assignin(mw, 'rc_en', rcEn);
assignin(mw, 'tau_op', 1/(2*pi*p.fop)); assignin(mw, 'op_en', opEn);
assignin(mw, 'td_sim', p.td); assignin(mw, 'td_en', tdEn);
assignin(mw, 't_step', 1.0e-3); assignin(mw, 'i_step_amp', 2.0);
assignin(mw, 'Ac', sys.A); assignin(mw, 'Bc', sys.B); assignin(mw, 'Cc', sys.C);
assignin(mw, 'Dc', sys.D); assignin(mw, 'x0_c', x0_c);

set_param(mdl, 'StopTime', sprintf('%.8g', tStop), 'FixedStep', sprintf('%.12g', dt));
out = sim(mdl);
r = struct('t', out.tout, 'vo', out.vo_log, 'iL', out.iL_log);
end

function [drop_mV, over_mV, fpk_kHz, iL_pk, settle_ms] = calcStepMetrics(r, Vo, tStep, bandV)
m = r.t >= tStep;
tt = r.t(m); vv = r.vo(m); ii = r.iL(m);
drop_mV = (Vo - min(vv)) * 1e3;
over_mV = max(0, max(vv) - Vo) * 1e3;
iL_pk = max(ii);
out_idx = find(abs(vv - Vo) > bandV);
if isempty(out_idx), settle_ms = 0;
elseif out_idx(end) == numel(vv), settle_ms = NaN;
else, settle_ms = (tt(out_idx(end)) - tStep) * 1e3;
end
% Hand-written Hann window FFT on transient vo (1.0..1.8 ms) for dominant ringing frequency
mf = r.t >= tStep & r.t <= (tStep + 0.8e-3);
tf_ = r.t(mf); vf = r.vo(mf) - Vo;
dt = median(diff(tf_)); N = numel(vf);
win = 0.5 * (1 - cos(2*pi*(0:N-1)' / max(N-1, 1)));
nf = 2^nextpow2(N * 4);
Y = abs(fft(vf .* win, nf)) * 2 / sum(win);
Y = Y(1:nf/2+1);
f = (0:nf/2) / (nf * dt);
fm = f >= 4e3 & f <= 40e3;
[~, im] = max(Y(fm));
fs = f(fm); fpk_kHz = fs(im) / 1e3;
if im==1 || im==numel(fs), fpk_kHz=NaN; end % no resolved interior peak
end

function drawFig07(outPath, runs, metrics, p, fn, cBlue, cOrange, cRed, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1320 530], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% A: Output voltage transient L0 vs L3 vs L4
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
sel = [1, 4, 5]; cols = {cBlue, cOrange, cRed}; lss = {'-', '--', '-'};
lbls = {'L0 标称', 'L3 +RC滤波', 'L4 最坏板级'};
for m = 1:3
    k = sel(m); r = runs{k};
    msk = r.t >= 0.92e-3 & r.t <= 1.75e-3;
    ds = 1:4:sum(msk); tt = r.t(msk); vv = r.vo(msk);
    plot(ax1, (tt(ds) - 1.0e-3)*1e3, vv(ds), lss{m}, 'Color', cols{m}, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('%s (跌 %.0f / 过 %.0f mV)', lbls{m}, metrics(k,1), metrics(k,2)));
end
yline(ax1, p.Vo, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [-0.08 0.75]);
xlabel(ax1, '阶跃后时间 t − 1.0 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 开关级 +2 A 并联恒流阶跃：L4 的衰减振铃', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

% B: FFT spectrum of L4 ringing vs L0
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
for m = [1, 3]
    k = sel(m); r = runs{k};
    mf = r.t >= 1.0e-3 & r.t <= 1.8e-3;
    tf_ = r.t(mf); vf = r.vo(mf) - p.Vo;
    dt = median(diff(tf_)); N = numel(vf);
    win = 0.5 * (1 - cos(2*pi*(0:N-1)' / max(N-1, 1)));
    nf = 2^nextpow2(N * 4);
    Y = abs(fft(vf .* win, nf)) * 2 / sum(win);
    f = (0:nf/2) / (nf * dt);
    plot(ax2, f/1e3, Y(1:nf/2+1)*1e3, '-', 'Color', cols{m}, 'LineWidth', 1.8, ...
        'DisplayName', lbls{m});
end
xlim(ax2, [2 40]);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '瞬态电压频谱 (mV)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. L4 瞬态频谱约 18 kHz，窗长 0.8 ms', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8.4);
text(ax2, metrics(5,3) + 1.5, 29, sprintf('L4 主峰: %.1f kHz', metrics(5,3)), ...
    'FontName', fn, 'FontSize', 8.2, 'Color', cRed, 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig08(outPath, runs, metrics, p, fn, cRed, cGreen, cBlue, cGray)
fig = figure('Color', 'w', 'Position', [80 80 1320 500], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% A: Output voltage L4 vs Fix_wc vs Fix_nom
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
sel = [5, 7, 6]; cols = {cRed, cGreen, cBlue}; lss = {'-', '-', '--'};
lbls = {'L4 原最坏板级', 'Fix 最小 PM角点 (33u/80u)', 'Fix 标称板级'};
for m = 1:3
    k = sel(m); r = runs{k};
    msk = r.t >= 0.92e-3 & r.t <= 1.75e-3;
    ds = 1:4:sum(msk); tt = r.t(msk); vv = r.vo(msk);
    plot(ax1, (tt(ds) - 1.0e-3)*1e3, vv(ds), lss{m}, 'Color', cols{m}, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('%s (跌 %.0f / 过 %.0f mV)', lbls{m}, metrics(k,1), metrics(k,2)));
end
yline(ax1, p.Vo, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [-0.08 0.75]);
xlabel(ax1, '阶跃后时间 t − 1.0 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 整改前后输出电压对比（+2 A 并联恒流阶跃）', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

% B: Inductor current L4 vs Fix_wc
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
for m = [1, 2]
    k = sel(m); r = runs{k};
    msk = r.t >= 0.95e-3 & r.t <= 1.65e-3;
    ds = 1:4:sum(msk); tt = r.t(msk); ii = r.iL(msk);
    plot(ax2, (tt(ds) - 1.0e-3)*1e3, ii(ds), '-', 'Color', cols{m}, 'LineWidth', 1.35, ...
        'DisplayName', sprintf('%s (峰值 %.2f A)', lbls{m}, metrics(k,4)));
end
xlim(ax2, [-0.05 0.65]);
xlabel(ax2, '阶跃后时间 t − 1.0 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '电感电流 i_L (A)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 电感电流对比：电流峰值随整改降低', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
