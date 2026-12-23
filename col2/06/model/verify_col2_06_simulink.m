function simRes = verify_col2_06_simulink()
%VERIFY_COL2_06_SIMULINK Column 2 Article 06 (V3) Simulink R2024a verification & figures
%   Runs averaged CCM PCMC Flyback simulations in MATLAB/Simulink R2024a:
%     - 3 load-step runs (+1 A, dt=1.0 us): orig, slow0, slowR
%     - 1 extended 50 ms load-step check on slow0 (+1 A, dt=1.0 us)
%     - 4 common-error ref-step runs (+0.1 V, dt=0.5 us): orig, orig_wc, trap, fix_wc
%     - 2 step-size checks on orig_wc ref step (0.25 us, 0.10 us)
%     - 5-group x 9-corner transient audit (90 runs, dt=0.5 us):
%         (1) 2.2k / 22nF, (2) 2.2k / 18nF, (3) 1k / 22nF same-parts,
%         (4) 1k / 18nF same-parts, (5) 1k / 18nF target-band
%   Exports fig03, fig05, fig_app1 (250 dpi PNG), ablation_5groups_art06.csv,
%   grid_1k22n_art06.csv, fix_grid_art06.csv, runs06.mat, part06_simulink_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'bss_col2_06_tl431_opto_loop';
modelPath = fullfile(root, [mdl '.slx']);
if ~isfile(modelPath)
    build_col2_06_tl431_opto_loop(false);
    if bdIsLoaded(mdl), close_system(mdl, 0); end
end
data = load(fullfile(root, 'part06_analytical_data.mat'));
r = data.results; p = r.p;

assert(~bdIsLoaded(mdl), 'Close the model before running.');
load_system(modelPath);
cleanupMdl = onCleanup(@() close_system(mdl, 0));
mw = get_param(mdl, 'ModelWorkspace');

assert(getSimulinkBlockHandle([mdl '/HF_shape']) > 0, 'Use the V3 model in a fresh directory.');
assignin(mw, 'A_fly', r.A_cl); assignin(mw, 'B_fly', [r.B_cl r.B_load]);
assignin(mw, 'C_fly', r.C_cl); assignin(mw, 'D_fly', [r.D_cl r.D_load]);
assignin(mw, 'wn_he', p.wn); assignin(mw, 'Qp_he', p.Qp); assignin(mw, 't_step', 0.5e-3);
set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig_app1_simulink_model.png'));

%% 1. Load-Step Runs (+1 A unit load perturbation, dt = 1.0 us) + 50 ms Long Window
ld_cfgs = {r.orig, r.slow0, r.slowR};
ld_runs = cell(1, 3);
ld_metrics = zeros(3, 4); % [drop_mV, over_mV, settle20mV_ms, f_band_kHz]
fprintf('=== Load-Step Runs (+1 A unit perturbation, dt = 1.0 us) ===\n');
for k = 1:3
    ld_runs{k} = runSim(mdl, mw, p, ld_cfgs{k}, 1.0, 0.0, 1.0e-6, 4.0e-3);
    [dr, ov, tst, fpk] = calcLoadMetrics(ld_runs{k}, 0.5e-3, 0.020);
    ld_metrics(k, :) = [dr, ov, tst, fpk];
    fprintf('  %-20s | drop=%6.1f mV | over=%6.1f mV | settle=%.3f ms\n', ld_cfgs{k}.name, dr, ov, tst);
end
slow_long = runSim(mdl, mw, p, r.slow0, 1.0, 0.0, 1.0e-6, 50.5e-3);
[~, ~, slow_ts, ~] = calcLoadMetrics(slow_long, 0.5e-3, 0.020);
assert(slow_ts > 32 && slow_ts < 36, 'slow0 50 ms last out-of-band sample should be ~34.1 ms');
fprintf('  slow0 50 ms check    | last out-of-band sample (±20 mV) = %.3f ms\n', slow_ts);

%% 2. Common-Error Ref-Step Runs (+0.1 V, dt = 0.5 us) + Step-Size Check
rf_cfgs = {r.orig, r.orig_wc, r.trap, r.fix_wc};
rf_runs = cell(1, 4);
rf_metrics = zeros(4, 3);
fprintf('\n=== Common-Error Reference-Step Runs (+0.1 V, dt = 0.5 us) ===\n');
for k = 1:4
    rf_runs{k} = runSim(mdl, mw, p, rf_cfgs{k}, 0.0, 0.1, 0.5e-6, 1.8e-3);
    [ovp, tst, pkm] = calcRefMetrics(rf_runs{k}, 0.5e-3, 0.1);
    rf_metrics(k, :) = [ovp, tst, pkm];
    fprintf('  %-26s | over=%5.1f%% | settle(±2%%)=%5.3f ms\n', rf_cfgs{k}.name, ovp, tst);
end
r_025 = runSim(mdl, mw, p, r.orig_wc, 0.0, 0.1, 0.25e-6, 1.8e-3);
r_010 = runSim(mdl, mw, p, r.orig_wc, 0.0, 0.1, 0.10e-6, 1.8e-3);
[ov25, ts25, ~] = calcRefMetrics(r_025, 0.5e-3, 0.1);
[ov10, ts10, ~] = calcRefMetrics(r_010, 0.5e-3, 0.1);

%% 3. Five-Group Single-Variable Ablation & Target-Band 9-Corner Audit (90 runs, dt = 0.5 us)
g_names = {'2.2k / 22nF (原方案)', '2.2k / 18nF (仅改Cc)', '1.0k / 22nF (同批仅改Rpull)', ...
           '1.0k / 18nF (同批改Rpull+Cc)', '1.0k / 18nF (目标带宽组)'};
ablation = zeros(5, 6); % [group_id, min_PM, min_GM, max_Ms, max_drop_mV, max_over_pct]
grid_1k22 = zeros(9, 6); % [CTR, fp_kHz, PM, load_drop_mV, ref_over_pct, ref_settle_ms]
fix_sweep = zeros(9, 6);

f_chk = logspace(1.5, 5.2, 6000); w_chk = 2*pi*f_chk;
Hshape = 1 ./ (1 + 1j*w_chk/(p.wn*p.Qp) + (1j*w_chk/p.wn).^2);
Gvc_fr = zeros(size(w_chk));
for k = 1:numel(w_chk)
    Gvc_fr(k) = r.C_cl * ((1j*w_chk(k)*eye(2) - r.A_cl) \ r.B_cl) + r.D_cl;
end
Gvc_fr = Gvc_fr .* Hshape;

fprintf('\n=== Five-Group Single-Variable Ablation & Target Audit (9 corners each) ===\n');
for g = 1:5
    pms = zeros(9,1); gms = zeros(9,1); mss = zeros(9,1);
    drs = zeros(9,1); ovs = zeros(9,1); idx = 0;
    for i = 1:3
        for j = 1:3
            idx = idx + 1;
            ce = 1 / (2*pi*r.orig.Rpull*r.fps_orig(j));
            ck = r.orig; ck.CTR = r.CTRs(i);
            if g == 1
                ck.Rpull = 2200; ck.Cc = 22e-9; ck.fp_opto = r.fps_orig(j);
            elseif g == 2
                ck.Rpull = 2200; ck.Cc = 18e-9; ck.fp_opto = r.fps_orig(j);
            elseif g == 3
                ck.Rpull = 1000; ck.Cc = 22e-9; ck.fp_opto = 1 / (2*pi*ck.Rpull*ce);
            elseif g == 4
                ck.Rpull = 1000; ck.Cc = 18e-9; ck.fp_opto = 1 / (2*pi*ck.Rpull*ce);
            else
                ck.Rpull = 1000; ck.Cc = 18e-9; ck.fp_opto = r.fps_fix(j);
            end
            s = 1j*w_chk;
            Gfb = ((ck.CTR*ck.Rpull)/ck.Rled) ./ (1 + s/(2*pi*ck.fp_opto)) .* (1 + 1./(s*ck.Cc*p.Rtop));
            [pms(idx), gms(idx), mss(idx)] = calcMarginsQuick(f_chk, Gfb .* Gvc_fr);
            rl = runSim(mdl, mw, p, ck, 1.0, 0.0, 0.5e-6, 3.0e-3);
            [drs(idx), ~, ~, ~] = calcLoadMetrics(rl, 0.5e-3, 0.020);
            rr = runSim(mdl, mw, p, ck, 0.0, 0.1, 0.5e-6, 1.8e-3);
            [ovs(idx), tsr, ~] = calcRefMetrics(rr, 0.5e-3, 0.1);
            if g == 3
                grid_1k22(idx, :) = [ck.CTR, ck.fp_opto/1e3, pms(idx), drs(idx), ovs(idx), tsr];
            elseif g == 5
                fix_sweep(idx, :) = [ck.CTR, ck.fp_opto/1e3, pms(idx), drs(idx), ovs(idx), tsr];
            end
        end
    end
    ablation(g, :) = [g, min(pms), min(gms), max(mss), max(drs), max(ovs)];
    fprintf('  G%d %-26s | PM>=%5.1f° | GM>=%5.1f dB | Ms<=%4.2f | drop<=%5.1f mV | over<=%4.1f%%\n', ...
        g, g_names{g}, ablation(g,2), ablation(g,3), ablation(g,4), ablation(g,5), ablation(g,6));
end
writematrix(ablation,  fullfile(root, 'ablation_5groups_art06.csv'));
writematrix(grid_1k22, fullfile(root, 'grid_1k22n_art06.csv'));
writematrix(fix_sweep, fullfile(root, 'fix_grid_art06.csv'));

%% 4. Export Main Figures 3 & 5 (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig03SlowCornersAndLoad(fullfile(figDir, 'fig03_supply_corner_and_transient.png'), ...
    r.CTRs, r.fps_orig, r.PM_slow0_grid, r.UNST_slow0_grid, ld_runs, ld_metrics, slow_long, slow_ts, ...
    fn, cBlue, cRed, cGreen, cGray);
drawFig05Rpull1k22nTradeoff(fullfile(figDir, 'fig05_rpull_1k_22n_tradeoff.png'), ...
    r.Rp_sw, r.pm_rp, r.ms_rp, r.orig, r.CTRs, r.fps_orig * 2.2, grid_1k22, ...
    fn, cBlue, cRed, cGreen, cOrange, cBorder);

save(fullfile(root, 'runs06.mat'), 'ld_runs', 'rf_runs', 'r_025', 'r_010', 'slow_long', '-v7');
simRes = struct('ld_metrics', ld_metrics, 'rf_metrics', rf_metrics, ...
    'conv_wc', [rf_metrics(2,1:2); ov25, ts25; ov10, ts10], ...
    'ablation', ablation, 'grid_1k22', grid_1k22, 'fix_grid', fix_sweep, ...
    'runCount', 100, 'slow_ts_ms', slow_ts);
save(fullfile(root, 'part06_simulink_data.mat'), 'simRes');
fprintf('Saved %s (100 simulations complete).\n', fullfile(root, 'part06_simulink_data.mat'));
end

%% ===== Helpers =====
function r = runSim(mdl, mw, p, c, iAmp, rAmp, dt, tStop)
assignin(mw, 'K0_fb', (c.CTR * c.Rpull) / c.Rled);
assignin(mw, 'Ki_slow', 1 / (p.Rtop * c.Cc));
assignin(mw, 'Kp_slow', c.Rc / p.Rtop);
assignin(mw, 'fast_en', double(c.fast));
assignin(mw, 'tau_opto', 1 / (2 * pi * c.fp_opto));
assignin(mw, 'i_step_amp', iAmp);
assignin(mw, 'ref_step_amp', rAmp);
assignin(mw, 'dt_sim', dt);
set_param(mdl, 'StopTime', sprintf('%.8g', tStop), 'FixedStep', sprintf('%.12g', dt));
out = sim(mdl);
r = struct('t', out.tout, 'vo_hat', out.vo_hat_log);
end

function [pm_min, gm_min, ms_max] = calcMarginsQuick(f, H)
mag = abs(H); ph = unwrap(angle(H))*180/pi; if ph(1)>0, ph=ph-360; end
ic = find((mag(1:end-1)-1).*(mag(2:end)-1)<=0);
pms = arrayfun(@(k) 180 + ph(k) + (-(mag(k)-1)/(mag(k+1)-mag(k)+eps))*(ph(k+1)-ph(k)), ic);
ip = find((ph(1:end-1)+180).*(ph(2:end)+180)<=0);
gms = arrayfun(@(k) -20*log10(mag(k) + (-(ph(k)+180)/(ph(k+1)-ph(k)+eps))*(mag(k+1)-mag(k))), ip);
if isempty(pms), pm_min = NaN; else, pm_min = min(pms); end
if isempty(gms), gm_min = Inf; else, gm_min = min(gms); end
ms_max = max(abs(1 ./ (1 + H)));
end

function [drop_mV, over_mV, settle_ms, fpk_kHz] = calcLoadMetrics(r, tStep, bandV)
m = r.t >= tStep; tt = r.t(m); vv = r.vo_hat(m);
drop_mV = max(0, -min(vv)) * 1e3;
over_mV = max(0, max(vv)) * 1e3;
out_idx = find(abs(vv) > bandV);
if isempty(out_idx), settle_ms = 0;
elseif out_idx(end) == numel(vv), settle_ms = NaN;
else, settle_ms = (tt(out_idx(end)) - tStep) * 1e3;
end
fpk_kHz = NaN;
end

function [over_pct, settle_ms, peak_mV] = calcRefMetrics(r, tStep, amp)
m = r.t >= tStep; tt = r.t(m); vv = r.vo_hat(m);
peak_mV = max(vv) * 1e3;
over_pct = max(0, (max(vv) - amp) / amp) * 100;
out_idx = find(abs(vv - amp) > 0.02 * amp);
if isempty(out_idx), settle_ms = 0;
elseif out_idx(end) == numel(vv), settle_ms = NaN;
else, settle_ms = (tt(out_idx(end)) - tStep) * 1e3;
end
end

function drawFig03SlowCornersAndLoad(outPath, CTRs, fps_orig, PM_slow0, UNST_slow0, ld_runs, ld_metrics, slow_long, slow_ts, fn, cBlue, cRed, cGreen, cGray)
fig = figure('Color', 'w', 'Position', [70 70 1360 500], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图3  独立供电（R_c=0）：标称弱阻尼衰减振铃，部分角点真正失稳', 'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

ax1 = nexttile(tl, 1);
cmap = [linspace(0.76,0.94,128)' linspace(0.16,0.48,128)' linspace(0.16,0.22,128)'; ...
        linspace(0.94,0.97,128)' linspace(0.48,0.88,128)' linspace(0.22,0.58,128)'];
imagesc(ax1, PM_slow0, [-20 12]); colormap(ax1, cmap);
cb = colorbar(ax1); cb.Label.String = 'PM (°)'; cb.Label.FontName = fn;
xticks(ax1, 1:3); xticklabels(ax1, arrayfun(@(x) sprintf('%.0f kHz', x/1e3), fps_orig, 'UniformOutput', false));
yticks(ax1, 1:3); yticklabels(ax1, arrayfun(@(x) sprintf('CTR %.1f', x), CTRs, 'UniformOutput', false));
xlabel(ax1, '光耦极点 f_{p,opto}', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '增量 CTR', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 独立供电（R_c=0）九角点：4 点右半平面极点失稳', 'FontName', fn, 'FontSize', 10.1, 'FontWeight', 'bold');
for i = 1:3
    for j = 1:3
        if UNST_slow0(i, j)
            lbl = sprintf('PM %.1f°\n[失稳]', PM_slow0(i, j));
            tc = 'w';
        else
            lbl = sprintf('PM %.1f°\n(弱阻尼)', PM_slow0(i, j));
            tc = [30 35 45]/255;
        end
        text(ax1, j, i, lbl, 'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 9.2, 'FontWeight', 'bold', 'Color', tc);
    end
end
set(ax1, 'FontName', fn, 'FontSize', 9.2);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
colsA = {cBlue, cRed, cGreen}; lssA = {'-', '--', '-.'};
lblsA = {'输出供电 (R_c=0)', '独立供电 (R_c=0, 标称弱阻尼)', '独立供电 (R_c=20 kΩ)'};
for k = 1:3
    rr = ld_runs{k};
    plot(ax2, (rr.t - 0.5e-3)*1e3, rr.vo_hat*1e3, lssA{k}, 'Color', colsA{k}, 'LineWidth', 1.8, ...
        'DisplayName', sprintf('%s (跌 %.0f / 峰 %.0f mV)', lblsA{k}, ld_metrics(k,1), ld_metrics(k,2)));
end
yline(ax2, 0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax2, [-0.15 3.0]); ylim(ax2, [-410 420]);
xlabel(ax2, '扰动后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax2, '输出电压偏差 ΔV_o (mV)', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. 标称点 +1 A 单位扰动（插图为 50 ms 衰减包络）', 'FontName', fn, 'FontSize', 10.1, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

pos2 = ax2.Position;
axIn = axes(fig, 'Position', [pos2(1) + pos2(3)*0.48, pos2(2) + pos2(4)*0.11, pos2(3)*0.49, pos2(4)*0.30]);
hold(axIn, 'on'); grid(axIn, 'on'); box(axIn, 'on');
t_ms = (slow_long.t - 0.5e-3) * 1e3;
m_in = t_ms >= 0 & t_ms <= 45;
plot(axIn, t_ms(m_in), slow_long.vo_hat(m_in)*1e3, '-', 'Color', cRed, 'LineWidth', 0.8);
yline(axIn,  20, ':', 'Color', cGray, 'LineWidth', 0.9);
yline(axIn, -20, ':', 'Color', cGray, 'LineWidth', 0.9);
xline(axIn, slow_ts, '--', 'Color', cBlue, 'LineWidth', 1.0);
text(axIn, slow_ts - 1.5, 210, sprintf('%.1f ms\n入 ±20 mV', slow_ts), 'FontName', fn, 'FontSize', 7.3, ...
    'Color', cBlue, 'HorizontalAlignment', 'right', 'BackgroundColor', [1 1 1 0.85]);
xlim(axIn, [0 45]); ylim(axIn, [-360 360]);
set(axIn, 'FontName', fn, 'FontSize', 7.5, 'Color', [0.99 0.99 1.0]);
xlabel(axIn, '50 ms 长窗 (ms)', 'FontName', fn, 'FontSize', 7.6);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05Rpull1k22nTradeoff(outPath, Rp_sw, pm_rp, ms_rp, orig, CTRs, fps_1k, grid_1k22, fn, cBlue, cRed, cGreen, cOrange, cBorder)
fig = figure('Color', 'w', 'Position', [60 60 1440 470], 'Visible', 'off');
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图5  保留 22 nF 仅降上拉至 1 kΩ：相位裕度改善与低 CTR 负载跌落取舍', 'FontName', fn, 'FontSize', 12.8, 'FontWeight', 'bold');

% Left: Rpull coupling sweep
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yyaxis(ax1, 'left');
plot(ax1, Rp_sw/1e3, pm_rp, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', 'PM (°)');
ylabel(ax1, 'PM (°)', 'FontName', fn, 'FontSize', 9.8); ylim(ax1, [0 90]); ax1.YColor = cBlue;
yyaxis(ax1, 'right');
plot(ax1, Rp_sw/1e3, ms_rp, '--', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', 'M_s');
ylabel(ax1, 'M_s', 'FontName', fn, 'FontSize', 9.8); ylim(ax1, [1.0 12.0]); set(ax1, 'YScale', 'log'); ax1.YColor = cRed;
xline(ax1, 1.0, ':', 'Color', cGreen, 'LineWidth', 1.3, 'HandleVisibility', 'off');
xline(ax1, orig.Rpull/1e3, ':', 'Color', cOrange, 'LineWidth', 1.3, 'HandleVisibility', 'off');
xline(ax1, 4.4, ':', 'Color', cRed, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, 1.06, 9.2, '1 kΩ',   'FontName', fn, 'FontSize', 7.8, 'Color', cGreen,  'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax1, 2.26, 9.2, '2.2 kΩ', 'FontName', fn, 'FontSize', 7.8, 'Color', cOrange, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax1, 4.34, 9.2, '4.4 kΩ', 'FontName', fn, 'FontSize', 7.8, 'Color', cRed,    'HorizontalAlignment', 'right', 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax1, [0.8 5.0]);
xlabel(ax1, '上拉电阻 R_{pull} (kΩ)', 'FontName', fn, 'FontSize', 9.8);
title(ax1, 'A. 上拉电阻双向耦合扫描', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 8.8);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.0);

% Middle & Right: 1 kOhm / 22 nF 9-corner PM & +1 A Load Drop
PMm   = reshape(grid_1k22(:,3), 3, 3)';
dropm = reshape(grid_1k22(:,4), 3, 3)';
mats  = {PMm, dropm};
modes = {'min', 'max'};
ttls  = {'B. 1 kΩ / 22 nF 最低 PM (°)', 'C. 1 kΩ / 22 nF 最大 +1 A 跌落 (mV)'};
fmts  = {'%.1f°', '%.0f mV'};

for k = 1:2
    ax = nexttile(tl, k + 1);
    M = mats{k};
    imagesc(ax, M);
    colormap(ax, [linspace(0.92,0.72,128)' linspace(0.95,0.82,128)' linspace(0.98,0.92,128)']);
    xticks(ax, 1:3); xticklabels(ax, arrayfun(@(x) sprintf('%.1f kHz', x/1e3), fps_1k, 'UniformOutput', false));
    yticks(ax, 1:3); yticklabels(ax, arrayfun(@(x) sprintf('CTR %.1f', x), CTRs, 'UniformOutput', false));
    xlabel(ax, '等效光耦极点 f_{p,opto}', 'FontName', fn, 'FontSize', 9.5);
    if k == 1, ylabel(ax, '增量 CTR', 'FontName', fn, 'FontSize', 9.8); end
    title(ax, ttls{k}, 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
    if strcmp(modes{k}, 'min'), [~, idx_e] = min(M(:)); else, [~, idx_e] = max(M(:)); end
    [ri, cj] = ind2sub([3,3], idx_e);
    hold(ax, 'on');
    rectangle(ax, 'Position', [cj-0.5, ri-0.5, 1, 1], 'FaceColor', [0.80 0.25 0.18], 'EdgeColor', 'none');
    for i = 1:3
        for j = 1:3
            tc = [25 35 48]/255; if i == ri && j == cj, tc = 'w'; end
            text(ax, j, i, sprintf(fmts{k}, M(i,j)), 'HorizontalAlignment', 'center', ...
                'FontName', fn, 'FontSize', 9.8, 'FontWeight', 'bold', 'Color', tc);
        end
    end
    set(ax, 'FontName', fn, 'FontSize', 8.8);
end

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
