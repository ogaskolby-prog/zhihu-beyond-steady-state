function results = verify_pcmc_subharmonic()
%VERIFY_PCMC_SUBHARMONIC Column 2 Article 04 analytical verification & figures 1..5
%   Synchronous CCM Buck with Peak Current-Mode Control (PCMC), fsw = 100 kHz.
%   Main point: Vin = 24 V, Vo = 16 V, Io = 3 A (D = 66.9% > 50%), L = 47 uH, RL = 20 mOhm.
%   Contrast point: Vo = 8 V (D = 33.6% < 50%).
%   Proves exact local boundary ma_crit = (m2 - m1)/2 vs universal 0.5*m2 vs Ridley Qp <= 1.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Locked Power-Stage Parameters
p = struct();
p.Vin = 24.0;
p.Vo = 16.0;
p.Vo_low = 8.0;
p.Io = 3.0;
p.Rload = p.Vo / p.Io;        % 16/3 Ohm
p.Rload_low = p.Vo_low / p.Io;% 8/3 Ohm
p.L = 47e-6;
p.RL = 0.020;                 % 20 mOhm DCR
p.C = 100e-6;
p.Resr = 0.005;               % 5 mOhm MLCC
p.fsw = 100e3;
p.Tsw = 1 / p.fsw;            % 10 us
p.wn = pi * p.fsw;            % fsw/2 = 50 kHz in rad/s

% Main operating point (D = 66.9% > 50%)
p.D = (p.Vo + p.RL * p.Io) / p.Vin;
p.Dp = 1 - p.D;
p.m1 = (p.Vin - p.Vo - p.RL * p.Io) / p.L;
p.m2 = (p.Vo + p.RL * p.Io) / p.L;
p.dIL = p.m1 * p.D * p.Tsw;
p.Ipk_ss = p.Io + p.dIL / 2;
p.Ival_ss = p.Io - p.dIL / 2;
p.ma_crit = (p.m2 - p.m1) / 2;     % exact local |alpha| = 1 boundary
p.ma_half = 0.5 * p.m2;            % universal D < 1 boundary

% Low-duty contrast point (D = 33.6% < 50%)
p.D_low = (p.Vo_low + p.RL * p.Io) / p.Vin;
p.m1_low = (p.Vin - p.Vo_low - p.RL * p.Io) / p.L;
p.m2_low = (p.Vo_low + p.RL * p.Io) / p.L;
p.dIL_low = p.m1_low * p.D_low * p.Tsw;
p.Ipk_low = p.Io + p.dIL_low / 2;

assert(p.D > 0.6 && p.D_low < 0.4, 'Duty operating points mismatch');
assert(p.Ival_ss > 1.0, 'Must be deep CCM');
fprintf('=== CCM Buck PCMC Operating Point (24V->16V/3A, L=47uH, RL=20mOhm, 100kHz) ===\n');
fprintf('D = %.4f (%.2f%%), dIL = %.3f A (Ival=%.2f A, Ipk=%.2f A)\n', p.D, p.D*100, p.dIL, p.Ival_ss, p.Ipk_ss);
fprintf('m1 = %.4f A/us, m2 = %.4f A/us, m2/m1 = %.3f\n', p.m1*1e-6, p.m2*1e-6, p.m2/p.m1);
fprintf('Exact local boundary ma_crit = (m2-m1)/2 = %.4f A/us (%.3f*m2) | 0.5*m2 = %.4f A/us\n', ...
    p.ma_crit*1e-6, p.ma_crit/p.m2, p.ma_half*1e-6);

%% 2. Six Slope Compensation Regimes & Ridley Outer Loop (fc = 8 kHz Type II)
ratios = [0.00, 0.20, 0.35, 0.50, 0.75, 1.00];
s = tf('s');
fz_v = 1.5e3; fp_v = 40.0e3; fc_target = 8.0e3;
Gcv_u = (1 + s/(2*pi*fz_v)) / (s*(1 + s/(2*pi*fp_v)));
reg = struct([]);
Gvcs = cell(1, numel(ratios));
Gcvs = cell(1, numel(ratios));
fprintf('\n=== Slope Compensation Regimes (Outer Type II fc = 8 kHz) ===\n');
for k = 1:numel(ratios)
    r = ratios(k);
    ma = r * p.m2;
    alpha = -(p.m2 - ma) / (p.m1 + ma);
    mc = 1 + ma / p.m1;
    Qp = 1 / (pi * (mc * p.Dp - 0.5));
    loc_stab = abs(alpha) < 1;

    Kdc = p.Rload / (1 + p.Rload * p.Tsw * (mc * p.Dp - 0.5) / p.L);
    wp = 1 / (p.Rload * p.C) + p.Tsw * (mc * p.Dp - 0.5) / (p.L * p.C);
    He = 1 / (1 + s / (p.wn * Qp) + (s / p.wn)^2);
    Gvc = Kdc * (1 + s * p.C * p.Resr) / (1 + s / wp) * He;
    Gvcs{k} = Gvc;

    if loc_stab
        Kv = 1 / abs(evalfr(Gvc * Gcv_u, 1j * 2 * pi * fc_target));
        Gcv = Kv * Gcv_u;
        Lloop = Gcv * Gvc;
        am = allmargin(Lloop);
        cl_stab = all(real(pole(feedback(Lloop, 1))) < 0);
        PM = min(am.PhaseMargin);
        GM_dB = 20 * log10(min(am.GainMargin));
        Ms = getPeakGain(feedback(1, Lloop), 1e-6);
        Gcvs{k} = Gcv;
    else
        Kv = NaN; cl_stab = false; PM = NaN; GM_dB = NaN; Ms = NaN; Gcvs{k} = [];
    end

    reg(k).ratio = r; reg(k).ma = ma; reg(k).alpha = alpha; reg(k).mc = mc;
    reg(k).Qp = Qp; reg(k).loc_stab = loc_stab; reg(k).cl_stab = cl_stab;
    reg(k).Kv = Kv; reg(k).PM = PM; reg(k).GM_dB = GM_dB; reg(k).Ms = Ms;
    reg(k).I_drop_lim = ma * p.D * p.Tsw;
    fprintf('  ma=%.2f*m2 (%.4f A/us): alpha=%+.4f (stab=%d), mc=%.3f, Qp=%+.2f | PM=%5.2f deg, GM=%5.2f dB, Ms=%4.2f | dIlim=%.2f A\n', ...
        r, ma*1e-6, alpha, loc_stab, mc, Qp, PM, GM_dB, Ms, reg(k).I_drop_lim);
end

% Exact ma/m2 for Qp = 1.0 at D = 66.92%
mc_qp1 = (1/pi + 0.5) / p.Dp;
ma_qp1_ratio = (mc_qp1 - 1) * p.m1 / p.m2;
fprintf('Exact ma/m2 for Ridley Qp = 1.0 @ D=%.2f%%: %.3f*m2 (%.4f A/us)\n', p.D*100, ma_qp1_ratio, ma_qp1_ratio*p.m2*1e-6);

% Assertions on headline facts
assert(~reg(1).loc_stab && ~reg(2).loc_stab, '0 and 0.20*m2 must be locally unstable');
assert(reg(3).loc_stab && reg(3).Qp > 4.0, '0.35*m2 must be stable with high Qp');
assert(reg(5).Qp < 1.0 && reg(5).Ms < 1.5, '0.75*m2 should give Qp < 1 and Ms < 1.5');

%% 3. Over-Compensation Sweep (ma/m2 = 0.35 .. 2.0)
r_sw = linspace(0.35, 2.0, 120);
pm_sw = zeros(size(r_sw)); gm_sw = zeros(size(r_sw));
ms_sw = zeros(size(r_sw)); qp_sw = zeros(size(r_sw));
ilim_drop = zeros(size(r_sw));
for k = 1:numel(r_sw)
    ma = r_sw(k) * p.m2; mc = 1 + ma / p.m1;
    Qp = 1 / (pi * (mc * p.Dp - 0.5));
    Kdc = p.Rload / (1 + p.Rload * p.Tsw * (mc * p.Dp - 0.5) / p.L);
    wp = 1 / (p.Rload * p.C) + p.Tsw * (mc * p.Dp - 0.5) / (p.L * p.C);
    Gvc = Kdc * (1 + s * p.C * p.Resr) / (1 + s / wp) / (1 + s / (p.wn * Qp) + (s / p.wn)^2);
    Kv = 1 / abs(evalfr(Gvc * Gcv_u, 1j * 2 * pi * fc_target));
    Lloop = Kv * Gcv_u * Gvc;
    am = allmargin(Lloop);
    pm_sw(k) = min(am.PhaseMargin);
    gm_sw(k) = 20 * log10(min(am.GainMargin));
    ms_sw(k) = getPeakGain(feedback(1, Lloop), 1e-6);
    qp_sw(k) = Qp;
    ilim_drop(k) = ma * p.D * p.Tsw;
end
sweep = struct('r', r_sw, 'pm', pm_sw, 'gm', gm_sw, 'ms', ms_sw, 'qp', qp_sw, 'ilim_drop', ilim_drop, 'ma_qp1_ratio', ma_qp1_ratio);

%% 4. Save MAT
results = struct('p', p, 'reg', reg, 'sweep', sweep, 'fz_v', fz_v, 'fp_v', fp_v, 'fc_target', fc_target);
save(fullfile(root, 'part04_analytical_data.mat'), 'results', 'Gvcs', 'Gcvs');
fprintf('Saved %s\n', fullfile(root, 'part04_analytical_data.mat'));

%% 5. Export Figures 1..5 (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig01Geom(fullfile(figDir, 'fig01_pcmc_geometry_and_perturbation.png'), p, fn, cBlue, cRed, cGreen, cGray, cBorder);
drawFig02Boundary(fullfile(figDir, 'fig02_boundary_and_ridley_Qp_map.png'), p, sweep, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFig03RidleyBode(fullfile(figDir, 'fig03_ridley_double_pole_bode.png'), Gvcs, reg, fn, cRed, cOrange, cGreen, cBlue, cGray);
drawFig04OuterNyq(fullfile(figDir, 'fig04_closed_loop_outer_typeII_nyquist.png'), Gvcs, Gcvs, reg, fn, cRed, cOrange, cGreen, cBlue, cGray, cBorder);
drawFig05Tradeoff(fullfile(figDir, 'fig05_overcompensation_tradeoff.png'), sweep, fn, cBlue, cRed, cGreen, cOrange, cGray);

fprintf('Saved figures fig01..fig05 to %s\n', figDir);
end

%% ===== Figure Helpers =====
function drawFig01Geom(outPath, p, fn, cBlue, cRed, cGreen, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1320 490], 'Visible', 'off');
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: D = 33.6% (< 50%, converging)
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
[t0, i0, tp, ip] = tracePerturb(p.m1_low, p.m2_low, 0, p.D_low, p.Tsw, 0.10, 3);
plot(ax1, t0*1e6, i0, '--', 'Color', cGray, 'LineWidth', 1.4, 'DisplayName', '稳态波形');
plot(ax1, tp*1e6, ip, '-', 'Color', cBlue, 'LineWidth', 2.0, 'DisplayName', '扰动 +0.10 A');
yline(ax1, p.Ipk_low, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax1, [0 30]); ylim(ax1, [1.5 5.4]);
xlabel(ax1, '时间 (μs)', 'FontName', fn, 'FontSize', 10);
ylabel(ax1, '电感电流 i_L (A)', 'FontName', fn, 'FontSize', 10);
title(ax1, sprintf('A. D = %.2f%% < 50%%：扰动逐拍衰减', p.D_low*100), 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.2);
text(ax1, 15, 4.9, sprintf('α = −m_2/m_1 = −%.3f\n|α| < 1 → 收敛', p.m2_low/p.m1_low), ...
    'FontName', fn, 'FontSize', 8.2, 'Color', cBlue, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 2);

% Panel B: D = 66.9% (> 50%, ma = 0, diverging)
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
[t0, i0, tp, ip] = tracePerturb(p.m1, p.m2, 0, p.D, p.Tsw, 0.10, 3);
plot(ax2, t0*1e6, i0, '--', 'Color', cGray, 'LineWidth', 1.4, 'DisplayName', '稳态波形');
plot(ax2, tp*1e6, ip, '-', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', '扰动 +0.10 A');
yline(ax2, p.Ipk_ss, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax2, [0 30]); ylim(ax2, [1.5 5.4]);
xlabel(ax2, '时间 (μs)', 'FontName', fn, 'FontSize', 10);
title(ax2, sprintf('B. D = %.2f%% > 50%%, m_a=0：扰动放大', p.D*100), 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.2);
text(ax2, 15, 4.9, sprintf('α = −m_2/m_1 = −%.3f\n|α| > 1 → 扰动放大', p.m2/p.m1), ...
    'FontName', fn, 'FontSize', 8.2, 'Color', cRed, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 2);

% Panel C: D = 66.9%, ma = 0.75*m2 (rapidly damped!)
ax3 = nexttile(tl, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
ma_d = 0.75 * p.m2;
[t0, i0, tp, ip] = tracePerturb(p.m1, p.m2, ma_d, p.D, p.Tsw, 0.10, 3);
plot(ax3, t0*1e6, i0, '--', 'Color', cGray, 'LineWidth', 1.4, 'DisplayName', '稳态波形');
plot(ax3, tp*1e6, ip, '-', 'Color', cGreen, 'LineWidth', 2.0, 'DisplayName', '加斜坡扰动 +0.10 A');
% Draw descending compensation line on each cycle
for kc = 0:2
    tc = linspace(0, p.Tsw, 50);
    hv = 'off'; if kc == 0, hv = 'on'; end
    plot(ax3, (kc*p.Tsw + tc)*1e6, (p.Ipk_ss + ma_d*p.D*p.Tsw) - ma_d*tc, ':', 'Color', [215 110 20]/255, 'LineWidth', 1.6, 'DisplayName', 'I_{cmd} − m_a·t', 'HandleVisibility', hv);
end
xlim(ax3, [0 30]); ylim(ax3, [1.5 5.4]);
xlabel(ax3, '时间 (μs)', 'FontName', fn, 'FontSize', 10);
title(ax3, 'C. 加斜坡 m_a = 0.75 m_2：迅速收敛', 'FontName', fn, 'FontSize', 10.6, 'FontWeight', 'bold');
set(ax3, 'FontName', fn, 'FontSize', 9);
legend(ax3, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 7.6);
text(ax3, 16, 4.9, sprintf('α = −(m_2−m_a)/(m_1+m_a)\n= −%.3f → 迅速收敛', (p.m2-ma_d)/(p.m1+ma_d)), ...
    'FontName', fn, 'FontSize', 8.0, 'Color', cGreen, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function [t0, i0, tp, ip] = tracePerturb(m1, m2, ma, D, Tsw, di0, nCyc)
% Exact piecewise-linear CCM peak current perturbation trace (Io = 3 A)
I_val = 3.0 - m1 * D * Tsw / 2;
t0 = []; i0 = []; tp = []; ip = [];
ipk = I_val + m1 * D * Tsw;
icmd = ipk + ma * D * Tsw;
i_cur = I_val + di0;
for k = 0:(nCyc - 1)
    tk = k * Tsw;
    t0 = [t0, tk, tk + D*Tsw, tk + Tsw]; %#ok<AGROW>
    i0 = [i0, I_val, ipk, I_val]; %#ok<AGROW>
    % Solve i_cur + m1*ton = icmd - ma*ton => ton = (icmd - i_cur)/(m1 + ma)
    ton = (icmd - i_cur) / (m1 + ma);
    ton = max(0.05*Tsw, min(0.95*Tsw, ton));
    i_peak = i_cur + m1 * ton;
    i_end = i_peak - m2 * (Tsw - ton);
    tp = [tp, tk, tk + ton, tk + Tsw]; %#ok<AGROW>
    ip = [ip, i_cur, i_peak, i_end]; %#ok<AGROW>
    i_cur = i_end;
end
end

function drawFig02Boundary(outPath, p, sweep, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 500], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Exact local boundary vs universal 0.5*m2 vs Qp=1 across D
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
Dg = linspace(0.25, 0.90, 200);
Dpg = 1 - Dg;
% Note: m2/m1 = D/(1-D) for ideal Buck => (m2-m1)/(2*m2) = (2D - 1)/(2D)
r_crit = max(0, (2*Dg - 1) ./ (2*Dg));
r_half = 0.5 * ones(size(Dg));
% Exact Qp = 1: mc*Dp - 0.5 = 1/pi => mc = (1/pi + 0.5)/Dp, ma/m2 = (mc - 1)*Dp/D
r_qp1 = max(0, ((1/pi + 0.5)./Dpg - 1) .* Dpg ./ Dg);
plot(ax1, Dg*100, r_crit, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '局部不发散下限 (m_2−m_1)/(2m_2)');
plot(ax1, Dg*100, r_half, '--', 'Color', cOrange, 'LineWidth', 1.9, 'DisplayName', '保守充分值 r = 0.5');
plot(ax1, Dg*100, r_qp1, '-', 'Color', cGreen, 'LineWidth', 2.1, 'DisplayName', '近似模型 Q_p = 1.0 设计线');
xline(ax1, p.D*100, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, p.D*100, p.ma_crit/p.m2, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7, 'HandleVisibility', 'off');
plot(ax1, p.D*100, sweep.ma_qp1_ratio, 's', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax1, p.D*100 - 1.5, 0.29, sprintf('D=%.2f%%\n下限 0.253', p.D*100), 'FontName', fn, 'FontSize', 7.8, 'Color', cRed, 'HorizontalAlignment', 'right');
text(ax1, p.D*100 - 1.5, 0.80, sprintf('Q_p=1.0\nr=%.3f', sweep.ma_qp1_ratio), 'FontName', fn, 'FontSize', 7.8, 'Color', cGreen, 'HorizontalAlignment', 'right');
xlim(ax1, [25 90]); ylim(ax1, [0 1.4]);
xlabel(ax1, '占空比 D (%)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '无量纲斜坡比 r = m_a / m_2', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 不发散下限 ≠ 工程设计值（三条边界线）', 'FontName', fn, 'FontSize', 11.2, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.2);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.0);

% Panel B: |alpha| and Qp vs ma/m2 at D = 66.9%
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
rg = linspace(0.28, 1.15, 200);
ag = abs(-(p.m2 - rg*p.m2) ./ (p.m1 + rg*p.m2));
qpg = 1 ./ (pi * ((1 + rg*p.m2/p.m1)*p.Dp - 0.5));
yyaxis(ax2, 'left');
plot(ax2, rg, qpg, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', 'Ridley 双极点 Q_p');
yline(ax2, 1.0, ':', 'Color', cGreen, 'LineWidth', 1.2, 'HandleVisibility', 'off');
ylabel(ax2, '品质因数 Q_p', 'FontName', fn, 'FontSize', 10);
ylim(ax2, [0 8]); ax2.YColor = cRed;
yyaxis(ax2, 'right');
plot(ax2, rg, ag, '--', 'Color', cBlue, 'LineWidth', 2.0, 'DisplayName', '|α| (相邻周期扰动衰减率)');
ylabel(ax2, '|α|', 'FontName', fn, 'FontSize', 10);
ylim(ax2, [0 1.1]); ax2.YColor = cBlue;
xline(ax2, 0.35, ':', 'Color', cOrange, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax2, 0.75, ':', 'Color', cGreen, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax2, 0.36, 0.88, sprintf('0.35 m_2\nQ_p = 4.89!'), 'FontName', fn, 'FontSize', 7.8, 'Color', cRed, ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax2, 0.76, 0.30, sprintf('0.75 m_2\nQ_p = 0.96'), 'FontName', fn, 'FontSize', 7.8, 'Color', cGreen, ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax2, [0.28 1.15]);
xlabel(ax2, '补偿斜坡比 m_a / m_2 (D = 66.9%)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 刚越过底线时 Q_p 仍高达 4.9，必须压到 1 以下', 'FontName', fn, 'FontSize', 11.2, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03RidleyBode(outPath, Gvcs, reg, fn, cRed, cOrange, cGreen, cBlue, cGray)
fig = figure('Color', 'w', 'Position', [80 80 1200 660], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图3  Ridley 连续时间近似 G_{vc}(s)：f_{sw}/2 = 50 kHz 处的双极点响应', 'FontName', fn, 'FontSize', 14.0, 'FontWeight', 'bold');
f = logspace(2.5, 5.0, 1200); w = 2*pi*f;
idxs = [3, 4, 5, 6];
cols = {cRed, cOrange, cGreen, cBlue};
lss = {'-', '--', '-', ':'};

ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
for m = 1:numel(idxs)
    k = idxs(m);
    [mag, ph] = bode(Gvcs{k}, w);
    mag = 20*log10(squeeze(mag)); ph = squeeze(ph);
    if ph(1) > 20, ph = ph - 360; end
    lbl = sprintf('m_a = %.2f m_2 (Q_p = %.2f)', reg(k).ratio, reg(k).Qp);
    semilogx(ax1, f/1e3, mag, lss{m}, 'Color', cols{m}, 'LineWidth', 2.0, 'DisplayName', lbl);
    semilogx(ax2, f/1e3, ph,  lss{m}, 'Color', cols{m}, 'LineWidth', 2.0);
end
xline(ax1, 50, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax2, 50, ':', 'Color', cGray, 'LineWidth', 1.2);
text(ax1, 46, 15, 'f_{sw}/2 = 50 kHz', 'FontName', fn, 'FontSize', 8.8, 'Color', cGray, 'HorizontalAlignment', 'right');
text(ax1, 53, 15, '>50 kHz 模型外推', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray, 'HorizontalAlignment', 'left');
xlim(ax1, [0.3 100]); ylim(ax1, [-34 22]);
ylabel(ax1, '|G_{vc}| (dBΩ)', 'FontName', fn, 'FontSize', 11);
set(ax1, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9.5);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 4, 'Box', 'off', 'FontSize', 8.8);

xlim(ax2, [0.3 100]); ylim(ax2, [-295 15]); yticks(ax2, -270:45:0);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 11);
ylabel(ax2, '相位 ∠G_{vc} (°)', 'FontName', fn, 'FontSize', 11);
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04OuterNyq(outPath, Gvcs, Gcvs, reg, fn, cRed, cOrange, cGreen, cBlue, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
idxs = [3, 4, 5, 6];
cols = {cRed, cOrange, cGreen, cBlue};
lss = {'-', '--', '-', ':'};
f = logspace(3, 5.0, 1200); w = 2*pi*f;

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
for m = 1:numel(idxs)
    k = idxs(m);
    [mag, ~] = bode(Gcvs{k} * Gvcs{k}, w);
    semilogx(ax1, f/1e3, 20*log10(squeeze(mag)), lss{m}, 'Color', cols{m}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%.2f m_2: GM=%.1f dB, M_s=%.2f', reg(k).ratio, reg(k).GM_dB, reg(k).Ms));
end
yline(ax1, 0, '--', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax1, 50, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax1, [1 100]); ylim(ax1, [-38 24]);
text(ax1, 52, 16, '>50 kHz 外推', 'FontName', fn, 'FontSize', 7.8, 'Color', cGray, 'HorizontalAlignment', 'left');
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 外环 Type II (f_c=8 kHz)：50 kHz 峰压缩近似 GM', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.2);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.0);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on'); axis(ax2, 'equal');
th = linspace(0, 2*pi, 360);
plot(ax2, -1 + (1/1.6)*cos(th), (1/1.6)*sin(th), '--', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', 'M_s = 1.6 目标圆');
wN = 2*pi*logspace(3.0, 5.2, 2000);
for m = 1:numel(idxs)
    k = idxs(m);
    h = squeeze(freqresp(Gcvs{k} * Gvcs{k}, wN));
    plot(ax2, real(h), imag(h), lss{m}, 'Color', cols{m}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%.2f m_2 (Q_p=%.2f)', reg(k).ratio, reg(k).Qp));
end
plot(ax2, -1, 0, 'kx', 'MarkerSize', 10, 'LineWidth', 2.2, 'HandleVisibility', 'off');
text(ax2, -1.0, 0.19, '(−1, 0)', 'FontName', fn, 'FontSize', 8.3, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax2, [-1.85 0.45]); ylim(ax2, [-1.45 0.85]);
xlabel(ax2, 'Re[T(jω)]', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, 'Im[T(jω)]', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 正频局部轨迹：0.35 m_2 钻入 M_s = 1.6 目标圆', 'FontName', fn, 'FontSize', 11.0, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05Tradeoff(outPath, sweep, fn, cBlue, cRed, cGreen, cOrange, cGray)
fig = figure('Color', 'w', 'Position', [80 80 1240 460], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yyaxis(ax1, 'left');
plot(ax1, sweep.r, sweep.pm, '-', 'Color', cBlue, 'LineWidth', 2.1, 'DisplayName', '相位裕度 PM (°)');
ylabel(ax1, 'PM (°)', 'FontName', fn, 'FontSize', 10); ylim(ax1, [40 76]); ax1.YColor = cBlue;
yyaxis(ax1, 'right');
plot(ax1, sweep.r, sweep.gm, '--', 'Color', cGreen, 'LineWidth', 2.0, 'DisplayName', '增益裕度 GM (dB)');
ylabel(ax1, 'GM (dB)', 'FontName', fn, 'FontSize', 10); ylim(ax1, [5 18]); ax1.YColor = cGreen;
xline(ax1, 0.75, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, 0.77, 16.5, '0.75 m_2 (Q_p≈0.96)', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray);
xlim(ax1, [0.35 2.0]);
xlabel(ax1, '补偿斜坡比 m_a / m_2', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 过补偿代价 1：PM 随 m_a 增大持续滑落', 'FontName', fn, 'FontSize', 11.0, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.2);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 8.3);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
yyaxis(ax2, 'left');
plot(ax2, sweep.r, sweep.ilim_drop, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '关断点斜坡等效电流 m_a·D·T_{sw} (A)');
ylabel(ax2, '关断点斜坡等效电流 (A)', 'FontName', fn, 'FontSize', 10); ylim(ax2, [0 5.0]); ax2.YColor = cRed;
yyaxis(ax2, 'right');
plot(ax2, sweep.r, sweep.ms, '--', 'Color', cOrange, 'LineWidth', 2.0, 'DisplayName', '近似模型灵敏度峰值 M_s');
yline(ax2, 1.6, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
ylabel(ax2, 'M_s', 'FontName', fn, 'FontSize', 10); ylim(ax2, [1.2 2.1]); ax2.YColor = cOrange;
xline(ax2, 0.75, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax2, [0.35 2.0]);
xlabel(ax2, '无量纲斜坡比 r = m_a / m_2', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 过补偿代价 2：关断点斜坡等效电流抬升', 'FontName', fn, 'FontSize', 10.8, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
