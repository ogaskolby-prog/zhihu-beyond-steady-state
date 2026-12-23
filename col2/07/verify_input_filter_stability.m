function results = verify_input_filter_stability()
%VERIFY_INPUT_FILTER_STABILITY Column 2 Article 07 analytical verification & figures
%   Cascaded Input LC EMI Filter (Lf=100 uH/50 mOhm, Cf=100 uF/10 mOhm, R0=1.00 Ohm, ff=1.59 kHz)
%   + Regulated CCM VMC Buck (Vin=18..36 V, nom 24 V -> Vo=12 V/5 A=60 W, RL=120 mOhm, eta=95.24%).
%   Verifies negative incremental input resistance with efficiency, exact closed-loop Zi(s),
%   Middlebrook impedance ratio Tm(s)=Zo(s)/Zi(s), Extra Element Theorem T'(s),
%   U-shaped Rd sensitivity, Middlebrook optimal damping nomogram, and AC/surge power.
%   Exports part07_analytical_data.mat, part07_damping_sweep.csv, and fig02, fig03, fig05, fig_app2.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Locked Buck Converter Parameters (24 V [18-36 V] -> 12 V / 5 A = 60 W)
p = struct();
p.Vin_nom = 24.0; p.Vin_min = 18.0; p.Vin_max = 36.0;
p.Vo = 12.0; p.Io = 5.0; p.Po = p.Vo * p.Io; % 60 W
p.Rload = p.Vo / p.Io;                       % 2.4 Ohm
p.L = 33e-6; p.RL = 0.120;                   % total conduction R (inductor DCR + FET Rds_on)
p.Co = 220e-6; p.Re = 0.010;
p.fsw = 100e3;
p.P_cond = p.Io^2 * p.RL;                    % 3.0 W conduction loss
p.Pin = p.Po + p.P_cond;                     % 63.0 W
p.eta = p.Po / p.Pin;                        % 95.238%

% Type III compensator designed at Vin = 24 V for fc = 12.0 kHz
s = tf('s');
Zload = (p.Rload * (1 + s*p.Co*p.Re)) / (1 + s*p.Co*(p.Rload + p.Re));
Gvd_24 = p.Vin_nom * Zload / (s*p.L + p.RL + Zload);
p.fz1 = 1.5e3; p.fz2 = 2.2e3; p.fp1 = 60e3; p.fp2 = 80e3;
wz1 = 2*pi*p.fz1; wz2 = 2*pi*p.fz2; wp1 = 2*pi*p.fp1; wp2 = 2*pi*p.fp2;
Gc0 = (1 + s/wz1)*(1 + s/wz2) / (s * (1 + s/wp1)*(1 + s/wp2));
p.K_gc = 1 / abs(evalfr(Gvd_24 * Gc0, 1j*2*pi*12e3));
Gc = p.K_gc * Gc0;
[numGc, denGc] = tfdata(Gc, 'v');
p.numGc = numGc; p.denGc = denGc;

% Verify standalone Buck at 24 V and 18 V
Vins = [24.0, 18.0];
buck_st = struct([]);
for iv = 1:2
    Vin = Vins(iv);
    D = (p.Vo + p.Io*p.RL) / Vin;
    Iin = D * p.Io;
    Rinc = -p.eta * Vin^2 / p.Po; % exact: -(Vin^2 / Pin) = -(eta * Vin^2 / Po)
    assert(abs(Rinc - (-Vin / Iin)) < 1e-10, 'Rinc identity check');
    Gvd = Vin * Zload / (s*p.L + p.RL + Zload);
    T = Gvd * Gc;
    [gm, pm, ~, wcp] = margin(T);
    ZD = (s*p.L + p.RL + Zload) / D^2;
    Yi = (1/Rinc)*feedback(T, 1) + (1/ZD)*feedback(1, T);
    Zi = minreal(1 / Yi);
    buck_st(iv).Vin = Vin; buck_st(iv).D = D; buck_st(iv).Iin = Iin;
    buck_st(iv).Rinc = Rinc; buck_st(iv).fc_kHz = wcp/(2*pi*1e3);
    buck_st(iv).PM = pm; buck_st(iv).GM_dB = 20*log10(gm);
    buck_st(iv).T = T; buck_st(iv).ZD = ZD; buck_st(iv).Yi = Yi; buck_st(iv).Zi = Zi;
    fprintf('Standalone Buck %2.0f V: D=%.3f, Iin=%.2f A, Rinc=%.2f Ohm, fc=%.1f kHz, PM=%.1f deg\n', ...
        Vin, D, Iin, Rinc, buck_st(iv).fc_kHz, pm);
end

%% 2. Locked Input LC EMI Filter & Parallel RC Damping Cases
p.Lf = 100e-6; p.RLf = 0.050;
p.Cf = 100e-6; p.RCf = 0.010;
p.Cd = 470e-6;
p.n = p.Cd / p.Cf;                              % 4.70
p.R0 = sqrt(p.Lf / p.Cf);                       % 1.000 Ohm
p.ff = 1 / (2*pi*sqrt(p.Lf * p.Cf));            % 1591.55 Hz
p.Rd_opt_th = p.R0 * sqrt((2+p.n)*(4+3*p.n) / (2*p.n^2*(4+p.n))); % 0.562 Ohm
p.Zo_opt_th = p.R0 * sqrt(2*(2+p.n) / p.n^2);                     % 0.779 Ohm
p.Rd_opt = 0.56; % Standard E12 resistor

fprintf('\nInput Filter: Lf=%.0f uH (%.0f mOhm), Cf=%.0f uF (%.0f mOhm), R0=%.2f Ohm, ff=%.2f kHz\n', ...
    p.Lf*1e6, p.RLf*1e3, p.Cf*1e6, p.RCf*1e3, p.R0, p.ff/1e3);
fprintf('Middlebrook optimal (Cd=%.0f uF, n=%.1f): Rd_opt=%.3f Ohm (use %.2f Ohm), th |Zo|max=%.2f Ohm\n', ...
    p.Cd*1e6, p.n, p.Rd_opt_th, p.Rd_opt, p.Zo_opt_th);

f = unique([logspace(-1, 6, 10000), 1350:0.1:1750]);
w = 2 * pi * f;

case_defs = {
    '未阻尼 (Cd=0)',          0,      Inf;
    '过小阻尼 (Rd=0.01 Ω)',   p.Cd,   0.01;
    '推荐阻尼 (Rd=0.56 Ω)',   p.Cd,   0.56;
    '实用阻尼 (Rd=1.0 Ω)',    p.Cd,   1.00;
    '越界仍稳 (Rd=7.5 Ω)',    p.Cd,   7.50;
    '高阻假设 (Rd=12 Ω)',    p.Cd,   12.0;
};

nC = size(case_defs, 1);
summary = zeros(nC * 2, 10); % [case_id, Vin, Rd, Zo_max, f_peak_kHz, max_ratio, max_Re, unstable, Ms_m, P_Rd_mW]
Zo_frs = cell(1, nC);
Tm_frs_18 = cell(1, nC);
Tm_frs_24 = cell(1, nC);
Tp_24 = cell(1, nC);
Tp_18 = cell(1, nC);

Zi_24_fr = squeeze(freqresp(buck_st(1).Zi, w));
Zi_18_fr = squeeze(freqresp(buck_st(2).Zi, w));

row = 0;
fprintf('\n=== Coupled Filter + Buck Analysis (24 V & 18 V) ===\n');
for k = 1:nC
    nm = case_defs{k, 1}; Cd = case_defs{k, 2}; Rd = case_defs{k, 3};
    ZL = s*p.Lf + p.RLf;
    YC = 1 / (p.RCf + 1/(s*p.Cf));
    if Cd > 0
        Yd = 1 / (Rd + 1/(s*Cd));
    else
        Yd = 0;
    end
    Zo = minreal(1 / (1/ZL + YC + Yd));
    Zo_fr = squeeze(freqresp(Zo, w));
    Zo_frs{k} = Zo_fr;
    [zmax, iz] = max(abs(Zo_fr));
    fpk_kHz = f(iz) / 1e3;

    for iv = 1:2
        row = row + 1;
        bs = buck_st(iv);
        % Use physical states below for internal stability.
        cl_p = coupledPoles(p,bs.Vin,Rd);
        rmax = max(real(cl_p));
        isU = rmax > 0;
        Zi_fr = Zi_24_fr; if iv == 2, Zi_fr = Zi_18_fr; end
        Tm_fr = Zo_fr ./ Zi_fr;
        if iv == 1, Tm_frs_24{k} = Tm_fr; else, Tm_frs_18{k} = Tm_fr; end
        max_rat = max(abs(Tm_fr));
        Ms_m = max(abs(1 ./ (1 + Tm_fr)));
        Tp = minreal(bs.T * (1 + Zo/bs.Rinc) / (1 + Zo/bs.ZD));
        if iv == 1, Tp_24{k} = Tp; else, Tp_18{k} = Tp; end

        % Steady-state 100 kHz harmonic AC ripple power in Rd (harmonics 1..25)
        P_Rd = 0;
        if Cd > 0
            for h = 1:25
                wh = 2*pi*h*p.fsw;
                Ih_rms = sqrt(2) * p.Io * abs(sin(h*pi*bs.D) / (h*pi));
                yL = 1 / (1j*wh*p.Lf + p.RLf);
                yC = 1 / (p.RCf + 1/(1j*wh*p.Cf));
                yD = 1 / (Rd + 1/(1j*wh*Cd));
                Id_rms = Ih_rms * abs(yD / (yL + yC + yD));
                P_Rd = P_Rd + Id_rms^2 * Rd;
            end
        end
        rd_val = Rd; if isinf(rd_val), rd_val = -1; end
        if isU, Ms_m = NaN; end
        summary(row, :) = [k, bs.Vin, rd_val, zmax, fpk_kHz, max_rat, rmax, double(isU), Ms_m, P_Rd*1e3];
        fprintf('  %-18s | %2.0f V | |Zo|max=%5.2fΩ@%.2fk | max|Zo/Zi|=%4.2f | maxRe=%+7.1f (%s) | Ms_m=%5.2f | P_Rd=%.1f mW\n', ...
            nm, bs.Vin, zmax, fpk_kHz, max_rat, rmax, string(isU), Ms_m, P_Rd*1e3);
    end
end
writematrix(summary, fullfile(root, 'part07_damping_sweep.csv'));

% Key physics assertions
assert(summary(1, 8) == 1 && summary(2, 8) == 1, 'Undamped must be unstable at both 24 V and 18 V');
assert(summary(5, 8) == 0 && summary(6, 8) == 0 && summary(6, 6) < 0.20, 'Optimal 0.56 Ohm must have >14 dB margin at 18 V');
assert(summary(10, 6) > 1.10 && summary(10, 8) == 0, 'Rd=7.5 Ohm at 18 V must cross |Zo|>|Zi| yet remain stable');
assert(summary(11, 8) == 0 && summary(12, 8) == 1, 'Rd=12 Ohm must be stable at 24 V and unstable at 18 V');

%% 3. Continuous Rd Sweep (0.01 .. 25 Ohm, Cd = 470 uF) for U-Shaped Curve
Rd_sw = logspace(-2, 1.4, 120);
zmax_sw = zeros(size(Rd_sw));
rat18_sw = zeros(size(Rd_sw));
rat24_sw = zeros(size(Rd_sw));
rmax18_sw = zeros(size(Rd_sw));
for k = 1:numel(Rd_sw)
    Rd = Rd_sw(k);
    Zo_k = minreal(1 / (1/(s*p.Lf+p.RLf) + 1/(p.RCf+1/(s*p.Cf)) + 1/(Rd+1/(s*p.Cd))));
    zfr = squeeze(freqresp(Zo_k, w));
    zmax_sw(k) = max(abs(zfr));
    rat24_sw(k) = max(abs(zfr ./ Zi_24_fr));
    rat18_sw(k) = max(abs(zfr ./ Zi_18_fr));
    rmax18_sw(k) = max(real(coupledPoles(p,p.Vin_min,Rd)));
end

%% 4. Save Analytical MAT
results = struct('p', p, 'buck_st', buck_st, 'case_defs', {case_defs}, 'summary', summary, ...
    'Rd_sw', Rd_sw, 'zmax_sw', zmax_sw, 'rat18_sw', rat18_sw, 'rat24_sw', rat24_sw, 'rmax18_sw', rmax18_sw);
save(fullfile(root, 'part07_analytical_data.mat'), 'results');

%% 5. Export Analytical Figures (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 50 148] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig02ImpedanceBode(fullfile(figDir, 'fig02_zo_vs_zi_impedance_bode.png'), ...
    f, Zo_frs, Zi_24_fr, Zi_18_fr, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder);
drawFig03NyquistAndRdSweep(fullfile(figDir, 'fig03_nyquist_tm_and_rd_sweep.png'), ...
    f, Tm_frs_18, Rd_sw, zmax_sw, rat18_sw, rmax18_sw, p, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder);
drawFig05DesignAndPower(fullfile(figDir, 'fig05_damping_nomogram_and_power.png'), ...
    p, summary, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFigApp2EET(fullfile(figDir, 'fig_app2_voltage_loop_eet_check.png'), ...
    f, buck_st, Tp_24, Tp_18, fn, cBlue, cRed, cGreen, cOrange, cGray);
fprintf('Saved analytical figures fig02, fig03, fig05, fig_app2 to %s\n', figDir);
end

%% ===== Plot Helpers =====
function drawFig02ImpedanceBode(outPath, f, Zo_frs, Zi_24, Zi_18, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [70 70 1320 580], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图2  滤波器输出阻抗 Z_o(s) 与 Buck 闭环输入阻抗 Z_i(s) 对比', 'FontName', fn, 'FontSize', 13.5, 'FontWeight', 'bold');

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
loglog(ax1, f/1e3, abs(Zi_24), '-',  'Color', cBlue,   'LineWidth', 2.3, 'DisplayName', '|Z_i|  24 V 满载 (低频 9.1 Ω)');
loglog(ax1, f/1e3, abs(Zi_18), '--', 'Color', [0.12 0.35 0.65], 'LineWidth', 2.2, 'DisplayName', '|Z_i|  18 V 满载 (低频 5.1 Ω)');
loglog(ax1, f/1e3, abs(Zo_frs{1}), '-',  'Color', cRed,    'LineWidth', 2.1, 'DisplayName', '|Z_o|  未阻尼 LC (峰 16.7 Ω)');
loglog(ax1, f/1e3, abs(Zo_frs{6}), '-.', 'Color', cPurple, 'LineWidth', 1.9, 'DisplayName', '|Z_o|  高阻假设 12 Ω (峰 7.0 Ω)');
loglog(ax1, f/1e3, abs(Zo_frs{5}), ':',  'Color', cOrange, 'LineWidth', 2.2, 'DisplayName', '|Z_o|  越界仍稳 7.5 Ω (峰 5.2 Ω)');
loglog(ax1, f/1e3, abs(Zo_frs{3}), '-',  'Color', cGreen,  'LineWidth', 2.2, 'DisplayName', '|Z_o|  并联 RC 0.56 Ω (峰 0.70 Ω)');
xline(ax1, 1.59, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax1, 1.66, 22, 'f_f = 1.59 kHz', 'FontName', fn, 'FontSize', 8.2, 'Color', cGray, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax1, [0.1 30]); ylim(ax1, [0.015 100]);
ylabel(ax1, '阻抗幅值 |Z| (Ω)', 'FontName', fn, 'FontSize', 10.2);
set(ax1, 'XScale', 'log', 'YScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 3, 'Box', 'off', 'FontSize', 8.2);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
ph_zi24 = unwrap(angle(Zi_24)) * 180 / pi; if ph_zi24(1) > 0, ph_zi24 = ph_zi24 - 360; end
ph_zi18 = unwrap(angle(Zi_18)) * 180 / pi; if ph_zi18(1) > 0, ph_zi18 = ph_zi18 - 360; end
ph_zo1  = angle(Zo_frs{1}) * 180 / pi;
ph_zo3  = angle(Zo_frs{3}) * 180 / pi;
semilogx(ax2, f/1e3, ph_zi24, '-',  'Color', cBlue,  'LineWidth', 2.2, 'DisplayName', '∠Z_i (24 V)：低频 −180° 负阻');
semilogx(ax2, f/1e3, ph_zi18, '--', 'Color', [0.12 0.35 0.65], 'LineWidth', 2.0, 'DisplayName', '∠Z_i (18 V)：1.59 kHz 约 −146°');
semilogx(ax2, f/1e3, ph_zo1,  '-',  'Color', cRed,   'LineWidth', 1.8, 'DisplayName', '∠Z_o (未阻尼)');
semilogx(ax2, f/1e3, ph_zo3,  '-',  'Color', cGreen, 'LineWidth', 1.9, 'DisplayName', '∠Z_o (并联 0.56 Ω)');
yline(ax2, -180, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax2, 0,    ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax2, 1.59, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax2, [0.1 30]); ylim(ax2, [-200 105]); yticks(ax2, -180:60:90);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax2, '阻抗相角 ∠Z (°)', 'FontName', fn, 'FontSize', 10.2);
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'southeast', 'Box', 'on', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03NyquistAndRdSweep(outPath, f, Tm_18, Rd_sw, zmax_sw, rat18_sw, rmax18_sw, p, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [70 70 1410 660], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图3  18 V 满载阻抗比 Nyquist 轨迹与阻尼电阻 U 形窗口', 'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

% Left: Nyquist of Tm = Zo / Zi at 18 V
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on'); axis(ax1, 'equal');
th = linspace(0, 2*pi, 360);
plot(ax1, cos(th), sin(th), '--', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', '|Z_o/Z_i| = 1 单位圆 (Middlebrook 充分边界)');
m_f = f>0; % zoom of positive-frequency branch only

plot(ax1, real(Tm_18{6}(m_f)), imag(Tm_18{6}(m_f)), '-.', 'Color', cPurple, 'LineWidth', 2.0, 'DisplayName', 'R_d = 12 Ω (包围 (-1,0) → 失稳)');
plot(ax1, real(Tm_18{5}(m_f)), imag(Tm_18{5}(m_f)), '-',  'Color', cOrange, 'LineWidth', 2.2, 'DisplayName', 'R_d = 7.5 Ω (出单位圆但未包围 → 仍稳)');
plot(ax1, real(Tm_18{3}(m_f)), imag(Tm_18{3}(m_f)), '-',  'Color', cGreen,  'LineWidth', 2.4, 'DisplayName', 'R_d = 0.56 Ω (|T_m| ≤ 0.15)');
for idx = [5 6]
    xx=Tm_18{idx}(:); q=find(f(:)>1300 & f(:)<1750 & imag(xx)>0,1);
    assert(~isempty(q) && q>1 && imag(xx(q-1))<=0);
    xr=interp1(imag(xx(q-1:q)),real(xx(q-1:q)),0);
    if idx==5
        c=cOrange; tx=xr+0.21; ty=0.05;
    else
        c=cPurple; tx=xr-0.18; ty=-0.03;
    end
    plot(ax1,xr,0,'o','Color',c,'MarkerFaceColor',c,'MarkerSize',4.5,'HandleVisibility','off');
    text(ax1,tx,ty,sprintf('%.3g',xr),'Color',c,'FontName',fn,'FontWeight','bold','HorizontalAlignment','center','FontSize',8.6,'BackgroundColor',[1 1 1 0.88],'Margin',1);
end
plot(ax1, -1, 0, 'kx', 'MarkerSize', 6, 'LineWidth', 1.3, 'HandleVisibility', 'off');
text(ax1, -1.06, -0.32, '(−1, 0)', 'FontName', fn, 'FontSize', 8.3, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 1.8);
xlim(ax1, [-1.6 0.55]); ylim(ax1, [-1.36 1.36]);
xlabel(ax1, 'Re[Z_o(jω) / Z_i(jω)]', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, 'Im[Z_o(jω) / Z_i(jω)]', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 正频率支路局部（判稳用完整极点）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 7.8);

% Right: U-shaped Rd sweep (0.01 .. 25 Ohm)
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
yyaxis(ax2, 'left');
semilogx(ax2, Rd_sw, zmax_sw, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '峰值输出阻抗 |Z_o|_{max} (Ω)');
ylabel(ax2, '|Z_o|_{max} (Ω)', 'FontName', fn, 'FontSize', 10.0); ylim(ax2, [0 11]); ax2.YColor = cBlue;
yyaxis(ax2, 'right');
semilogx(ax2, Rd_sw, rat18_sw, '--', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', '18 V 最大阻抗比 max|Z_o/Z_i|');
yline(ax2, 1.0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
ylabel(ax2, '18 V max|Z_o / Z_i|', 'FontName', fn, 'FontSize', 10.0); ylim(ax2, [0 2.45]); ax2.YColor = cRed;

% Shade unstable Rd region at 18 V (rmax18_sw > 0)
i_unst = find(rmax18_sw > 0, 1, 'first');
if ~isempty(i_unst)
    Rd_crit = fzero(@(r) max(real(coupledPoles(p,p.Vin_min,r))), Rd_sw(i_unst-1:i_unst));
    assert(abs(Rd_crit-8.4)<0.03);
    svec=2i*pi*f;
    Ybase=1./(svec*p.Lf+p.RLf)+1./(p.RCf+1./(svec*p.Cf));
    Zi_ref=localZi(p,f);
    ratio=@(r) max(abs(1./(Ybase+1./(r+1./(svec*p.Cd)))./Zi_ref));
    Rd_amp=fzero(@(r) ratio(r)-1,[5 7]);
    assert(abs(Rd_amp-6.33)<0.02);
    xline(ax2,Rd_amp,'--',sprintf('幅值触界 %.2f Ω',Rd_amp),'LabelVerticalAlignment','bottom','LabelHorizontalAlignment','left','HandleVisibility','off','FontName',fn);
    patch(ax2, [Rd_crit 25 25 Rd_crit], [0 0 2.45 2.45], [0.98 0.88 0.88], 'FaceAlpha', 0.55, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    xline(ax2, Rd_crit, ':', 'Color', cRed, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    text(ax2, Rd_crit * 1.06, 2.12, sprintf('18 V 失稳区\nR_d > %.1f Ω', Rd_crit), 'FontName', fn, 'FontSize', 8.0, 'Color', cRed);
end
xline(ax2, p.Rd_opt, ':', 'Color', cGreen, 'LineWidth', 1.3, 'HandleVisibility', 'off');
text(ax2, p.Rd_opt * 0.92, 1.55, sprintf('选取\n%.2f Ω', p.Rd_opt), 'FontName', fn, 'FontSize', 8.0, ...
    'Color', cGreen, 'HorizontalAlignment', 'right', 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax2, 0.015, 0.92, sprintf('过小 R_d 阻尼减弱\n(谐振下移至 667 Hz)'), 'FontName', fn, 'FontSize', 7.8, 'Color', cBlue, ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax2, [0.01 25]);
xlabel(ax2, '并联阻尼电阻 R_d (Ω) [C_d = 470 μF, n = 4.7]', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. 阻尼电阻过小与过大都会恶化峰值阻抗', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05DesignAndPower(outPath, p, summary, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [70 70 1320 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图5  理想 LC 的并联阻尼选型与串联/并联功耗对比', 'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

% Left: Normalized Middlebrook nomogram vs n = Cd / Cf
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
n_vec = linspace(1.0, 10.0, 200);
rd_n = sqrt((2 + n_vec) .* (4 + 3*n_vec) ./ (2 * n_vec.^2 .* (4 + n_vec)));
zo_n = sqrt(2 * (2 + n_vec) ./ (n_vec.^2));
plot(ax1, n_vec, zo_n, '-',  'Color', cBlue,   'LineWidth', 2.2, 'DisplayName', '最优峰值阻抗 |Z_o|_{max} / R_0');
plot(ax1, n_vec, rd_n, '--', 'Color', cOrange, 'LineWidth', 2.1, 'DisplayName', '最优阻尼电阻 R_{d,opt} / R_0');
plot(ax1, p.n, p.Zo_opt_th/p.R0, 'o', 'Color', cBlue,   'MarkerFaceColor', cBlue,   'MarkerSize', 7, 'HandleVisibility', 'off');
plot(ax1, p.n, p.Rd_opt_th/p.R0, 's', 'Color', cOrange, 'MarkerFaceColor', cOrange, 'MarkerSize', 7, 'HandleVisibility', 'off');
xline(ax1, p.n, ':', 'Color', cGreen, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, p.n + 0.25, 1.55, sprintf('本例 n = 4.7 (470/100 μF)\nR_{d,opt} = 0.56 R_0\n|Z_o|_{max} = 0.78 R_0'), ...
    'FontName', fn, 'FontSize', 8.2, 'Color', cGreen, 'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax1, [1 10]); ylim(ax1, [0 2.6]);
xlabel(ax1, '阻尼电容比 n = C_d / C_f', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '相对特征阻抗 R_0 的倍数', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 并联 RC 最优参数与电容比关系 (R_0 = √(L_f/C_f))', 'FontName', fn, 'FontSize', 10.1, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8.2);

% Right: Series vs Parallel Damping Power Comparison at 18 V / 60 W (Iin = 3.5 A)
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
Iin_18 = p.Pin / p.Vin_min; % 3.50 A
P_ser_18 = Iin_18^2 * p.Rd_opt;           % 6.86 W
P_ser_24 = (p.Pin / p.Vin_nom)^2 * p.Rd_opt; % 3.86 W
P_par_18 = summary(6, 10) / 1e3;          % W (from 100 kHz harmonics)
P_par_24 = summary(5, 10) / 1e3;          % W
vals_mW = [P_ser_18*1e3, P_ser_24*1e3, P_par_18*1e3, P_par_24*1e3];
cats = categorical({'串联 0.56 Ω\n(18 V)', '串联 0.56 Ω\n(24 V)', '并联 RC 0.56 Ω\n(18 V 稳态交流)', '并联 RC 0.56 Ω\n(24 V 稳态交流)'});
cats = reordercats(cats, {'串联 0.56 Ω\n(18 V)', '串联 0.56 Ω\n(24 V)', '并联 RC 0.56 Ω\n(18 V 稳态交流)', '并联 RC 0.56 Ω\n(24 V 稳态交流)'});
b = bar(ax2, vals_mW, 0.52);
b.FaceColor = 'flat';
b.CData(1,:) = cRed; b.CData(2,:) = cOrange; b.CData(3,:) = cGreen; b.CData(4,:) = cBlue;
set(ax2, 'YScale', 'log', 'XTick', 1:4, 'XTickLabel', {'串联 18 V', '串联 24 V', '并联 RC 18 V', '并联 RC 24 V'}, 'FontName', fn, 'FontSize', 8.8);
ylim(ax2, [1 25000]);
ylabel(ax2, '阻尼电阻稳态功耗 (mW，对数轴)', 'FontName', fn, 'FontSize', 10.0);
lbls = {sprintf('%.2f W', P_ser_18), sprintf('%.2f W', P_ser_24), sprintf('%.1f mW', P_par_18*1e3), sprintf('%.1f mW', P_par_24*1e3)};
for i = 1:4
    text(ax2, i, vals_mW(i)*1.38, lbls{i}, 'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 8.8, 'FontWeight', 'bold');
end
text(ax2, 3.5, 450, sprintf('注：并联支路无直流持续功耗，\n但仍有交流纹波损耗，且理想母线突变 12 V\n支路耗能约 34 mJ'), ...
    'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 7.8, 'Color', cGray, ...
    'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);
title(ax2, 'B. 固定母线  ·  串联直流损耗与并联谐波损耗估算', 'FontName', fn, 'FontSize', 10.1, 'FontWeight', 'bold');

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFigApp2EET(outPath, f, buck_st, Tp_24, Tp_18, fn, cBlue, cRed, cGreen, cOrange, cGray)
fig = figure('Color', 'w', 'Position', [70 70 1320 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '附图  Extra Element Theorem：输入滤波器对原电压环开环增益 T(s) 的畸变影响（18 V 满载）', 'FontName', fn, 'FontSize', 12.2, 'FontWeight', 'bold');

w = 2*pi*f;
T0 = squeeze(freqresp(buck_st(2).T, w));
Tu = squeeze(freqresp(Tp_18{1}, w));
Tb = squeeze(freqresp(Tp_18{5}, w));
To = squeeze(freqresp(Tp_18{3}, w));

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(T0)), '--', 'Color', cBlue,   'LineWidth', 2.0, 'DisplayName', '单机无滤波 T(s)');
semilogx(ax1, f/1e3, 20*log10(abs(Tu)), '-',  'Color', cRed,    'LineWidth', 1.9, 'DisplayName', '未阻尼 T''(s)（含右半平面零点，失稳）');
semilogx(ax1, f/1e3, 20*log10(abs(Tb)), '-.', 'Color', cOrange, 'LineWidth', 1.9, 'DisplayName', 'R_d = 7.5 Ω 越界仍稳 T''(s)');
semilogx(ax1, f/1e3, 20*log10(abs(To)), '-',  'Color', cGreen,  'LineWidth', 2.0, 'DisplayName', '并联 RC 0.56 Ω T''(s)（交越附近接近单机）');
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [0.3 40]); ylim(ax1, [-65 45]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '电压环幅值 |T| (dB)', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 18 V 电压环幅频畸变', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northeast', 'Box', 'on', 'FontSize', 7.8);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
for item = {{T0,'--',cBlue,2.0},{Tu,'-',cRed,1.9},{Tb,'-.',cOrange,1.9},{To,'-',cGreen,2.0}}
    it = item{1};
    ph = unwrap(angle(it{1})) * 180 / pi; if ph(1) > 0, ph = ph - 360; end
    semilogx(ax2, f/1e3, ph, it{2}, 'Color', it{3}, 'LineWidth', it{4});
end
yline(ax2, -180, ':', 'Color', cGray, 'LineWidth', 1.0);
xlim(ax2, [0.3 40]); ylim(ax2, [-555 -20]); yticks(ax2, -540:60:-60);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax2, '电压环相位 ∠T (°)', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. 18 V 电压环相位（展开相位）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function Zi=localZi(p,f)
s=2i*pi*f; V=p.Vin_min;
Z=p.Rload.*(1+s*p.Co*p.Re)./(1+s*p.Co*(p.Rload+p.Re));
X=s*p.L+p.RL+Z; D=(p.Vo+p.Io*p.RL)/V;
T=V*Z./X.*polyval(p.numGc,s)./polyval(p.denGc,s);
Zi=(1+T)./(D^2./X-T*p.Pin/V^2);
end

function ev=coupledPoles(p,V,Rd)
% State order: iLf, vCf, iL, vCo, integrator, lead1, lead2, [vCd].
% Assemble the linearized equations row by row to avoid canceled TF poles.
hasD=isfinite(Rd);
E=eye(7+hasD); A=zeros(size(E));
F=E(1,:); C=E(2,:); L=E(3,:); O=E(4,:); U=E(5,:); X=E(6,:); Y=E(7,:);
gd=0; B=0*F;
if hasD, gd=1/Rd; B=E(8,:); end
D=(p.Vo+p.Io*p.RL)/V;
u1=X+(p.fp1/p.fz1)*(U-X);
d=Y+(p.fp2/p.fz2)*(u1-Y);
v=(O+p.Re*L)*(p.Rload/(p.Rload+p.Re));
b=(F-D*L-p.Io*d+C/p.RCf+gd*B)/(1/p.RCf+gd);
A(1,:)=(-p.RLf*F-b)/p.Lf;
A(2,:)=(b-C)/(p.RCf*p.Cf);
A(3,:)=(D*b+V*d-p.RL*L-v)/p.L;
A(4,:)=(L-v/p.Rload)/p.Co;
A(5,:)=-p.K_gc*v;
A(6,:)=2*pi*p.fp1*(U-X);
A(7,:)=2*pi*p.fp2*(u1-Y);
if hasD, A(8,:)=gd*(b-B)/p.Cd; end
ev=eig(A);
end
