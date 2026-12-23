function results = verify_tl431_opto_loop()
%VERIFY_TL431_OPTO_LOOP Column 2 Article 06 (V3) analytical verification & figures
%   Isolated CCM PCMC Flyback (Vin=48 V, Vo=12 V, Io=3 A, 100 kHz, Np:Ns=2:1, Lp=120 uH)
%   with TL431 + Optocoupler feedback (Fast+Slow two-lane vs Slow-Only aux-rail).
%   Exports part06_analytical_data.mat, five_modes_45corners.csv, same_parts06.csv,
%   and figures fig01, fig02, fig04, fig_app2 (250 dpi PNG).

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Locked Isolated Power Stage (CCM PCMC Flyback)
p = struct();
p.Vin = 48.0; p.Vo = 12.0; p.Io = 3.0;
p.Rload = p.Vo / p.Io;        % 4.0 Ohm
p.n = 2.0;                    % Np:Ns = 2:1
p.Lp = 120e-6;                % 120 uH primary magnetizing inductance
p.Ls = p.Lp / p.n^2;          % 30 uH referred to secondary
p.RL = 0.020;                 % 20 mOhm secondary-referred winding resistance
p.Co = 470e-6;                % 470 uF output cap
p.Resr = 0.025;               % 25 mOhm ESR
p.fsw = 100e3; p.Tsw = 1/p.fsw;
p.Rcs = 0.25;                 % primary current sense gain (V/A)
p.ma_ratio = 0.25;            % slope comp ratio r = ma / m2_p

% Averaged equations with q = 1 - d. Secondary conduction carries RL.
p.Dp = (p.Vin/p.n - p.RL*p.Io) / (p.Vin/p.n + p.Vo);
p.D = 1 - p.Dp;
p.ILs = p.Io / p.Dp;
p.ILp = p.ILs / p.n;
p.dILp = (p.Vin * p.D) / (p.Lp * p.fsw);
p.ILp_pk = p.ILp + p.dILp / 2;
p.ILp_val = p.ILp - p.dILp / 2;
assert(p.ILp_val > 1.0, 'Operating point must be firmly in CCM');

p.m1_p = p.Vin / p.Lp;
p.m2_p = (p.n * (p.Vo + p.RL * p.ILs)) / p.Lp;
p.ma_p = p.ma_ratio * p.m2_p;
p.mc = 1 + p.ma_p / p.m1_p;
p.Qp = 1 / (pi * (p.mc * p.Dp - 0.5));
p.wn = pi * p.fsw;
p.f_rhpz = p.Dp^2 * (p.Vin/p.n + p.Vo) / (2 * pi * p.Ls * p.Io);
p.f_esr = 1 / (2 * pi * p.Co * p.Resr);

% Approximate peak-current closure with empirical two-pole high-frequency shaping
m1_s = p.m1_p * p.n;
Rcs_s = p.Rcs / p.n;
Fm = 1 / (p.mc * m1_s * p.Tsw * Rcs_s);

alpha = p.Rload / (p.Rload + p.Resr);
A_p = [ -(p.Dp*p.RL + p.Dp^2 * alpha * p.Resr) / p.Ls,  -p.Dp * alpha / p.Ls; ...
         p.Dp * alpha / p.Co,                            -alpha / (p.Rload * p.Co) ];
B_p = [ (p.Vin/p.n + p.Vo + p.RL*p.ILs + p.Dp*alpha*p.Resr*p.ILs) / p.Ls; ...
        -alpha * p.ILs / p.Co ];
B_load = [ p.Dp * alpha * p.Resr / p.Ls; -alpha / p.Co ];
D_load = -alpha * p.Resr;
C_p = [ p.Dp * alpha * p.Resr, alpha ];
D_p = -alpha * p.Resr * p.ILs;

A_cl = A_p - B_p * [Fm * Rcs_s, 0];
B_cl = B_p * Fm;
C_cl = C_p - D_p * [Fm * Rcs_s, 0];
D_cl = D_p * Fm;

f = logspace(1.5, 5.2, 6000);
w = 2 * pi * f;
Gvc_base = zeros(size(w));
Hshape = 1 ./ (1 + 1j*w/(p.wn*p.Qp) + (1j*w/p.wn).^2);
for k = 1:numel(w)
    Gvc_base(k) = C_cl * ((1j*w(k)*eye(2) - A_cl) \ B_cl) + D_cl;
end
Gvc_fr = Gvc_base .* Hshape;

Gvc_dc = abs(D_cl - C_cl * (A_cl \ B_cl));
zz = eig(A_cl - B_cl * (C_cl / D_cl)) / (2 * pi);
assert(abs(max(real(zz)) - p.f_rhpz) < 1e-4 && abs(min(real(zz)) + p.f_esr) < 1e-4);

fprintf('=== Isolated CCM PCMC Flyback (48V->12V/3A, 100kHz, Np:Ns=2:1, Lp=120uH) ===\n');
fprintf('D = %.2f%%, ILp_avg = %.2f A (peak %.2f A, valley %.2f A, CCM)\n', ...
    p.D*100, p.ILp, p.ILp_pk, p.ILp_val);
fprintf('RHPZ = %.2f kHz, ESR zero = %.2f kHz, HF_shape Q = %.2f, |Gvc(0)| = %.2f V/V (%.1f dB)\n', ...
    p.f_rhpz/1e3, p.f_esr/1e3, p.Qp, Gvc_dc, 20*log10(Gvc_dc));

%% 2. TL431 + Optocoupler Feedback Configurations
p.Rtop = 38e3; p.Rbot = 10e3; p.Vref = 2.5;

orig      = struct('name','输出供电 (Rc=0)',         'CTR',1.0, 'Rpull',2200, 'Rled',750, 'Cc',22e-9, 'Rc',0,    'fp_opto',10e3, 'fast',true);
slow0     = orig; slow0.name     = '独立供电 (Rc=0)';          slow0.fast = false;
slowR     = orig; slowR.name     = '独立供电 (Rc=20k)';        slowR.fast = false; slowR.Rc = 20e3;
slowR38   = orig; slowR38.name   = '独立供电 (Rc=38k)';        slowR38.fast = false; slowR38.Rc = 38e3;
fastR20   = orig; fastR20.name   = '输出供电 (Rc=20k)';        fastR20.Rc = 20e3;
trap      = orig; trap.name      = 'Rpull翻倍 (4.4k/5k)';      trap.Rpull = 4400; trap.fp_opto = 5e3;
orig_wc   = orig; orig_wc.name   = '原方案最低 PM (1.6/3k)';   orig_wc.CTR = 1.6; orig_wc.fp_opto = 3e3;
mod_1k_wc = orig; mod_1k_wc.name = '仅改1k上拉最差 (1.6/6.6k)'; mod_1k_wc.Rpull = 1000; mod_1k_wc.CTR = 1.6; mod_1k_wc.fp_opto = 3e3 * 2.2;
fix_nom   = struct('name','目标组标称 (1k/18n/15k)', 'CTR',1.0, 'Rpull',1000, 'Rled',750, 'Cc',18e-9, 'Rc',0,    'fp_opto',15e3, 'fast',true);
fix_wc    = fix_nom; fix_wc.name = '目标组最低 PM (1.6/10k)';  fix_wc.CTR = 1.6; fix_wc.fp_opto = 10e3;

cases = {orig, slow0, slowR, slowR38, fastR20, trap, orig_wc, mod_1k_wc, fix_nom, fix_wc};
fprintf('\n=== Feedback Comparison (Gfb * Gvc) ===\n');
stats = struct([]);
resps = cell(1, numel(cases));
for k = 1:numel(cases)
    c = cases{k};
    T = evalTL431(c, p.Rtop, w) .* Gvc_fr;
    st = calcMargins(f, T);
    resps{k} = T;
    stats(k).name = c.name;
    stats(k).fc_kHz = st.fc_kHz; stats(k).PM = st.PM;
    stats(k).GM_dB = st.GM_dB;   stats(k).Ms = st.Ms;
    rz = double(c.fast)*p.Rtop + c.Rc;
    if rz == 0, stats(k).fz_Hz = NaN; else, stats(k).fz_Hz = 1 / (2*pi*rz*c.Cc); end
    fprintf('  %-26s | fc=%5.2f kHz | PM=%6.2f deg | GM=%6.2f dB | Ms=%5.2f | fz=%.1f Hz\n', ...
        c.name, st.fc_kHz, st.PM, st.GM_dB, st.Ms, stats(k).fz_Hz);
end

% Exact ideal small-signal equivalence check: b=1, Rc=0 vs b=0, Rc=38k
assert(max(abs(evalTL431(orig, p.Rtop, w) - evalTL431(slowR38, p.Rtop, w))) < 1e-12, ...
    'Output-supplied Rc=0 and independent-supplied Rc=38k must match identically in ideal model');
assert(stats(3).PM > stats(2).PM + 50, 'Adding 20k under b=0 must rescue PM');
assert(stats(5).PM < stats(1).PM - 10, 'Adding 20k under b=1 must reduce PM');

%% 3. Five Supply/Rc Topologies x 9 Corners (45-Corner Stability Audit)
CTRs = [0.6, 1.0, 1.6];
fps_orig = [3e3, 10e3, 15e3];
fps_fix  = [10e3, 15e3, 22e3];
Gplant_ss = ss(A_cl, B_cl, C_cl, D_cl) * tf(1, [1/p.wn^2, 1/(p.wn*p.Qp), 1]);

mode_cfgs = {orig, slow0, slowR, slowR38, fastR20};
five_tbl = zeros(5, 5); % [mode_id, nom_PM, min_PM, max_Ms, n_unstable]
PM_slow0_grid = zeros(3, 3);
UNST_slow0_grid = false(3, 3);

fprintf('\n=== Five Supply/Rc Topologies x 9 Corners (45 Corners) ===\n');
for m = 1:5
    base = mode_cfgs{m};
    pms = zeros(3, 3); mss = zeros(3, 3); nUnst = 0;
    for i = 1:3
        for j = 1:3
            ck = base; ck.CTR = CTRs(i); ck.fp_opto = fps_orig(j);
            st = calcMargins(f, evalTL431(ck, p.Rtop, w) .* Gvc_fr);
            pms(i, j) = st.PM; mss(i, j) = st.Ms;
            K0 = ck.CTR * ck.Rpull / ck.Rled;
            Hopto_tf = tf(1, [1/(2*pi*ck.fp_opto), 1]);
            rz = double(ck.fast)*p.Rtop + ck.Rc;
            Gcomp_tf = tf([rz*ck.Cc, 1], [p.Rtop*ck.Cc, 0]);
            cl_p = pole(feedback(Gplant_ss * K0 * Hopto_tf * Gcomp_tf, 1));
            isU = max(real(cl_p)) > 0;
            if isU, nUnst = nUnst + 1; end
            if m == 2
                PM_slow0_grid(i, j) = st.PM;
                UNST_slow0_grid(i, j) = isU;
            end
        end
    end
    five_tbl(m, :) = [m, pms(2, 2), min(pms(:)), max(mss(:)), nUnst];
    fprintf('  Mode %d (%-18s): nom PM=%5.1f°, min PM=%6.1f°, unstable=%d/9\n', ...
        m, base.name, pms(2, 2), min(pms(:)), nUnst);
end
assert(five_tbl(2, 5) == 4, 'slow0 must have 4 unstable corners in averaged model');
writematrix(five_tbl, fullfile(root, 'five_modes_45corners.csv'));

%% 4. Corner Grids & Rpull Coupling Sweep
PM_orig = zeros(3,3); GM_orig = zeros(3,3); Ms_orig = zeros(3,3);
PM_1k22 = zeros(3,3); GM_1k22 = zeros(3,3); Ms_1k22 = zeros(3,3);
PM_fix  = zeros(3,3); GM_fix  = zeros(3,3); Ms_fix  = zeros(3,3);
for i = 1:3
    for j = 1:3
        co = orig; co.CTR = CTRs(i); co.fp_opto = fps_orig(j);
        so = calcMargins(f, evalTL431(co, p.Rtop, w) .* Gvc_fr);
        PM_orig(i,j) = so.PM; GM_orig(i,j) = so.GM_dB; Ms_orig(i,j) = so.Ms;

        ce = 1 / (2*pi*orig.Rpull*fps_orig(j));
        c1k = orig; c1k.Rpull = 1000; c1k.CTR = CTRs(i); c1k.fp_opto = 1 / (2*pi*c1k.Rpull*ce);
        s1k = calcMargins(f, evalTL431(c1k, p.Rtop, w) .* Gvc_fr);
        PM_1k22(i,j) = s1k.PM; GM_1k22(i,j) = s1k.GM_dB; Ms_1k22(i,j) = s1k.Ms;

        cf = fix_nom; cf.CTR = CTRs(i); cf.fp_opto = fps_fix(j);
        sf = calcMargins(f, evalTL431(cf, p.Rtop, w) .* Gvc_fr);
        PM_fix(i,j) = sf.PM; GM_fix(i,j) = sf.GM_dB; Ms_fix(i,j) = sf.Ms;
    end
end
assert(min(PM_1k22(:)) >= 48 && min(GM_1k22(:)) >= 10 && max(Ms_1k22(:)) <= 1.55);

C_opto_fix = 1 / (2*pi*2200*10e3); % 7.234 nF
Rp_sw = linspace(800, 5000, 80);
pm_rp = zeros(size(Rp_sw)); ms_rp = zeros(size(Rp_sw));
fp_rp = 1 ./ (2*pi*Rp_sw*C_opto_fix);
for k = 1:numel(Rp_sw)
    ck = orig; ck.Rpull = Rp_sw(k); ck.fp_opto = fp_rp(k);
    sk = calcMargins(f, evalTL431(ck, p.Rtop, w) .* Gvc_fr);
    pm_rp(k) = sk.PM; ms_rp(k) = sk.Ms;
end

sameParts = zeros(27, 8); idx = 0;
cfg_sp = [22e-9, 0; 18e-9, 0; 18e-9, 2.2e-9];
for m = 1:3
    for i = 1:3
        for j = 1:3
            ce = 1 / (2*pi*orig.Rpull*fps_orig(j));
            cc = orig; cc.Rpull = 1000; cc.Cc = cfg_sp(m,1); cc.CTR = CTRs(i);
            cc.fp_opto = 1 / (2*pi*cc.Rpull*(ce + cfg_sp(m,2)));
            sz = calcMargins(f, evalTL431(cc, p.Rtop, w) .* Gvc_fr);
            idx = idx + 1;
            sameParts(idx, :) = [m, cc.Cc*1e9, cfg_sp(m,2)*1e9, cc.CTR, cc.fp_opto/1e3, sz.PM, sz.GM_dB, sz.Ms];
        end
    end
end
writematrix(sameParts, fullfile(root, 'same_parts06.csv'));

%% 5. Save MAT
results = struct('p', p, 'orig', orig, 'slow0', slow0, 'slowR', slowR, 'slowR38', slowR38, ...
    'fastR20', fastR20, 'trap', trap, 'orig_wc', orig_wc, 'mod_1k_wc', mod_1k_wc, ...
    'fix_nom', fix_nom, 'fix_wc', fix_wc, ...
    'stats', stats, 'CTRs', CTRs, 'fps_orig', fps_orig, 'fps_fix', fps_fix, ...
    'five_tbl', five_tbl, 'PM_slow0_grid', PM_slow0_grid, 'UNST_slow0_grid', UNST_slow0_grid, ...
    'PM_orig', PM_orig, 'GM_orig', GM_orig, 'Ms_orig', Ms_orig, ...
    'PM_1k22', PM_1k22, 'GM_1k22', GM_1k22, 'Ms_1k22', Ms_1k22, ...
    'PM_fix', PM_fix, 'GM_fix', GM_fix, 'Ms_fix', Ms_fix, ...
    'Rp_sw', Rp_sw, 'fp_rp', fp_rp, 'pm_rp', pm_rp, 'ms_rp', ms_rp, ...
    'B_load', B_load, 'D_load', D_load, 'dc', Gvc_dc, ...
    'A_cl', A_cl, 'B_cl', B_cl, 'C_cl', C_cl, 'D_cl', D_cl, 'Fm', Fm, 'Rcs_s', Rcs_s);
save(fullfile(root, 'part06_analytical_data.mat'), 'results');

%% 6. Export Analytical Figures (250 dpi PNG)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 50 148] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig01Schematic(fullfile(figDir, 'fig01_tl431_opto_schematic.png'), fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFig02TwoLaneOverlay(fullfile(figDir, 'fig02_tl431_fast_slow_bode.png'), f, w, p.Rtop, orig, slow0, slowR, slowR38, fastR20, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder);
drawFig04Rc20AndOpto(fullfile(figDir, 'fig04_rc20k_and_opto_lag.png'), f, resps, stats, p, fn, cBlue, cRed, cGreen, cPurple, cOrange, cGray, cBorder);
drawFigApp2Nyquist(fullfile(figDir, 'fig_app2_nyquist_comparison.png'), f, resps, stats, fn, cBlue, cRed, cGreen, cPurple, cOrange, cGray, cBorder);
fprintf('Saved analytical figures fig01, fig02, fig04, fig_app2 to %s\n', figDir);
end

%% ===== Helpers =====
function Gfb = evalTL431(c, Rtop, w)
s = 1j * w;
Zf = c.Rc + 1 ./ (s * c.Cc);
K0 = (c.CTR * c.Rpull) / c.Rled;
Hopto = 1 ./ (1 + s / (2 * pi * c.fp_opto));
if c.fast
    Gfb = K0 .* Hopto .* (1 + Zf / Rtop);
else
    Gfb = K0 .* Hopto .* (Zf / Rtop);
end
end

function st = calcMargins(f, H)
mag = abs(H);
ph_u = unwrap(angle(H)) * 180 / pi;
if ph_u(1) > 0, ph_u = ph_u - 360; end
dmag = mag - 1;
idx_c = find(dmag(1:end-1) .* dmag(2:end) <= 0);
fc_list = []; pm_list = [];
for m = 1:numel(idx_c)
    k = idx_c(m);
    t = -dmag(k) / (dmag(k+1) - dmag(k) + eps);
    fc_list(end+1) = f(k) + t * (f(k+1) - f(k)); %#ok<AGROW>
    pm_list(end+1) = 180 + ph_u(k) + t * (ph_u(k+1) - ph_u(k)); %#ok<AGROW>
end
dph = ph_u + 180;
idx_p = find(dph(1:end-1) .* dph(2:end) <= 0);
gm_list = [];
for m = 1:numel(idx_p)
    k = idx_p(m);
    t = -dph(k) / (dph(k+1) - dph(k) + eps);
    mg_m = mag(k) + t * (mag(k+1) - mag(k));
    gm_list(end+1) = -20 * log10(mg_m); %#ok<AGROW>
end
if isempty(fc_list), fc_kHz = NaN; PM = NaN;
else, [PM, im] = min(pm_list); fc_kHz = fc_list(im) / 1e3; end
if isempty(gm_list), GM_dB = Inf;
else, GM_dB = min(gm_list); end
Ms = max(abs(1 ./ (1 + H)));
st = struct('fc_kHz', fc_kHz, 'PM', PM, 'GM_dB', GM_dB, 'Ms', Ms, 'nCross', numel(fc_list));
end

function drawFig01Schematic(outPath, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [50 50 1500 650], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图1  TL431 + 光耦反馈原理图：两路电流路径与环路注入点位置', 'FontName', fn, 'FontSize', 13.5, 'FontWeight', 'bold');

for mode = 1:2
    ax = nexttile(tl, mode); hold(ax, 'on');
    xlim(ax, [0 104]); ylim(ax, [0 80]);
    set(ax, 'XTick', [], 'YTick', [], 'Box', 'on', 'XColor', cBorder, 'YColor', cBorder);
    cInk = [24 32 44] / 255;

    % Primary tint & isolation barrier at x = 67.5
    patch(ax, [67.5 103.2 103.2 67.5], [0.8 0.8 79.2 79.2], [0.97 0.98 0.995], 'EdgeColor', 'none');
    plot(ax, [67.5 67.5], [2 77], '--', 'Color', [0.55 0.62 0.70], 'LineWidth', 1.1);
    text(ax, 23.0, 2.8, '副边 (Secondary)', 'FontName', fn, 'FontSize', 8.4, 'Color', cGray, 'HorizontalAlignment', 'center');
    text(ax, 85.5, 2.8, '原边 (Primary)', 'FontName', fn, 'FontSize', 8.4, 'Color', cGray, 'HorizontalAlignment', 'center');

    % --- Output terminal Vo=12 V (x=6.5) & Main Load branch tapped BEFORE Rinj ---
    plot(ax, [3.0 10.5], [64 64], '-', 'Color', cInk, 'LineWidth', 1.8);
    plot(ax, 3.0, 64, 'o', 'Color', cInk, 'MarkerFaceColor', 'w', 'MarkerSize', 5.5, 'LineWidth', 1.5);
    text(ax, 2.6, 68.8, 'V_o = 12 V', 'FontName', fn, 'FontSize', 8.8, 'FontWeight', 'bold', 'Color', cInk, 'HorizontalAlignment', 'left');
    % Load branch (x = 7.2) down to SGND so Rinj is clearly NOT in load current loop
    plot(ax, 7.2, 64, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.2);
    plot(ax, [7.2 7.2], [64 47], '-', 'Color', cGray, 'LineWidth', 1.4);
    rectangle(ax, 'Position', [5.6 35 3.2 12], 'EdgeColor', cGray, 'LineWidth', 1.3, 'FaceColor', [0.97 0.97 0.98]);
    text(ax, 7.2, 41, sprintf('主\n负\n载'), 'FontName', fn, 'FontSize', 7.3, 'Color', cGray, 'HorizontalAlignment', 'center');
    plot(ax, [7.2 7.2], [35 8.5], '-', 'Color', cGray, 'LineWidth', 1.4);
    plot(ax, [7.2 24.5], [8.5 8.5], '-', 'Color', cGray, 'LineWidth', 1.3);

    % --- Common feedback sense branch (x = 10.5 .. 24.5) ---
    if mode == 1
        % Rinj sits strictly on common feedback sense path BEFORE split at x=24.5
        rectangle(ax, 'Position', [12.0 62.4 7.5 3.2], 'EdgeColor', cGreen, 'LineWidth', 1.6, 'FaceColor', [0.92 0.99 0.94]);
        text(ax, 15.75, 64.0, 'R_{inj}', 'FontName', fn, 'FontSize', 7.5, 'FontWeight', 'bold', 'Color', cGreen, 'HorizontalAlignment', 'center');
        plot(ax, [10.5 12.0], [64 64], '-', 'Color', cInk, 'LineWidth', 1.6);
        plot(ax, [19.5 24.5], [64 64], '-', 'Color', cInk, 'LineWidth', 1.6);
        text(ax, 15.8, 58.6, '环路注入点', 'FontName', fn, 'FontSize', 7.5, 'FontWeight', 'bold', 'Color', cGreen, 'HorizontalAlignment', 'center');
        text(ax, 15.8, 54.6, '(不串入主负载)', 'FontName', fn, 'FontSize', 6.9, 'Color', cGreen, 'HorizontalAlignment', 'center');
        plot(ax, 24.5, 64, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);
        plot(ax, [24.5 57.5], [64 64], '-', 'Color', cInk, 'LineWidth', 1.7);
        plot(ax, [57.5 57.5], [64 61.5], '-', 'Color', cInk, 'LineWidth', 1.7);
    else
        plot(ax, [10.5 35.0], [64 64], '-', 'Color', cInk, 'LineWidth', 1.6);
        plot(ax, 24.5, 64, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);
        plot(ax, [38.5 42.5], [62.2 65.8], '-', 'Color', cRed, 'LineWidth', 2.0);
        plot(ax, [38.5 42.5], [65.8 62.2], '-', 'Color', cRed, 'LineWidth', 2.0);
        text(ax, 40.5, 69.0, '断开 V_o (b = 0)', 'FontName', fn, 'FontSize', 8.2, 'FontWeight', 'bold', ...
            'Color', cRed, 'HorizontalAlignment', 'center', 'BackgroundColor', [1 0.96 0.96], 'EdgeColor', cRed, 'Margin', 1.5);
        plot(ax, [57.5 57.5], [68.4 61.5], '-', 'Color', cGreen, 'LineWidth', 1.8);
        plot(ax, 57.5, 68.8, 'o', 'Color', cGreen, 'MarkerFaceColor', 'w', 'MarkerSize', 5.8, 'LineWidth', 1.6);
        text(ax, 57.5, 73.2, 'V_{aux} (独立辅助供电)', 'FontName', fn, 'FontSize', 8.4, 'FontWeight', 'bold', ...
            'Color', cGreen, 'HorizontalAlignment', 'center');
    end

    % --- Divider at x = 24.5: Rtop (38k) & Rbot (10k) ---
    plot(ax, [24.5 24.5], [64 54.0], '-', 'Color', cInk, 'LineWidth', 1.6);
    drawResV(ax, 24.5, 42.5, 54.0, 3.6, cInk);
    text(ax, 21.6, 48.2, sprintf('R_{top}\n38 kΩ'), 'FontName', fn, 'FontSize', 8.0, 'Color', cInk, 'HorizontalAlignment', 'right');
    plot(ax, [24.5 24.5], [42.5 24.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, 24.5, 24.5, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);

    plot(ax, [24.5 24.5], [24.5 20.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    drawResV(ax, 24.5, 11.5, 20.5, 3.6, cInk);
    text(ax, 21.6, 16.0, sprintf('R_{bot}\n10 kΩ'), 'FontName', fn, 'FontSize', 8.0, 'Color', cInk, 'HorizontalAlignment', 'right');
    plot(ax, [24.5 24.5], [11.5 8.5], '-', 'Color', cInk, 'LineWidth', 1.6);

    % --- Secondary GND bus ---
    plot(ax, [24.5 57.5], [8.5 8.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    drawGnd(ax, 41.0, 8.5, cInk);
    text(ax, 46.8, 5.2, 'SGND', 'FontName', fn, 'FontSize', 7.4, 'Color', cGray, 'HorizontalAlignment', 'left');

    % --- REF line (y = 24.5) ---
    plot(ax, [24.5 54.0], [24.5 24.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, 30.0, 24.5, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);
    text(ax, 50.0, 26.8, 'REF', 'FontName', fn, 'FontSize', 7.8, 'Color', cGray, 'HorizontalAlignment', 'center');

    % --- Compensation branch (y = 35.5) ---
    plot(ax, [30.0 30.0], [24.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, 57.5, 35.5, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);
    if mode == 1
        plot(ax, [30.0 38.0], [35.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
        drawCapH(ax, 38.0, 40.2, 35.5, 5.2, cInk);
        plot(ax, [40.2 57.5], [35.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
        text(ax, 39.1, 40.3, 'C_c = 22 nF', 'FontName', fn, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', cInk, 'HorizontalAlignment', 'center');
        text(ax, 39.1, 30.8, '(R_c = 0, 未串电阻)', 'FontName', fn, 'FontSize', 7.6, 'Color', cGray, 'HorizontalAlignment', 'center');
    else
        plot(ax, [30.0 33.2], [35.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
        drawCapH(ax, 33.2, 35.2, 35.5, 5.0, cInk);
        plot(ax, [35.2 39.8], [35.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
        rectangle(ax, 'Position', [39.8 33.7 9.4 3.6], 'EdgeColor', cGreen, 'LineWidth', 1.5, 'LineStyle', '--', 'FaceColor', [0.94 0.99 0.96]);
        plot(ax, [49.2 57.5], [35.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
        text(ax, 34.2, 40.2, 'C_c = 22 nF', 'FontName', fn, 'FontSize', 7.9, 'Color', cInk, 'HorizontalAlignment', 'center');
        text(ax, 44.5, 35.5, 'R_c', 'FontName', fn, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', cGreen, 'HorizontalAlignment', 'center');
        text(ax, 40.2, 30.2, '无 R_c 失零点；补 20/38 kΩ', 'FontName', fn, 'FontSize', 7.5, 'Color', cGreen, 'HorizontalAlignment', 'center');
    end

    % --- TL431 at x = 57.5 ---
    plot(ax, [57.5 57.5], [8.5 20.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, [57.5 57.5], [28.5 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    patch(ax, [54.1 60.9 57.5], [20.5 20.5 28.5], 'w', 'EdgeColor', cInk, 'LineWidth', 1.7);
    plot(ax, [53.9 61.1], [28.5 28.5], '-', 'Color', cInk, 'LineWidth', 1.9);
    plot(ax, [53.9 52.9], [28.5 27.2], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, [61.1 62.1], [28.5 29.8], '-', 'Color', cInk, 'LineWidth', 1.6);
    text(ax, 55.2, 31.6, 'K', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray, 'HorizontalAlignment', 'right');
    text(ax, 59.5, 15.5, 'A', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray);
    text(ax, 62.0, 23.2, 'TL431', 'FontName', fn, 'FontSize', 8.2, 'FontWeight', 'bold', 'Color', cInk);

    % --- Rled (750 Ohm) & Conditional Rbias (dashed) ---
    drawResV(ax, 57.5, 53.5, 61.5, 3.2, cInk);
    text(ax, 54.8, 57.5, sprintf('R_{led}\n750 Ω'), 'FontName', fn, 'FontSize', 8.0, 'Color', cInk, 'HorizontalAlignment', 'right');

    plot(ax, [57.5 57.5], [53.5 52.0], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, 57.5, 52.0, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 3.6);
    plot(ax, [57.5 47.0 47.0], [52.0 52.0 50.2], '--', 'Color', cGray, 'LineWidth', 1.1);
    rectangle(ax, 'Position', [45.6 43.2 2.8 7.0], 'EdgeColor', cGray, 'LineWidth', 1.1, 'LineStyle', '--', 'FaceColor', 'w');
    plot(ax, [47.0 47.0 57.5], [43.2 40.5 40.5], '--', 'Color', cGray, 'LineWidth', 1.1);
    plot(ax, 57.5, 40.5, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 3.6);
    text(ax, 44.5, 46.8, sprintf('R_{bias}\n(按需)'), 'FontName', fn, 'FontSize', 7.3, 'Color', cGray, 'HorizontalAlignment', 'right');

    % --- Optocoupler box ---
    rectangle(ax, 'Position', [53.3 41.6 27.5 9.6], 'EdgeColor', cOrange, 'LineWidth', 1.2, 'LineStyle', ':');
    text(ax, 67.5, 38.8, '光耦 (CTR)', 'FontName', fn, 'FontSize', 8.0, 'FontWeight', 'bold', 'Color', cOrange, ...
        'HorizontalAlignment', 'center', 'BackgroundColor', 'w', 'Margin', 1.5);

    % LED & optical arrows
    plot(ax, [57.5 57.5], [52.0 49.2], '-', 'Color', cInk, 'LineWidth', 1.6);
    patch(ax, [54.9 60.1 57.5], [49.2 49.2 44.0], [1 0.95 0.90], 'EdgeColor', cInk, 'LineWidth', 1.5);
    plot(ax, [54.9 60.1], [44.0 44.0], '-', 'Color', cInk, 'LineWidth', 1.7);
    plot(ax, [57.5 57.5], [44.0 35.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    quiver(ax, 61.5, 47.7, 4.8, -0.5, 0, 'Color', cOrange, 'LineWidth', 1.3, 'MaxHeadSize', 0.8);
    quiver(ax, 61.5, 45.3, 4.8, -0.5, 0, 'Color', cOrange, 'LineWidth', 1.3, 'MaxHeadSize', 0.8);

    % --- Primary side ---
    plot(ax, [71.8 71.8], [44.0 49.2], '-', 'Color', cInk, 'LineWidth', 2.0);
    plot(ax, [71.8 76.8], [47.8 50.4], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, [71.8 76.8], [45.4 42.8], '-', 'Color', cInk, 'LineWidth', 1.6);
    quiver(ax, 73.7, 44.4, 2.7, -1.4, 0, 'Color', cInk, 'LineWidth', 1.4, 'MaxHeadSize', 0.9);
    plot(ax, [76.8 76.8], [50.4 54.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    drawResV(ax, 76.8, 54.5, 62.5, 3.2, cInk);
    plot(ax, [76.8 76.8], [62.5 66.5], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, [73.8 79.8], [66.5 66.5], '-', 'Color', cInk, 'LineWidth', 2.0);
    text(ax, 76.8, 70.0, 'V_{dd} = 5 V', 'FontName', fn, 'FontSize', 8.4, 'FontWeight', 'bold', 'Color', cInk, 'HorizontalAlignment', 'center');
    text(ax, 80.2, 58.5, sprintf('R_{pull}\n2.2 kΩ'), 'FontName', fn, 'FontSize', 8.0, 'Color', cInk, 'HorizontalAlignment', 'left');

    plot(ax, [76.8 76.8], [42.8 18], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, [76.8 90.5], [18 18], '-', 'Color', cInk, 'LineWidth', 1.6);
    drawGnd(ax, 83.6, 18, cInk);
    text(ax, 83.6, 11.2, 'PGND', 'FontName', fn, 'FontSize', 7.6, 'Color', cGray, 'HorizontalAlignment', 'center');

    plot(ax, 76.8, 52.2, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.5);
    plot(ax, [76.8 96.8], [52.2 52.2], '-', 'Color', cInk, 'LineWidth', 1.6);
    plot(ax, 96.8, 52.2, 'o', 'Color', cInk, 'MarkerFaceColor', 'w', 'MarkerSize', 5.4, 'LineWidth', 1.5);
    text(ax, 96.5, 56.0, 'FB 脚', 'FontName', fn, 'FontSize', 8.4, 'FontWeight', 'bold', 'Color', cInk, 'HorizontalAlignment', 'center');

    plot(ax, 90.5, 52.2, 'o', 'Color', cInk, 'MarkerFaceColor', cInk, 'MarkerSize', 4.0);
    plot(ax, [90.5 90.5], [52.2 37.5], '-', 'Color', cInk, 'LineWidth', 1.5);
    drawCapV(ax, 90.5, 35.2, 37.5, 5.0, cInk);
    plot(ax, [90.5 90.5], [35.2 18], '-', 'Color', cInk, 'LineWidth', 1.5);
    text(ax, 94.0, 36.4, 'C_{opto}', 'FontName', fn, 'FontSize', 8.1, 'Color', cInk, 'HorizontalAlignment', 'left');

    % --- Signal path overlays ---
    if mode == 1
        quiver(ax, 27.5, 66.8, 28.0, 0, 0, 'Color', cRed, 'LineWidth', 2.2, 'MaxHeadSize', 0.16);
        quiver(ax, 61.5, 62.5, 0, -15.5, 0, 'Color', cRed, 'LineWidth', 2.2, 'MaxHeadSize', 0.30);
        text(ax, 42.5, 72.2, '快通道：V_o → R_{led} → LED (b = 1)', 'FontName', fn, 'FontSize', 8.5, ...
            'FontWeight', 'bold', 'Color', cRed, 'HorizontalAlignment', 'center', ...
            'BackgroundColor', [1 0.96 0.96], 'EdgeColor', cRed, 'Margin', 2);

        quiver(ax, 28.0, 59.5, 0, -31.5, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.15);
        quiver(ax, 32.0, 21.8, 19.5, 0, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.22);
        quiver(ax, 61.5, 28.5, 0, 12.0, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.34);
        text(ax, 41.0, 14.5, '慢通道：经 R_{top}、C_c 与 TL431', 'FontName', fn, 'FontSize', 8.2, ...
            'FontWeight', 'bold', 'Color', cBlue, 'HorizontalAlignment', 'center', ...
            'BackgroundColor', [0.94 0.97 1.0], 'EdgeColor', cBlue, 'Margin', 2);

        title(ax, 'A. 输出供电（b = 1）：两路共用 LED，R_{inj} 须在分叉前', 'FontName', fn, 'FontSize', 10.3, 'FontWeight', 'bold');
    else
        quiver(ax, 28.0, 59.5, 0, -31.5, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.15);
        quiver(ax, 32.0, 21.8, 19.5, 0, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.22);
        quiver(ax, 61.5, 28.5, 0, 12.0, 0, 'Color', cBlue, 'LineWidth', 2.0, 'MaxHeadSize', 0.34);
        text(ax, 41.0, 14.5, '仅剩慢通道（快通道直通消失）', 'FontName', fn, 'FontSize', 8.2, ...
            'FontWeight', 'bold', 'Color', cBlue, 'HorizontalAlignment', 'center', ...
            'BackgroundColor', [0.94 0.97 1.0], 'EdgeColor', cBlue, 'Margin', 2);

        title(ax, 'B. 独立辅助供电（b = 0）：快通道消失，需补串 R_c', 'FontName', fn, 'FontSize', 10.3, 'FontWeight', 'bold');
    end
end

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawResV(ax, xc, y1, y2, w, col)
rectangle(ax, 'Position', [xc - w/2, y1, w, y2 - y1], 'EdgeColor', col, 'LineWidth', 1.6, 'FaceColor', 'w');
end

function drawCapH(ax, x1, x2, yc, h, col)
plot(ax, [x1 x1], [yc - h/2, yc + h/2], '-', 'Color', col, 'LineWidth', 2.0);
plot(ax, [x2 x2], [yc - h/2, yc + h/2], '-', 'Color', col, 'LineWidth', 2.0);
end

function drawCapV(ax, xc, y1, y2, w, col)
plot(ax, [xc - w/2, xc + w/2], [y1 y1], '-', 'Color', col, 'LineWidth', 2.0);
plot(ax, [xc - w/2, xc + w/2], [y2 y2], '-', 'Color', col, 'LineWidth', 2.0);
end

function drawGnd(ax, xc, y0, col)
plot(ax, [xc xc], [y0 y0 - 1.8], '-', 'Color', col, 'LineWidth', 1.6);
plot(ax, [xc - 3.0, xc + 3.0], [y0 - 1.8, y0 - 1.8], '-', 'Color', col, 'LineWidth', 1.7);
plot(ax, [xc - 2.0, xc + 2.0], [y0 - 3.1, y0 - 3.1], '-', 'Color', col, 'LineWidth', 1.5);
plot(ax, [xc - 1.0, xc + 1.0], [y0 - 4.4, y0 - 4.4], '-', 'Color', col, 'LineWidth', 1.4);
end

function drawFig02TwoLaneOverlay(outPath, f, w, Rtop, orig, slow0, slowR, slowR38, fastR20, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1320 580], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图2  五种反馈接法的幅相频响：输出供电 R_c=0 与独立供电 R_c=38 kΩ 理想重合', 'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

G1 = evalTL431(orig, Rtop, w);
G2 = evalTL431(slow0, Rtop, w);
G3 = evalTL431(slowR, Rtop, w);
G4 = evalTL431(slowR38, Rtop, w);
G5 = evalTL431(fastR20, Rtop, w);

% Subsample markers cleanly on log frequency grid for the exact overlay curve
mkIdx = round(linspace(1, numel(f), 28));

ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(G1)), '-',  'Color', cBlue,   'LineWidth', 2.4, 'DisplayName', '输出供电, R_c=0（等效 38 kΩ，零点 190 Hz）');
semilogx(ax1, f(mkIdx)/1e3, 20*log10(abs(G4(mkIdx))), 'o', 'Color', cOrange, 'MarkerFaceColor', 'w', 'MarkerSize', 5.5, 'LineWidth', 1.5, ...
    'DisplayName', '独立供电, R_c=38 kΩ（理想小信号完全重合）');
semilogx(ax1, f/1e3, 20*log10(abs(G2)), '--', 'Color', cRed,    'LineWidth', 2.0, 'DisplayName', '独立供电, R_c=0（无有限零点）');
semilogx(ax1, f/1e3, 20*log10(abs(G3)), '-.', 'Color', cGreen,  'LineWidth', 2.0, 'DisplayName', '独立供电, R_c=20 kΩ（零点 362 Hz）');
semilogx(ax1, f/1e3, 20*log10(abs(G5)), ':',  'Color', cPurple, 'LineWidth', 2.3, 'DisplayName', '输出供电, R_c=20 kΩ（等效 58 kΩ，零点 125 Hz，中频 +3.7 dB）');

xline(ax1, 0.190, ':', 'Color', cBlue,  'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax1, 0.362, ':', 'Color', cGreen, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax1, 10,    ':', 'Color', cGray,  'LineWidth', 1.1, 'HandleVisibility', 'off');
text(ax1, 0.182, -38, '190 Hz', 'FontName', fn, 'FontSize', 8.0, 'Color', cBlue,  'HorizontalAlignment', 'right', 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax1, 0.380, -24, '362 Hz', 'FontName', fn, 'FontSize', 8.0, 'Color', cGreen, 'HorizontalAlignment', 'left',  'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax1, 10.6,   26, 'f_{p,opto} = 10 kHz', 'FontName', fn, 'FontSize', 8.0, 'Color', cGray, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax1, [0.05 50]); ylim(ax1, [-65 38]);
ylabel(ax1, '|H(jω)| (dB)', 'FontName', fn, 'FontSize', 10.2);
set(ax1, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.1);

ax2 = nexttile(tl); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
ph1 = unwrap(angle(G1))*180/pi; if ph1(1) > 0, ph1 = ph1 - 360; end
ph2 = unwrap(angle(G2))*180/pi; if ph2(1) > 0, ph2 = ph2 - 360; end
ph3 = unwrap(angle(G3))*180/pi; if ph3(1) > 0, ph3 = ph3 - 360; end
ph4 = unwrap(angle(G4))*180/pi; if ph4(1) > 0, ph4 = ph4 - 360; end
ph5 = unwrap(angle(G5))*180/pi; if ph5(1) > 0, ph5 = ph5 - 360; end
semilogx(ax2, f/1e3, ph1, '-',  'Color', cBlue,   'LineWidth', 2.4);
semilogx(ax2, f(mkIdx)/1e3, ph4(mkIdx), 'o', 'Color', cOrange, 'MarkerFaceColor', 'w', 'MarkerSize', 5.5, 'LineWidth', 1.5);
semilogx(ax2, f/1e3, ph2, '--', 'Color', cRed,    'LineWidth', 2.0);
semilogx(ax2, f/1e3, ph3, '-.', 'Color', cGreen,  'LineWidth', 2.0);
semilogx(ax2, f/1e3, ph5, ':',  'Color', cPurple, 'LineWidth', 2.3);
xline(ax2, 10, ':', 'Color', cGray, 'LineWidth', 1.1);
xlim(ax2, [0.05 50]); ylim(ax2, [-190 10]); yticks(ax2, -180:45:0);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax2, '相位 ∠H(jω) (°) [未含反相]', 'FontName', fn, 'FontSize', 10.2);
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04Rc20AndOpto(outPath, f, resps, stats, p, fn, cBlue, cRed, cGreen, cPurple, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1320 490], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图4  同一只 20 kΩ 的相反效果与光耦极点相位滞后对比', 'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
sel = [1, 2, 3, 5]; cols = {cBlue, cRed, cGreen, cPurple}; lss = {'-', '--', '-.', ':'}; lws = [2.1, 1.9, 2.0, 2.3];
for m = 1:4
    k = sel(m);
    semilogx(ax1, f/1e3, 20*log10(abs(resps{k})), lss{m}, 'Color', cols{m}, 'LineWidth', lws(m), ...
        'DisplayName', sprintf('%s (f_c=%.1f kHz, PM=%.1f°)', stats(k).name, stats(k).fc_kHz, stats(k).PM));
end
yline(ax1, 0, '--', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [0.2 40]); ylim(ax1, [-35 40]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax1, '开环幅值 |T(jω)| (dB)', 'FontName', fn, 'FontSize', 10.2);
title(ax1, 'A. 串 20 kΩ：独立供电救回 PM，输出供电反降 13°', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 8.0);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
fc_g = linspace(0.5, 8.0, 250);
plot(ax2, fc_g, atan(fc_g/3)*180/pi, '-', 'Color', cRed, 'LineWidth', 2.1, 'DisplayName', '光耦极点 f_{p,opto} = 3 kHz');
plot(ax2, fc_g, atan(fc_g/10)*180/pi, '--', 'Color', cOrange, 'LineWidth', 2.0, 'DisplayName', '光耦极点 f_{p,opto} = 10 kHz');
plot(ax2, fc_g, atan(fc_g/15)*180/pi, '-', 'Color', cGreen, 'LineWidth', 2.1, 'DisplayName', '光耦极点 f_{p,opto} = 15 kHz');
plot(ax2, fc_g, atan(fc_g*1e3/p.f_rhpz)*180/pi, ':', 'Color', cGray, 'LineWidth', 2.0, 'DisplayName', sprintf('反激 RHPZ (%.1f kHz)', p.f_rhpz/1e3));
xline(ax2, 4.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax2, 4.15, 53.1, '4 kHz: 53.1°', 'FontName', fn, 'FontSize', 8.0, 'Color', cRed,  'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
text(ax2, 4.15, 8.1,  '4 kHz: 8.1°',  'FontName', fn, 'FontSize', 8.0, 'Color', cGray, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 1.5);
xlim(ax2, [0.5 8.0]); ylim(ax2, [0 75]);
xlabel(ax2, '交越频率 f_c (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax2, '单项相位滞后 (°)', 'FontName', fn, 'FontSize', 10.2);
title(ax2, 'B. 几千赫兹频段：光耦极点比 RHPZ 更吃相位', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 8.1);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFigApp2Nyquist(outPath, f, resps, stats, fn, cBlue, cRed, cGreen, cPurple, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '附图  完整环路开环幅频与 Nyquist 轨迹（原方案 vs 仅改 1 kΩ 上拉）', 'FontName', fn, 'FontSize', 12.6, 'FontWeight', 'bold');

sel = [1, 6, 7, 8]; cols = {cBlue, cPurple, cRed, cGreen}; lss = {'--', '-.', '-', '-'};

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
for m = 1:4
    k = sel(m);
    semilogx(ax1, f/1e3, 20*log10(abs(resps{k})), lss{m}, 'Color', cols{m}, 'LineWidth', 1.9, ...
        'DisplayName', sprintf('%s (f_c=%.1fk, PM=%.1f°)', stats(k).name, stats(k).fc_kHz, stats(k).PM));
end
yline(ax1, 0, '--', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [0.2 50]); ylim(ax1, [-45 40]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 完整环路开环幅频', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 7.8);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on'); axis(ax2, 'equal');
th = linspace(0, 2*pi, 360);
plot(ax2, -1 + (1/1.55)*cos(th), (1/1.55)*sin(th), ':', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', 'M_s = 1.55 目标圆');
m_w = f >= 300 & f <= 60e3;
for m = 1:4
    k = sel(m);
    h = resps{k}(m_w);
    plot(ax2, real(h), imag(h), lss{m}, 'Color', cols{m}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (M_s=%.2f)', stats(k).name, stats(k).Ms));
end
plot(ax2, -1, 0, 'kx', 'MarkerSize', 10, 'LineWidth', 2.2, 'HandleVisibility', 'off');
text(ax2, -1.0, 0.22, '(−1, 0)', 'FontName', fn, 'FontSize', 8.2, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax2, [-1.95 0.35]); ylim(ax2, [-1.55 0.85]);
xlabel(ax2, 'Re[T(jω)]', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax2, 'Im[T(jω)]', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. Nyquist：1 kΩ 最差角点（绿）在圆外，2.2 kΩ 最差角点（红）入圆内', 'FontName', fn, 'FontSize', 9.5, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 1, 'Box', 'off', 'FontSize', 7.8);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
