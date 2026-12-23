function results = verify_pm_vs_ms_stability()
%VERIFY_PM_VS_MS_STABILITY Column 2 Article 02 analytical verification & figures
%   Compares identical fc = 8 kHz & PM = 55 deg Buck systems (A vs B),
%   multi-crossing allmargin trap (C), and two engineering fixes (D1, D2).
%   Exports fig01..fig05 (250 dpi PNG) and saves part02_analytical_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir)
    mkdir(figDir);
end

%% 1. Locked Power-Stage Parameters (Continued from Column 2 Article 01)
p = struct();
p.Vin = 24.0;
p.Vo = 5.0;
p.Io = 3.0;
p.Rload = p.Vo / p.Io;      % 5/3 Ohm (1.6667 Ohm)
p.L = 47e-6;                % 47 uH
p.C = 100e-6;               % 100 uF
p.Resr = 0.005;             % 5 mOhm MLCC
p.fsw = 100e3;              % 100 kHz
p.Tsw = 1 / p.fsw;          % 10 us
p.D = p.Vo / p.Vin;         % 5/24
p.Vm = 1.0;                 % 0..1 V rising sawtooth, average gain 1/Vm = 1
p.fc_target = 8.0e3;
p.pm_target = 55.0;

% 2nd-stage LC post-filter (realistic EMI/ripple post-filter on same Buck)
p.L2 = 2.2e-6;              % 2.2 uH
p.C2 = 47e-6;               % 47 uF
p.R2_B = 0.120;             % 120 mOhm (System B, Fix D1, Fix D2)
p.R2_C = 0.020;             % 20 mOhm  (System C: 3-crossing allmargin trap)
p.f2_post = 1 / (2 * pi * sqrt(p.L2 * p.C2)); % ~15.65 kHz
p.f_split = 2.0e3;          % 2 kHz AC/DC split-sensing crossover (Fix D2)
p.tau_split = 1 / (2 * pi * p.f_split);

%% 2. Continuous Plant Models & Exact State-Space Verification
s = tf('s');
Gvd1 = p.Vin * (1 + s*p.C*p.Resr) / ...
    (p.L*p.C*(1 + p.Resr/p.Rload)*s^2 + (p.L/p.Rload + p.C*p.Resr)*s + 1);
Zol1 = p.L*s*(1 + s*p.C*p.Resr) / ...
    (p.L*p.C*(1 + p.Resr/p.Rload)*s^2 + (p.L/p.Rload + p.C*p.Resr)*s + 1);

[Gvd2_vo1, Gvd2_vo2, Zol2] = buildTwoStageTF(p, p.R2_B, s);
[~, Gvd2c_vo2, ~] = buildTwoStageTF(p, p.R2_C, s);
Gvd2_split = minreal((Gvd2_vo2 + s*p.tau_split*Gvd2_vo1) / (1 + s*p.tau_split));

% Verify 4-state continuous State-Space matches transfer functions (<1e-11)
[A2, B2, C2m, D2m] = buildTwoStageSS(p, p.R2_B);
sys2 = ss(A2, B2, C2m, D2m);
wchk = 2 * pi * logspace(2, 5.2, 220);
err_vo1 = relMaxErr(sys2(2,1) * p.Vin, Gvd2_vo1, wchk);
err_vo2 = relMaxErr(sys2(3,1) * p.Vin, Gvd2_vo2, wchk);
err_zol = relMaxErr(-sys2(3,2), Zol2, wchk);
assert(err_vo1 < 1e-11 && err_vo2 < 1e-11 && err_zol < 1e-11, ...
    '4-state SS mismatch: vo1=%.2e, vo2=%.2e, zol=%.2e', err_vo1, err_vo2, err_zol);
assert(all(D2m(:,1) == 0), 'Plant direct feedthrough from vsw must be zero!');

%% 3. Design Exact Compensators for A, B, C, D1, D2
% System A: Single-stage 5 mOhm Buck, fc = 8.00 kHz, PM = 55.00 deg
fz1_A = 1.50e3; fp_A = 50.0e3;
angG1 = unwrapNegDeg(evalfr(Gvd1, 1j*2*pi*p.fc_target));
needA = -180 + p.pm_target - angG1;
remA = needA - (-90 + atand(p.fc_target/fz1_A) - 2*atand(p.fc_target/fp_A));
fz2_A = p.fc_target / tand(remA);
GcA_u = (1 + s/(2*pi*fz1_A))*(1 + s/(2*pi*fz2_A)) / (s*(1 + s/(2*pi*fp_A))^2);
KA = 1 / abs(evalfr(Gvd1 * GcA_u, 1j*2*pi*p.fc_target));
GcA = KA * GcA_u;

% System B: 2-stage LC Buck (R2=120 mOhm), SAME fc = 8.00 kHz, SAME PM = 55.00 deg
fp_B = 60.0e3;
angG2 = unwrapNegDeg(evalfr(Gvd2_vo2, 1j*2*pi*p.fc_target));
needB = -180 + p.pm_target - angG2;
eachZB = (needB + 90 + 2*atand(p.fc_target/fp_B)) / 2;
fz_B = p.fc_target / tand(eachZB);
GcB_u = (1 + s/(2*pi*fz_B))^2 / (s*(1 + s/(2*pi*fp_B))^2);
KB = 1 / abs(evalfr(Gvd2_vo2 * GcB_u, 1j*2*pi*p.fc_target));
GcB = KB * GcB_u;

% System C: Multi-crossing allmargin trap (R2=20 mOhm, fc_1 = 5.00 kHz)
fz1_C = 1.00e3; fz2_C = 1.60e3; fp_C = 45.0e3;
GcC_u = (1 + s/(2*pi*fz1_C))*(1 + s/(2*pi*fz2_C)) / (s*(1 + s/(2*pi*fp_C))^2);
KC = 1 / abs(evalfr(Gvd2c_vo2 * GcC_u, 1j*2*pi*5.0e3));
GcC = KC * GcC_u;

% Fix D1: Pure compensation backoff on System B hardware (fc = 4.00 kHz, fp = 25 kHz)
fz1_D1 = 1.00e3; fz2_D1 = 1.20e3; fp_D1 = 25.0e3;
GcD1_u = (1 + s/(2*pi*fz1_D1))*(1 + s/(2*pi*fz2_D1)) / (s*(1 + s/(2*pi*fp_D1))^2);
KD1 = 1 / abs(evalfr(Gvd2_vo2 * GcD1_u, 1j*2*pi*4.0e3));
GcD1 = KD1 * GcD1_u;

% Fix D2: Split AC/DC feedback at 2.0 kHz on System B hardware, KEEP fc = 8.00 kHz
fz1_D2 = 1.50e3; fz2_D2 = 2.00e3; fp_D2 = 50.0e3;
GcD2_u = (1 + s/(2*pi*fz1_D2))*(1 + s/(2*pi*fz2_D2)) / (s*(1 + s/(2*pi*fp_D2))^2);
KD2 = 1 / abs(evalfr(Gvd2_split * GcD2_u, 1j*2*pi*p.fc_target));
GcD2 = KD2 * GcD2_u;

%% 4. Loop-Gain Metrics, Sensitivity, Damping Ratio & Step Responses
t_step = linspace(0, 2.0e-3, 8001)';
sysA = analyzeSystem(Gvd1, GcA, Zol1, t_step, 'A: 1-stage (fc=8k, PM=55)');
sysB = analyzeSystem(Gvd2_vo2, GcB, Zol2, t_step, 'B: 2-stage (fc=8k, PM=55)');
sysC = analyzeSystem(Gvd2c_vo2, GcC, [], t_step, 'C: 3-crossing (R2=20 mOhm)');
sysD1 = analyzeSystem(Gvd2_vo2, GcD1, Zol2, t_step, 'D1: Backoff (fc=4k, vo2)');
% Exact closed-loop transfer for D2 (split sensing feeds [vo1; vo2] -> v_fb)
P2_ss = ss(A2, [B2(:,1)*p.Vin, B2(:,2)], C2m(2:3, :), D2m(2:3, :));
Hsplit = [s*p.tau_split/(1+s*p.tau_split), 1/(1+s*p.tau_split)];
CL_D2 = feedback(P2_ss, GcD2 * Hsplit, 1, [1 2], -1);
Lf_D2 = Gvd2_split * GcD2;
Tvo2_D2 = minreal(Gvd2_vo2 * GcD2 * feedback(1, Lf_D2));
sysD2 = analyzeSystemSplit(Gvd2_split, GcD2, CL_D2(2, 2), feedback(Lf_D2, 1), Tvo2_D2, ...
    t_step, 'D2: Split sensing (fc=8k)');

% D2 light-load low-ESR boundary check (Rload = 50 Ohm, R2 = 5 mOhm, fixed GcD2)
p_ll = p; p_ll.Rload = 50.0;
[A2_ll, B2_ll, C2_ll, D2_ll] = buildTwoStageSS(p_ll, 0.005);
P2_ll = ss(A2_ll, [B2_ll(:,1)*p_ll.Vin, B2_ll(:,2)], C2_ll(2:3, :), D2_ll(2:3, :));
CL_D2_ll = feedback(P2_ll, GcD2 * Hsplit, 1, [1 2], -1);
L_D2_ll = minreal(Hsplit * P2_ll(:,1) * GcD2);
am_ll = allmargin(L_D2_ll);
[~, z_ll] = damp(CL_D2_ll);
[Ms_ll, wMs_ll] = getPeakGain(feedback(1, L_D2_ll), 1e-6);
[Zo_ll, wZo_ll] = getPeakGain(CL_D2_ll(2, 2), 1e-6);
d2_ll = struct('Rload', 50.0, 'R2_mOhm', 5.0, 'Ms', Ms_ll, 'fMs', wMs_ll/(2*pi), ...
    'zmin', min(z_ll), 'Zout_peak', Zo_ll, 'fZout', wZo_ll/(2*pi), ...
    'numCrossings', numel(am_ll.PMFrequency), 'crossFreqs', am_ll.PMFrequency/(2*pi), ...
    'stable', all(real(pole(CL_D2_ll)) < 0));

% Strict assertions on headline metrics
assert(abs(sysA.fc - 8000) < 5 && abs(sysA.PM - 55.0) < 0.05, 'System A target mismatch!');
assert(abs(sysB.fc - 8000) < 5 && abs(sysB.PM - 55.0) < 0.05, 'System B target mismatch!');
assert(sysA.stable && sysB.stable && sysC.stable && sysD1.stable && sysD2.stable, ...
    'All 5 systems A, B, C, D1, D2 must be closed-loop stable!');
assert(sysA.Ms < 1.35 && sysB.Ms > 3.5, 'Expected huge Ms contrast between A and B!');
assert(sysC.numCrossings == 3 && sysC.Ms > 15, 'Expected 3 crossings & Ms>15 for System C!');
assert(sysD1.Ms < 1.50 && sysD2.Ms < 1.40, 'Expected D1 & D2 to suppress Ms below 1.5!');

%% 5. Fixed-Compensator R2 Sensitivity Sweeps (Fixed B vs Fixed C, 10..150 mOhm)
prevWarn = warning('off', 'Control:analysis:MarginUnstable');
cleanupWarn = onCleanup(@() warning(prevWarn));
r2_vec = linspace(0.010, 0.150, 281);
maxRe_C = zeros(size(r2_vec));
Ms_C = nan(size(r2_vec));
nCross_C = zeros(size(r2_vec));
maxRe_B = zeros(size(r2_vec));
Ms_B = nan(size(r2_vec));
for k = 1:numel(r2_vec)
    [~, G_k, ~] = buildTwoStageTF(p, r2_vec(k), s);
    L_k = G_k * GcC;
    p_k = pole(feedback(L_k, 1));
    maxRe_C(k) = max(real(p_k));
    am_k = allmargin(L_k);
    nCross_C(k) = numel(am_k.PMFrequency);
    if maxRe_C(k) < 0
        Ms_C(k) = getPeakGain(feedback(1, L_k), 1e-6);
    end
    LB_k = G_k * GcB;
    maxRe_B(k) = max(real(pole(feedback(LB_k, 1))));
    if maxRe_B(k) < 0
        Ms_B(k) = getPeakGain(feedback(1, LB_k), 1e-6);
    end
end
r2_crit_mOhm = fzero(@(r) maxRealEig(p, GcC, r), [0.016 0.017]) * 1e3;
r2_crit_B_mOhm = fzero(@(r) maxRealEig(p, GcB, r), [0.020 0.120]) * 1e3;
maxRe_B_20 = maxRealEig(p, GcB, 0.020);
maxRe_C_20 = maxRealEig(p, GcC, 0.020);
L_C = Gvd2c_vo2 * GcC;

%% 6. Save MAT & Print Summary
comp = struct('fz1_A', fz1_A, 'fz2_A', fz2_A, 'fp_A', fp_A, 'KA', KA, ...
    'fz_B', fz_B, 'fp_B', fp_B, 'KB', KB, ...
    'fz1_C', fz1_C, 'fz2_C', fz2_C, 'fp_C', fp_C, 'KC', KC, ...
    'fz1_D1', fz1_D1, 'fz2_D1', fz2_D1, 'fp_D1', fp_D1, 'KD1', KD1, ...
    'fz1_D2', fz1_D2, 'fz2_D2', fz2_D2, 'fp_D2', fp_D2, 'KD2', KD2);
sweepC = struct('r2_vec', r2_vec, 'maxRe_C', maxRe_C, 'Ms_C', Ms_C, ...
    'nCross_C', nCross_C, 'r2_crit_mOhm', r2_crit_mOhm, ...
    'maxRe_B', maxRe_B, 'Ms_B', Ms_B, 'r2_crit_B_mOhm', r2_crit_B_mOhm, ...
    'maxRe_B_20', maxRe_B_20, 'maxRe_C_20', maxRe_C_20);
results = struct('p', p, 'comp', comp, 'sysA', sysA, 'sysB', sysB, ...
    'sysC', sysC, 'sysD1', sysD1, 'sysD2', sysD2, 'd2_ll', d2_ll, 'sweepC', sweepC, ...
    'ss_err', struct('vo1', err_vo1, 'vo2', err_vo2, 'zol', err_zol));

save(fullfile(root, 'part02_analytical_data.mat'), 'results', 'L_C', ...
    'GcA', 'GcB', 'GcC', 'GcD1', 'GcD2', 'Gvd1', 'Gvd2_vo1', 'Gvd2_vo2', 'Gvd2c_vo2', 'Gvd2_split');

fprintf('=== Column 2 Article 02 V2 Analytical Summary ===\n');
fprintf('4-state SS check: vo1=%.2e, vo2=%.2e, zol=%.2e (D(:,1)=0)\n', err_vo1, err_vo2, err_zol);
printSys(sysA);
printSys(sysB);
printSys(sysC);
printSys(sysD1);
printSys(sysD2);
fprintf('Zout peaks: A=%.3f Ohm | B=%.3f Ohm (@%.2fk) | D1=%.3f Ohm | D2=%.3f Ohm (@%.2fk)\n', ...
    sysA.Zout_peak, sysB.Zout_peak, sysB.fZout/1e3, sysD1.Zout_peak, sysD2.Zout_peak, sysD2.fZout/1e3);
fprintf('D2 dual ref: fb=%.3f (%.2f%% ov) | vo2=%.3f (%.2f%% ov)\n', ...
    sysD2.Mt, sysD2.ref_ov_fb_pct, sysD2.peak_vo2_ref, sysD2.ref_ov_vo2_pct);
fprintf('D2 light-load low-ESR (50 Ohm, 5 mOhm): stab=%d, Ms=%.2f, zmin=%.3f, Zout=%.3f Ohm, nCross=%d\n', ...
    d2_ll.stable, d2_ll.Ms, d2_ll.zmin, d2_ll.Zout_peak, d2_ll.numCrossings);
fprintf('System C crossings (kHz): %s | PMs (deg): %s | GMs (dB): %s\n', ...
    mat2str(round(sysC.crossFreqs/1e3, 2)), mat2str(round(sysC.crossPMs, 2)), ...
    mat2str(round(sysC.allGM_dB, 2)));
fprintf('Fixed-B ESR boundary: %.2f mOhm (20 mOhm maxRe=%+.0f /s)\n', r2_crit_B_mOhm, maxRe_B_20);
fprintf('Fixed-C ESR boundary: %.2f mOhm (20 mOhm maxRe=%+.0f /s)\n', r2_crit_mOhm, maxRe_C_20);
fprintf('All analytical assertions PASSED.\n');

%% 7. Export Figures 1..5 (250 dpi PNG)
fontName = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 63 160] / 255;
cGray   = [95 107 122] / 255;
cLight  = [236 240 245] / 255;
cBorder = [180 190 202] / 255;

LA = Gvd1 * GcA;
LB = Gvd2_vo2 * GcB;
LC = Gvd2c_vo2 * GcC;

drawFig01Arch(fullfile(figDir, 'fig01_two_stage_buck_and_split_sensing.png'), p, fontName, cBlue, cRed, cGreen, cOrange, cGray, cLight);
drawFig02Bode(fullfile(figDir, 'fig02_same_pm_bode_comparison.png'), LA, LB, sysA, sysB, fontName, cBlue, cRed, cGray, cBorder);
drawFig03Nyquist(fullfile(figDir, 'fig03_nyquist_and_ms_circle.png'), LA, LB, sysA, sysB, fontName, cBlue, cRed, cGray, cBorder);
drawFig04SensPoles(fullfile(figDir, 'fig04_sensitivity_and_closed_loop_poles.png'), LA, LB, sysA, sysB, fontName, cBlue, cRed, cGray, cBorder);
drawFig05MultiCross(fullfile(figDir, 'fig05_multi_crossing_allmargin_trap.png'), LC, sysC, sweepC, fontName, cPurple, cRed, cOrange, cGray, cBorder);

fprintf('Saved figures fig01..fig05 to %s\n', figDir);
end

%% ===== Helper Functions =====
function [Gvd_vo1, Gvd_vo2, Zol2] = buildTwoStageTF(p, R2, s)
Z2 = 1 / (1/p.Rload + s*p.C2/(1 + s*p.C2*R2));
Z_mid = s*p.L2 + Z2;
Z_tot = 1 / (1/Z_mid + s*p.C/(1 + s*p.C*p.Resr));
Gvd_vo1 = minreal(p.Vin * Z_tot / (s*p.L + Z_tot));
Gvd_vo2 = minreal(Gvd_vo1 * (Z2 / Z_mid));
Z_back1 = 1 / (1/(s*p.L) + s*p.C/(1 + s*p.C*p.Resr));
Zol2 = minreal(1 / (1/p.Rload + s*p.C2/(1 + s*p.C2*R2) + 1/(s*p.L2 + Z_back1)));
end

function x = maxRealEig(p, Gc, R2)
[A, B, C, ~] = buildTwoStageSS(p, R2);
h = ss(minreal(Gc));
x = max(real(eig([A, p.Vin*B(:,1)*h.C; -h.B*C(3,:), h.A])));
end

function [A2, B2, C2m, D2m] = buildTwoStageSS(p, R2)
a2 = p.Rload / (p.Rload + R2);
A2 = [ -p.Resr/p.L,  -1/p.L,   p.Resr/p.L,                0;
        1/p.C,        0,      -1/p.C,                     0;
        p.Resr/p.L2,  1/p.L2, -(p.Resr + a2*R2)/p.L2,    -a2/p.L2;
        0,            0,       a2/p.C2,                  -a2/(p.Rload*p.C2) ];
B2 = [ 1/p.L, 0;
       0,     0;
       0,     a2*R2/p.L2;
       0,    -a2/p.C2 ];
C2m = [ 1,      0,  0,      0;
        p.Resr, 1, -p.Resr, 0;
        0,      0,  a2*R2,  a2 ];
D2m = [ 0, 0;
        0, 0;
        0, -a2*R2 ];
end

function e = relMaxErr(G1, G2, w)
h1 = squeeze(freqresp(G1, w));
h2 = squeeze(freqresp(G2, w));
e = max(abs(h1 - h2) ./ abs(h2));
end

function ph = unwrapNegDeg(z)
ph = rad2deg(angle(z));
if ph > 0
    ph = ph - 360;
end
if ph > -100
    ph = ph - 360;
end
end

function out = analyzeSystem(Gvd, Gc, Zol, t, label)
Lol = Gvd * Gc;
[gm, pm, wcg, wcp] = margin(Lol);
am = allmargin(Lol);
T = feedback(Lol, 1);
S = feedback(1, Lol);
p_cl = pole(T);
[wn, zeta] = damp(T);
[zmin, iz] = min(zeta);
stable = all(real(p_cl) < 0);
if stable
    [Ms, wMs] = getPeakGain(S, 1e-6);
    [Mt, wMt] = getPeakGain(T, 1e-6);
    fMs = wMs / (2*pi); fMt = wMt / (2*pi);
else
    Ms = NaN; Mt = NaN; fMs = NaN; fMt = NaN;
end
yref = step(T, t);
ref_ov_pct = (max(yref) - 1) * 100;
if ~isempty(Zol) && stable
    Zcl = minreal(Zol / (1 + Lol));
    [Zout_peak, wZo] = getPeakGain(Zcl, 1e-6);
    fZout = wZo / (2*pi);
    dv = -step(Zcl, t);
    drop_mV = -min(dv) * 1e3;
    over_mV = max(dv) * 1e3;
    idxS = find(abs(dv) > 0.010, 1, 'last');
    if isempty(idxS), settle10_ms = 0; elseif idxS >= numel(t), settle10_ms = NaN; else, settle10_ms = t(idxS + 1) * 1e3; end
else
    dv = []; drop_mV = NaN; over_mV = NaN; settle10_ms = NaN; Zout_peak = NaN; fZout = NaN;
end
out = struct('label', label, 'fc', wcp/(2*pi), 'fg', wcg/(2*pi), ...
    'PM', pm, 'GM_dB', 20*log10(gm), 'Ms', Ms, 'Ms_dB', 20*log10(Ms), 'fMs', fMs, ...
    'dmin', 1/Ms, 'Mt', Mt, 'fMt', fMt, 'Zout_peak', Zout_peak, 'fZout', fZout, ...
    'poles', p_cl, 'zmin', zmin, 'fz_min', wn(iz)/(2*pi), ...
    'stable', stable, 'numCrossings', numel(am.PMFrequency), ...
    'crossFreqs', am.PMFrequency/(2*pi), 'crossPMs', am.PhaseMargin, ...
    'allGM_dB', 20*log10(am.GainMargin), ...
    't', t, 'dv', dv, 'yref', yref, 'drop_mV', drop_mV, ...
    'over_mV', over_mV, 'settle10_ms', settle10_ms, 'ref_ov_pct', ref_ov_pct);
end

function out = analyzeSystemSplit(Gvd_eq, Gc, CL_dist, T_fb, T_vo2, t, label)
Lol = Gvd_eq * Gc;
[gm, pm, wcg, wcp] = margin(Lol);
am = allmargin(Lol);
S = feedback(1, Lol);
p_cl = pole(CL_dist);
[wn, zeta] = damp(CL_dist);
[zmin, iz] = min(zeta);
[Ms, wMs] = getPeakGain(S, 1e-6);
[Mt_fb, wMt] = getPeakGain(T_fb, 1e-6);
[peak_vo2_ref, wVo2] = getPeakGain(T_vo2, 1e-6);
[Zout_peak, wZo] = getPeakGain(CL_dist, 1e-6);
dv = step(CL_dist, t);
yref_fb = step(T_fb, t);
yref_vo2 = step(T_vo2, t);
idxS = find(abs(dv) > 0.010, 1, 'last');
if isempty(idxS), s10 = 0; elseif idxS >= numel(t), s10 = NaN; else, s10 = t(idxS + 1) * 1e3; end
out = struct('label', label, 'fc', wcp/(2*pi), 'fg', wcg/(2*pi), ...
    'PM', pm, 'GM_dB', 20*log10(gm), 'Ms', Ms, 'Ms_dB', 20*log10(Ms), 'fMs', wMs/(2*pi), ...
    'dmin', 1/Ms, 'Mt', Mt_fb, 'fMt', wMt/(2*pi), ...
    'peak_vo2_ref', peak_vo2_ref, 'fVo2_ref', wVo2/(2*pi), ...
    'Zout_peak', Zout_peak, 'fZout', wZo/(2*pi), ...
    'poles', p_cl, 'zmin', zmin, 'fz_min', wn(iz)/(2*pi), ...
    'stable', all(real(p_cl) < 0), 'numCrossings', numel(am.PMFrequency), ...
    'crossFreqs', am.PMFrequency/(2*pi), 'crossPMs', am.PhaseMargin, ...
    'allGM_dB', 20*log10(am.GainMargin), ...
    't', t, 'dv', dv, 'yref', yref_fb, 'yref_vo2', yref_vo2, ...
    'drop_mV', -min(dv)*1e3, 'over_mV', max(dv)*1e3, 'settle10_ms', s10, ...
    'ref_ov_pct', (max(yref_fb)-1)*100, 'ref_ov_fb_pct', (max(yref_fb)-1)*100, ...
    'ref_ov_vo2_pct', (max(yref_vo2)-1)*100);
end

function printSys(s)
fprintf('%-28s | fc=%5.2fk PM=%5.2f GM=%5.2fdB Ms=%5.2f (dmin=%.3f) Mt=%4.2f | zmin=%.3f (@%4.1fk) | nC=%d | drop=%5.1fmV over=%4.1fmV refOv=%4.1f%%\n', ...
    s.label, s.fc/1e3, s.PM, s.GM_dB, s.Ms, s.dmin, s.Mt, s.zmin, s.fz_min/1e3, ...
    s.numCrossings, s.drop_mV, s.over_mV, s.ref_ov_pct);
end

function drawFig01Arch(outPath, p, fontName, cBlue, cRed, cGreen, cOrange, cGray, cLight)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1400 660]);
ax = axes(fig, 'Position', [0.02 0.04 0.96 0.88]);
axis(ax, [0 100 0 50]); axis(ax, 'off'); hold(ax, 'on');

title(ax, '图1  同样 8 kHz 交越与 55° 相位裕度：二级 LC 后级滤波及分频采样结构', ...
    'FontName', fontName, 'FontSize', 16, 'FontWeight', 'bold', 'Color', [20 28 38]/255);

% Top: System A (1-stage Buck)
boxRect(ax, [3 28.5 94 18.5], [244 248 253]/255, cBlue, 1.4);
text(ax, 5, 44.6, 'A. 基准系统 A：单级 5 mΩ 陶瓷电容 Buck  (fc = 8.00 kHz, PM = 55.0°, GM = 25.0 dB, Ms = 1.28)', ...
    'FontName', fontName, 'FontSize', 11.2, 'FontWeight', 'bold', 'Color', cBlue);
boxRect(ax, [6 35 12 7], cLight, cBlue, 1.5);
text(ax, 12, 38.5, '24 V 同步半桥', 'FontName', fontName, 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
boxRect(ax, [24 35 11 7], cLight, cBlue, 1.5);
text(ax, 29.5, 38.5, 'L1 = 47 μH', 'FontName', fontName, 'FontSize', 9.5, 'HorizontalAlignment', 'center');
plot(ax, [18 24], [38.5 38.5], '-', 'Color', cBlue, 'LineWidth', 1.6);
plot(ax, [35 58], [38.5 38.5], '-', 'Color', cBlue, 'LineWidth', 1.6);
drawShuntRC(ax, 46, 38.5, cBlue, fontName, 'C1=100 μF', '5 mΩ');
boxRect(ax, [58 35 14 7], cLight, cBlue, 1.5);
text(ax, 65, 38.5, 'Rload=1.67 Ω', 'FontName', fontName, 'FontSize', 9.3, 'HorizontalAlignment', 'center');
text(ax, 54, 40.3, 'Vo', 'FontName', fontName, 'FontSize', 9.3, 'FontWeight', 'bold', 'Color', cBlue);
plot(ax, [54 54 30 30], [38.5 31.2 31.2 31.2], '-', 'Color', cGray, 'LineWidth', 1.3);
boxRect(ax, [76 31.0 18 10.5], [255 255 255]/255, cBlue, 1.3);
text(ax, 85, 38.2, '采样点唯一', 'FontName', fontName, 'FontSize', 9.5, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', cBlue);
text(ax, 85, 34.4, 'Type III: fz=[1.50, 2.17] kHz', 'FontName', fontName, 'FontSize', 8.5, 'HorizontalAlignment', 'center', 'Color', cGray);
text(ax, 30, 32.8, '直接反馈 Vo → Type III → PWM', 'FontName', fontName, 'FontSize', 8.6, 'Color', cGray);

% Bottom: System B (2-stage LC post-filter) + Fix D2 split sensing
boxRect(ax, [3 3.2 94 22.8], [255 247 245]/255, cRed, 1.4);
text(ax, 5, 23.6, 'B. 系统 B：加二级 LC 后级滤波（独立 f2 ≈ 15.65 kHz），同为 fc = 8.00 kHz、PM = 55.0°，但 GM = 2.81 dB、Ms = 3.79', ...
    'FontName', fontName, 'FontSize', 10.7, 'FontWeight', 'bold', 'Color', cRed);
boxRect(ax, [5.5 13.8 11.0 6.6], cLight, cBlue, 1.4);
text(ax, 11.0, 17.1, '24 V 半桥', 'FontName', fontName, 'FontSize', 9.2, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
boxRect(ax, [20.0 13.8 10.0 6.6], cLight, cBlue, 1.4);
text(ax, 25.0, 17.1, 'L1=47 μH', 'FontName', fontName, 'FontSize', 9.0, 'HorizontalAlignment', 'center');
plot(ax, [16.5 20.0], [17.1 17.1], '-', 'Color', cBlue, 'LineWidth', 1.6);
plot(ax, [30.0 46.5], [17.1 17.1], '-', 'Color', cBlue, 'LineWidth', 1.6);
drawShuntRC(ax, 33.2, 17.1, cBlue, fontName, 'C1=100 μF', 'ESR1=5 mΩ');
text(ax, 44.3, 19.0, 'Vo1', 'FontName', fontName, 'FontSize', 9.1, 'FontWeight', 'bold', 'Color', cGreen, 'HorizontalAlignment', 'center');

% Stage-2 post-filter highlighted
boxRect(ax, [46.5 13.8 10.2 6.6], [255 238 232]/255, cOrange, 1.8);
text(ax, 51.6, 17.1, 'L2=2.2 μH', 'FontName', fontName, 'FontSize', 9.0, 'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'Color', cOrange);
plot(ax, [56.7 72.5], [17.1 17.1], '-', 'Color', cRed, 'LineWidth', 1.6);
drawShuntRC(ax, 60.0, 17.1, cRed, fontName, 'C2=47 μF', sprintf('R2=%.0f mΩ (C2 ESR)', p.R2_B*1e3));
text(ax, 70.7, 19.0, 'Vo2', 'FontName', fontName, 'FontSize', 9.1, 'FontWeight', 'bold', 'Color', cRed, 'HorizontalAlignment', 'center');
boxRect(ax, [72.5 13.8 10.8 6.6], cLight, cBlue, 1.4);
text(ax, 77.9, 17.1, '负载+1A阶跃', 'FontName', fontName, 'FontSize', 8.6, 'HorizontalAlignment', 'center');

% System B direct Vo2 sensing line (red) — drop cleanly right of C2/R2 label
plot(ax, [70.7 70.7 11.0], [17.1 5.6 5.6], '-', 'Color', cRed, 'LineWidth', 1.5);
plot(ax, 70.7, 17.1, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 4.5);
text(ax, 38, 6.7, '系统 B / 方案 D1：直接采后级 Vo2（跨过 L2-C2 相位陡降区）', 'FontName', fontName, 'FontSize', 8.3, 'Color', cRed, 'HorizontalAlignment', 'center');

% Fix D2 split AC/DC sensing: BOTH Vo1 (green dashed) and Vo2 (red dotted) enter D2 mixer box!
plot(ax, [44.3 44.3 85.2], [17.1 9.8 9.8], '--', 'Color', cGreen, 'LineWidth', 1.5);
plot(ax, 44.3, 17.1, 'o', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 4.5);
plot(ax, [70.7 85.2], [7.8 7.8], ':', 'Color', cRed, 'LineWidth', 1.6);
plot(ax, 70.7, 7.8, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 3.8);
boxRect(ax, [85.2 5.4 10.4 14.2], [234 246 239]/255, cGreen, 1.5);
text(ax, 90.4, 16.5, '方案 D2', 'FontName', fontName, 'FontSize', 9.4, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', cGreen);
text(ax, 90.4, 13.0, '分频混合器', 'FontName', fontName, 'FontSize', 8.6, 'HorizontalAlignment', 'center', 'Color', cGreen);
text(ax, 90.4, 9.8, 'AC ← Vo1', 'FontName', fontName, 'FontSize', 8.0, 'HorizontalAlignment', 'center', 'Color', cGreen, 'FontWeight', 'bold');
text(ax, 90.4, 7.4, 'DC ← Vo2', 'FontName', fontName, 'FontSize', 8.0, 'HorizontalAlignment', 'center', 'Color', cRed, 'FontWeight', 'bold');
text(ax, 54.0, 10.9, 'D2 高频支路 (f_{split} = 2 kHz)', 'FontName', fontName, 'FontSize', 8.0, 'Color', cGreen, 'BackgroundColor', [255 247 245]/255);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawShuntRC(ax, x, yTop, col, fontName, cLbl, rLbl)
plot(ax, x, yTop, 'o', 'Color', col, 'MarkerFaceColor', col, 'MarkerSize', 4.5);
plot(ax, [x x], [yTop yTop-1.6], '-', 'Color', col, 'LineWidth', 1.5);
plot(ax, [x-1.4 x+1.4], [yTop-1.6 yTop-1.6], '-', 'Color', col, 'LineWidth', 1.9);
plot(ax, [x-1.4 x+1.4], [yTop-2.3 yTop-2.3], '-', 'Color', col, 'LineWidth', 1.9);
plot(ax, [x x], [yTop-2.3 yTop-3.1], '-', 'Color', col, 'LineWidth', 1.5);
rectangle(ax, 'Position', [x-0.8 yTop-5.0 1.6 1.9], 'FaceColor', 'w', 'EdgeColor', col, 'LineWidth', 1.4);
plot(ax, [x x], [yTop-5.0 yTop-5.9], '-', 'Color', col, 'LineWidth', 1.5);
plot(ax, [x-1.2 x+1.2], [yTop-5.9 yTop-5.9], '-', 'Color', col, 'LineWidth', 1.6);
text(ax, x+2.0, yTop-2.0, cLbl, 'FontName', fontName, 'FontSize', 7.8, 'Color', [40 48 58]/255);
text(ax, x+2.0, yTop-4.3, rLbl, 'FontName', fontName, 'FontSize', 7.8, 'FontWeight', 'bold', 'Color', col);
end

function boxRect(ax, pos, fc, ec, lw)
rectangle(ax, 'Position', pos, 'Curvature', 0.08, 'FaceColor', fc, 'EdgeColor', ec, 'LineWidth', lw);
end

function drawFig02Bode(outPath, LA, LB, sA, sB, fontName, cBlue, cRed, cGray, cBorder)
f = logspace(2, 5.2, 1200); w = 2*pi*f;
hA = squeeze(freqresp(LA, w)); hB = squeeze(freqresp(LB, w));
phA = unwrap(angle(hA))*180/pi; phB = unwrap(angle(hB))*180/pi;
if phA(1) > 0, phA = phA - 360; end
if phB(1) > 0, phB = phB - 360; end

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1280 780]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图2  相同交越频率 (8 kHz)、相同相位裕度 (55°) 的两套系统开环 Bode 图', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, 20*log10(abs(hA)), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 A: fc=%.2f kHz, PM=%.1f°, GM=%.1f dB, Ms=%.2f', sA.fc/1e3, sA.PM, sA.GM_dB, sA.Ms));
hold(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(hB)), '--', 'Color', cRed, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 B: fc=%.2f kHz, PM=%.1f°, GM=%.2f dB, Ms=%.2f', sB.fc/1e3, sB.PM, sB.GM_dB, sB.Ms));
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xline(ax1, 8.0, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
plot(ax1, sB.fg/1e3, -sB.GM_dB, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax1, 18.0, 12.0, sprintf('系统 B 在 %.1f kHz 处\nGM 仅剩 %.2f dB', sB.fg/1e3, sB.GM_dB), ...
    'FontName', fontName, 'FontSize', 9.5, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fontName, 'FontSize', 12);
ylim(ax1, [-65 60]); xlim(ax1, [0.1 150]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'northeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10);

ax2 = nexttile(tl);
semilogx(ax2, f/1e3, phA, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '系统 A 相位（8 kHz 后缓慢下降）');
hold(ax2, 'on');
semilogx(ax2, f/1e3, phB, '--', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '系统 B 相位（8 kHz 后在 L2-C2 处陡降）');
yline(ax2, -180, '--', 'Color', [80 80 80]/255, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax2, 8.0, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xline(ax2, 50.0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
plot(ax2, 8.0, -125, 'o', 'Color', [40 40 40]/255, 'MarkerFaceColor', [40 40 40]/255, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax2, 9.4, -46, sprintf('交越点几乎重合:\nfc = 8.00 kHz, PM = 55.0°'), ...
    'FontName', fontName, 'FontSize', 9.3, 'Color', [35 45 55]/255, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
text(ax2, 53, -38, sprintf('>50 kHz (f_{sw}/2)\n平均模型外推'), ...
    'FontName', fontName, 'FontSize', 8.2, 'Color', cGray, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);
xlabel(ax2, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '开环相位 ∠T (deg)', 'FontName', fontName, 'FontSize', 12);
ylim(ax2, [-340 0]); xlim(ax2, [0.1 150]); yticks(ax2, -315:45:0);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax2, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03Nyquist(outPath, LA, LB, sA, sB, fontName, cBlue, cRed, cGray, cBorder)
w = 2*pi*logspace(2.5, 5.2, 3000);
hA = squeeze(freqresp(LA, w));
hB = squeeze(freqresp(LB, w));
[~, iA] = min(abs(1 + hA));
[~, iB] = min(abs(1 + hB));

th = linspace(0, 2*pi, 400);
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1280 650]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图3  Nyquist 曲线与灵敏度圆：为什么 (-1, 0) 的最近距离比 PM 更管用', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

ax1 = nexttile(tl);
plot(ax1, cos(th), sin(th), ':', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', '单位圆 |T| = 1');
hold(ax1, 'on');
plot(ax1, -1 + 0.625*cos(th), 0.625*sin(th), '--', 'Color', [215 110 20]/255, 'LineWidth', 1.3, 'DisplayName', '目标圆 Ms = 1.6 (r = 0.625)');
plot(ax1, real(hA), imag(hA), '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', sprintf('系统 A (d_{min}=%.3f, Ms=%.2f)', sA.dmin, sA.Ms));
plot(ax1, real(hB), imag(hB), '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', sprintf('系统 B (d_{min}=%.3f, Ms=%.2f)', sB.dmin, sB.Ms));
plot(ax1, -1, 0, 'kx', 'MarkerSize', 11, 'LineWidth', 2.4, 'HandleVisibility', 'off');
plot(ax1, real(hB(iB)), imag(hB(iB)), 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7, 'HandleVisibility', 'off');
plot(ax1, [-1, real(hB(iB))], [0, imag(hB(iB))], '-', 'Color', cRed, 'LineWidth', 1.4, 'HandleVisibility', 'off');
xlabel(ax1, '实部 Re{T(jω)}', 'FontName', fontName, 'FontSize', 12);
ylabel(ax1, '虚部 Im{T(jω)}', 'FontName', fontName, 'FontSize', 12);
title(ax1, 'A. 正频率轨迹局部（ω > 0）', 'FontName', fontName, 'FontSize', 12, 'FontWeight', 'bold');
axis(ax1, 'equal'); xlim(ax1, [-1.9 1.6]); ylim(ax1, [-2.2 1.2]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 10.5);
legend(ax1, 'Location', 'southoutside', 'NumColumns', 2, 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.0);

ax2 = nexttile(tl);
plot(ax2, cos(th), sin(th), ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
hold(ax2, 'on');
plot(ax2, -1 + 0.625*cos(th), 0.625*sin(th), '--', 'Color', [215 110 20]/255, 'LineWidth', 1.3, 'HandleVisibility', 'off');
plot(ax2, real(hA), imag(hA), '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '系统 A 轨迹');
plot(ax2, real(hB), imag(hB), '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '系统 B 轨迹（擦着 -1 点绕过）');
plot(ax2, -1, 0, 'kx', 'MarkerSize', 12, 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot(ax2, [-1, real(hA(iA))], [0, imag(hA(iA))], '-', 'Color', cBlue, 'LineWidth', 1.4, 'HandleVisibility', 'off');
plot(ax2, [-1, real(hB(iB))], [0, imag(hB(iB))], '-', 'Color', cRed, 'LineWidth', 1.6, 'HandleVisibility', 'off');
text(ax2, -0.96, 0.31, sprintf('系统 B 最小距离\nd_{min} = %.3f\nMs = 1/d_{min} = %.2f', sB.dmin, sB.Ms), ...
    'FontName', fontName, 'FontSize', 9.0, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
text(ax2, -0.45, -0.96, sprintf('系统 A\nd_{min} = %.3f\nMs = %.2f', sA.dmin, sA.Ms), ...
    'FontName', fontName, 'FontSize', 9.2, 'Color', cBlue, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
xlabel(ax2, '实部 Re{T(jω)}', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '虚部 Im{T(jω)}', 'FontName', fontName, 'FontSize', 12);
title(ax2, 'B. (-1, 0) 临界点局部放大', 'FontName', fontName, 'FontSize', 12, 'FontWeight', 'bold');
axis(ax2, 'equal'); xlim(ax2, [-1.45 -0.05]); ylim(ax2, [-1.25 0.55]);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 10.5);
legend(ax2, 'Location', 'southoutside', 'NumColumns', 2, 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04SensPoles(outPath, LA, LB, sA, sB, fontName, cBlue, cRed, cGray, cBorder)
f = logspace(2.5, 5.0, 1200); w = 2*pi*f;
SA = 20*log10(abs(squeeze(freqresp(feedback(1, LA), w))));
SB = 20*log10(abs(squeeze(freqresp(feedback(1, LB), w))));

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1340 560]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图4  灵敏度峰值 |S(jω)| 与闭环主导极点阻尼比对比', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, SA, '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 A: Ms = %.2f (%.2f dB)', sA.Ms, sA.Ms_dB));
hold(ax1, 'on');
semilogx(ax1, f/1e3, SB, '-', 'Color', cRed, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('系统 B: Ms = %.2f (%.2f dB)', sB.Ms, sB.Ms_dB));
yline(ax1, 20*log10(1.6), '--', 'Color', [215 110 20]/255, 'LineWidth', 1.2, 'DisplayName', '常用参考线 Ms = 1.6 (4.1 dB)');
yline(ax1, 20*log10(2.0), ':', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', '警戒线 Ms = 2.0 (6.0 dB)');
xlabel(ax1, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax1, '灵敏度幅值 |S| (dB)', 'FontName', fontName, 'FontSize', 12);
title(ax1, 'A. 灵敏度函数 S(s) = 1 / (1 + T(s))', 'FontName', fontName, 'FontSize', 12, 'FontWeight', 'bold');
xlim(ax1, [0.3 100]); ylim(ax1, [-35 16]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 10.5, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'southeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.3);

ax2 = nexttile(tl);
pA = sA.poles / (2*pi*1e3); pB = sB.poles / (2*pi*1e3);
xline(ax2, 0, '-', 'Color', [60 60 60]/255, 'LineWidth', 1.3, 'HandleVisibility', 'off'); hold(ax2, 'on');
yline(ax2, 0, ':', 'Color', [150 150 150]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(ax2, real(pA), imag(pA), 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 8.5, ...
    'DisplayName', sprintf('系统 A (最小阻尼 ζ = %.3f)', sA.zmin));
plot(ax2, real(pB), imag(pB), 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 8.5, ...
    'DisplayName', sprintf('系统 B (最小阻尼 ζ = %.3f @ %.1f kHz)', sB.zmin, sB.fz_min/1e3));
text(ax2, -11.5, 19.5, sprintf('系统 B 的欠阻尼极点\n几乎贴住虚轴 → 17.5 kHz 振铃'), ...
    'FontName', fontName, 'FontSize', 9.2, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
xlabel(ax2, '实部 Re(p) / 2π (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '虚部 Im(p) / 2π (kHz)', 'FontName', fontName, 'FontSize', 12);
title(ax2, 'B. 局部闭环极点与低阻尼复极点（快极点略去）', 'FontName', fontName, 'FontSize', 11.6, 'FontWeight', 'bold');
xlim(ax2, [-14 1.5]); ylim(ax2, [-24 24]);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 10.5);
legend(ax2, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.3);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05MultiCross(outPath, LC, sC, sw, fontName, cPurple, cRed, cOrange, cGray, cBorder)
f = logspace(2.2, 4.9, 1400); w = 2*pi*f;
hC = squeeze(freqresp(LC, w));

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1340 580]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图5  多交越点陷阱（系统 C, R2 = 20 mΩ）：3 个 0 dB 交越点与 allmargin 风险', ...
    'FontName', fontName, 'FontSize', 15.5, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, 20*log10(abs(hC)), '-', 'Color', cPurple, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('开环 |T(jω)|  (Ms = %.2f, 勉强稳定)', sC.Ms));
hold(ax1, 'on');
yline(ax1, 0, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
plot(ax1, sC.crossFreqs/1e3, zeros(size(sC.crossFreqs)), 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7.5, ...
    'DisplayName', '3 个 0 dB 交越点 (5.00 / 17.92 / 19.20 kHz)');
text(ax1, 3.0, 12.5, sprintf('交越 1 (下穿): 5.00 kHz\nPM = +%.1f°', sC.crossPMs(1)), ...
    'FontName', fontName, 'FontSize', 8.6, 'Color', cPurple, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);
text(ax1, 8.8, 13.5, sprintf('二级 LC 谐振峰\n交越 2 (上穿): %.2f kHz, PM = %.1f°\n交越 3 (下穿): %.2f kHz, PM = %.1f°', ...
    sC.crossFreqs(2)/1e3, sC.crossPMs(2), sC.crossFreqs(3)/1e3, sC.crossPMs(3)), ...
    'FontName', fontName, 'FontSize', 8.1, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);
xlabel(ax1, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fontName, 'FontSize', 12);
title(ax1, 'A. 5 kHz 交越看着稳，18 kHz 处却又穿过 0 dB 两次', 'FontName', fontName, 'FontSize', 11.5, 'FontWeight', 'bold');
xlim(ax1, [1 50]); ylim(ax1, [-28 32]);
grid(ax1, 'on'); set(ax1, 'FontName', fontName, 'FontSize', 10.5, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'southoutside', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.2);

% Inset zoom on 16.5..20.5 kHz so 2nd & 3rd crossings are unmistakably legible on mobile
axIn5 = axes(fig, 'Position', [0.10 0.25 0.16 0.24]);
hold(axIn5, 'on'); grid(axIn5, 'on'); box(axIn5, 'on');
plot(axIn5, f/1e3, 20*log10(abs(hC)), '-', 'Color', cPurple, 'LineWidth', 1.8);
yline(axIn5, 0, '--', 'Color', cGray, 'LineWidth', 0.9);
plot(axIn5, sC.crossFreqs(2:3)/1e3, [0 0], 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 6);
xlim(axIn5, [17.0 20.0]); ylim(axIn5, [-5 4]);
xticks(axIn5, [17 18.5 20]);
title(axIn5, '17–20 kHz 放大', 'FontName', fontName, 'FontSize', 8.2);
set(axIn5, 'FontName', fontName, 'FontSize', 7.8);

ax2 = nexttile(tl);
okC = sw.maxRe_C < 0;
okB = sw.maxRe_B < 0;
semilogy(ax2, sw.r2_vec(okB)*1e3, sw.Ms_B(okB), '--', 'Color', [33 102 172]/255, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('固定 B 原补偿 (临界 %.2f mΩ)', sw.r2_crit_B_mOhm));
hold(ax2, 'on');
semilogy(ax2, sw.r2_vec(okC)*1e3, sw.Ms_C(okC), '-', 'Color', cOrange, 'LineWidth', 2.3, ...
    'DisplayName', sprintf('固定 C 重调补偿 (临界 %.2f mΩ)', sw.r2_crit_mOhm));
xline(ax2, sw.r2_crit_B_mOhm, ':', 'Color', [33 102 172]/255, 'LineWidth', 1.5, 'HandleVisibility', 'off');
xline(ax2, sw.r2_crit_mOhm, '--', 'Color', cRed, 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(ax2, 20, sC.Ms, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 8, ...
    'DisplayName', sprintf('系统 C (R2=20 mΩ, Ms=%.1f)', sC.Ms));
yline(ax2, 2.0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
text(ax2, 23, 28, '20 → 16.63 mΩ 到达临界 ↑→∞', ...
    'FontName', fontName, 'FontSize', 8.3, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);
text(ax2, 71, 25, sprintf('B 原补偿\n67.01 mΩ 失稳 ↑→∞'), ...
    'FontName', fontName, 'FontSize', 8.3, 'Color', [33 102 172]/255, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);
xlabel(ax2, '后级电容 ESR R2 (mΩ)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '灵敏度峰值 Ms（倍数，对数轴）', 'FontName', fontName, 'FontSize', 11.5);
title(ax2, 'B. 固定补偿扫 R2：B 在 67 mΩ 失稳，C 在 16.6 mΩ 失稳', 'FontName', fontName, 'FontSize', 11.3, 'FontWeight', 'bold');
xlim(ax2, [10 150]); ylim(ax2, [1 50]);
grid(ax2, 'on'); set(ax2, 'FontName', fontName, 'FontSize', 10.5, 'YMinorGrid', 'on');
legend(ax2, 'Location', 'southoutside', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 8.6);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
