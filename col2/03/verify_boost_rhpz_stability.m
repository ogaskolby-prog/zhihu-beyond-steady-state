function results = verify_boost_rhpz_stability()
%VERIFY_BOOST_RHPZ_STABILITY Column 2 Article 03 analytical verification & figures
%   Synchronous CCM Boost DC-DC (Vin = 9..18 V, Vo = 24 V, Io = 2 A, fsw = 100 kHz).
%   Proves RHPZ physics, Vin/Io drift, VMC-vs-CMC RHPZ invariance, bandwidth wall
%   (Cases A/B/C), hardware fix (Case D: L = 47 uH) and C-only fix (Case A2: C = 330 uF).
%   Exports fig01..fig05 (250 dpi PNG) and saves part03_analytical_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir)
    mkdir(figDir);
end

%% 1. Locked Power-Stage Parameters
p = struct();
p.Vin_nom = 12.0;
p.Vin_min = 9.0;
p.Vin_max = 18.0;
p.Vins = [18.0, 12.0, 9.0];
p.Vo = 24.0;
p.Io = 2.0;
p.Rload = p.Vo / p.Io;     % 12 Ohm (48 W)
p.fsw = 100e3;             % 100 kHz
p.Tsw = 1 / p.fsw;         % 10 us
p.Vm = 1.0;                % 0..1 V rising sawtooth, average gain 1/Vm = 1

% Baseline hardware (Cases A, B, C)
p.L_base = 150e-6;         % 150 uH
p.RL_base = 0.050;         % 50 mOhm DCR
p.C_base = 100e-6;         % 100 uF
p.Resr = 0.005;            % 5 mOhm MLCC

% Hardware redesign Fix D (smaller L)
p.L_D = 47e-6;             % 47 uH
p.RL_D = 0.025;            % 25 mOhm DCR

% C-only alternative Fix A2 (larger C, same L_base & safe fc = 600 Hz)
p.C_A2 = 330e-6;           % 330 uF

% Inner current-loop design (Average CMC, Dixon slope ratio <= 0.40)
p.fc_i = 10.0e3;
p.fz_i = 1.80e3;
p.fp_i = 35.0e3;

% Outer voltage-loop design frequencies
p.fz_v_base = 150.0;
p.fp_v_base = 15.0e3;
p.fz_v_D = 450.0;
p.fp_v_D = 25.0e3;

s = tf('s');
wchk = 2 * pi * logspace(1, 5, 400);

%% 2. Operating Points & Jacobian State-Space Verification
ops_base = cell(1, 3);
ops_D    = cell(1, 3);
ops_A2   = cell(1, 3);

fprintf('=== CCM Boost Operating Points (Vo=24V, Io=2A, fsw=100kHz) ===\n');
for k = 1:3
    Vin = p.Vins(k);
    ops_base{k} = buildBoostPoint(Vin, p.Vo, p.Rload, p.L_base, p.RL_base, p.C_base, p.Resr, p.fsw, s);
    ops_D{k}    = buildBoostPoint(Vin, p.Vo, p.Rload, p.L_D,    p.RL_D,    p.C_base, p.Resr, p.fsw, s);
    ops_A2{k}   = buildBoostPoint(Vin, p.Vo, p.Rload, p.L_base, p.RL_base, p.C_A2,   p.Resr, p.fsw, s);

    % Verify Jacobian SS matches closed-form symbolic small-signal TF (< 1e-11)
    Gvd_sym = buildBoostGvdSymbolic(ops_base{k}, p.Rload, p.L_base, p.RL_base, p.C_base, p.Resr, s);
    err_sym = relMaxErr(ops_base{k}.Gvd, Gvd_sym, wchk);
    assert(err_sym < 1e-11, 'Symbolic TF mismatch at Vin=%.0fV: %.2e', Vin, err_sym);
    ops_base{k}.err_sym = err_sym;

    Gvd_sym_D = buildBoostGvdSymbolic(ops_D{k}, p.Rload, p.L_D, p.RL_D, p.C_base, p.Resr, s);
    err_sym_D = relMaxErr(ops_D{k}.Gvd, Gvd_sym_D, wchk);
    assert(err_sym_D < 1e-11, 'Fix D symbolic TF mismatch at Vin=%.0fV: %.2e', Vin, err_sym_D);
    ops_D{k}.err_sym = err_sym_D;

    % Deep CCM check
    assert(ops_base{k}.IL > ops_base{k}.dIL / 2, 'Base not CCM at Vin=%.0fV', Vin);
    assert(ops_D{k}.IL > ops_D{k}.dIL / 2, 'Fix D not CCM at Vin=%.0fV', Vin);

    fprintf('Base L=150uH Vin=%2dV: D=%.4f, IL=%.2fA, dIL=%.2fA, f0=%.1f Hz (z=%.3f), f_rhpz=%.2f kHz, symErr=%.2e\n', ...
        Vin, ops_base{k}.D, ops_base{k}.IL, ops_base{k}.dIL, ops_base{k}.f0, ops_base{k}.zeta0, ops_base{k}.f_rhpz/1e3, err_sym);
end
for k = 1:3
    Vin = p.Vins(k);
    fprintf('FixD L= 47uH Vin=%2dV: D=%.4f, IL=%.2fA, dIL=%.2fA, f0=%.1f Hz (z=%.3f), f_rhpz=%.2f kHz, symErr=%.2e\n', ...
        Vin, ops_D{k}.D, ops_D{k}.IL, ops_D{k}.dIL, ops_D{k}.f0, ops_D{k}.zeta0, ops_D{k}.f_rhpz/1e3, ops_D{k}.err_sym);
end

%% 3. Open-Loop +0.08 Duty Step: RHPZ vs LHPZ Minimum-Phase Twin (Vin = 12 V)
op12 = ops_base{2};
w_rhpz12 = 2 * pi * op12.f_rhpz;
Gvd12_lhpz = minreal(op12.Gvd * (1 + s/w_rhpz12) / (1 - s/w_rhpz12), 1e-10);
mag_diff = relMaxMagErr(op12.Gvd, Gvd12_lhpz, wchk);
assert(mag_diff < 1e-12, 'RHPZ vs LHPZ magnitude mismatch: %.2e', mag_diff);

d_step = 0.08;
t_ol = linspace(0, 5e-3, 5001)';
y_lin_rhpz = step(d_step * op12.Gvd, t_ol);
y_lin_lhpz = step(d_step * Gvd12_lhpz, t_ol);

alpha_b = p.Rload / (p.Rload + p.Resr);
d1 = op12.D + d_step;
ode_ol = @(t, x) [ ...
    (p.Vin_nom - p.RL_base*x(1) - (1-d1)*alpha_b*(x(2) + p.Resr*(1-d1)*x(1))) / p.L_base; ...
    (alpha_b*((1-d1)*x(1) - x(2)/p.Rload)) / p.C_base ];
[~, x_nl] = ode45(ode_ol, t_ol, [op12.IL; p.Vo], odeset('RelTol', 1e-10, 'AbsTol', 1e-12));
vo_nl = alpha_b * (x_nl(:,2) + p.Resr*(1-d1)*x_nl(:,1));
iL_nl = x_nl(:,1);

[vmin_nl, imin_nl] = min(vo_nl);
icr_nl = find(vo_nl > p.Vo, 1, 'first');
[vmin_lin, imin_lin] = min(y_lin_rhpz);
icr_lin = find(y_lin_rhpz > 0, 1, 'first');

assert(vmin_nl < p.Vo - 0.05, 'Expected nonlinear inverse dip < -50 mV');
assert(min(y_lin_lhpz) >= -1e-6, 'LHPZ twin must not dip below zero');

q1 = 1 - d1;
final_nl_ss_V = p.Vin_nom * q1 / (q1^2 + p.RL_base / p.Rload);
ol = struct( ...
    'd_step', d_step, 't', t_ol, ...
    'y_lin_rhpz', y_lin_rhpz, 'y_lin_lhpz', y_lin_lhpz, ...
    'vo_nl', vo_nl, 'iL_nl', iL_nl, 'mag_diff', mag_diff, ...
    'dip_nl_mV', (vmin_nl - p.Vo)*1e3, 't_dip_nl_ms', t_ol(imin_nl)*1e3, 't_cross_nl_ms', t_ol(icr_nl)*1e3, ...
    'dip_lin_mV', vmin_lin*1e3, 't_dip_lin_ms', t_ol(imin_lin)*1e3, 't_cross_lin_ms', t_ol(icr_lin)*1e3, ...
    'final_nl_5ms_V', vo_nl(end), 'final_nl_V', final_nl_ss_V, 'final_lin_V', p.Vo + d_step*dcgain(op12.Gvd));
fprintf('OL +0.08 duty step (12V): NL dip=%.2f mV @ %.3f ms (cross %.3f ms, DC_ss=%.4fV, 5ms=%.2fV) | Lin dip=%.2f mV @ %.3f ms | magDiff=%.2e\n', ...
    ol.dip_nl_mV, ol.t_dip_nl_ms, ol.t_cross_nl_ms, ol.final_nl_V, ol.final_nl_5ms_V, ol.dip_lin_mV, ol.t_dip_lin_ms, mag_diff);

%% 4. Inner Current Loops & Exact VMC-vs-CMC RHPZ Invariance
Gci_base_u = (1 + s/(2*pi*p.fz_i)) / (s*(1 + s/(2*pi*p.fp_i)));
Ki_base = 1 / abs(evalfr(ops_base{2}.Gid * Gci_base_u, 1j*2*pi*p.fc_i));
Gci_base = Ki_base * Gci_base_u;

Ki_D = 1 / abs(evalfr(ops_D{2}.Gid * Gci_base_u, 1j*2*pi*p.fc_i));
Gci_D = Ki_D * Gci_base_u;

Ki_A2 = 1 / abs(evalfr(ops_A2{2}.Gid * Gci_base_u, 1j*2*pi*p.fc_i));
Gci_A2 = Ki_A2 * Gci_base_u;

% Compute approximate Dixon slope-envelope ratio across 9..18 V (must be < 1.0)
Kmid_base = Ki_base / (2*pi*p.fz_i);
Kmid_D    = Ki_D    / (2*pi*p.fz_i);
slope_base = max(Kmid_base * max(p.Vins, p.Vo - p.Vins) / p.L_base / p.fsw);
slope_D    = max(Kmid_D    * max(p.Vins, p.Vo - p.Vins) / p.L_D    / p.fsw);
assert(slope_base < 1.0 && slope_D < 1.0, 'Dixon slope ratio too high: base=%.2f, D=%.2f', slope_base, slope_D);
[~, pm_i_base] = margin(Gci_base * ops_base{2}.Gid);
[~, pm_i_D]    = margin(Gci_D    * ops_D{2}.Gid);
fprintf('Inner loops (fc_i=10kHz): Base PM_i=%.2f deg (slope=%.2f), FixD PM_i=%.2f deg (slope=%.2f)\n', ...
    pm_i_base, slope_base, pm_i_D, slope_D);

% Outer-loop effective plants Gvc = (Gci/(1+Gci*Gid))*Gvd
Gvc_base = cell(1, 3);
Gvc_D    = cell(1, 3);
Gvc_A2   = cell(1, 3);
rhpz_diff_max = 0;
for k = 1:3
    Gvc_base{k} = minreal((Gci_base / (1 + Gci_base * ops_base{k}.Gid)) * ops_base{k}.Gvd, 1e-8);
    Gvc_D{k}    = minreal((Gci_D    / (1 + Gci_D    * ops_D{k}.Gid))    * ops_D{k}.Gvd,    1e-8);
    Gvc_A2{k}   = minreal((Gci_A2   / (1 + Gci_A2   * ops_A2{k}.Gid))   * ops_A2{k}.Gvd,   1e-8);
    zc = zero(Gvc_base{k});
    fr_cmc = real(zc(real(zc) > 0)) / (2*pi);
    diff_hz = abs(fr_cmc - ops_base{k}.f_rhpz);
    rhpz_diff_max = max(rhpz_diff_max, diff_hz);
    assert(diff_hz < 1e-9, 'CMC changed RHPZ at Vin=%.0fV: diff=%.2e Hz', p.Vins(k), diff_hz);
end
fprintf('VMC vs CMC RHPZ invariance max diff = %.2e Hz (PASS)\n', rhpz_diff_max);

%% 5. Outer Voltage Loops (Cases A, B, C, D, A2) & Full Line-Range Evaluation
Gcv_base_u = (1 + s/(2*pi*p.fz_v_base)) / (s*(1 + s/(2*pi*p.fp_v_base)));
Gcv_D_u    = (1 + s/(2*pi*p.fz_v_D))    / (s*(1 + s/(2*pi*p.fp_v_D)));

Kv_A  = 1 / abs(evalfr(Gvc_base{2} * Gcv_base_u, 1j*2*pi*600.0));   Gcv_A  = Kv_A  * Gcv_base_u;
Kv_B  = 1 / abs(evalfr(Gvc_base{2} * Gcv_base_u, 1j*2*pi*1500.0));  Gcv_B  = Kv_B  * Gcv_base_u;
Kv_C  = 1 / abs(evalfr(Gvc_base{2} * Gcv_base_u, 1j*2*pi*3000.0));  Gcv_C  = Kv_C  * Gcv_base_u;
Kv_D  = 1 / abs(evalfr(Gvc_D{2}    * Gcv_D_u,    1j*2*pi*1800.0));  Gcv_D  = Kv_D  * Gcv_D_u;
Kv_A2 = 1 / abs(evalfr(Gvc_A2{2}   * Gcv_base_u, 1j*2*pi*600.0));   Gcv_A2 = Kv_A2 * Gcv_base_u;

t_ls = linspace(0, 8e-3, 8001)';
caseA  = evalCaseAllVins('A: 150uH, fc=600Hz',   ops_base, Gci_base, Gvc_base, Gcv_A,  t_ls, p.Vins);
caseB  = evalCaseAllVins('B: 150uH, fc=1500Hz',  ops_base, Gci_base, Gvc_base, Gcv_B,  t_ls, p.Vins);
caseC  = evalCaseAllVins('C: 150uH, fc=3000Hz',  ops_base, Gci_base, Gvc_base, Gcv_C,  t_ls, p.Vins);
caseD  = evalCaseAllVins('D: 47uH, fc=1800Hz',   ops_D,    Gci_D,    Gvc_D,    Gcv_D,  t_ls, p.Vins);
caseA2 = evalCaseAllVins('A2: 150uH/330uF,600Hz',ops_A2,   Gci_A2,   Gvc_A2,   Gcv_A2, t_ls, p.Vins);

% Assert key editorial facts
assert(caseA.v(3).stable && caseA.v(3).Ms <= 1.6, 'Case A should stay Ms <= 1.6 at 9V');
assert(caseB.v(2).PM > 55 && caseB.v(2).Ms > 2.2, 'Case B 12V should be PM-deceptive');
assert(caseB.v(3).PM > 45 && caseB.v(3).Ms > 3.0, 'Case B 9V should have PM>45 yet Ms>3');
assert(caseC.v(2).stable && caseC.v(2).Ms > 6.0,  'Case C 12V should be borderline stable');
assert(~caseC.v(3).stable,                        'Case C 9V must be unstable');
assert(caseD.v(3).stable && caseD.v(3).Ms <= 1.65,'Case D should stay healthy at 9V');

% Print summary table
allCases = {caseA, caseB, caseC, caseD, caseA2};
fprintf('\n=== Outer-Loop Summary (Vin = 18 / 12 / 9 V) ===\n');
for m = 1:numel(allCases)
    cs = allCases{m};
    fprintf('-- %s --\n', cs.label);
    for k = [2, 3, 1]
        v = cs.v(k);
        fprintf('  Vin=%2dV: stab=%d, fc=%6.1f Hz, PM=%6.2f deg, GM=%6.2f dB, Ms=%6.2f (%.2f dB), zmin=%.3f (@%.2fkHz), +1A drop=%.1f mV, over=%.1f mV, ts=%.2f ms\n', ...
            v.Vin, v.stable, v.fc, v.PM, v.GM_dB, v.Ms, v.Ms_dB, v.zmin, v.fz_min/1e3, v.drop_mV, v.over_mV, v.settle10_ms);
    end
end

% Exact Vin stability boundary for Case C (between 9 V and 12 V)
vin_scan = linspace(9.0, 12.0, 301);
stab_scan = false(size(vin_scan));
pm_scan = zeros(size(vin_scan));
for k = 1:numel(vin_scan)
    op_tmp = buildBoostPoint(vin_scan(k), p.Vo, p.Rload, p.L_base, p.RL_base, p.C_base, p.Resr, p.fsw, s);
    Gvc_tmp = minreal((Gci_base / (1 + Gci_base * op_tmp.Gid)) * op_tmp.Gvd, 1e-8);
    Ltmp = Gcv_C * Gvc_tmp;
    stab_scan(k) = all(real(pole(feedback(Ltmp, 1))) < 0);
    am_t = allmargin(Ltmp);
    pm_scan(k) = min(am_t.PhaseMargin);
end
vin_crit_C = fzero(@(v) maxRealBoostLoad(v, 2.0, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_C), [9.0 12.0]);
fprintf('Case C Vin stability boundary: Vin_crit = %.5f V (below this, closed-loop poles enter RHP)\n', vin_crit_C);

%% 5b. Case B @ 9 V Continuous Constant-Current Load Scan (12 Ohm || I_step, 2.0..3.1 A)
io_scan = linspace(2.0, 3.1, 111);
fz_scan = zeros(size(io_scan));
fc_scan = zeros(size(io_scan));
pm_scan_b = zeros(size(io_scan));
re_max_scan = zeros(size(io_scan));
re_osc_scan = zeros(size(io_scan));
for k = 1:numel(io_scan)
    [Tk, fzk] = boostLoopLoad(9.0, io_scan(k), 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_B);
    amk = allmargin(Tk);
    pk = pole(feedback(Tk, 1));
    fz_scan(k) = fzk;
    fc_scan(k) = amk.PMFrequency(1) / (2*pi);
    pm_scan_b(k) = min(amk.PhaseMargin);
    re_max_scan(k) = max(real(pk));
    % Track dominant oscillatory conjugate pole pair
    cpx = pk(abs(imag(pk)) > 2*pi*500);
    if ~isempty(cpx)
        re_osc_scan(k) = max(real(cpx));
    else
        re_osc_scan(k) = NaN;
    end
end
i_eq_B9 = fzero(@(io) abs(evalfr(boostLoopLoad(9.0, io, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_B), ...
    1j*2*pi*getFzLoad(9.0, io, p.L_base, p.RL_base))) - 1, [2.0 2.6]);
i_crit_B9 = fzero(@(io) maxRealBoostLoad(9.0, io, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_B), [2.7 3.0]);
i_crit_C12 = fzero(@(io) maxRealBoostLoad(12.0, io, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_C), [2.0 3.0]);
[TB9_eq, fz_eq_B9] = boostLoopLoad(9.0, i_eq_B9, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_B);
pm_eq_B9 = min(allmargin(TB9_eq).PhaseMargin);
TA9_3 = boostLoopLoad(9.0, 3.0, 12.0, p.L_base, p.RL_base, p.C_base, p.Resr, Gci_base, Gcv_A);
TD9_3 = boostLoopLoad(9.0, 3.0, 12.0, p.L_D,    p.RL_D,    p.C_base, p.Resr, Gci_D,    Gcv_D);
ms_A9_3 = getPeakGain(feedback(1, TA9_3), 1e-6);
ms_D9_3 = getPeakGain(feedback(1, TD9_3), 1e-6);

scanB9 = struct('io', io_scan, 'fz', fz_scan, 'fc', fc_scan, 'pm', pm_scan_b, ...
    're_max', re_max_scan, 're_osc', re_osc_scan, ...
    'i_eq', i_eq_B9, 'fz_eq', fz_eq_B9, 'pm_eq', pm_eq_B9, ...
    'i_crit', i_crit_B9, 'i_crit_C12', i_crit_C12, ...
    'ms_A9_3', ms_A9_3, 'ms_D9_3', ms_D9_3);
fprintf('Load scan B @ 9V (Rinc=12 Ohm): fc=fz @ %.4f A (%.1f Hz, PM=%.2f deg) | pole crosses 0 @ %.4f A | C@12V crit=%.4f A\n', ...
    i_eq_B9, fz_eq_B9, pm_eq_B9, i_crit_B9, i_crit_C12);
fprintf('9V / 3A Ms (Rinc=12 Ohm): A=%.3f, D=%.3f (both stable)\n', ms_A9_3, ms_D9_3);

%% 6. Save Analytical MAT File
comp = struct( ...
    'Ki_base', Ki_base, 'Kmid_base', Kmid_base, 'PM_i_base', pm_i_base, 'slope_base', slope_base, ...
    'Ki_D', Ki_D, 'Kmid_D', Kmid_D, 'PM_i_D', pm_i_D, 'slope_D', slope_D, ...
    'Ki_A2', Ki_A2, ...
    'Kv_A', Kv_A, 'Kv_B', Kv_B, 'Kv_C', Kv_C, 'Kv_D', Kv_D, 'Kv_A2', Kv_A2);

results = struct( ...
    'p', p, 'comp', comp, 'ol', ol, 'scanB9', scanB9, ...
    'caseA', caseA, 'caseB', caseB, 'caseC', caseC, 'caseD', caseD, 'caseA2', caseA2, ...
    'vin_crit_C', vin_crit_C, 'rhpz_diff_max', rhpz_diff_max, ...
    'ops_base', {ops_base}, 'ops_D', {ops_D});

% Save TFs separately (clean load for build_col2_03_boost_rhpz.m)
Gvd12_base = ops_base{2}.Gvd;
Gid12_base = ops_base{2}.Gid;
Gvc12_base = Gvc_base{2};
Gvc9_base  = Gvc_base{3};
Gvc12_D    = Gvc_D{2};
save(fullfile(root, 'part03_analytical_data.mat'), ...
    'results', 'Gci_base', 'Gci_D', 'Gci_A2', ...
    'Gcv_A', 'Gcv_B', 'Gcv_C', 'Gcv_D', 'Gcv_A2', ...
    'Gvd12_base', 'Gid12_base', 'Gvd12_lhpz', 'Gvc12_base', 'Gvc9_base', 'Gvc12_D');
fprintf('Saved %s\n', fullfile(root, 'part03_analytical_data.mat'));

%% 7. Export Figures 1..5 (250 dpi PNG, light engineer-notes theme)
fontName = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cLight  = [236 240 245] / 255;
cBorder = [180 190 202] / 255;

drawFig01Physics(fullfile(figDir, 'fig01_boost_rhpz_physics_and_inverse_step.png'), p, op12, ol, fontName, cBlue, cRed, cGreen, cOrange, cGray, cLight);
drawFig02TwinAndMap(fullfile(figDir, 'fig02_rhpz_vs_lhpz_and_operating_map.png'), p, op12, Gvd12_lhpz, fontName, cBlue, cRed, cOrange, cGray, cBorder);
drawFig03VmcVsCmc(fullfile(figDir, 'fig03_vmc_vs_cmc_rhpz_myth.png'), op12, Gvc_base{2}, fontName, cBlue, cRed, cGreen, cGray, cBorder);
drawFig04BandwidthWall(fullfile(figDir, 'fig04_cmc_bandwidth_wall_bode_nyquist.png'), Gvc_base, Gcv_A, Gcv_B, Gcv_C, caseA, caseB, caseC, fontName, cBlue, cOrange, cRed, cGray, cBorder);
drawFig05FixD(fullfile(figDir, 'fig05_hardware_fix_smaller_L_and_tradeoff.png'), p, scanB9, caseA, caseA2, caseD, t_ls, fontName, cBlue, cGreen, cOrange, cRed, cGray, cBorder);

fprintf('Saved figures fig01..fig05 to %s\n', figDir);
end

%% ===== Analytical Helpers =====
function op = buildBoostPoint(Vin, Vo, R, L, RL, C, Resr, fsw, s)
disc = Vin^2 - 4 * Vo * (RL * Vo / R);
assert(disc > 0, 'No DC equilibrium for Vin=%.2fV', Vin);
Dp = (Vin + sqrt(disc)) / (2 * Vo);   % stable CCM branch
D = 1 - Dp;
IL = (Vo / R) / Dp;
alpha = R / (R + Resr);
A = [ -(RL + alpha*Resr*Dp^2)/L,  -alpha*Dp/L;
       alpha*Dp/C,                -alpha/(R*C) ];
Bd = [ (alpha*Vo + 2*alpha*Resr*Dp*IL)/L;
      -alpha*IL/C ];
Bi = [ alpha*Resr*Dp/L;
      -alpha/C ];
Cvo = [ alpha*Resr*Dp, alpha ];
Dvo_d = -alpha*Resr*IL;
Dvo_i = -alpha*Resr;

Gvd = minreal(tf(ss(A, Bd, Cvo, Dvo_d)), 1e-12);
Gid = minreal(tf(ss(A, Bd, [1 0], 0)), 1e-12);
z = zero(Gvd);
pl = pole(Gvd);
op = struct( ...
    'Vin', Vin, 'D', D, 'Dp', Dp, 'IL', IL, ...
    'dIL', Vin * D / (L * fsw), ...
    'f0', abs(pl(1)) / (2*pi), 'zeta0', -real(pl(1)) / abs(pl(1)), ...
    'f_rhpz', real(z(real(z) > 0)) / (2*pi), ...
    'f_esr', -real(z(real(z) < 0)) / (2*pi), ...
    'A', A, 'Bd', Bd, 'Bi', Bi, 'Cvo', Cvo, 'Dvo_d', Dvo_d, 'Dvo_i', Dvo_i, ...
    'Gvd', Gvd, 'Gid', Gid, 's_ref', s);
end

function Gvd_sym = buildBoostGvdSymbolic(op, R, L, RL, C, Resr, s)
% Textbook small-signal control-to-output TF of CCM Boost with RL and Resr
Dp = op.Dp;
alpha = R / (R + Resr);
den = L*C*s^2 + (RL*C + alpha*Resr*Dp^2*C + alpha*L/R)*s + alpha*(Dp^2 + RL/R);
% Exact numerator from state-space Cramer rule (matches Jacobian to machine precision)
b1 = op.Bd(1);
b2 = op.Bd(2);
num_iL = b1*(s + alpha/(R*C)) - b2*(alpha*Dp/L);
num_vC = b2*(s + (RL + alpha*Resr*Dp^2)/L) + b1*(alpha*Dp/C);
Gvd_sym = minreal((op.Dvo_d*den + alpha*Resr*Dp*L*C*num_iL + alpha*L*C*num_vC) / den, 1e-12);
end

function e = relMaxErr(G1, G2, w)
h1 = squeeze(freqresp(G1, w));
h2 = squeeze(freqresp(G2, w));
e = max(abs(h1 - h2) ./ abs(h2));
end

function e = relMaxMagErr(G1, G2, w)
h1 = abs(squeeze(freqresp(G1, w)));
h2 = abs(squeeze(freqresp(G2, w)));
e = max(abs(h1 - h2) ./ h2);
end

function cs = evalCaseAllVins(label, ops, Gci, Gvcs, Gcv, t_ls, Vins)
cs = struct('label', label);
wgrid = 2 * pi * logspace(1, 5, 4000);
for k = 1:3
    op = ops{k};
    Lloop = Gcv * Gvcs{k};
    am = allmargin(Lloop);
    T = feedback(Lloop, 1);
    S = feedback(1, Lloop);
    pcl = pole(T);
    stable = all(real(pcl) < 0);
    if stable
        Ms = max(abs(squeeze(freqresp(S, wgrid))));
        Ms_dB = 20*log10(Ms);
        [wn, zeta] = damp(T);
        [zmin, iz] = min(zeta);
        fz_min = wn(iz) / (2*pi);
        % Exact closed-loop SS from additive parallel +i_step to vo
        sys_p = ss(op.A, [op.Bd, op.Bi], [op.Cvo; 1 0], [op.Dvo_d, op.Dvo_i; 0, 0]);
        sys_in = feedback(sys_p * blkdiag(Gci, 1), 1, 1, 2);
        sys_cl = feedback(sys_in * blkdiag(Gcv, 1), 1, 1, 1);
        y_ls = step(sys_cl(1, 2), t_ls);
        drop_mV = -min(y_ls) * 1e3;
        over_mV = max(0, max(y_ls)) * 1e3;
        idx_out = find(abs(y_ls) > 0.050, 1, 'last');
        if isempty(idx_out)
            settle10_ms = 0;
        else
            settle10_ms = t_ls(idx_out) * 1e3;
        end
    else
        Ms = Inf; Ms_dB = Inf; zmin = NaN; fz_min = NaN;
        y_ls = nan(size(t_ls)); drop_mV = NaN; over_mV = NaN; settle10_ms = NaN;
    end
    pm_min = min(am.PhaseMargin);
    gm_min = 20 * log10(min(am.GainMargin));
    fc_act = am.PMFrequency(1) / (2*pi);
    cs.v(k) = struct( ...
        'Vin', Vins(k), 'stable', stable, 'nCross', numel(am.PMFrequency), ...
        'fc', fc_act, 'PM', pm_min, 'GM_dB', gm_min, 'Ms', Ms, 'Ms_dB', Ms_dB, ...
        'zmin', zmin, 'fz_min', fz_min, 'y_ls', y_ls, ...
        'drop_mV', drop_mV, 'over_mV', over_mV, 'settle10_ms', settle10_ms, 'poles', pcl);
end
end

%% ===== Figure Functions =====
function drawFig01Physics(outPath, p, op12, ol, fn, cBlue, cRed, cGreen, cOrange, cGray, cLight)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Clean Boost Ton vs Toff Schematic
ax1 = nexttile(tl, 1);
hold(ax1, 'on'); axis(ax1, 'off');
xlim(ax1, [0 10]); ylim(ax1, [0 6.8]);
title(ax1, 'A. 同步 CCM Boost 两段工作模态（占空比加大瞬间）', 'FontName', fn, 'FontSize', 12, 'FontWeight', 'bold');

% Top card: Ton
rectangle(ax1, 'Position', [0.2 3.55 9.6 2.8], 'Curvature', 0.04, 'FaceColor', [253 245 245]/255, 'EdgeColor', cRed, 'LineWidth', 1.2);
text(ax1, 0.5, 6.0, '导通阶段 T_{on}（占空比 d 加大时变长）', 'FontName', fn, 'FontSize', 10.5, 'FontWeight', 'bold', 'Color', cRed);
drawBoostMini(ax1, 0.7, 3.85, true, fn, cRed, cGray, cLight);
text(ax1, 5.55, 5.25, '• 下管导通，电感储能上升', 'FontName', fn, 'FontSize', 9.5, 'Color', [40 48 60]/255);
text(ax1, 5.55, 4.70, '• 同步上管关断，续流中断', 'FontName', fn, 'FontSize', 9.5, 'Color', [40 48 60]/255);
text(ax1, 5.55, 4.15, '• 仅靠电容 C 供电 → V_o 先跌', 'FontName', fn, 'FontSize', 9.2, 'FontWeight', 'bold', 'Color', cRed);

% Bottom card: Toff
rectangle(ax1, 'Position', [0.2 0.3 9.6 2.8], 'Curvature', 0.04, 'FaceColor', [242 248 244]/255, 'EdgeColor', cGreen, 'LineWidth', 1.2);
text(ax1, 0.5, 2.75, '关断阶段 T_{off}（电感电流 i_L 爬高后再回升）', 'FontName', fn, 'FontSize', 10.5, 'FontWeight', 'bold', 'Color', cGreen);
drawBoostMini(ax1, 0.7, 0.6, false, fn, cGreen, cGray, cLight);
text(ax1, 5.55, 2.0, '• 下管关断，上管续流导通', 'FontName', fn, 'FontSize', 9.5, 'Color', [40 48 60]/255);
text(ax1, 5.55, 1.45, '• 平均注入电流 = (1−d)·i_L', 'FontName', fn, 'FontSize', 9.5, 'Color', [40 48 60]/255);
text(ax1, 5.55, 0.90, '• 关断期间 i_L 降，跨周期均值渐升', 'FontName', fn, 'FontSize', 9.0, 'FontWeight', 'bold', 'Color', cGreen);

text(ax1, 5.0, 0.05, sprintf('基准：V_{in}=%.0f V, V_o=%.0f V, I_o=%.0f A, L=150 \\muH, C=100 \\muF, f_{rhpz}=%.2f kHz', ...
    p.Vin_nom, p.Vo, p.Io, op12.f_rhpz/1e3), 'FontName', fn, 'FontSize', 9, 'Color', cGray, 'HorizontalAlignment', 'center');

% Panel B: Open-loop +0.08 duty step (RHPZ vs LHPZ twin)
ax2 = nexttile(tl, 2);
hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
t_ms = ol.t * 1e3;
plot(ax2, t_ms, p.Vo + ol.y_lin_lhpz, '--', 'Color', cBlue, 'LineWidth', 1.8, 'DisplayName', '左半平面镜像 (无反相跌落，仍有过冲)');
plot(ax2, t_ms, p.Vo + ol.y_lin_rhpz, ':', 'Color', cOrange, 'LineWidth', 1.9, 'DisplayName', '线性 RHPZ 模型 (G_{vd})');
plot(ax2, t_ms, ol.vo_nl, '-', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', '非线性平均 ODE (实际工作点)');
yline(ax2, p.Vo, 'Color', cGray, 'LineStyle', '-.', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlim(ax2, [0 3.0]); ylim(ax2, [23.4 32.2]);
xlabel(ax2, '时间 (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, sprintf('B. 开环占空比阶跃 (+%.2f, V_{in}=12 V)：先跌后升', ol.d_step), 'FontName', fn, 'FontSize', 12, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.5);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.8, 'Box', 'off');

% Inset zoom on inverse dip (0..0.28 ms)
axIn = axes(fig, 'Position', [0.71 0.19 0.24 0.28]);
hold(axIn, 'on'); grid(axIn, 'on'); box(axIn, 'on');
plot(axIn, t_ms, p.Vo + ol.y_lin_lhpz, '--', 'Color', cBlue, 'LineWidth', 1.5);
plot(axIn, t_ms, p.Vo + ol.y_lin_rhpz, ':', 'Color', cOrange, 'LineWidth', 1.6);
plot(axIn, t_ms, ol.vo_nl, '-', 'Color', cRed, 'LineWidth', 1.8);
yline(axIn, p.Vo, 'Color', cGray, 'LineStyle', '-.', 'LineWidth', 0.8);
plot(axIn, ol.t_dip_nl_ms, p.Vo + ol.dip_nl_mV/1e3, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 5);
text(axIn, ol.t_dip_nl_ms + 0.015, p.Vo + ol.dip_nl_mV/1e3 - 0.005, ...
    sprintf('%.1f mV (%.2f ms)', ol.dip_nl_mV, ol.t_dip_nl_ms), ...
    'FontName', fn, 'FontSize', 7.8, 'Color', cRed, 'FontWeight', 'bold', ...
    'BackgroundColor', [1 1 1 0.85], 'Margin', 1);
xlim(axIn, [0 0.25]); ylim(axIn, [23.85 24.30]);
xticks(axIn, [0 0.1 0.2]);
title(axIn, '初始 0.25 ms 放大', 'FontName', fn, 'FontSize', 8.5);
set(axIn, 'FontName', fn, 'FontSize', 8);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawBoostMini(ax, x0, y0, isOn, fn, cHi, cGray, cLight)
% Compact Boost power stage sketch inside card
% Vin rail -> L -> SW node -> Diode/High-side -> C & R
plot(ax, [x0 x0+0.6], [y0+1.1 y0+1.1], 'Color', cGray, 'LineWidth', 1.8);
text(ax, x0, y0+1.4, 'V_{in}', 'FontName', fn, 'FontSize', 8.5, 'Color', cGray);
% L box
rectangle(ax, 'Position', [x0+0.6 y0+0.92 0.85 0.36], 'FaceColor', cLight, 'EdgeColor', cGray, 'LineWidth', 1.3);
text(ax, x0+1.02, y0+1.1, 'L', 'FontName', fn, 'FontSize', 9, 'HorizontalAlignment', 'center');
plot(ax, [x0+1.45 x0+2.1], [y0+1.1 y0+1.1], 'Color', cHi, 'LineWidth', 2.0);
% Low-side switch
if isOn
    plot(ax, [x0+2.1 x0+2.1], [y0+1.1 y0+0.1], 'Color', cHi, 'LineWidth', 2.6);
    text(ax, x0+1.98, y0+0.55, 'ON', 'FontName', fn, 'FontSize', 8, 'FontWeight', 'bold', 'Color', cHi, 'HorizontalAlignment', 'right');
else
    plot(ax, [x0+2.1 x0+2.1], [y0+1.1 y0+0.78], 'Color', cGray, 'LineWidth', 1.4);
    plot(ax, [x0+2.1 x0+2.1], [y0+0.35 y0+0.1], 'Color', cGray, 'LineWidth', 1.4);
    plot(ax, [x0+2.1 x0+2.35], [y0+0.35 y0+0.74], 'Color', cGray, 'LineWidth', 1.4);
    text(ax, x0+1.98, y0+0.55, 'OFF', 'FontName', fn, 'FontSize', 8, 'Color', cGray, 'HorizontalAlignment', 'right');
end
% High-side switch / diode
if isOn
    plot(ax, [x0+2.1 x0+2.45], [y0+1.1 y0+1.1], 'Color', cGray, 'LineWidth', 1.4);
    plot(ax, [x0+2.45 x0+2.85], [y0+1.1 y0+1.36], 'Color', cGray, 'LineWidth', 1.4);
    plot(ax, [x0+2.9 x0+3.35], [y0+1.1 y0+1.1], 'Color', cGray, 'LineWidth', 1.4);
    text(ax, x0+2.68, y0+1.52, '断开', 'FontName', fn, 'FontSize', 8, 'Color', cHi, 'HorizontalAlignment', 'center');
else
    plot(ax, [x0+2.1 x0+3.35], [y0+1.1 y0+1.1], 'Color', cHi, 'LineWidth', 2.4);
    text(ax, x0+2.72, y0+1.4, '续流', 'FontName', fn, 'FontSize', 8, 'FontWeight', 'bold', 'Color', cHi, 'HorizontalAlignment', 'center');
end
% C & R
plot(ax, [x0+3.35 x0+4.25], [y0+1.1 y0+1.1], 'Color', cGray, 'LineWidth', 1.6);
plot(ax, [x0+3.35 x0+3.35], [y0+1.1 y0+0.68], 'Color', cGray, 'LineWidth', 1.5);
plot(ax, [x0+3.18 x0+3.52], [y0+0.68 y0+0.68], 'Color', cGray, 'LineWidth', 1.8);
plot(ax, [x0+3.18 x0+3.52], [y0+0.52 y0+0.52], 'Color', cGray, 'LineWidth', 1.8);
plot(ax, [x0+3.35 x0+3.35], [y0+0.52 y0+0.1], 'Color', cGray, 'LineWidth', 1.5);
text(ax, x0+3.02, y0+0.58, 'C', 'FontName', fn, 'FontSize', 8.5, 'HorizontalAlignment', 'right');
rectangle(ax, 'Position', [x0+4.1 y0+0.32 0.30 0.56], 'FaceColor', 'w', 'EdgeColor', cGray, 'LineWidth', 1.3);
plot(ax, [x0+4.25 x0+4.25], [y0+1.1 y0+0.88], 'Color', cGray, 'LineWidth', 1.5);
plot(ax, [x0+4.25 x0+4.25], [y0+0.32 y0+0.1], 'Color', cGray, 'LineWidth', 1.5);
text(ax, x0+4.25, y0+0.6, 'R', 'FontName', fn, 'FontSize', 8.5, 'HorizontalAlignment', 'center');
% Ground rail
plot(ax, [x0 x0+4.4], [y0+0.1 y0+0.1], 'Color', cGray, 'LineWidth', 1.5);
% Arrow showing discharge during Ton or charge during Toff
if isOn
    quiver(ax, x0+3.55, y0+0.92, 0.45, 0, 0, 'Color', cHi, 'LineWidth', 1.6, 'MaxHeadSize', 0.8);
    text(ax, x0+3.78, y0+1.26, 'C 放电', 'FontName', fn, 'FontSize', 7.5, 'Color', cHi, 'HorizontalAlignment', 'center');
end
end

function drawFig02TwinAndMap(outPath, p, op12, Gvd12_lhpz, fn, cBlue, cRed, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
f = logspace(2, 4.7, 900);
w = 2 * pi * f;
[magR, phR] = bode(op12.Gvd, w);
[magL, phL] = bode(Gvd12_lhpz, w);
magR = 20*log10(squeeze(magR)); phR = squeeze(phR);
magL = 20*log10(squeeze(magL)); phL = squeeze(phL);
% Unwrap nicely near 0 deg
if phR(1) > 180, phR = phR - 360; end
if phL(1) > 180, phL = phL - 360; end

% Left side: stacked Bode mag + phase
axMag = axes(fig, 'Position', [0.07 0.56 0.40 0.31]);
hold(axMag, 'on'); grid(axMag, 'on'); box(axMag, 'on');
semilogx(axMag, f/1e3, magL, '--', 'Color', cBlue, 'LineWidth', 2.0, 'DisplayName', 'LHPZ 镜像 (最小相位)');
semilogx(axMag, f/1e3, magR, '-', 'Color', cRed, 'LineWidth', 1.8, 'DisplayName', 'RHPZ Boost (非最小相位)');
xline(axMag, op12.f_rhpz/1e3, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(axMag, op12.f_rhpz/1e3 * 1.07, 32, sprintf('f_{rhpz} = %.2f kHz\n幅值完全重合', op12.f_rhpz/1e3), ...
    'FontName', fn, 'FontSize', 8.5, 'Color', cGray);
xlim(axMag, [0.1 50]); ylim(axMag, [-18 52]);
ylabel(axMag, '幅值 (dB)', 'FontName', fn, 'FontSize', 10);
set(axMag, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9);
title(axMag, 'A. RHPZ 与 LHPZ 镜像 Bode 对比 (V_{in}=12 V)', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
legend(axMag, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.8, 'Box', 'off');

axPh = axes(fig, 'Position', [0.07 0.14 0.40 0.36]);
hold(axPh, 'on'); grid(axPh, 'on'); box(axPh, 'on');
semilogx(axPh, f/1e3, phL, '--', 'Color', cBlue, 'LineWidth', 2.0);
semilogx(axPh, f/1e3, phR, '-', 'Color', cRed, 'LineWidth', 1.8);
xline(axPh, op12.f_rhpz/1e3, ':', 'Color', cGray, 'LineWidth', 1.2);
text(axPh, 3.3, -64, {'LHPZ: 转折点 +45°', '高频趋近 +90°'}, 'FontName', fn, 'FontSize', 8.0, 'Color', cBlue, 'FontWeight', 'bold');
text(axPh, 4.6, -280, {'RHPZ: 转折点 −45°', '高频趋近 −90° (渐近差 180°)'}, 'FontName', fn, 'FontSize', 7.8, 'Color', cRed, 'FontWeight', 'bold');
xlim(axPh, [0.1 50]); ylim(axPh, [-305 10]);
yticks(axPh, -270:45:0);
xlabel(axPh, '频率 (kHz)', 'FontName', fn, 'FontSize', 10);
ylabel(axPh, '相位 (°)', 'FontName', fn, 'FontSize', 10);
set(axPh, 'XScale', 'log', 'FontName', fn, 'FontSize', 9);

% Right side: f_rhpz contour map over (Vin, Io)
axMap = axes(fig, 'Position', [0.56 0.14 0.38 0.73]);
hold(axMap, 'on'); box(axMap, 'on');
vin_g = linspace(9, 18, 120);
io_g = linspace(0.5, 3.0, 100);
[VV, II] = meshgrid(vin_g, io_g);
RR = p.Vo ./ II;
Dp_g = (VV + sqrt(VV.^2 - 4*p.Vo*(p.RL_base*p.Vo./RR))) / (2*p.Vo);
FR_kHz = (Dp_g.^2 .* RR - p.RL_base) / (2*pi*p.L_base*1e3);

[Cmat, hC] = contourf(axMap, VV, II, FR_kHz, [1.0 1.5 2 3 4 5 7 10 15 20 30]);
clabel(Cmat, hC, 'FontName', fn, 'FontSize', 7.8, 'Color', [25 32 45]/255);
colormap(axMap, flipud(parula(256)));
cb = colorbar(axMap); cb.Label.String = 'f_{rhpz} (kHz)'; cb.Label.FontName = fn;
% Mark 3 locked points at Io = 2 A + worst-case (9 V, 3 A)
plot(axMap, 9, 2.0, 'o', 'MarkerSize', 8.5, 'MarkerFaceColor', cRed, 'MarkerEdgeColor', 'w', 'LineWidth', 1.3);
plot(axMap, 9, 3.0, 'd', 'MarkerSize', 8.5, 'MarkerFaceColor', [140 20 20]/255, 'MarkerEdgeColor', 'w', 'LineWidth', 1.3);
plot(axMap, 12, 2.0, 's', 'MarkerSize', 8, 'MarkerFaceColor', cOrange, 'MarkerEdgeColor', 'w', 'LineWidth', 1.3);
plot(axMap, 18, 2.0, '^', 'MarkerSize', 8, 'MarkerFaceColor', cBlue, 'MarkerEdgeColor', 'w', 'LineWidth', 1.3);
text(axMap, 9.25, 2.86, {'9 V, 3 A', '1.03 kHz'}, 'FontName', fn, 'FontSize', 7.8, ...
    'FontWeight', 'bold', 'Color', [140 20 20]/255, 'BackgroundColor', [1 1 1 0.88], 'Margin', 1.5);
text(axMap, 9.25, 2.16, {'9 V, 2 A (额定最坏)', 'f_{rhpz} = 1.63 kHz'}, 'FontName', fn, 'FontSize', 8.0, ...
    'FontWeight', 'bold', 'Color', cRed, 'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);
text(axMap, 12.25, 2.22, {'12 V', '3.02 kHz'}, 'FontName', fn, 'FontSize', 8, ...
    'Color', cOrange, 'BackgroundColor', [1 1 1 0.82], 'Margin', 2);
text(axMap, 15.8, 2.22, {'18 V', '7.00 kHz'}, 'FontName', fn, 'FontSize', 8, ...
    'Color', cBlue, 'BackgroundColor', [1 1 1 0.82], 'Margin', 2);
xlabel(axMap, '输入电压 V_{in} (V)', 'FontName', fn, 'FontSize', 10.5);
ylabel(axMap, '负载电流 I_o (A)', 'FontName', fn, 'FontSize', 10.5);
title(axMap, 'B. L = 150 \muH 时 f_{rhpz} 随 V_{in} 与 I_o 的漂移', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
set(axMap, 'FontName', fn, 'FontSize', 9.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03VmcVsCmc(outPath, op12, Gvc12, fn, cBlue, cRed, cGreen, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 500], 'Visible', 'off');
f = logspace(1.5, 4.7, 900);
w = 2 * pi * f;
[mV, pV] = bode(op12.Gvd, w);
[mC, pC] = bode(Gvc12, w);
mV = 20*log10(squeeze(mV)); pV = squeeze(pV);
mC = 20*log10(squeeze(mC)); pC = squeeze(pC);
if pV(1) > 180, pV = pV - 360; end
if pC(1) > 180, pC = pC - 360; end

axMag = axes(fig, 'Position', [0.07 0.56 0.43 0.30]);
hold(axMag, 'on'); grid(axMag, 'on'); box(axMag, 'on');
semilogx(axMag, f/1e3, mV, '-', 'Color', cBlue, 'LineWidth', 1.9, 'DisplayName', 'VMC 被控对象 G_{vd} (含 644 Hz 谐振)');
semilogx(axMag, f/1e3, mC, '-', 'Color', cGreen, 'LineWidth', 2.0, 'DisplayName', '平均 CMC 外环对象 G_{vc} (降阶平滑)');
xline(axMag, op12.f_rhpz/1e3, '--', 'Color', cRed, 'LineWidth', 1.3, 'HandleVisibility', 'off');
xlim(axMag, [0.05 50]); ylim(axMag, [-20 55]);
ylabel(axMag, '幅值 (dB)', 'FontName', fn, 'FontSize', 10);
set(axMag, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9);
title(axMag, 'A. VMC 与平均 CMC 外环被控对象对比 (V_{in}=12 V)', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
legend(axMag, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.5, 'Box', 'off');

axPh = axes(fig, 'Position', [0.07 0.14 0.43 0.36]);
hold(axPh, 'on'); grid(axPh, 'on'); box(axPh, 'on');
semilogx(axPh, f/1e3, pV, '-', 'Color', cBlue, 'LineWidth', 1.9);
semilogx(axPh, f/1e3, pC, '-', 'Color', cGreen, 'LineWidth', 2.0);
xline(axPh, op12.f_rhpz/1e3, '--', 'Color', cRed, 'LineWidth', 1.3);
text(axPh, op12.f_rhpz/1e3 * 1.1, -48, sprintf('RHPZ 纹丝不动\n%.4f kHz', op12.f_rhpz/1e3), ...
    'FontName', fn, 'FontSize', 8.8, 'FontWeight', 'bold', 'Color', cRed, ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);
xlim(axPh, [0.05 50]); ylim(axPh, [-290 10]);
yticks(axPh, -270:45:0);
xlabel(axPh, '频率 (kHz)', 'FontName', fn, 'FontSize', 10);
ylabel(axPh, '相位 (°)', 'FontName', fn, 'FontSize', 10);
set(axPh, 'XScale', 'log', 'FontName', fn, 'FontSize', 9);

% Panel B: Pole-Zero Map zoom
axPZ = axes(fig, 'Position', [0.58 0.14 0.38 0.72]);
hold(axPZ, 'on'); grid(axPZ, 'on'); box(axPZ, 'on');
xline(axPZ, 0, 'Color', cRed, 'LineWidth', 1.2, 'LineStyle', '--', 'HandleVisibility', 'off');
yline(axPZ, 0, 'Color', cGray, 'LineWidth', 0.8, 'HandleVisibility', 'off');
pV_s = pole(op12.Gvd) / (2*pi*1e3);
pC_s = pole(Gvc12) / (2*pi*1e3);
zV_s = zero(op12.Gvd) / (2*pi*1e3); zV_s = zV_s(real(zV_s) > 0);
zC_s = zero(Gvc12) / (2*pi*1e3);    zC_s = zC_s(real(zC_s) > 0);
% Keep dominant poles in view (-12..+5 kHz)
pC_view = pC_s(real(pC_s) > -13);
plot(axPZ, real(pV_s), imag(pV_s), 'x', 'Color', cBlue, 'MarkerSize', 11, 'LineWidth', 2.2, 'DisplayName', 'VMC 极点 (谐振 LC)');
plot(axPZ, real(pC_view), imag(pC_view), 'x', 'Color', cGreen, 'MarkerSize', 10, 'LineWidth', 2.2, 'DisplayName', 'CMC 主极点 (已消谐振)');
plot(axPZ, real(zV_s), imag(zV_s), 'o', 'Color', cBlue, 'MarkerSize', 11, 'LineWidth', 2.2, 'DisplayName', 'VMC RHPZ');
plot(axPZ, real(zC_s), imag(zC_s), '+', 'Color', cRed, 'MarkerSize', 12, 'LineWidth', 2.2, 'DisplayName', 'CMC RHPZ (完全重合)');
text(axPZ, 3.02, -0.58, sprintf('+%.2f kHz\n(相差 < 10^{-11} Hz)', real(zC_s)), ...
    'FontName', fn, 'FontSize', 8.5, 'Color', cRed, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(axPZ, -0.8, 1.05, {'VMC 谐振双极点', '(±0.64 kHz)'}, 'FontName', fn, 'FontSize', 8.2, 'Color', cBlue, 'HorizontalAlignment', 'center');
xlim(axPZ, [-4.5 5.0]); ylim(axPZ, [-1.8 1.8]);
xlabel(axPZ, '实部 σ / 2π (kHz)', 'FontName', fn, 'FontSize', 10);
ylabel(axPZ, '虚部 jω / 2π (kHz)', 'FontName', fn, 'FontSize', 10);
title(axPZ, 'B. S 平面零极点：内环消掉了极点，消不掉 RHPZ', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
set(axPZ, 'FontName', fn, 'FontSize', 9);
legend(axPZ, 'Location', 'northoutside', 'NumColumns', 2, 'FontName', fn, 'FontSize', 8.2, 'Box', 'off');

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04BandwidthWall(outPath, Gvc_base, Gcv_A, Gcv_B, Gcv_C, caseA, caseB, caseC, fn, cBlue, cOrange, cRed, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 515], 'Visible', 'off');
f = logspace(2, 4.3, 900); w = 2*pi*f;
LA12 = Gcv_A * Gvc_base{2}; LB12 = Gcv_B * Gvc_base{2}; LC12 = Gcv_C * Gvc_base{2};
LB9  = Gcv_B * Gvc_base{3}; LC9  = Gcv_C * Gvc_base{3};

% Left stacked Bode
axMag = axes(fig, 'Position', [0.065 0.56 0.43 0.30]);
hold(axMag, 'on'); grid(axMag, 'on'); box(axMag, 'on');
[mA,~] = bode(LA12, w); [mB,~] = bode(LB12, w); [mC,~] = bode(LC12, w); [mC9,~] = bode(LC9, w);
semilogx(axMag, f/1e3, 20*log10(squeeze(mA)), '-', 'Color', cBlue, 'LineWidth', 1.9, 'DisplayName', 'A: 0.6 kHz (12V)');
semilogx(axMag, f/1e3, 20*log10(squeeze(mB)), '-', 'Color', cOrange, 'LineWidth', 1.9, 'DisplayName', 'B: 1.5 kHz (12V)');
semilogx(axMag, f/1e3, 20*log10(squeeze(mC)), '-', 'Color', cRed, 'LineWidth', 1.9, 'DisplayName', 'C: 3.0 kHz (12V)');
semilogx(axMag, f/1e3, 20*log10(squeeze(mC9)), '--', 'Color', cRed, 'LineWidth', 1.5, 'DisplayName', 'C: 9V (失稳)');
yline(axMag, 0, 'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xline(axMag, 3.023, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(axMag, [0.1 15]); ylim(axMag, [-28 32]);
ylabel(axMag, '开环幅值 (dB)', 'FontName', fn, 'FontSize', 10);
set(axMag, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9);
title(axMag, 'A. 硬推外环带宽撞上 RHPZ 墙 (开环 Bode)', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
legend(axMag, 'Location', 'northoutside', 'NumColumns', 2, 'FontName', fn, 'FontSize', 8.2, 'Box', 'off');

axPh = axes(fig, 'Position', [0.065 0.14 0.43 0.36]);
hold(axPh, 'on'); grid(axPh, 'on'); box(axPh, 'on');
[~,pA] = bode(LA12, w); [~,pB] = bode(LB12, w); [~,pC] = bode(LC12, w); [~,pC9] = bode(LC9, w);
pA = squeeze(pA); pB = squeeze(pB); pC = squeeze(pC); pC9 = squeeze(pC9);
if pA(1)  > 0, pA  = pA  - 360; end
if pB(1)  > 0, pB  = pB  - 360; end
if pC(1)  > 0, pC  = pC  - 360; end
if pC9(1) > 0, pC9 = pC9 - 360; end
semilogx(axPh, f/1e3, pA, '-', 'Color', cBlue, 'LineWidth', 1.9);
semilogx(axPh, f/1e3, pB, '-', 'Color', cOrange, 'LineWidth', 1.9);
semilogx(axPh, f/1e3, pC, '-', 'Color', cRed, 'LineWidth', 1.9);
semilogx(axPh, f/1e3, pC9, '--', 'Color', cRed, 'LineWidth', 1.5);
yline(axPh, -180, 'Color', cGray, 'LineStyle', '-.', 'LineWidth', 1.0);
xline(axPh, 3.023, ':', 'Color', cGray, 'LineWidth', 1.1);
xlim(axPh, [0.1 15]); ylim(axPh, [-285 -50]);
yticks(axPh, -270:45:-90);
xlabel(axPh, '频率 (kHz)', 'FontName', fn, 'FontSize', 10);
ylabel(axPh, '开环相位 (°)', 'FontName', fn, 'FontSize', 10);
set(axPh, 'XScale', 'log', 'FontName', fn, 'FontSize', 9);

% Right Nyquist Zoom with Ms=1.6 and Ms=2.0 circles
axNy = axes(fig, 'Position', [0.57 0.14 0.39 0.72]);
hold(axNy, 'on'); grid(axNy, 'on'); box(axNy, 'on'); axis(axNy, 'equal');
th = linspace(0, 2*pi, 360);
plot(axNy, -1 + (1/1.6)*cos(th), (1/1.6)*sin(th), '--', 'Color', cGray, 'LineWidth', 1.2, 'DisplayName', 'M_s = 1.6 健康圆');
plot(axNy, -1 + (1/2.0)*cos(th), (1/2.0)*sin(th), ':', 'Color', cRed, 'LineWidth', 1.2, 'DisplayName', 'M_s = 2.0 警戒圆');
wNy = 2 * pi * logspace(1.5, 4.8, 2000);
plotNyq(axNy, LA12, wNy, '-', cBlue, 1.9, sprintf('A @ 12V (M_s=%.2f)', caseA.v(2).Ms));
plotNyq(axNy, LB12, wNy, '-', cOrange, 1.9, sprintf('B @ 12V (M_s=%.2f)', caseB.v(2).Ms));
plotNyq(axNy, LB9,  wNy, '--', cOrange, 1.6, sprintf('B @ 9V (PM=%.1f°, M_s=%.2f)', caseB.v(3).PM, caseB.v(3).Ms));
plotNyq(axNy, LC12, wNy, '-', cRed, 1.9, sprintf('C @ 12V (M_s=%.2f)', caseC.v(2).Ms));
plotNyq(axNy, LC9,  wNy, '--', cRed, 1.7, 'C @ 9V (包围 −1 点，失稳)');
plot(axNy, -1, 0, 'x', 'Color', 'k', 'MarkerSize', 10, 'LineWidth', 2.2, 'HandleVisibility', 'off');
xlim(axNy, [-2.2 0.35]); ylim(axNy, [-1.5 0.65]);
xlabel(axNy, 'Re[L(jω)]', 'FontName', fn, 'FontSize', 10);
ylabel(axNy, 'Im[L(jω)]', 'FontName', fn, 'FontSize', 10);
title(axNy, 'B. 正频局部轨迹与灵敏度圆', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
set(axNy, 'FontName', fn, 'FontSize', 9);
legend(axNy, 'Location', 'northoutside', 'NumColumns', 2, 'FontName', fn, 'FontSize', 7.8, 'Box', 'off');
text(axNy, -1.0, 0.25, '(−1, 0)', 'FontName', fn, 'FontSize', 8.5, 'HorizontalAlignment', 'center', ...
    'BackgroundColor', [1 1 1 0.85], 'EdgeColor', cBorder, 'Margin', 2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function plotNyq(ax, Lsys, w, ls, col, lw, lbl)
h = squeeze(freqresp(Lsys, w));
plot(ax, real(h), imag(h), ls, 'Color', col, 'LineWidth', lw, 'DisplayName', lbl);
end

function drawFig05FixD(outPath, p, scanB9, caseA, caseA2, caseD, t_ls, fn, cBlue, cGreen, cOrange, cRed, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Case B @ 9 V Load Scan (2.356 A fc=fz vs 2.878 A pole crossing!)
ax1 = nexttile(tl, 1);
hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
yyaxis(ax1, 'left');
plot(ax1, scanB9.io, scanB9.fz/1e3, '-', 'Color', cGreen, 'LineWidth', 2.0, 'DisplayName', 'f_{rhpz} (kHz)');
plot(ax1, scanB9.io, scanB9.fc/1e3, '-', 'Color', cBlue, 'LineWidth', 2.0, 'DisplayName', '外环交越 f_c (kHz)');
ylabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10);
ylim(ax1, [0.8 4.8]);
ax1.YColor = cBlue;
yyaxis(ax1, 'right');
plot(ax1, scanB9.io, scanB9.re_osc, '--', 'Color', cRed, 'LineWidth', 1.9, 'DisplayName', '共轭极点实部 (s^{-1})');
yline(ax1, 0, ':', 'Color', cRed, 'LineWidth', 1.1, 'HandleVisibility', 'off');
ylabel(ax1, '极点实部 Re(p) (s^{-1})', 'FontName', fn, 'FontSize', 10);
ylim(ax1, [-1200 1200]);
ax1.YColor = cRed;
xline(ax1, scanB9.i_eq, ':', 'Color', cGreen, 'LineWidth', 1.3, 'HandleVisibility', 'off');
xline(ax1, scanB9.i_crit, '--', 'Color', cRed, 'LineWidth', 1.3, 'HandleVisibility', 'off');
text(ax1, scanB9.i_eq - 0.02, 920, sprintf('%.3f A\nf_c=f_{rhpz}\n仍稳(PM=%.1f°)', scanB9.i_eq, scanB9.pm_eq), ...
    'FontName', fn, 'FontSize', 7.4, 'Color', cGreen, 'HorizontalAlignment', 'right', ...
    'BackgroundColor', [1 1 1 0.88], 'Margin', 1.5);
text(ax1, scanB9.i_crit - 0.02, -480, sprintf('%.3f A\n极点穿虚轴', scanB9.i_crit), ...
    'FontName', fn, 'FontSize', 7.4, 'Color', cRed, 'HorizontalAlignment', 'right', ...
    'BackgroundColor', [1 1 1 0.88], 'Margin', 1.5);
xlim(ax1, [2.0 3.05]);
xlabel(ax1, '目标总负载电流 I_o (A, 12 Ω || 恒流)', 'FontName', fn, 'FontSize', 10);
title(ax1, 'A. 方案 B @ 9 V 负载扫描：两道边界相隔 0.52 A', 'FontName', fn, 'FontSize', 11.0, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'FontName', fn, 'FontSize', 7.9, 'Box', 'off');

% Panel B: Linearized +1 A load step at Vin = 12 V (A vs A2 vs D)
ax2 = nexttile(tl, 2);
hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
tm = t_ls * 1e3;
plot(ax2, tm, p.Vo + caseA.v(2).y_ls, '-', 'Color', cBlue, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('A: 150\\muH / 100\\muF (跌落 %.0f mV)', caseA.v(2).drop_mV));
plot(ax2, tm, p.Vo + caseA2.v(2).y_ls, '--', 'Color', cOrange, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('A2: 150\\muH / 330\\muF (跌落 %.0f mV)', caseA2.v(2).drop_mV));
plot(ax2, tm, p.Vo + caseD.v(2).y_ls, '-', 'Color', cGreen, 'LineWidth', 2.1, ...
    'DisplayName', sprintf('D: 47\\muH / 100\\muF (跌落 %.0f mV)', caseD.v(2).drop_mV));
yline(ax2, p.Vo, 'Color', cGray, 'LineStyle', '-.', 'LineWidth', 0.8, 'HandleVisibility', 'off');
xlim(ax2, [0 3.0]); ylim(ax2, [22.2 24.35]);
xlabel(ax2, '阶跃后时间 (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 线性化 +1 A 阶跃对比 (12 V)：D 标称交越 3×', 'FontName', fn, 'FontSize', 11.0, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 1, 'FontName', fn, 'FontSize', 8.3, 'Box', 'off');
text(ax2, 1.52, 22.42, sprintf('含铜阻估算 (12 V)：\n• L=150 \\muH: Δi_L ≈ 0.40 A\n• L=47 \\muH:  Δi_L ≈ 1.28 A\n• 换 330 \\muF 容值为原来 3.3×'), ...
    'FontName', fn, 'FontSize', 8.5, 'Color', [40 48 60]/255, ...
    'BackgroundColor', [248 250 252]/255, 'EdgeColor', cBorder, 'Margin', 4);
exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function [T, fz] = boostLoopLoad(Vin, Io, Rinc, L, RL, C, Resr, Gci, Gcv)
q = (Vin + sqrt(Vin^2 - 4*24*RL*Io)) / 48;
I = Io / q;
alpha = Rinc / (Rinc + Resr);
fz = (24*q/I - RL) / (2*pi*L);
A = [-(RL + alpha*Resr*q^2)/L, -alpha*q/L; alpha*q/C, -alpha/(Rinc*C)];
B = [(24 + alpha*Resr*q*I)/L; -alpha*I/C];
P = ss(A, B, [alpha*Resr*q, alpha; 1, 0], [-alpha*Resr*I; 0]);
inner = feedback(P * ss(Gci), 1, 1, 2);
T = inner(1, 1) * ss(Gcv);
end

function fz = getFzLoad(Vin, Io, L, RL)
q = (Vin + sqrt(Vin^2 - 4*24*RL*Io)) / 48;
I = Io / q;
fz = (24*q/I - RL) / (2*pi*L);
end

function mr = maxRealBoostLoad(Vin, Io, Rinc, L, RL, C, Resr, Gci, Gcv)
T = boostLoopLoad(Vin, Io, Rinc, L, RL, C, Resr, Gci, Gcv);
mr = max(real(pole(feedback(T, 1))));
end
