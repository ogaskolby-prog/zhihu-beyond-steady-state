function results = verify_buck_esr_stability()
%VERIFY_BUCK_ESR_STABILITY Analytical model, RC realization, ESR sweep, and figures
%   Column 2 Article 01: VMC CCM Buck low-ESR ceramic capacitor instability.
%   Generates figures fig01..fig05 (250 dpi PNG) and saves part01_analytical_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir)
    mkdir(figDir);
end

%% 1. Locked Power-Stage Parameters
p = struct();
p.Vin = 24.0;
p.Vo = 5.0;
p.Io = 3.0;
p.Rload = p.Vo / p.Io;              % 1.6667 Ohm
p.L = 47e-6;                        % 47 uH
p.C = 100e-6;                       % 100 uF effective capacitance
p.fsw = 100e3;                      % 100 kHz
p.Tsw = 1 / p.fsw;                  % 10 us
p.D = p.Vo / p.Vin;                 % 0.208333
p.dIL = (p.Vin - p.Vo) * p.D / (p.L * p.fsw); % 0.842199 App
p.Vm = 1.0;                         % Normalized PWM ramp amplitude (Gpwm = 1)
p.Resr_old = 0.300;                 % 300 mOhm electrolytic
p.Resr_new = 0.005;                 % 5 mOhm MLCC
p.fc_target = 8.0e3;                % 8 kHz target crossover

% Theoretical steady-state output voltage ripple estimates (actual D = 5/24)
p.dv_esr_old = p.dIL * p.Resr_old;                    % 252.66 mVpp (textbook, ESR << Rload)
p.dv_esr_old_par = p.dIL * (p.Resr_old * p.Rload / (p.Resr_old + p.Rload)); % 214.12 mVpp (ESR||Rload high-freq approx)
p.dv_cap_old = p.dIL / (8 * p.C * p.fsw);             % 10.53 mVpp
p.dv_tri_old = estimateTriangularRipple(p.dIL, p.C, p.Tsw, p.D, p.Resr_old);
p.dv_per_old = calcExactPeriodicRipple(p, p.Resr_old); % exact 2-segment LC+ESR+Rload periodic steady state

p.dv_esr_new = p.dIL * p.Resr_new;                    % 4.21 mVpp
p.dv_esr_new_par = p.dIL * (p.Resr_new * p.Rload / (p.Resr_new + p.Rload));
p.dv_cap_new = p.dIL / (8 * p.C * p.fsw);             % 10.53 mVpp
p.dv_tri_new = estimateTriangularRipple(p.dIL, p.C, p.Tsw, p.D, p.Resr_new); % ~11.17 mVpp (actual D = 5/24)
p.dv_per_new = calcExactPeriodicRipple(p, p.Resr_new); % exact ~11.14 mVpp

assert(abs(p.dv_per_old*1e3 - 214.24) < 0.5, 'Exact periodic ripple A mismatch: %.2f mVpp', p.dv_per_old*1e3);
assert(abs(p.dv_per_new*1e3 - 11.14) < 0.3, 'Exact periodic ripple C mismatch: %.2f mVpp', p.dv_per_new*1e3);

%% 2. Control-to-Output Plant Models (Ideal DCR = 0 baseline)
s = tf('s');
makeGvd = @(Resr) p.Vin * (1 + s * p.C * Resr) / ...
    (p.L * p.C * (1 + Resr / p.Rload) * s^2 + (p.L / p.Rload + p.C * Resr) * s + 1);

Gvd_old = makeGvd(p.Resr_old);
Gvd_new = makeGvd(p.Resr_new);

% Verify exact state-space model matches Gvd(s)
for resr_chk = [p.Resr_old, p.Resr_new]
    alpha = p.Rload / (p.Rload + resr_chk);
    Ap = [-alpha * resr_chk / p.L, -alpha / p.L; ...
           alpha / p.C,            -alpha / (p.Rload * p.C)];
    Bp = [1 / p.L; 0] * p.Vin;
    Cp = [alpha * resr_chk, alpha];
    Gss = tf(ss(Ap, Bp, Cp, 0));
    Gref = makeGvd(resr_chk);
    wchk = 2 * pi * logspace(1, 5.5, 200);
    diff_rel = max(abs(squeeze(freqresp(Gss, wchk)) - squeeze(freqresp(Gref, wchk))) ./ ...
        abs(squeeze(freqresp(Gref, wchk))));
    assert(diff_rel < 1e-11, 'State-space plant does not match Gvd(s)!');
end

% Plant characteristics
f0_old = 1 / (2 * pi * sqrt(p.L * p.C * (1 + p.Resr_old / p.Rload)));
fesr_old = 1 / (2 * pi * p.C * p.Resr_old);
[~, zeta_old] = damp(Gvd_old);
Q_old = 1 / (2 * zeta_old(1));

f0_new = 1 / (2 * pi * sqrt(p.L * p.C * (1 + p.Resr_new / p.Rload)));
fesr_new = 1 / (2 * pi * p.C * p.Resr_new);
[~, zeta_new] = damp(Gvd_new);
Q_new = 1 / (2 * zeta_new(1));

fr_old_8k = evalfr(Gvd_old, 1j * 2 * pi * p.fc_target);
fr_new_8k = evalfr(Gvd_new, 1j * 2 * pi * p.fc_target);
mag_old_8k_dB = 20 * log10(abs(fr_old_8k));
mag_new_8k_dB = 20 * log10(abs(fr_new_8k));
ph_old_8k_deg = unwrapPhaseDeg(fr_old_8k);
ph_new_8k_deg = unwrapPhaseDeg(fr_new_8k);
dph_8k_deg = ph_new_8k_deg - ph_old_8k_deg;

% Also compute DCR sensitivity note (RL = 30 mOhm)
RL_note = 0.030;
Gvd_old_rl = p.Vin * (1 + s * p.C * p.Resr_old) / ...
    (p.L * p.C * (1 + p.Resr_old / p.Rload) * s^2 + ...
     (p.L / p.Rload + p.C * (RL_note + p.Resr_old + RL_note * p.Resr_old / p.Rload)) * s + ...
     (1 + RL_note / p.Rload));
Gvd_new_rl = p.Vin * (1 + s * p.C * p.Resr_new) / ...
    (p.L * p.C * (1 + p.Resr_new / p.Rload) * s^2 + ...
     (p.L / p.Rload + p.C * (RL_note + p.Resr_new + RL_note * p.Resr_new / p.Rload)) * s + ...
     (1 + RL_note / p.Rload));
[~, zeta_old_rl] = damp(Gvd_old_rl);
[~, zeta_new_rl] = damp(Gvd_new_rl);
Q_old_rl = 1 / (2 * zeta_old_rl(1));
Q_new_rl = 1 / (2 * zeta_new_rl(1));

%% 3. Compensator Designs (Continuous + Inverting Op-Amp RC Realization)
% Type II: tuned at 300 mOhm for fc = 8.0 kHz
fz_II = 1.0e3;
fp_II = 50.0e3;
Gc2_unit = (1 + s / (2 * pi * fz_II)) / (s * (1 + s / (2 * pi * fp_II)));
K2 = 1 / abs(evalfr(Gvd_old * Gc2_unit, 1j * 2 * pi * p.fc_target));
Gc2 = K2 * Gc2_unit;

% Physical RC for Type II (R1 = 10 kOhm)
R1 = 10e3;
wz_II = 2 * pi * fz_II;
wp_II = 2 * pi * fp_II;
Csum_II = 1 / (K2 * R1);
C2_II = Csum_II * wz_II / wp_II;
C1_II = Csum_II - C2_II;
R2_II = 1 / (wz_II * C1_II);
Gc2_rc = (1 + s * R2_II * C1_II) / ...
    (s * R1 * (C1_II + C2_II) * (1 + s * R2_II * C1_II * C2_II / (C1_II + C2_II)));

% Verify Type II RC matches Gc2 (unrounded & rounded table values)
w_test = 2 * pi * logspace(1, 5.5, 300);
err_rc2 = max(abs(squeeze(freqresp(Gc2_rc, w_test)) - squeeze(freqresp(Gc2, w_test))) ./ ...
    abs(squeeze(freqresp(Gc2, w_test))));
assert(err_rc2 < 1e-12, 'Type II RC realization error too large: %.2e', err_rc2);
R2_II_rnd = 3.149e3; C1_II_rnd = 50.54e-9; C2_II_rnd = 1.03e-9;
Gc2_rnd = (1 + s * R2_II_rnd * C1_II_rnd) / ...
    (s * R1 * (C1_II_rnd + C2_II_rnd) * (1 + s * R2_II_rnd * C1_II_rnd * C2_II_rnd / (C1_II_rnd + C2_II_rnd)));
err_rc2_rnd = max(abs(squeeze(freqresp(Gc2_rnd, w_test)) - squeeze(freqresp(Gc2, w_test))) ./ ...
    abs(squeeze(freqresp(Gc2, w_test))));

% Type III: tuned at 5 mOhm for fc = 8.0 kHz (fz1=1.50 kHz, fz2=1.85 kHz, fp1=fp2=50 kHz)
fz1_III = 1.50e3;
fz2_III = 1.85e3;
fp1_III = 50.0e3;
fp2_III = 50.0e3;
Gc3_unit = (1 + s / (2 * pi * fz1_III)) * (1 + s / (2 * pi * fz2_III)) / ...
    (s * (1 + s / (2 * pi * fp1_III)) * (1 + s / (2 * pi * fp2_III)));
K3 = 1 / abs(evalfr(Gvd_new * Gc3_unit, 1j * 2 * pi * p.fc_target));
Gc3 = K3 * Gc3_unit;

% Physical RC for Type III (R1 = 10 kOhm)
wz1_III = 2 * pi * fz1_III;
wz2_III = 2 * pi * fz2_III;
wp1_III = 2 * pi * fp1_III;
wp2_III = 2 * pi * fp2_III;
Csum_III = 1 / (K3 * R1);
C2_III = Csum_III * wz1_III / wp1_III;
C1_III = Csum_III - C2_III;
R2_III = 1 / (wz1_III * C1_III);
R3_III = R1 / (wp2_III / wz2_III - 1);
C3_III = 1 / (wp2_III * R3_III);
Gc3_rc = (1 + s * R2_III * C1_III) * (1 + s * (R1 + R3_III) * C3_III) / ...
    (s * R1 * (C1_III + C2_III) * ...
     (1 + s * R2_III * C1_III * C2_III / (C1_III + C2_III)) * ...
     (1 + s * R3_III * C3_III));

% Verify Type III RC matches Gc3 (unrounded & rounded table values)
err_rc3 = max(abs(squeeze(freqresp(Gc3_rc, w_test)) - squeeze(freqresp(Gc3, w_test))) ./ ...
    abs(squeeze(freqresp(Gc3, w_test))));
assert(err_rc3 < 1e-12, 'Type III RC realization error too large: %.2e', err_rc3);
R2_III_rnd = 1.073e3; R3_III_rnd = 384.22;
C1_III_rnd = 98.85e-9; C2_III_rnd = 3.06e-9; C3_III_rnd = 8.28e-9;
Gc3_rnd = (1 + s * R2_III_rnd * C1_III_rnd) * (1 + s * (R1 + R3_III_rnd) * C3_III_rnd) / ...
    (s * R1 * (C1_III_rnd + C2_III_rnd) * ...
     (1 + s * R2_III_rnd * C1_III_rnd * C2_III_rnd / (C1_III_rnd + C2_III_rnd)) * ...
     (1 + s * R3_III_rnd * C3_III_rnd));
err_rc3_rnd = max(abs(squeeze(freqresp(Gc3_rnd, w_test)) - squeeze(freqresp(Gc3, w_test))) ./ ...
    abs(squeeze(freqresp(Gc3, w_test))));

% Type III exact phase breakdown at fc = 8.0 kHz
ph_z_lead_8k = atand(p.fc_target / fz1_III) + atand(p.fc_target / fz2_III);
ph_p_lag_8k  = -90 - atand(p.fc_target / fp1_III) - atand(p.fc_target / fp2_III);
ph_gc3_8k    = ph_z_lead_8k + ph_p_lag_8k;

%% 4. Closed-Loop Metrics for Cases A, B, C (and Bonus Case D: 300 mOhm + Type III)
prevWarn = warning('off', 'Control:analysis:MarginUnstable');
cleanupWarn = onCleanup(@() warning(prevWarn));

caseA = analyzeLoop(Gvd_old, Gc2, 'Case A: 300 mOhm + Type II');
caseB = analyzeLoop(Gvd_new, Gc2, 'Case B: 5 mOhm + orig Type II');
caseC = analyzeLoop(Gvd_new, Gc3, 'Case C: 5 mOhm + Type III');
caseD = analyzeLoop(Gvd_old, Gc3, 'Case D: 300 mOhm + Type III');

% Verify headline locked metrics
assert(abs(caseA.PM - 52.90) < 0.05, 'Case A PM mismatch: %.2f', caseA.PM);
assert(abs(caseB.PM - (-5.57)) < 0.05, 'Case B PM mismatch: %.2f', caseB.PM);
assert(abs(caseC.PM - 57.15) < 0.05, 'Case C PM mismatch: %.2f', caseC.PM);
assert(caseA.stable && ~caseB.stable && caseC.stable && caseD.stable, ...
    'Expected stability flags (A=1, B=0, C=1, D=1) failed!');
assert(caseA.numCrossings == 1 && caseB.numCrossings == 1 && caseC.numCrossings == 1, ...
    'Expected single crossover in nominal cases A, B, C.');

% Also check Type II/III under RL = 30 mOhm
caseB_rl = analyzeLoop(Gvd_new_rl, Gc2, 'Case B (DCR=30 mOhm)');
caseC_rl = analyzeLoop(Gvd_new_rl, Gc3, 'Case C (DCR=30 mOhm)');

% Dual-capacitor parallel admittance: 100 uF/300 mOhm || 100 uF/5 mOhm
Y_par = 1/p.Rload + (s*p.C)/(1 + s*p.C*p.Resr_old) + (s*p.C)/(1 + s*p.C*p.Resr_new);
Z_par = minreal(1 / Y_par);
Gvd_par = minreal(p.Vin * Z_par / (s*p.L + Z_par));
caseParII  = analyzeLoop(Gvd_par, Gc2, 'Par: 100u(300m)||100u(5m)+II');
caseParIII = analyzeLoop(Gvd_par, Gc3, 'Par: 100u(300m)||100u(5m)+III');
assert(abs(caseParII.PM - 11.29) < 0.25, 'Parallel + Type II PM mismatch: %.2f', caseParII.PM);
assert(abs(caseParIII.PM - 71.03) < 0.25, 'Parallel + Type III PM mismatch: %.2f', caseParIII.PM);

%% 5. ESR Sweep: 1 mOhm to 300 mOhm
esr_vec = logspace(log10(0.001), log10(0.300), 300);
pm_II = zeros(size(esr_vec));
fc_II = zeros(size(esr_vec));
maxRe_II = zeros(size(esr_vec));
pm_III = zeros(size(esr_vec));
fc_III = zeros(size(esr_vec));
maxRe_III = zeros(size(esr_vec));
Ms_III = zeros(size(esr_vec));

for i = 1:numel(esr_vec)
    Gi = makeGvd(esr_vec(i));
    L2 = Gi * Gc2;
    [~, pm_II(i), ~, wcp2] = margin(L2);
    fc_II(i) = wcp2 / (2 * pi);
    maxRe_II(i) = max(real(pole(feedback(L2, 1))));

    L3 = Gi * Gc3;
    [~, pm_III(i), ~, wcp3] = margin(L3);
    fc_III(i) = wcp3 / (2 * pi);
    maxRe_III(i) = max(real(pole(feedback(L3, 1))));
    Ms_III(i) = getPeakGain(feedback(1, L3));
end

esr_crit0 = interp1(pm_II, esr_vec, 0);
esr_crit45 = interp1(pm_II, esr_vec, 45);
fesr_crit0 = 1 / (2 * pi * p.C * esr_crit0);
fesr_crit45 = 1 / (2 * pi * p.C * esr_crit45);

assert(all(maxRe_III < 0), 'Type III should remain stable across 1..300 mOhm!');
assert(esr_crit0 > 0.020 && esr_crit0 < 0.032, 'Unexpected critical ESR boundary.');
assert(esr_crit45 > 0.220 && esr_crit45 < 0.260, 'Unexpected 45 deg ESR boundary.');

%% 6. Averaged Load-Step (3 A -> 4 A) Analytical Check
% Output impedance Zout(s) = -Vo(s)/Idist(s) open-loop & closed-loop
makeZoutOL = @(Resr) makeZoutFunc(p, Resr, s);
Zol_old = makeZoutOL(p.Resr_old);
Zol_new = makeZoutOL(p.Resr_new);

Zcl_A = Zol_old / (1 + Gvd_old * Gc2);
Zcl_B = Zol_new / (1 + Gvd_new * Gc2);
Zcl_C = Zol_new / (1 + Gvd_new * Gc3);

t_avg = linspace(0, 2.5e-3, 5001)';
dv_A = -step(Zcl_A, t_avg); % +1 A load step => negative dv_o
dv_B = -step(Zcl_B, t_avg);
dv_C = -step(Zcl_C, t_avg);

undershoot_A_mV = -min(dv_A) * 1e3;
undershoot_C_mV = -min(dv_C) * 1e3;
dv_inst_A_mV = 1.0 * (p.Resr_old * p.Rload / (p.Resr_old + p.Rload)) * 1e3; % 254.24 mV
dv_inst_C_mV = 1.0 * (p.Resr_new * p.Rload / (p.Resr_new + p.Rload)) * 1e3; % 4.99 mV
settle_A_ms = calcSettleTimeMs(t_avg, dv_A, 0.010); % +-10 mV band
settle_C_ms = calcSettleTimeMs(t_avg, dv_C, 0.010);

%% 7. Package Results Struct & Save MAT
results = struct();
results.p = p;
results.plant = struct('f0_old', f0_old, 'fesr_old', fesr_old, 'Q_old', Q_old, ...
    'f0_new', f0_new, 'fesr_new', fesr_new, 'Q_new', Q_new, ...
    'mag_old_8k_dB', mag_old_8k_dB, 'mag_new_8k_dB', mag_new_8k_dB, ...
    'ph_old_8k_deg', ph_old_8k_deg, 'ph_new_8k_deg', ph_new_8k_deg, ...
    'dph_8k_deg', dph_8k_deg, 'Q_old_rl', Q_old_rl, 'Q_new_rl', Q_new_rl);
results.comp = struct('fz_II', fz_II, 'fp_II', fp_II, 'K2', K2, ...
    'R1', R1, 'R2_II', R2_II, 'C1_II', C1_II, 'C2_II', C2_II, ...
    'err_rc2', err_rc2, 'err_rc2_rnd', err_rc2_rnd, ...
    'fz1_III', fz1_III, 'fz2_III', fz2_III, 'fp1_III', fp1_III, 'fp2_III', fp2_III, ...
    'K3', K3, 'R2_III', R2_III, 'R3_III', R3_III, 'C1_III', C1_III, ...
    'C2_III', C2_III, 'C3_III', C3_III, 'err_rc3', err_rc3, 'err_rc3_rnd', err_rc3_rnd, ...
    'ph_z_lead_8k', ph_z_lead_8k, 'ph_gc3_8k', ph_gc3_8k);
results.caseA = caseA;
results.caseB = caseB;
results.caseC = caseC;
results.caseD = caseD;
results.caseB_rl = caseB_rl;
results.caseC_rl = caseC_rl;
results.caseParII = caseParII;
results.caseParIII = caseParIII;
results.sweep = struct('esr_vec', esr_vec, 'pm_II', pm_II, 'fc_II', fc_II, ...
    'maxRe_II', maxRe_II, 'pm_III', pm_III, 'fc_III', fc_III, ...
    'maxRe_III', maxRe_III, 'Ms_III', Ms_III, ...
    'esr_crit0', esr_crit0, 'fesr_crit0', fesr_crit0, ...
    'esr_crit45', esr_crit45, 'fesr_crit45', fesr_crit45);
results.step_avg = struct('t', t_avg, 'dv_A', dv_A, 'dv_B', dv_B, 'dv_C', dv_C, ...
    'dv_inst_A_mV', dv_inst_A_mV, 'dv_inst_C_mV', dv_inst_C_mV, ...
    'undershoot_A_mV', undershoot_A_mV, 'undershoot_C_mV', undershoot_C_mV, ...
    'settle_A_ms', settle_A_ms, 'settle_C_ms', settle_C_ms);

save(fullfile(root, 'part01_analytical_data.mat'), 'results', 'Gc2', 'Gc3', ...
    'Gvd_old', 'Gvd_new', 'Gvd_par');

%% 8. Print Verified Summary
fprintf('=== Buck VMC Low-ESR Analytical Verification Summary (V2) ===\n');
fprintf('Power stage: Vin=%.0f V, Vo=%.0f V, Io=%.0f A (Rload=%.4f Ohm), L=%.0f uH, C=%.0f uF, fsw=%.0f kHz\n', ...
    p.Vin, p.Vo, p.Io, p.Rload, p.L*1e6, p.C*1e6, p.fsw/1e3);
fprintf('Duty D=%.5f, dI_L=%.4f App\n', p.D, p.dIL);
fprintf('Ripple (300 mOhm): textbook=%.2f mVpp, ESR||Rload=%.2f mVpp, Tri(D=5/24)=%.2f mVpp, ExactPeriodic=%.2f mVpp\n', ...
    p.dv_esr_old*1e3, p.dv_esr_old_par*1e3, p.dv_tri_old*1e3, p.dv_per_old*1e3);
fprintf('Ripple (  5 mOhm): ESR=%.2f mVpp, Cap=%.2f mVpp, Tri(D=5/24)=%.2f mVpp, ExactPeriodic=%.2f mVpp\n', ...
    p.dv_esr_new*1e3, p.dv_cap_new*1e3, p.dv_tri_new*1e3, p.dv_per_new*1e3);
fprintf('Plant 300 mOhm: f0=%.2f kHz, fesr=%.2f kHz, Q=%.2f (DCR=30m: %.2f), |Gvd(8k)|=%.2f dB, ang=%.2f deg\n', ...
    f0_old/1e3, fesr_old/1e3, Q_old, Q_old_rl, mag_old_8k_dB, ph_old_8k_deg);
fprintf('Plant   5 mOhm: f0=%.2f kHz, fesr=%.2f kHz, Q=%.2f (DCR=30m: %.2f), |Gvd(8k)|=%.2f dB, ang=%.2f deg (dph=%.2f deg)\n', ...
    f0_new/1e3, fesr_new/1e3, Q_new, Q_new_rl, mag_new_8k_dB, ph_new_8k_deg, dph_8k_deg);
fprintf('Type II RC (R1=10k): R2=%.3f kOhm, C1=%.2f nF, C2=%.2f nF (exact=%.2e, rounded=%.3f%%)\n', ...
    R2_II/1e3, C1_II*1e9, C2_II*1e9, err_rc2, err_rc2_rnd*100);
fprintf('Type III RC (R1=10k): R2=%.3f kOhm, R3=%.2f Ohm, C1=%.2f nF, C2=%.2f nF, C3=%.2f nF (exact=%.2e, rounded=%.3f%%)\n', ...
    R2_III/1e3, R3_III, C1_III*1e9, C2_III*1e9, C3_III*1e9, err_rc3, err_rc3_rnd*100);
fprintf('Type III @ 8 kHz: double-zero lead = +%.2f deg, net Gc3 phase = +%.2f deg\n', ph_z_lead_8k, ph_gc3_8k);
printCase(caseA);
printCase(caseB);
printCase(caseC);
printCase(caseD);
printCase(caseParII);
printCase(caseParIII);
printCase(caseB_rl);
printCase(caseC_rl);
fprintf('Type II ESR boundaries: PM=45 deg at %.2f mOhm (fesr=%.2f kHz); PM=0 deg at %.2f mOhm (fesr=%.2f kHz)\n', ...
    esr_crit45*1e3, fesr_crit45/1e3, esr_crit0*1e3, fesr_crit0/1e3);
fprintf('Averaged 3A->4A step: Case A inst=%.2f mV, max=%.1f mV (settle=%.3f ms) | Case C inst=%.2f mV, max=%.1f mV (settle=%.3f ms)\n', ...
    dv_inst_A_mV, undershoot_A_mV, settle_A_ms, dv_inst_C_mV, undershoot_C_mV, settle_C_ms);
fprintf('All analytical assertions PASSED.\n');

%% 9. Export Figures 1..5 (250 dpi PNG)
fontName = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [230 126 34] / 255;
cGray   = [95 107 122] / 255;
cLight  = [236 240 245] / 255;
cBorder = [180 190 202] / 255;

drawFig01Architecture(fullfile(figDir, 'fig01_buck_vmc_architecture.png'), ...
    results.comp, fontName, cBlue, cRed, cGreen, cGray, cLight);
drawFig02PlantBode(fullfile(figDir, 'fig02_plant_bode_esr_dual_effect.png'), ...
    Gvd_old, Gvd_new, p, results.plant, fontName, cBlue, cRed, cGray, cBorder);
drawFig03OpenLoopBode(fullfile(figDir, 'fig03_open_loop_bode_three_cases.png'), ...
    Gvd_old*Gc2, Gvd_new*Gc2, Gvd_new*Gc3, caseA, caseB, caseC, ...
    fontName, cBlue, cRed, cGreen, cGray, cBorder);
drawFig04PolesAndSweep(fullfile(figDir, 'fig04_closed_loop_poles_and_esr_sweep.png'), ...
    caseA, caseB, caseC, results.sweep, fontName, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFig05Compensator(fullfile(figDir, 'fig05_compensator_phase_boost_type2_vs_type3.png'), ...
    Gc2, Gc3, results.comp, p.fc_target, fontName, cBlue, cGreen, cGray, cBorder);

fprintf('Saved figures fig01..fig05 to %s\n', figDir);
end

%% ===== Helper Functions =====
function dv_pp = estimateTriangularRipple(dIL, C, Tsw, D, Resr)
%ESTIMATETRIANGULARRIPPLE Output ripple from asymmetric triangular iL (actual D)
%   Injects all AC inductor ripple into series R_ESR-C (ignores Rload shunting).
%   Preserves the exact switching corner at t = D*Tsw.
n1 = 1000; n2 = 3800;
t1 = linspace(0, D * Tsw, n1 + 1);
t2 = linspace(D * Tsw, Tsw, n2 + 1);
t = [t1, t2(2:end)];
ic = [-dIL/2 + (dIL / (D * Tsw)) * t1, ...
       dIL/2 - (dIL / ((1 - D) * Tsw)) * (t2(2:end) - D * Tsw)];
vc = cumtrapz(t, ic) / C;
vc = vc - mean(vc);
vo = vc + ic * Resr;
dv_pp = max(vo) - min(vo);
end

function dv_pp = calcExactPeriodicRipple(p, Resr)
%CALCEXACTPERIODICRIPPLE Exact constant-duty periodic steady-state ripple
%   Solves 2-segment (ON: [0, D*Tsw], OFF: [D*Tsw, Tsw]) LC+ESR+Rload equations
%   via matrix exponentials and evaluates switching edges & interior samples.
a = p.Rload / (p.Rload + Resr);
A = [-a*Resr/p.L, -a/p.L; a/p.C, -a/(p.Rload*p.C)];
b = [1/p.L; 0];
c = [a*Resr, a];
t1 = p.D * p.Tsw;
t2 = (1 - p.D) * p.Tsw;
[E1, g1] = matExpStep(A, b * p.Vin, t1);
[E2, g2] = matExpStep(A, b * 0,     t2);
% Periodic boundary: x(Tsw) = E2*(E1*x0 + g1) + g2 = x0
x0 = (eye(2) - E2 * E1) \ (E2 * g1 + g2);
x1 = E1 * x0 + g1;
v_all = zeros(1, 2002);
idx = 1;
for tau = linspace(0, t1, 501)
    [Et, gt] = matExpStep(A, b * p.Vin, tau);
    v_all(idx) = c * (Et * x0 + gt);
    idx = idx + 1;
end
for tau = linspace(0, t2, 1501)
    [Et, gt] = matExpStep(A, b * 0, tau);
    v_all(idx) = c * (Et * x1 + gt);
    idx = idx + 1;
end
dv_pp = max(v_all) - min(v_all);
end

function [E, g] = matExpStep(A, u, dt)
% Augmented matrix exponential for dx/dt = A*x + u over [0, dt]
M = [A, u; zeros(1, size(A, 2) + 1)];
EM = expm(M * dt);
E = EM(1:2, 1:2);
g = EM(1:2, 3);
end

function Zout = makeZoutFunc(p, Resr, s)
% Open-loop output impedance Zout(s) = -Vo(s)/Idist(s) with DCR = 0
num = p.L * s * (1 + s * p.C * Resr);
den = p.L * p.C * (1 + Resr / p.Rload) * s^2 + (p.L / p.Rload + p.C * Resr) * s + 1;
Zout = num / den;
end

function phDeg = unwrapPhaseDeg(z)
phDeg = rad2deg(angle(z));
if phDeg > 0
    phDeg = phDeg - 360;
end
end

function out = analyzeLoop(Gvd, Gc, label)
Lol = Gvd * Gc;
[gm, pm, wcg, wcp] = margin(Lol);
am = allmargin(Lol);
p_cl = pole(feedback(Lol, 1));
maxRe = max(real(p_cl));
isStable = (maxRe < 0);
if isStable
    Ms = getPeakGain(feedback(1, Lol));
else
    Ms = NaN;
end
out = struct('label', label, 'fc', wcp / (2 * pi), 'fg', wcg / (2 * pi), ...
    'PM', pm, 'GM_dB', 20 * log10(gm), 'Ms', Ms, ...
    'Ms_dB', 20 * log10(Ms), 'poles', p_cl, 'maxRe', maxRe, ...
    'stable', isStable, 'numCrossings', numel(am.PMFrequency));
end

function printCase(c)
if isnan(c.Ms)
    msStr = '   N/A (unstable)';
else
    msStr = sprintf('%5.2f (%5.2f dB)', c.Ms, c.Ms_dB);
end
fprintf('%-30s | fc=%6.3f kHz | PM=%6.2f deg | GM=%7.2f dB | Ms=%s | maxRe=%8.1f | stable=%d\n', ...
    c.label, c.fc/1e3, c.PM, c.GM_dB, msStr, c.maxRe, c.stable);
end

function ts_ms = calcSettleTimeMs(t, y, band)
idx = find(abs(y) > band, 1, 'last');
if isempty(idx)
    ts_ms = 0;
elseif idx == numel(t)
    ts_ms = NaN;
else
    ts_ms = t(idx + 1) * 1e3;
end
end

function drawFig01Architecture(outPath, comp, fontName, cBlue, cRed, cGreen, cGray, cLight)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1400 720]);
ax = axes(fig, 'Position', [0.02 0.04 0.96 0.88]);
axis(ax, [0 100 0 56]);
axis(ax, 'off');
hold(ax, 'on');

title(ax, '图1  电压模式 CCM Buck 功率级、ESR 位置与 Type II / Type III 补偿器结构对比', ...
    'FontName', fontName, 'FontSize', 16, 'FontWeight', 'bold', 'Color', [20 28 38]/255);

% Top half: Power stage + VMC feedback loop
boxRect(ax, [3 28 94 25], [248 250 253]/255, [195 205 218]/255, 1.2);
text(ax, 5, 51, 'A. 电压模式控制 (VMC) 同步 CCM Buck 闭环框图  (24 V → 5 V / 3 A, fsw = 100 kHz)', ...
    'FontName', fontName, 'FontSize', 11.5, 'FontWeight', 'bold', 'Color', cBlue);

% Power stage boxes
boxRect(ax, [6 37 11 9], cLight, cBlue, 1.6);
text(ax, 11.5, 42.5, '输入电源', 'FontName', fontName, 'FontSize', 10, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax, 11.5, 39.2, 'Vin = 24 V', 'FontName', fontName, 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'Color', cGray);

boxRect(ax, [22 37 14 9], [255 245 232]/255, [215 128 30]/255, 1.6);
text(ax, 29, 43.3, '同步半桥开关', 'FontName', fontName, 'FontSize', 10, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax, 29, 40.3, '瞬时: v_{sw} = q·Vin (q∈{0,1})', 'FontName', fontName, 'FontSize', 8.0, 'HorizontalAlignment', 'center', 'Color', cGray);
text(ax, 29, 38.2, '周期平均: v_{sw,avg} = d·Vin', 'FontName', fontName, 'FontSize', 8.0, 'HorizontalAlignment', 'center', 'Color', cGray);

boxRect(ax, [41 37 12 9], cLight, cBlue, 1.6);
text(ax, 47, 42.6, '功率电感 L', 'FontName', fontName, 'FontSize', 10, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax, 47, 39.2, '47 μH', 'FontName', fontName, 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'Color', cGray);

% Output node Vo rail -> shunt RC capacitor branch to GND (NOT series with load!)
plot(ax, [53 77], [41.5 41.5], '-', 'Color', cBlue, 'LineWidth', 1.8);
plot(ax, 64.5, 41.5, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 5);
plot(ax, [64.5 64.5], [41.5 39.8], '-', 'Color', cRed, 'LineWidth', 1.6);
% Capacitor plates
plot(ax, [62.9 66.1], [39.8 39.8], '-', 'Color', cRed, 'LineWidth', 2.0);
plot(ax, [62.9 66.1], [39.0 39.0], '-', 'Color', cRed, 'LineWidth', 2.0);
plot(ax, [64.5 64.5], [39.0 38.2], '-', 'Color', cRed, 'LineWidth', 1.6);
% Series ESR resistor to GND
rectangle(ax, 'Position', [63.5 35.8 2.0 2.4], 'FaceColor', [255 238 238]/255, 'EdgeColor', cRed, 'LineWidth', 1.5);
plot(ax, [64.5 64.5], [35.8 34.9], '-', 'Color', cRed, 'LineWidth', 1.6);
plot(ax, [63.1 65.9], [34.9 34.9], '-', 'Color', cRed, 'LineWidth', 1.8);
plot(ax, [63.6 65.4], [34.4 34.4], '-', 'Color', cRed, 'LineWidth', 1.3);
text(ax, 67.0, 39.4, 'C = 100 μF', 'FontName', fontName, 'FontSize', 8.5, 'Color', [30 30 30]/255);
text(ax, 67.0, 37.0, 'ESR: 300→5 mΩ', 'FontName', fontName, 'FontSize', 8.3, 'FontWeight', 'bold', 'Color', cRed);
text(ax, 64.5, 44.3, '对地并联支路 (同时改 Q 与 f_{ESR})', 'FontName', fontName, 'FontSize', 8.2, 'HorizontalAlignment', 'center', 'Color', cRed, 'FontWeight', 'bold');

boxRect(ax, [77 37 16 9], cLight, cBlue, 1.6);
text(ax, 85, 42.6, '阻性负载 + 扰动', 'FontName', fontName, 'FontSize', 10, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax, 85, 39.2, 'R = 1.67 Ω (3 A)', 'FontName', fontName, 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'Color', cGray);

% Forward arrows
arrow2D(ax, [17 41.5], [22 41.5], cBlue);
arrow2D(ax, [36 41.5], [41 41.5], cBlue);
arrow2D(ax, [71.5 41.5], [77 41.5], cBlue);
text(ax, 74.2, 43.3, 'Vo', 'FontName', fontName, 'FontSize', 9.5, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', cBlue);

% Clean feedback path: ONLY from Vo down and underneath straight to error summer (NO spur into PWM!)
plot(ax, 74.2, 41.5, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 5);
plot(ax, [74.2 74.2 16.5 16.5], [41.5 28.4 28.4 30.2], '-', 'Color', cGray, 'LineWidth', 1.4);
arrow2D(ax, [16.5 30.2], [18.5 30.2], cGray);
text(ax, 75.0, 34.5, '采样 Vo', 'FontName', fontName, 'FontSize', 8.6, 'Color', cGray, 'VerticalAlignment', 'middle');

% Vref input arrow into error summer
arrow2D(ax, [10.0 31.6], [18.5 31.6], cGray);
text(ax, 9.6, 31.6, 'Vref = 5 V', 'FontName', fontName, 'FontSize', 8.6, 'Color', cBlue, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');

boxRect(ax, [18.5 29.3 13 4.4], [255 255 255]/255, cGray, 1.4);
text(ax, 25, 31.5, '误差 e = Vref − Vo', 'FontName', fontName, 'FontSize', 9.2, 'HorizontalAlignment', 'center');

arrow2D(ax, [31.5 31.5], [36 31.5], cGray);
boxRect(ax, [36 29.3 17 4.4], [234 246 239]/255, cGreen, 1.6);
text(ax, 44.5, 31.5, '补偿器 Gc(s)', 'FontName', fontName, 'FontSize', 9.6, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', cGreen);

arrow2D(ax, [53 31.5], [58 31.5], cGray);
text(ax, 55.5, 33.1, 'd', 'FontName', fontName, 'FontSize', 9, 'HorizontalAlignment', 'center', 'Color', cGray);

boxRect(ax, [58 29.3 13.5 4.4], [255 245 232]/255, [215 128 30]/255, 1.4);
text(ax, 64.75, 31.5, '100 kHz PWM', 'FontName', fontName, 'FontSize', 9.2, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

% Duty/gate path from PWM up to half-bridge
plot(ax, [60.2 60.2 55.4 55.4 29 29], [33.7 35.1 35.1 35.6 35.6 37.0], '-', 'Color', [215 128 30]/255, 'LineWidth', 1.4);
arrow2D(ax, [29 35.6], [29 37.0], [215 128 30]/255);
text(ax, 42.2, 34.4, '0~1 V 上升锯齿比较 (平均增益 1/Vm = 1)', 'FontName', fontName, 'FontSize', 8.0, 'HorizontalAlignment', 'center', 'Color', [160 95 20]/255);

% Bottom Left: Type II Compensator summary card
boxRect(ax, [3 2.5 44.5 23.0], [255 247 247]/255, cRed, 1.4);
text(ax, 5.2, 23.2, 'B. 原 Type II 补偿器 (1 零点 / 2 极点, 相位提升受限 < 90°)', ...
    'FontName', fontName, 'FontSize', 11, 'FontWeight', 'bold', 'Color', cRed);
drawOpAmpNetwork(ax, 5, 4.6, false, fontName, cRed, cGray);
text(ax, 27.5, 18.8, '传函结构:', 'FontName', fontName, 'FontSize', 9.8, 'FontWeight', 'bold', 'Color', [30 30 30]/255);
text(ax, 27.5, 15.8, sprintf('fz = %.1f kHz,  fp = %.0f kHz', comp.fz_II/1e3, comp.fp_II/1e3), 'FontName', fontName, 'FontSize', 9.5, 'Color', cRed);
text(ax, 27.5, 13.0, sprintf('K2 = %.1f rad/s', comp.K2), 'FontName', fontName, 'FontSize', 9.5, 'Color', cGray);
text(ax, 27.5, 9.8, sprintf('R1 = %.0f kΩ,  R2 = %.2f kΩ', comp.R1/1e3, comp.R2_II/1e3), 'FontName', fontName, 'FontSize', 9.1, 'Color', [40 48 58]/255);
text(ax, 27.5, 7.2, sprintf('C1 = %.2f nF,  C2 = %.2f nF', comp.C1_II*1e9, comp.C2_II*1e9), 'FontName', fontName, 'FontSize', 9.1, 'Color', [40 48 58]/255);
text(ax, 27.5, 4.4, '依赖 300 mΩ ESR 零点 (5.31 kHz) 补相位', 'FontName', fontName, 'FontSize', 8.8, 'FontWeight', 'bold', 'Color', cRed);

% Bottom Right: Type III Compensator summary card
boxRect(ax, [52.5 2.5 44.5 23.0], [242 250 245]/255, cGreen, 1.4);
text(ax, 54.7, 23.2, 'C. 重设计 Type III 补偿器 (2 零点 / 3 极点, 最高约 180° 提升)', ...
    'FontName', fontName, 'FontSize', 11, 'FontWeight', 'bold', 'Color', cGreen);
drawOpAmpNetwork(ax, 54.5, 4.6, true, fontName, cGreen, cGray);
text(ax, 77.0, 18.8, '新增超前支路 R3 + C3:', 'FontName', fontName, 'FontSize', 9.8, 'FontWeight', 'bold', 'Color', cGreen);
text(ax, 77.0, 15.8, sprintf('fz = [%.2f, %.2f] kHz', comp.fz1_III/1e3, comp.fz2_III/1e3), 'FontName', fontName, 'FontSize', 9.5, 'Color', cGreen);
text(ax, 77.0, 13.0, sprintf('fp = [%.0f, %.0f] kHz, K3 = %.1f', comp.fp1_III/1e3, comp.fp2_III/1e3, comp.K3), 'FontName', fontName, 'FontSize', 9.5, 'Color', cGray);
text(ax, 77.0, 9.8, sprintf('R1=%.0fk, R2=%.2fk, R3=%.0f Ω', comp.R1/1e3, comp.R2_III/1e3, comp.R3_III), 'FontName', fontName, 'FontSize', 9.1, 'Color', [40 48 58]/255);
text(ax, 77.0, 7.2, sprintf('C1=%.2f nF, C2=%.2f nF, C3=%.2f nF', comp.C1_III*1e9, comp.C2_III*1e9, comp.C3_III*1e9), 'FontName', fontName, 'FontSize', 8.9, 'Color', [40 48 58]/255);
text(ax, 77.0, 4.4, '不依赖 ESR 零点, 在 1~300 mΩ 全段稳定', 'FontName', fontName, 'FontSize', 8.8, 'FontWeight', 'bold', 'Color', cGreen);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawOpAmpNetwork(ax, x0, y0, isType3, fontName, cAccent, cGray)
% Simplified clean schematic icon of inverting op-amp Type II / Type III
% Input rail + R1
plot(ax, [x0 x0+3.5], [y0+4 y0+4], '-', 'Color', cGray, 'LineWidth', 1.4);
rectangle(ax, 'Position', [x0+3.5 y0+3.1 4.2 1.8], 'FaceColor', 'w', 'EdgeColor', cGray, 'LineWidth', 1.4);
text(ax, x0+5.6, y0+4, 'R1', 'FontName', fontName, 'FontSize', 8, 'HorizontalAlignment', 'center');
plot(ax, [x0+7.7 x0+11.5], [y0+4 y0+4], '-', 'Color', cGray, 'LineWidth', 1.4);

if isType3
    % Parallel R3+C3 branch above R1
    plot(ax, [x0+2.0 x0+2.0 x0+3.3], [y0+4 y0+8.2 y0+8.2], '-', 'Color', cAccent, 'LineWidth', 1.5);
    rectangle(ax, 'Position', [x0+3.3 y0+7.4 3.2 1.6], 'FaceColor', [234 246 239]/255, 'EdgeColor', cAccent, 'LineWidth', 1.4);
    text(ax, x0+4.9, y0+8.2, 'R3', 'FontName', fontName, 'FontSize', 7.5, 'HorizontalAlignment', 'center', 'Color', cAccent);
    plot(ax, [x0+6.5 x0+7.4], [y0+8.2 y0+8.2], '-', 'Color', cAccent, 'LineWidth', 1.5);
    plot(ax, [x0+7.4 x0+7.4], [y0+7.2 y0+9.2], '-', 'Color', cAccent, 'LineWidth', 1.8);
    plot(ax, [x0+8.1 x0+8.1], [y0+7.2 y0+9.2], '-', 'Color', cAccent, 'LineWidth', 1.8);
    plot(ax, [x0+8.1 x0+9.5 x0+9.5], [y0+8.2 y0+8.2 y0+4], '-', 'Color', cAccent, 'LineWidth', 1.5);
    text(ax, x0+7.75, y0+10.0, 'C3', 'FontName', fontName, 'FontSize', 7.5, 'HorizontalAlignment', 'center', 'Color', cAccent);
end

% Op-amp triangle
patch(ax, [x0+11.5 x0+11.5 x0+17.5], [y0+0.8 y0+6.2 y0+3.5], [250 252 255]/255, ...
    'EdgeColor', cGray, 'LineWidth', 1.5);
text(ax, x0+12.3, y0+4.2, '−', 'FontName', fontName, 'FontSize', 10, 'HorizontalAlignment', 'center');
text(ax, x0+12.3, y0+2.1, '+', 'FontName', fontName, 'FontSize', 8.5, 'HorizontalAlignment', 'center');
% Non-inverting reference bias wire + label
plot(ax, [x0+9.2 x0+11.5], [y0+2.1 y0+2.1], '-', 'Color', cGray, 'LineWidth', 1.2);
text(ax, x0+8.9, y0+2.1, 'Vref', 'FontName', fontName, 'FontSize', 7.8, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'Color', [33 102 172]/255);
plot(ax, [x0+17.5 x0+19.8], [y0+3.5 y0+3.5], '-', 'Color', cGray, 'LineWidth', 1.4);

% Feedback branch 1: R2 + C1
plot(ax, [x0+10.4 x0+10.4 x0+12.0], [y0+4 y0+10.4 y0+10.4], '-', 'Color', cGray, 'LineWidth', 1.3);
rectangle(ax, 'Position', [x0+12.0 y0+9.6 3.0 1.6], 'FaceColor', 'w', 'EdgeColor', cGray, 'LineWidth', 1.3);
text(ax, x0+13.5, y0+10.4, 'R2', 'FontName', fontName, 'FontSize', 7.5, 'HorizontalAlignment', 'center');
plot(ax, [x0+15.0 x0+15.8], [y0+10.4 y0+10.4], '-', 'Color', cGray, 'LineWidth', 1.3);
plot(ax, [x0+15.8 x0+15.8], [y0+9.5 y0+11.3], '-', 'Color', cGray, 'LineWidth', 1.6);
plot(ax, [x0+16.5 x0+16.5], [y0+9.5 y0+11.3], '-', 'Color', cGray, 'LineWidth', 1.6);
plot(ax, [x0+16.5 x0+18.6 x0+18.6], [y0+10.4 y0+10.4 y0+3.5], '-', 'Color', cGray, 'LineWidth', 1.3);
text(ax, x0+16.15, y0+12.2, 'C1', 'FontName', fontName, 'FontSize', 7.5, 'HorizontalAlignment', 'center');

% Feedback branch 2: C2
plot(ax, [x0+10.4 x0+10.4 x0+14.1], [y0+10.4 y0+14.2 y0+14.2], '-', 'Color', cGray, 'LineWidth', 1.2);
plot(ax, [x0+14.1 x0+14.1], [y0+13.3 y0+15.1], '-', 'Color', cGray, 'LineWidth', 1.6);
plot(ax, [x0+14.8 x0+14.8], [y0+13.3 y0+15.1], '-', 'Color', cGray, 'LineWidth', 1.6);
plot(ax, [x0+14.8 x0+18.6 x0+18.6], [y0+14.2 y0+14.2 y0+10.4], '-', 'Color', cGray, 'LineWidth', 1.2);
text(ax, x0+14.45, y0+15.9, 'C2', 'FontName', fontName, 'FontSize', 7.5, 'HorizontalAlignment', 'center');

text(ax, x0+1.5, y0+2.5, 'Vo', 'FontName', fontName, 'FontSize', 8.5, 'Color', cGray);
text(ax, x0+18.8, y0+1.9, 'vctrl', 'FontName', fontName, 'FontSize', 8.5, 'Color', cGray);
end

function boxRect(ax, pos, fc, ec, lw)
rectangle(ax, 'Position', pos, 'Curvature', 0.08, 'FaceColor', fc, 'EdgeColor', ec, 'LineWidth', lw);
end

function arrow2D(ax, p1, p2, col)
plot(ax, [p1(1) p2(1)], [p1(2) p2(2)], '-', 'Color', col, 'LineWidth', 1.6);
dx = p2(1) - p1(1);
dy = p2(2) - p1(2);
L = hypot(dx, dy);
if L < 1e-6
    return;
end
ux = dx / L; uy = dy / L;
sz = 0.9;
px = -uy; py = ux;
patch(ax, [p2(1), p2(1)-sz*ux+0.42*sz*px, p2(1)-sz*ux-0.42*sz*px], ...
    [p2(2), p2(2)-sz*uy+0.42*sz*py, p2(2)-sz*uy-0.42*sz*py], col, 'EdgeColor', col);
end

function drawFig02PlantBode(outPath, Gvd_old, Gvd_new, p, pl, fontName, cBlue, cRed, cGray, cBorder)
f = logspace(2, 5.7, 1200);
w = 2 * pi * f;
hOld = squeeze(freqresp(Gvd_old, w));
hNew = squeeze(freqresp(Gvd_new, w));
magOld = 20 * log10(abs(hOld));
magNew = 20 * log10(abs(hNew));
phOld = unwrap(angle(hOld)) * 180 / pi;
phNew = unwrap(angle(hNew)) * 180 / pi;

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1280 780]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图2  ESR 对 Buck 控制到输出传函 Gvd(s) 的双重影响（高频段为平均模型数学外推）', ...
    'FontName', fontName, 'FontSize', 15, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, magOld, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '原电解电容: ESR = 300 mΩ');
hold(ax1, 'on');
semilogx(ax1, f/1e3, magNew, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', '低 ESR MLCC: ESR = 5 mΩ');
xline(ax1, p.fc_target/1e3, '--', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax1, pl.fesr_old/1e3, ':', 'Color', cBlue, 'LineWidth', 1.4, 'HandleVisibility', 'off');
xline(ax1, pl.fesr_new/1e3, ':', 'Color', cRed, 'LineWidth', 1.4, 'HandleVisibility', 'off');
plot(ax1, p.fc_target/1e3, pl.mag_old_8k_dB, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 6, 'HandleVisibility', 'off');
plot(ax1, p.fc_target/1e3, pl.mag_new_8k_dB, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 6, 'HandleVisibility', 'off');

text(ax1, 2.35, 36.8, sprintf('LC 谐振峰升高\nQ: %.2f → %.2f', pl.Q_old, pl.Q_new), ...
    'FontName', fontName, 'FontSize', 10, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 4);
text(ax1, 5.6, 26, sprintf('原 f_{ESR}\n5.31 kHz'), ...
    'FontName', fontName, 'FontSize', 9.5, 'Color', cBlue, 'BackgroundColor', 'w', 'Margin', 2);
text(ax1, 145, 22, sprintf('MLCC f_{ESR}\n318.3 kHz\n(右移 60 倍)'), ...
    'FontName', fontName, 'FontSize', 9.5, 'Color', cRed, 'BackgroundColor', 'w', 'Margin', 2);
text(ax1, 8.6, 1.5, sprintf('fc = 8 kHz\n300 mΩ: %.1f dB\n5 mΩ: %.1f dB', pl.mag_old_8k_dB, pl.mag_new_8k_dB), ...
    'FontName', fontName, 'FontSize', 9.2, 'Color', cGray, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);

ylabel(ax1, '幅值 |Gvd| (dB)', 'FontName', fontName, 'FontSize', 12);
ylim(ax1, [-68 48]);
xlim(ax1, [0.1 500]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.5);

ax2 = nexttile(tl);
semilogx(ax2, f/1e3, phOld, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', 'ESR = 300 mΩ (f_{ESR} = 5.31 kHz)');
hold(ax2, 'on');
semilogx(ax2, f/1e3, phNew, '-', 'Color', cRed, 'LineWidth', 2.2, 'DisplayName', 'ESR = 5 mΩ (f_{ESR} = 318.3 kHz)');
xline(ax2, p.fc_target/1e3, '--', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax2, -180, ':', 'Color', [120 120 120]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(ax2, p.fc_target/1e3, pl.ph_old_8k_deg, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 6, 'HandleVisibility', 'off');
plot(ax2, p.fc_target/1e3, pl.ph_new_8k_deg, 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 6, 'HandleVisibility', 'off');
% Double-headed phase drop arrow at 8 kHz
quiver(ax2, 8.0, pl.ph_old_8k_deg, 0, pl.dph_8k_deg, 0, 'Color', [40 40 40]/255, 'LineWidth', 1.8, 'MaxHeadSize', 0.25, 'HandleVisibility', 'off');
text(ax2, 9.5, -142, sprintf('8 kHz 处相位暴跌\n%.1f° → %.1f°\n(损失 %.1f°)', ...
    pl.ph_old_8k_deg, pl.ph_new_8k_deg, abs(pl.dph_8k_deg)), ...
    'FontName', fontName, 'FontSize', 10, 'FontWeight', 'bold', 'Color', cRed, ...
    'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 4);

xlabel(ax2, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '相位 ∠Gvd (deg)', 'FontName', fontName, 'FontSize', 12);
ylim(ax2, [-200 15]);
xlim(ax2, [0.1 500]);
yticks(ax2, [-180 -135 -90 -45 0]);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax2, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03OpenLoopBode(outPath, LA, LB, LC, caseA, caseB, caseC, fontName, cBlue, cRed, cGreen, cGray, cBorder)
f = logspace(2, 5.5, 1200);
w = 2 * pi * f;
hA = squeeze(freqresp(LA, w));
hB = squeeze(freqresp(LB, w));
hC = squeeze(freqresp(LC, w));
phA = unwrap(angle(hA)) * 180 / pi;
phB = unwrap(angle(hB)) * 180 / pi;
phC = unwrap(angle(hC)) * 180 / pi;

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1280 780]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图3  三种工况开环环路增益 T(s) Bode 图对比（高频段为平均模型数学外推）', ...
    'FontName', fontName, 'FontSize', 15, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, 20*log10(abs(hA)), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('工况 A: 300 mΩ + Type II (fc=%.2f kHz, PM=%.1f°)', caseA.fc/1e3, caseA.PM));
hold(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(hB)), '--', 'Color', cRed, 'LineWidth', 2.4, ...
    'DisplayName', sprintf('工况 B: 5 mΩ + 原 Type II (fc=%.2f kHz, PM=%.1f° 失稳)', caseB.fc/1e3, caseB.PM));
semilogx(ax1, f/1e3, 20*log10(abs(hC)), '-', 'Color', cGreen, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('工况 C: 5 mΩ + Type III (fc=%.2f kHz, PM=%.1f°)', caseC.fc/1e3, caseC.PM));
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
plot(ax1, caseA.fc/1e3, 0, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 6, 'HandleVisibility', 'off');
plot(ax1, caseB.fc/1e3, 0, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 6.5, 'HandleVisibility', 'off');
plot(ax1, caseC.fc/1e3, 0, '^', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 6.5, 'HandleVisibility', 'off');
ylabel(ax1, '开环幅值 |T| (dB)', 'FontName', fontName, 'FontSize', 12);
ylim(ax1, [-85 60]);
xlim(ax1, [0.1 300]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'northeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.2);

ax2 = nexttile(tl);
semilogx(ax2, f/1e3, phA, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', '工况 A: 稳定');
hold(ax2, 'on');
semilogx(ax2, f/1e3, phB, '--', 'Color', cRed, 'LineWidth', 2.4, 'DisplayName', '工况 B: 交越处已低于 −180°');
semilogx(ax2, f/1e3, phC, '-', 'Color', cGreen, 'LineWidth', 2.2, 'DisplayName', '工况 C: 恢复充裕裕度');
yline(ax2, -180, '--', 'Color', [80 80 80]/255, 'LineWidth', 1.3, 'HandleVisibility', 'off');
plot(ax2, caseA.fc/1e3, -180 + caseA.PM, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 6.5, 'HandleVisibility', 'off');
plot(ax2, caseB.fc/1e3, -180 + caseB.PM, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7, 'HandleVisibility', 'off');
plot(ax2, caseC.fc/1e3, -180 + caseC.PM, '^', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 7, 'HandleVisibility', 'off');

text(ax2, 9.5, -120, sprintf('PM_C = +%.1f°\nPM_A = +%.1f°', caseC.PM, caseA.PM), ...
    'FontName', fontName, 'FontSize', 10, 'Color', cGreen, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
text(ax2, 7.6, -218, sprintf('PM_B = %.1f° (GM = %.1f dB)\n交越前相位已跌破 −180°', caseB.PM, caseB.GM_dB), ...
    'FontName', fontName, 'FontSize', 9.8, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);

xlabel(ax2, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '开环相位 ∠T (deg)', 'FontName', fontName, 'FontSize', 12);
ylim(ax2, [-275 0]);
xlim(ax2, [0.1 300]);
yticks(ax2, -270:45:0);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax2, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04PolesAndSweep(outPath, caseA, caseB, caseC, sw, fontName, cBlue, cRed, cGreen, cOrange, ~, cBorder)
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1380 560]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图4  闭环主导极点迁移与 ESR 参数扫描稳定边界 (1 mΩ ~ 300 mΩ)', ...
    'FontName', fontName, 'FontSize', 16, 'FontWeight', 'bold');

% Left: S-plane dominant poles (zoom near imaginary axis)
ax1 = nexttile(tl);
patch(ax1, [0 20 20 0], [-14 14 14 -14], [255 240 240]/255, 'EdgeColor', 'none', 'HandleVisibility', 'off');
hold(ax1, 'on');
xline(ax1, 0, '-', 'Color', [60 60 60]/255, 'LineWidth', 1.4, 'HandleVisibility', 'off');
yline(ax1, 0, ':', 'Color', [160 160 160]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');

% Plot dominant poles with |Im| < 20 kHz
pA = caseA.poles(abs(real(caseA.poles)) < 8e4) / (2*pi*1e3);
pB = caseB.poles(abs(real(caseB.poles)) < 8e4) / (2*pi*1e3);
pC = caseC.poles(abs(real(caseC.poles)) < 8e4) / (2*pi*1e3);
plot(ax1, real(pA), imag(pA), 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 9, ...
    'DisplayName', '工况 A: 300 mΩ + Type II');
plot(ax1, real(pB), imag(pB), 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 9.5, ...
    'DisplayName', '工况 B: 5 mΩ + 原 Type II (右半平面)');
plot(ax1, real(pC), imag(pC), '^', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 9.5, ...
    'DisplayName', '工况 C: 5 mΩ + Type III');

text(ax1, 0.55, 8.2, sprintf('右半平面失稳区\nRe(p) > 0\n(%.2f ± j%.2f kHz)', ...
    max(real(pB)), max(abs(imag(pB)))), 'FontName', fontName, 'FontSize', 9.3, 'Color', cRed, ...
    'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
text(ax1, -9.5, -10.5, '左半平面稳定区', 'FontName', fontName, 'FontSize', 9.8, 'Color', cGreen, 'FontWeight', 'bold');
text(ax1, -4.9, 1.8, sprintf('三组工况负实极点位置接近\n(约 −0.88 kHz，尺度下近乎重合)'), 'FontName', fontName, 'FontSize', 8.2, 'Color', [60 68 78]/255, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 2);

xlabel(ax1, '实部 Re(p) / 2π (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax1, '虚部 Im(p) / 2π (kHz)', 'FontName', fontName, 'FontSize', 12);
title(ax1, 'A. 闭环主导极点位置（右半平面即振荡发散）', 'FontName', fontName, 'FontSize', 12, 'FontWeight', 'bold');
xlim(ax1, [-11 3.5]);
ylim(ax1, [-13 13]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 11);
legend(ax1, 'Location', 'northwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 9.8);

% Right: ESR sweep PM curve for Type II vs Type III
ax2 = nexttile(tl);
semilogx(ax2, sw.esr_vec*1e3, sw.pm_II, '-', 'Color', cRed, 'LineWidth', 2.4, ...
    'DisplayName', '原 Type II 相位裕度');
hold(ax2, 'on');
semilogx(ax2, sw.esr_vec*1e3, sw.pm_III, '-', 'Color', cGreen, 'LineWidth', 2.4, ...
    'DisplayName', '重设计 Type III 相位裕度');
yline(ax2, 0, '--', 'Color', cRed, 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(ax2, 45, '--', 'Color', cOrange, 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax2, sw.esr_crit0*1e3, ':', 'Color', cRed, 'LineWidth', 1.3, 'HandleVisibility', 'off');
xline(ax2, sw.esr_crit45*1e3, ':', 'Color', cOrange, 'LineWidth', 1.3, 'HandleVisibility', 'off');
plot(ax2, 300, caseA.PM, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 7.5, 'HandleVisibility', 'off');
plot(ax2, 5, caseB.PM, 's', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 7.5, 'HandleVisibility', 'off');
plot(ax2, 5, caseC.PM, '^', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 7.5, 'HandleVisibility', 'off');

text(ax2, 1.4, -18, sprintf('PM = 0° 失稳边界\nESR = %.1f mΩ', sw.esr_crit0*1e3), ...
    'FontName', fontName, 'FontSize', 9.3, 'Color', cRed, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);
text(ax2, 40, 31, sprintf('PM = 45° 预警线\nESR = %.1f mΩ', sw.esr_crit45*1e3), ...
    'FontName', fontName, 'FontSize', 9.3, 'Color', [175 95 15]/255, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 3);

xlabel(ax2, '电容 ESR (mΩ)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '相位裕度 PM (deg)', 'FontName', fontName, 'FontSize', 12);
title(ax2, 'B. ESR 参数扫描：原 Type II 越界 vs Type III 全段稳定', 'FontName', fontName, 'FontSize', 12, 'FontWeight', 'bold');
xlim(ax2, [1 320]);
ylim(ax2, [-28 125]);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax2, 'Location', 'northwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05Compensator(outPath, Gc2, Gc3, comp, fc, fontName, cBlue, cGreen, cGray, cBorder)
f = logspace(2, 5.7, 1200);
w = 2 * pi * f;
h2 = squeeze(freqresp(Gc2, w));
h3 = squeeze(freqresp(Gc3, w));
ph2 = unwrap(angle(h2)) * 180 / pi;
ph3 = unwrap(angle(h3)) * 180 / pi;
% Shift by 0 so phase reads from -90 deg (integrator)
ph2_fc = interp1(f, ph2, fc);
ph3_fc = interp1(f, ph3, fc);
boost = ph3_fc - ph2_fc;

fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [80 80 1280 760]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图5  Type II 与 Type III 补偿器频率响应及相位提升能力对比', ...
    'FontName', fontName, 'FontSize', 16, 'FontWeight', 'bold');

ax1 = nexttile(tl);
semilogx(ax1, f/1e3, 20*log10(abs(h2)), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('Type II: fz = %.1f kHz, fp = %.0f kHz', comp.fz_II/1e3, comp.fp_II/1e3));
hold(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(h3)), '-', 'Color', cGreen, 'LineWidth', 2.2, ...
    'DisplayName', sprintf('Type III: fz = [%.2f, %.2f] kHz, fp = [%.0f, %.0f] kHz', ...
    comp.fz1_III/1e3, comp.fz2_III/1e3, comp.fp1_III/1e3, comp.fp2_III/1e3));
xline(ax1, fc/1e3, '--', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
text(ax1, 8.6, 5, 'fc = 8 kHz', 'FontName', fontName, 'FontSize', 9.8, 'Color', cGray);
ylabel(ax1, '补偿器增益 |Gc| (dB)', 'FontName', fontName, 'FontSize', 12);
ylim(ax1, [-35 20]);
xlim(ax1, [0.1 500]);
grid(ax1, 'on');
set(ax1, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax1, 'Location', 'northeast', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.5);

ax2 = nexttile(tl);
semilogx(ax2, f/1e3, ph2, '-', 'Color', cBlue, 'LineWidth', 2.2, 'DisplayName', 'Type II 相位 (最大接近 0°)');
hold(ax2, 'on');
semilogx(ax2, f/1e3, ph3, '-', 'Color', cGreen, 'LineWidth', 2.2, 'DisplayName', 'Type III 相位 (双零点强超前)');
xline(ax2, fc/1e3, '--', 'Color', cGray, 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax2, 0, ':', 'Color', [140 140 140]/255, 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(ax2, fc/1e3, ph2_fc, 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 6.5, 'HandleVisibility', 'off');
plot(ax2, fc/1e3, ph3_fc, '^', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 7, 'HandleVisibility', 'off');
quiver(ax2, fc/1e3, ph2_fc, 0, boost, 0, 'Color', cGreen, 'LineWidth', 1.8, 'MaxHeadSize', 0.25, 'HandleVisibility', 'off');
text(ax2, 9.2, (ph2_fc+ph3_fc)/2 - 4, sprintf('8 kHz 处多补 %.1f°\nType II: %.1f°\nType III: %.1f°', ...
    boost, ph2_fc, ph3_fc), 'FontName', fontName, 'FontSize', 10, 'FontWeight', 'bold', ...
    'Color', cGreen, 'BackgroundColor', 'w', 'EdgeColor', cBorder, 'Margin', 4);

xlabel(ax2, '频率 (kHz)', 'FontName', fontName, 'FontSize', 12);
ylabel(ax2, '补偿器相位 ∠Gc (deg)', 'FontName', fontName, 'FontSize', 12);
ylim(ax2, [-145 75]);
xlim(ax2, [0.1 500]);
yticks(ax2, [-135 -90 -45 0 45]);
grid(ax2, 'on');
set(ax2, 'FontName', fontName, 'FontSize', 11, 'XMinorGrid', 'on');
legend(ax2, 'Location', 'southwest', 'Color', 'w', 'EdgeColor', cBorder, 'FontSize', 10.5);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
