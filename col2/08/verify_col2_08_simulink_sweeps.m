function simRes = verify_col2_08_simulink_sweeps(replotOnly)
%VERIFY_COL2_08_SIMULINK_SWEEPS Execute TRUE frequency-by-frequency sine-injection sweeps
%   in Simulink R2024a with coherent IQ lock-in (sampled IQ projection over nominal whole periods).
%   Pass replotOnly=true to re-export figures from saved part08_simulink_sweeps.mat.

if nargin < 1, replotOnly = false; end
root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

an = load(fullfile(root, 'part08_analytical_data.mat'));
res = an.results;
pb = res.pb;

if replotOnly
    S = load(fullfile(root, 'part08_simulink_sweeps.mat'));
    simRes = S.simRes;
    sw_buck_nom = simRes.sw_buck_nom; sw_buck_small = simRes.sw_buck_small;
    sw_buck_large = simRes.sw_buck_large; sw_buck_12V = simRes.sw_buck_12V;
    sw_buck_light = simRes.sw_buck_light;
    sw_tl_nom_A = simRes.sw_tl_nom_A; sw_tl_nom_B = simRes.sw_tl_nom_B;
    sw_tl_deg_A = simRes.sw_tl_deg_A; sw_tl_deg_B = simRes.sw_tl_deg_B;
    wf_lin = simRes.wf_lin; wf_sat = simRes.wf_sat;
else

mdl1 = 'bss_col2_08_buck_sweep';
mdl2 = 'bss_col2_08_tl431_sweep';
p1 = fullfile(root, [mdl1 '.slx']);
p2 = fullfile(root, [mdl2 '.slx']);
if ~isfile(p1) || ~isfile(p2), build_col2_08_sweep_models(false); end

%% --- PART A: Buck Sine-Injection Sweeps in Simulink R2024a ---
assert(~bdIsLoaded(mdl1), 'Close %s before running.', mdl1);
load_system(p1);
clean1 = onCleanup(@() close_system(mdl1, 0));
mw1 = get_param(mdl1, 'ModelWorkspace');

% First verify exact pre-injection equilibrium (ripple=0, noise=0, 0 <= t < 0.2 ms)
setBuckParams(mw1, pb, 24.0, 3.0, 0.03, 8000, 0, 0, 1e-6);
set_param(mdl1, 'StopTime', '0.5e-3', 'FixedStep', '1e-6');
outEq = sim(mdl1);
pre = outEq.tout < 0.195e-3;
err_vy_eq = max(abs(outEq.vy_log(pre) - pb.Vo));
err_vx_eq = max(abs(outEq.vx_log(pre) - pb.Vo));
err_d_eq  = max(abs(outEq.duty_log(pre) - pb.D0));
fprintf('Buck pre-injection equilibrium check: vy_err=%.2e V, vx_err=%.2e V, d_err=%.2e\n', ...
    err_vy_eq, err_vx_eq, err_d_eq);
assert(err_vy_eq < 1e-10 && err_vx_eq < 1e-10 && err_d_eq < 1e-10, 'Buck not in exact equilibrium!');

% Frequency grid for Buck sweeps (26 frequencies: 200 Hz .. 40 kHz)
f_buck = unique(round([logspace(log10(200), log10(40e3), 24), 2300, 8000]));
ampShaped = @(fk) (fk < 1500)*0.100 + (fk >= 1500 & fk <= 15000)*0.035 + (fk > 15000)*0.060;
ampSmall  = @(fk) 0.0015; % 1.5 mV peak fixed -> buried in 3 mVrms noise!
ampLarge  = @(fk) 0.700;  % 700 mV peak fixed -> hard duty saturation around 8..40 kHz!

fprintf('\n=== Running Buck Frequency-by-Frequency Sine Sweeps (%d pts/sweep) ===\n', numel(f_buck));
sw_buck_nom   = runBuckSweep(mdl1, mw1, pb, 24.0, 3.0, f_buck, ampShaped, 1, 1, 1e-6, '24V/3A 合适幅度 (分段 35-100 mV)');
sw_buck_small = runBuckSweep(mdl1, mw1, pb, 24.0, 3.0, f_buck, ampSmall,  1, 1, 1e-6, '24V/3A 幅度过小 (1.5 mV)');
sw_buck_large = runBuckSweep(mdl1, mw1, pb, 24.0, 3.0, f_buck, ampLarge,  1, 1, 1e-6, '24V/3A 幅度过大 (700 mV)');
sw_buck_12V   = runBuckSweep(mdl1, mw1, pb, 12.0, 3.0, f_buck, ampShaped, 1, 1, 1e-6, '12V/3A 低压输入');
sw_buck_light = runBuckSweep(mdl1, mw1, pb, 24.0, 0.3, f_buck, ampShaped, 1, 1, 1e-6, '24V/0.3A 轻载高 Q');

% Step-size convergence check at 8 kHz (dt = 0.5 us vs 1.0 us, clean ripple=0, noise=0)
[T_1u, ~] = runOneBuckPoint(mdl1, mw1, pb, 24.0, 3.0, 8000, 0.035, 0, 0, 1.0e-6);
[T_05u, ~] = runOneBuckPoint(mdl1, mw1, pb, 24.0, 3.0, 8000, 0.035, 0, 0, 0.5e-6);
dt_mag_diff = abs(20*log10(abs(T_1u)) - 20*log10(abs(T_05u)));
dt_ph_diff  = abs(angle(T_1u/T_05u) * 180/pi);
fprintf('Buck 8 kHz dt check (1.0 us vs 0.5 us): dMag=%.4f dB, dPh=%.4f deg\n', dt_mag_diff, dt_ph_diff);
assert(dt_mag_diff < 0.05 && dt_ph_diff < 0.2, 'Step-size check failed!');

% Capture clean 8 kHz time-domain waveforms for Fig 4B (35 mV linear vs 700 mV saturated, noise=0, ripple=1)
[~, wf_lin] = runOneBuckPoint(mdl1, mw1, pb, 24.0, 3.0, 8000, 0.035, 1, 0, 0.5e-6);
[~, wf_sat] = runOneBuckPoint(mdl1, mw1, pb, 24.0, 3.0, 8000, 0.700, 1, 0, 0.5e-6);
fprintf('8 kHz waveform check: linear d=[%.3f, %.3f] (THD_vy=%.2f%%) | 700mV d=[%.3f, %.3f] (THD_vy=%.1f%%)\n', ...
    min(wf_lin.duty), max(wf_lin.duty), wf_lin.thd_pct, min(wf_sat.duty), max(wf_sat.duty), wf_sat.thd_pct);
assert(min(wf_sat.duty) <= 0.021 && wf_sat.thd_pct > 5.0, '700 mV must visibly saturate duty & distort waveform');

% Accuracy assertion for proper Buck sweep vs analytical T_buck_ideal
T_ref_b = interp1(res.f, res.T_buck_ideal, f_buck);
mag_err_nom = abs(20*log10(abs(sw_buck_nom.T)) - 20*log10(abs(T_ref_b)));
ph_err_nom  = abs(angle(sw_buck_nom.T ./ T_ref_b) * 180/pi);
fprintf('Proper Buck sweep vs analytical max error: dMag=%.2f dB, dPh=%.2f deg\n', max(mag_err_nom), max(ph_err_nom));
assert(max(mag_err_nom) < 0.5 && max(ph_err_nom) < 2.5, 'Proper Buck sweep accuracy check failed!');
clear clean1; % closes mdl1

%% --- PART B: TL431 + Opto Sine-Injection Sweeps in Simulink R2024a ---
assert(~bdIsLoaded(mdl2), 'Close %s before running.', mdl2);
load_system(p2);
clean2 = onCleanup(@() close_system(mdl2, 0));
mw2 = get_param(mdl2, 'ModelWorkspace');

% Verify exact zero equilibrium before injection
setTL431Params(mw2, 1.0, 10e3, 1.0, 0.02, 4000, 1e-6);
set_param(mdl2, 'StopTime', '0.5e-3', 'FixedStep', '1e-6');
outEq2 = sim(mdl2);
pre2 = outEq2.tout < 0.195e-3;
assert(max(abs(outEq2.vy_log(pre2))) < 1e-12 && max(abs(outEq2.vx_log(pre2))) < 1e-12, 'TL431 not in equilibrium!');

% Frequency grid for TL431 sweeps (26 frequencies: 60 Hz .. 25 kHz)
f_tl = unique(round([logspace(log10(60), log10(25e3), 24), 190, 4950]));
fprintf('\n=== Running TL431 + Opto Frequency-by-Frequency Sine Sweeps (%d pts/sweep) ===\n', numel(f_tl));
sw_tl_nom_A = runTL431Sweep(mdl2, mw2, 1.0, 10e3, 1.0, f_tl, 'TL431 标称 · A点(分叉前)');
sw_tl_nom_B = runTL431Sweep(mdl2, mw2, 1.0, 10e3, 2.0, f_tl, 'TL431 标称 · B点(仅38k)');
sw_tl_deg_A = runTL431Sweep(mdl2, mw2, 1.6,  3e3, 1.0, f_tl, 'TL431 劣化 · A点(分叉前)');
sw_tl_deg_B = runTL431Sweep(mdl2, mw2, 1.6,  3e3, 2.0, f_tl, 'TL431 劣化 · B点(仅38k)');

% Accuracy assertions vs analytical Article 06 models
assert(abs(sw_tl_nom_A.PM - res.tl_cases(1).PM_true) < 0.8, 'TL431 nom A PM mismatch');
assert(abs(sw_tl_nom_B.PM - res.tl_cases(1).PM_wrong) < 1.0, 'TL431 nom B PM mismatch');
assert(abs(sw_tl_deg_A.PM - res.tl_cases(2).PM_true) < 0.8, 'TL431 deg A PM mismatch');
assert(abs(sw_tl_deg_B.PM - res.tl_cases(2).PM_wrong) < 1.0, 'TL431 deg B PM mismatch');
assert(sw_tl_deg_A.PM < 26.0 && sw_tl_deg_B.PM > 85.0, 'Degraded TL431 trap contrast failed');
clear clean2; % closes mdl2

%% --- PART C: Save Summary CSV & MAT ---
allSweeps = {sw_buck_nom, sw_buck_small, sw_buck_large, sw_buck_12V, sw_buck_light, ...
             sw_tl_nom_A, sw_tl_nom_B, sw_tl_deg_A, sw_tl_deg_B};
% Preserve all crossings. A single displayed margin is meaningful only after screening.
status = {'full','noisy','clipped','full','full','full','slow_only','full','slow_only'};
summary = cell(numel(allSweeps),8);
crossings = cell(0,5);
for k = 1:numel(allSweeps)
    s0 = allSweeps{k};
    db = 20*log10(abs(s0.T));
    ph = unwrapNegDeg(s0.T);
    ix = find((db(1:end-1)>=0 & db(2:end)<0) | (db(1:end-1)<0 & db(2:end)>=0));
    for ii = ix(:).'
        a = db(ii)/(db(ii)-db(ii+1));
        fc = s0.f(ii)*(s0.f(ii+1)/s0.f(ii))^a;
        pc = ph(ii)+a*(ph(ii+1)-ph(ii));
        direction = 'up';
        if db(ii+1)<db(ii), direction = 'down'; end
        crossings(end+1,:) = {k,status{k},direction,fc,pc}; %#ok<AGROW>
    end
    pmFull = NaN;
    if strcmp(status{k},'full') && numel(ix)==1 && isfinite(s0.PM)
        pmFull = s0.PM;
    end
    gm = s0.GM;
    if ~isfinite(gm) || ~isfinite(pmFull), gm = NaN; end
    summary(k,:) = {k,s0.label,status{k},numel(ix),s0.fc_kHz,s0.PM,pmFull,gm};
end
writecell([{'id','case','status','crossings','last_down_kHz','last_down_phase_plus_180_deg','full_PM_deg','full_GM_dB_in_band'};summary],fullfile(root,'part08_sweep_summary.csv'));
writecell([{'id','status','direction','crossing_Hz','phase_deg'};crossings],fullfile(root,'part08_crossings.csv'));

simRes = struct( ...
    'f_buck', f_buck, 'f_tl', f_tl, ...
    'sw_buck_nom', sw_buck_nom, 'sw_buck_small', sw_buck_small, 'sw_buck_large', sw_buck_large, ...
    'sw_buck_12V', sw_buck_12V, 'sw_buck_light', sw_buck_light, ...
    'sw_tl_nom_A', sw_tl_nom_A, 'sw_tl_nom_B', sw_tl_nom_B, ...
    'sw_tl_deg_A', sw_tl_deg_A, 'sw_tl_deg_B', sw_tl_deg_B, ...
    'wf_lin', wf_lin, 'wf_sat', wf_sat, ...
    'dt_check', struct('dMag_dB', dt_mag_diff, 'dPh_deg', dt_ph_diff), ...
    'sweepCount', numel(allSweeps));
save(fullfile(root, 'part08_simulink_sweeps.mat'), 'simRes', '-v7');
end

%% --- PART D: Export Crisp 250 dpi Publication Figures ---
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 50 148] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig02BuckSweep(fullfile(figDir, 'fig02_buck_sweep_vs_analytic_and_wrong_node.png'), ...
    res, sw_buck_nom, fn, cBlue, cRed, cGreen, cGray, cBorder);
drawFig03TL431Trap(fullfile(figDir, 'fig03_tl431_correct_vs_missed_fast_lane.png'), ...
    res, sw_tl_nom_A, sw_tl_nom_B, sw_tl_deg_A, sw_tl_deg_B, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder);
drawFig04AmplitudeEffects(fullfile(figDir, 'fig04_injection_amplitude_noise_and_clipping.png'), ...
    res, sw_buck_nom, sw_buck_small, sw_buck_large, wf_lin, wf_sat, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder);
drawFig05OperatingPointAndRinj(fullfile(figDir, 'fig05_operating_point_and_rinj_guide.png'), ...
    res, sw_buck_nom, sw_buck_12V, sw_buck_light, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder);
drawFigApp2Accuracy(fullfile(figDir, 'fig_app2_sweep_accuracy_and_thd.png'), ...
    res, sw_buck_nom, sw_buck_small, sw_buck_large, sw_tl_nom_A, fn, cBlue, cRed, cGreen, cOrange, cGray);

fprintf('Saved part08_simulink_sweeps.mat and all publication figures to %s\n', figDir);
end

%% ===== Simulation & IQ Demodulation Helpers =====
function setBuckParams(mw, pb, Vin, Io, A_inj, f_inj, rip_en, noi_en, dt)
Rload = pb.Vo / Io;
D0 = pb.Vo / Vin;
assignin(mw, 'Vin_dc', Vin);
assignin(mw, 'Rload', Rload);
assignin(mw, 'D0', D0);
assignin(mw, 'IL0', Io);
assignin(mw, 'vC0', pb.Vo);
assignin(mw, 'A_inj', A_inj);
assignin(mw, 'f_inj', f_inj);
assignin(mw, 'ripple_en', double(rip_en));
assignin(mw, 'noise_en', double(noi_en));
assignin(mw, 'dt_sim', dt);
end

function [Tval, wf] = runOneBuckPoint(mdl, mw, pb, Vin, Io, fk, A_inj, rip_en, noi_en, dt)
setBuckParams(mw, pb, Vin, Io, A_inj, fk, rip_en, noi_en, dt);
t_inj = 0.2e-3;
t_settle = max(3.5e-3, 4.0 / fk);
nMeas = max(4, ceil(2.5e-3 * fk));
Tcyc = 1 / fk;
t_win_start = t_inj + t_settle;
t_stop = t_win_start + nMeas * Tcyc + 2*dt;
set_param(mdl, 'StopTime', sprintf('%.8g', t_stop), 'FixedStep', sprintf('%.12g', dt));
out = sim(mdl);
t = out.tout; vy = out.vy_log; vx = out.vx_log; duty = out.duty_log;

% Nominal integer-cycle window on a fixed sampling grid [t_win_start, t_win_start + nMeas*Tcyc)
t_end = t_win_start + nMeas * Tcyc;
m = (t >= t_win_start) & (t < t_end - 0.5*dt);
tw = t(m);
vy_ac = vy(m) - mean(vy(m));
vx_ac = vx(m) - mean(vx(m));
ek = exp(-1j * 2 * pi * fk * tw);
Vy = (2 / numel(tw)) * sum(vy_ac .* ek);
Vx = (2 / numel(tw)) * sum(vx_ac .* ek);
Tval = -Vy / Vx;

% Compute THD of vy over harmonics 2..5 (for nonlinearity check)
h_pow = 0;
for h = 2:5
    Vh = (2 / numel(tw)) * sum(vy_ac .* exp(-1j * 2 * pi * h * fk * tw));
    h_pow = h_pow + abs(Vh)^2;
end
thd_pct = 100 * sqrt(h_pow) / max(abs(Vy), 1e-9);

% Save last 3 cycles for waveform inspection
m3 = t >= (t_end - 3*Tcyc) & t <= t_end;
wf = struct('t_ms', (t(m3) - t(find(m3,1)))*1e3, 'vy', vy(m3), 'vx', vx(m3), ...
    'duty', duty(m3), 'Vx_mV', abs(Vx)*1e3, 'Vy_mV', abs(Vy)*1e3, 'thd_pct', thd_pct);
end

function sw = runBuckSweep(mdl, mw, pb, Vin, Io, f_vec, ampFn, rip_en, noi_en, dt, label)
nF = numel(f_vec);
T_arr = zeros(1, nF);
Vx_mV = zeros(1, nF); Vy_mV = zeros(1, nF); thd_arr = zeros(1, nF); dmin = zeros(1, nF);
for k = 1:nF
    fk = f_vec(k);
    [Tk, wf] = runOneBuckPoint(mdl, mw, pb, Vin, Io, fk, ampFn(fk), rip_en, noi_en, dt);
    T_arr(k) = Tk;
    Vx_mV(k) = wf.Vx_mV; Vy_mV(k) = wf.Vy_mV; thd_arr(k) = wf.thd_pct; dmin(k) = min(wf.duty);
end
[fc, pm, gm] = calcSweepMargin(f_vec, T_arr);
sw = struct('label', label, 'f', f_vec, 'T', T_arr, 'Vx_mV', Vx_mV, 'Vy_mV', Vy_mV, ...
    'thd_pct', thd_arr, 'dmin', dmin, 'fc_kHz', fc/1e3, 'PM', pm, 'GM', gm, 'selection', 'last_down');
fprintf('  %-34s | fc=%5.2f kHz | last_down_phase+180=%5.2f deg | GM_raw=%5.2f dB | min(d)=%.3f\n', ...
    label, sw.fc_kHz, sw.PM, sw.GM, min(dmin));
end

function setTL431Params(mw, CTR, fp_opto, inj_mode, A_inj, f_inj, dt)
assignin(mw, 'CTR', CTR);
assignin(mw, 'wp_opto', 2*pi*fp_opto);
assignin(mw, 'inj_mode', double(inj_mode));
assignin(mw, 'A_inj', A_inj);
assignin(mw, 'f_inj', f_inj);
assignin(mw, 'dt_sim', dt);
end

function sw = runTL431Sweep(mdl, mw, CTR, fp_opto, inj_mode, f_vec, label)
nF = numel(f_vec);
T_arr = zeros(1, nF);
dt = 1.0e-6; t_inj = 0.2e-3;
for k = 1:nF
    fk = f_vec(k);
    setTL431Params(mw, CTR, fp_opto, inj_mode, 0.02, fk, dt);
    Tcyc = 1 / fk;
    t_settle = max(4.0e-3, 4.0 / fk);
    nMeas = max(3, ceil(2.0e-3 * fk));
    t_win_start = t_inj + t_settle;
    t_end = t_win_start + nMeas * Tcyc;
    set_param(mdl, 'StopTime', sprintf('%.8g', t_end + 2*dt), 'FixedStep', sprintf('%.12g', dt));
    out = sim(mdl);
    t = out.tout; vy = out.vy_log; vx = out.vx_log;
    m = (t >= t_win_start) & (t < t_end - 0.5*dt);
    tw = t(m);
    ek = exp(-1j * 2 * pi * fk * tw);
    Vy = (2 / numel(tw)) * sum((vy(m) - mean(vy(m))) .* ek);
    Vx = (2 / numel(tw)) * sum((vx(m) - mean(vx(m))) .* ek);
    T_arr(k) = -Vy / Vx;
end
[fc, pm, gm] = calcSweepMargin(f_vec, T_arr);
sw = struct('label', label, 'f', f_vec, 'T', T_arr, 'fc_kHz', fc/1e3, 'PM', pm, 'GM', gm, 'selection', 'last_down');
fprintf('  %-34s | fc=%6.3f kHz | last_down_phase+180=%5.2f deg | GM_raw=%5.2f dB\n', label, sw.fc_kHz, sw.PM, sw.GM);
end

function [fc, pm, gm] = calcSweepMargin(f, T)
mag = abs(T);
ph = unwrap(angle(T)) * 180 / pi;
while ph(1) > 0, ph = ph - 360; end
idx = find(mag(1:end-1) >= 1 & mag(2:end) < 1, 1, 'last');
if isempty(idx)
    fc = NaN; pm = NaN;
else
    fc = 10^interp1(log10(mag(idx:idx+1)), log10(f(idx:idx+1)), 0);
    phc = interp1(log10(f(idx:idx+1)), ph(idx:idx+1), log10(fc));
    pm = 180 + phc;
end
idxg = find(ph(1:end-1) >= -180 & ph(2:end) < -180, 1, 'first');
if isempty(idxg)
    gm = NaN; % No downward phase crossing observed in the scan band
else
    fg = 10^interp1(ph(idxg:idxg+1), log10(f(idxg:idxg+1)), -180);
    mg = 10^interp1(log10(f(idxg:idxg+1)), log10(mag(idxg:idxg+1)), log10(fg));
    gm = -20*log10(mg);
end
end

function ph = unwrapNegDeg(T)
ph = unwrap(angle(T)) * 180 / pi;
while ph(1) > 0, ph = ph - 360; end
end

%% ===== Plotting Helpers =====
function drawFig02BuckSweep(outPath, res, swA, fn, cBlue, cRed, cGreen, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [50 50 1340 620], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图 2   第 01 篇 Buck 扫频对比：正确注入点 (V_o 端) 与分压与求和点之间注入', ...
    'FontName', fn, 'FontSize', 13.0, 'FontWeight', 'bold');

f = res.f;
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(res.T_buck_ideal)), '-', 'Color', cBlue, 'LineWidth', 2.2, ...
    'DisplayName', '理想运放解析 T(s)（f_c = 8.0 kHz, PM = 57.2°）');
semilogx(ax1, swA.f/1e3, 20*log10(abs(swA.T)), 'o', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 5.2, ...
    'DisplayName', sprintf('A 点理想补偿扫频（f_c = %.1f kHz, PM = %.1f°）', swA.fc_kHz, swA.PM));
semilogx(ax1, f/1e3, 20*log10(abs(res.Tv_buck_A)), ':', 'Color', cGray, 'LineWidth', 1.5, 'DisplayName', 'A 点 2 MHz 运放解析（PM 56.8°）');
semilogx(ax1, f/1e3, 20*log10(abs(res.Tv_buck_B)), '--', 'Color', cRed, 'LineWidth', 1.9, ...
    'DisplayName', '误注 B 点 FB 脚解析 T_v（2 MHz 运放，8 kHz 处 |Z_o/Z_i| ≈ 493）');
semilogx(ax1, res.f_sw_B/1e3, 20*log10(abs(res.Tv_B_td)), 's', 'Color', cRed, 'MarkerFaceColor', 'w', 'MarkerSize', 5.5, 'LineWidth', 1.3, ...
    'DisplayName', 'B 点等效线性系统正弦响应');
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xline(ax1, 8.0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax1, 8.8, 22, sprintf('8 kHz 处误读 +53.4 dB\n分压侧 2.06 kΩ，求和端 4.18 Ω'), ...
    'FontName', fn, 'FontSize', 8.4, 'Color', cRed, 'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax1, [0.2 42]); ylim(ax1, [-28 122]); yticks(ax1, -20:20:120);
ylabel(ax1, '电压比幅值 (dB)', 'FontName', fn, 'FontSize', 10.2);
set(ax1, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.3);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
semilogx(ax2, f/1e3, unwrapNegDeg(res.T_buck_ideal), '-', 'Color', cBlue, 'LineWidth', 2.2);
semilogx(ax2, swA.f/1e3, unwrapNegDeg(swA.T), 'o', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 5.2);
semilogx(ax2, f/1e3, unwrapNegDeg(res.Tv_buck_A), ':', 'Color', cGray, 'LineWidth', 1.5);
semilogx(ax2, f/1e3, unwrapNegDeg(res.Tv_buck_B), '--', 'Color', cRed, 'LineWidth', 1.9);
semilogx(ax2, res.f_sw_B/1e3, unwrapNegDeg(res.Tv_B_td), 's', 'Color', cRed, 'MarkerFaceColor', 'w', 'MarkerSize', 5.5, 'LineWidth', 1.3);
yline(ax2, -180, ':', 'Color', cGray, 'LineWidth', 1.1);
xline(ax2, 8.0, ':', 'Color', cGray, 'LineWidth', 1.0);
text(ax2, 8.8, -82, sprintf('A 点理想补偿扫频\nPM = %.1f°（含噪声）', swA.PM), ...
    'FontName', fn, 'FontSize', 8.4, 'Color', cGreen, 'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax2, [0.2 42]); ylim(ax2, [-228 5]); yticks(ax2, -210:30:0);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax2, '相位 ∠(-v_y/v_x) (°)', 'FontName', fn, 'FontSize', 10.2);
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig03TL431Trap(outPath, res, nomA, nomB, degA, degB, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [50 50 1340 620], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图 3   第 06 篇 TL431 + 光耦反激扫频：同一角点，整环 24.9° 与局部读数 88.7°', ...
    'FontName', fn, 'FontSize', 12.8, 'FontWeight', 'bold');

f = res.f;
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(res.tl_cases(1).T_full)), '-', 'Color', cBlue, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('标称整环 · A 点（%.2f kHz，%.1f°）',nomA.fc_kHz,nomA.PM));
semilogx(ax1, nomA.f/1e3, 20*log10(abs(nomA.T)), 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 4.5, 'HandleVisibility', 'off');
semilogx(ax1, f/1e3, 20*log10(abs(res.tl_cases(2).T_full)), '-', 'Color', cRed, 'LineWidth', 2.1, ...
    'DisplayName', sprintf('劣化整环 · A 点（%.2f kHz，%.1f°）',degA.fc_kHz,degA.PM));
semilogx(ax1, degA.f/1e3, 20*log10(abs(degA.T)), 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 4.5, 'HandleVisibility', 'off');
semilogx(ax1, f/1e3, 20*log10(abs(res.tl_cases(1).Tv_wrong)), '--', 'Color', cGreen, 'LineWidth', 1.9, ...
    'DisplayName', '标称局部 · B 点仅 38 kΩ（f_c = 185 Hz, 局部读数 = 88.0°）');
semilogx(ax1, nomB.f/1e3, 20*log10(abs(nomB.T)), 's', 'Color', cGreen, 'MarkerFaceColor', 'w', 'MarkerSize', 5.0, 'LineWidth', 1.2, 'HandleVisibility', 'off');
semilogx(ax1, f/1e3, 20*log10(abs(res.tl_cases(2).Tv_wrong)), '-.', 'Color', cOrange, 'LineWidth', 2.0, ...
    'DisplayName', '劣化局部 · B 点仅 38 kΩ（f_c = 187 Hz, 局部读数 = 88.7°）');
semilogx(ax1, degB.f/1e3, 20*log10(abs(degB.T)), '^', 'Color', cOrange, 'MarkerFaceColor', 'w', 'MarkerSize', 5.0, 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xline(ax1, 0.186, ':', 'Color', cOrange, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xline(ax1, 4.8, ':', 'Color', cRed, 'LineWidth', 1.0, 'HandleVisibility', 'off');
text(ax1, 0.21, -28, sprintf('B 点测到 T_{slow}/(1+T_{fast})\n两组局部穿越均在 185–187 Hz'), ...
    'FontName', fn, 'FontSize', 8.3, 'Color', cOrange, 'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax1, [0.06 25]); ylim(ax1, [-72 58]);
ylabel(ax1, '幅值 (dB)', 'FontName', fn, 'FontSize', 10.2);
set(ax1, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 8.2);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
semilogx(ax2, f/1e3, unwrapNegDeg(res.tl_cases(1).T_full), '-', 'Color', cBlue, 'LineWidth', 2.0);
semilogx(ax2, nomA.f/1e3, unwrapNegDeg(nomA.T), 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 4.5);
semilogx(ax2, f/1e3, unwrapNegDeg(res.tl_cases(2).T_full), '-', 'Color', cRed, 'LineWidth', 2.1);
semilogx(ax2, degA.f/1e3, unwrapNegDeg(degA.T), 'o', 'Color', cRed, 'MarkerFaceColor', cRed, 'MarkerSize', 4.5);
semilogx(ax2, f/1e3, unwrapNegDeg(res.tl_cases(1).Tv_wrong), '--', 'Color', cGreen, 'LineWidth', 1.9);
semilogx(ax2, nomB.f/1e3, unwrapNegDeg(nomB.T), 's', 'Color', cGreen, 'MarkerFaceColor', 'w', 'MarkerSize', 5.0, 'LineWidth', 1.2);
semilogx(ax2, f/1e3, unwrapNegDeg(res.tl_cases(2).Tv_wrong), '-.', 'Color', cOrange, 'LineWidth', 2.0);
semilogx(ax2, degB.f/1e3, unwrapNegDeg(degB.T), '^', 'Color', cOrange, 'MarkerFaceColor', 'w', 'MarkerSize', 5.0, 'LineWidth', 1.2);
yline(ax2, -180, ':', 'Color', cGray, 'LineWidth', 1.1);
xline(ax2, 0.186, ':', 'Color', cOrange, 'LineWidth', 1.0);
xline(ax2, 4.8, ':', 'Color', cRed, 'LineWidth', 1.0);
text(ax2, 0.50, -205, sprintf('劣化整环 PM = 24.9°（红线）\n曲线 = 解析，散点 = Simulink 扫频'), ...
    'FontName', fn, 'FontSize', 8.3, 'Color', cRed, 'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);
xlim(ax2, [0.06 25]); ylim(ax2, [-345 -60]); yticks(ax2, -330:30:-90);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.2);
ylabel(ax2, '相位 (°)', 'FontName', fn, 'FontSize', 10.2);
set(ax2, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig04AmplitudeEffects(outPath, res, swNom, swSmall, swLarge, wfLin, wfSat, fn, cBlue, cRed, cGreen, cOrange, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [40 40 1380 720], 'Visible', 'off');
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图 4   注入幅度窗口：左侧含每通道 3 mV rms 噪声，右侧关闭通道噪声。均叠加 100 kHz 纹波', ...
    'FontName', fn, 'FontSize', 12.4, 'FontWeight', 'bold');

f = res.f;
% Left Top: Bode Magnitude
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, f/1e3, 20*log10(abs(res.T_buck_ideal)), '-', 'Color', cBlue, 'LineWidth', 2.0, 'DisplayName', '解析基准');
semilogx(ax1, swNom.f/1e3, 20*log10(abs(swNom.T)), 'o-', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 4.5, 'LineWidth', 1.2, ...
    'DisplayName', '合适幅度 (35–100 mV)');
semilogx(ax1, swSmall.f/1e3, 20*log10(abs(swSmall.T)), 'x--', 'Color', cOrange, 'MarkerSize', 6.0, 'LineWidth', 1.1, ...
    'DisplayName', '1.5 mV（过零附近散点反复跨线）');
semilogx(ax1, swLarge.f/1e3, 20*log10(abs(swLarge.T)), 's-.', 'Color', cRed, 'MarkerFaceColor', 'w', 'MarkerSize', 4.8, 'LineWidth', 1.3, ...
    'DisplayName', sprintf('幅度过大 (700 mV，削顶压缩 f_c=%.1f kHz)', swLarge.fc_kHz));
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [0.2 42]); ylim(ax1, [-32 32]);
ylabel(ax1, '幅值 (dB)', 'FontName', fn, 'FontSize', 10.0);
text(ax1, 0.28, -4.5, sprintf('1.5 mV 组 | 7975 Hz 和 8000 Hz\n%.2f dB 与 %+.2f dB',20*log10(abs(swSmall.T(swSmall.f==7975))),20*log10(abs(swSmall.T(swSmall.f==8000)))), 'FontName',fn,'FontSize',8.2,'Color',cOrange);
title(ax1, 'A. 不同注入幅度的扫频幅频对比', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'XTickLabel', [], 'FontName', fn, 'FontSize', 8.8);
legend(ax1, 'Location', 'southwest', 'Box', 'on', 'FontSize', 7.8);

% Right Top: 8 kHz Duty Cycle Waveform (Linear 35 mV vs Clipped 700 mV)
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
plot(ax2, wfLin.t_ms, wfLin.duty, '-', 'Color', cGreen, 'LineWidth', 1.9, ...
    'DisplayName', sprintf('35 mV 注入：占空比 %.3f–%.3f（线性）', min(wfLin.duty), max(wfLin.duty)));
plot(ax2, wfSat.t_ms, wfSat.duty, '-', 'Color', cRed, 'LineWidth', 1.8, ...
    'DisplayName', sprintf('700 mV 注入：底部削顶至 0.02（非线性）'));
yline(ax2, 0.02, '--', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax2, [0 max(wfLin.t_ms)]); ylim(ax2, [-0.04 0.74]);
ylabel(ax2, '占空比 d(t)', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'C. 8 kHz 处占空比时域波形（判断是否过驱）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax2, 'XTickLabel', [], 'FontName', fn, 'FontSize', 8.8);
legend(ax2, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8.0);

% Left Bottom: Bode Phase
ax3 = nexttile(tl, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
semilogx(ax3, f/1e3, unwrapNegDeg(res.T_buck_ideal), '-', 'Color', cBlue, 'LineWidth', 2.0);
semilogx(ax3, swNom.f/1e3, unwrapNegDeg(swNom.T), 'o-', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 4.5, 'LineWidth', 1.2);
semilogx(ax3, swSmall.f/1e3, unwrapNegDeg(swSmall.T), 'x--', 'Color', cOrange, 'MarkerSize', 6.0, 'LineWidth', 1.1);
semilogx(ax3, swLarge.f/1e3, unwrapNegDeg(swLarge.T), 's-.', 'Color', cRed, 'MarkerFaceColor', 'w', 'MarkerSize', 4.8, 'LineWidth', 1.3);
yline(ax3, -180, ':', 'Color', cGray, 'LineWidth', 1.0);
xlim(ax3, [0.2 42]); ylim(ax3, [-215 10]); yticks(ax3, -210:30:0);
xlabel(ax3, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax3, '相位 (°)', 'FontName', fn, 'FontSize', 10.0);
title(ax3, 'B. 不同注入幅度的扫频相频对比', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax3, 'XScale', 'log', 'FontName', fn, 'FontSize', 8.8);

% Right Bottom: 8 kHz Output Voltage AC Waveform (Linear vs Distorted)
ax4 = nexttile(tl, 4); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
plot(ax4, wfLin.t_ms, (wfLin.vy - 5.0)*1e3, '-', 'Color', cGreen, 'LineWidth', 1.9, ...
    'DisplayName', sprintf('35 mV 注入：v_y 近似正弦（THD %.1f%%）', wfLin.thd_pct));
plot(ax4, wfSat.t_ms, (wfSat.vy - 5.0)*1e3, '-', 'Color', cRed, 'LineWidth', 1.7, ...
    'DisplayName', sprintf('700 mV 注入：v_y 明显畸变（THD %.1f%%）', wfSat.thd_pct));
xlim(ax4, [0 max(wfLin.t_ms)]); ylim(ax4, [-1100 1100]);
xlabel(ax4, '时间 (ms) [8 kHz 稳态 3 个周期]', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax4, '输出交流分量 v_y − 5 V (mV)', 'FontName', fn, 'FontSize', 10.0);
title(ax4, 'D. 8 kHz 处输出节点波形（示波器直视线性度）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax4, 'FontName', fn, 'FontSize', 8.8);
legend(ax4, 'Location', 'northeast', 'Box', 'on', 'FontSize', 8.0);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig05OperatingPointAndRinj(outPath, res, swNom, sw12, swLight, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [50 50 1360 540], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '图 5   工作点漂移与注入电阻直流压降：一次扫频只代表当前工况', ...
    'FontName', fn, 'FontSize', 12.8, 'FontWeight', 'bold');

% Left: Operating-point Bode Magnitude (with PM labels)
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
f = res.f;
semilogx(ax1, f/1e3, 20*log10(abs(res.ops(1).T)), '-', 'Color', cBlue, 'LineWidth', 2.1, ...
    'DisplayName', sprintf('24 V / 3 A 满载（f_c=%.1f kHz, PM=%.1f°）', swNom.fc_kHz, swNom.PM));
semilogx(ax1, swNom.f/1e3, 20*log10(abs(swNom.T)), 'o', 'Color', cBlue, 'MarkerFaceColor', cBlue, 'MarkerSize', 4.3, 'HandleVisibility', 'off');
semilogx(ax1, f/1e3, 20*log10(abs(res.ops(2).T)), '--', 'Color', cPurple, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('12 V / 3 A 低压（f_c=%.1f kHz, PM=%.1f°）', sw12.fc_kHz, sw12.PM));
semilogx(ax1, sw12.f/1e3, 20*log10(abs(sw12.T)), 's', 'Color', cPurple, 'MarkerFaceColor', 'w', 'MarkerSize', 4.8, 'LineWidth', 1.2, 'HandleVisibility', 'off');
semilogx(ax1, f/1e3, 20*log10(abs(res.ops(3).T)), '-.', 'Color', cRed, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('24 V / 0.3 A 强制 PWM（Q=20.7, PM=%.1f°）', swLight.PM));
semilogx(ax1, swLight.f/1e3, 20*log10(abs(swLight.T)), '^', 'Color', cRed, 'MarkerFaceColor', 'w', 'MarkerSize', 4.8, 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.1, 'HandleVisibility', 'off');
xlim(ax1, [0.2 42]); ylim(ax1, [-28 45]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '电压比幅值 (dB)', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 同一补偿器在三种输入/负载工作点的扫频对比', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'southwest', 'Box', 'on', 'FontSize', 8.2);

% Right: TL431 R_inj DC Output Voltage Shift
ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
rdc = res.rinj_dc;
x = 1:numel(rdc.Rinj);
b = bar(ax2, x, [rdc.dVo_2k2_mV(:), rdc.dVo_1k0_mV(:)], 0.72);
b(1).FaceColor = cBlue; b(2).FaceColor = cOrange;
b(1).DisplayName = sprintf('2.2 kΩ 上拉（支路直流 %.2f mA）', rdc.I_dc_2k2*1e3);
b(2).DisplayName = sprintf('1.0 kΩ 上拉（支路直流 %.2f mA）', rdc.I_dc_1k0*1e3);
yline(ax2, 120, '--', 'Color', cRed, 'LineWidth', 1.1, 'DisplayName', '12 V 的 1% 偏差线 (120 mV)');
for i = 1:numel(x)
    text(ax2, x(i)+0.16, rdc.dVo_1k0_mV(i)*1.16, sprintf('%.0f', rdc.dVo_1k0_mV(i)), ...
        'HorizontalAlignment', 'center', 'FontName', fn, 'FontSize', 8.0, 'Color', cOrange, 'FontWeight', 'bold');
end
set(ax2, 'YScale', 'log', 'XTick', x, 'XTickLabel', arrayfun(@(r) sprintf('%d Ω', r), rdc.Rinj, 'UniformOutput', false), ...
    'FontName', fn, 'FontSize', 9.0);
ylim(ax2, [10 4500]);
xlabel(ax2, 'TL431 分叉前注入电阻 R_{inj}', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax2, '电阻直流压降估算 (mV，对数轴)', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. 仅串电阻，次级未接入，支路电流按固定值估算', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
legend(ax2, 'Location', 'northwest', 'Box', 'on', 'FontSize', 8.2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFigApp2Accuracy(outPath, res, swNom, swSmall, swLarge, swTL, fn, cBlue, cRed, cGreen, cOrange, cGray)
fig = figure('Color', 'w', 'Position', [50 50 1320 480], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '附图 2   逐频正弦扫频误差与通道信号幅度校核', 'FontName', fn, 'FontSize', 12.2, 'FontWeight', 'bold');

T_ref_b = interp1(res.f, res.T_buck_ideal, swNom.f);
e_mag_nom = 20*log10(abs(swNom.T)) - 20*log10(abs(T_ref_b));
e_ph_nom  = angle(swNom.T ./ T_ref_b) * 180/pi;
T_ref_t = interp1(res.f, res.tl_cases(1).T_full, swTL.f);
e_mag_tl = 20*log10(abs(swTL.T)) - 20*log10(abs(T_ref_t));

ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
semilogx(ax1, swNom.f/1e3, e_mag_nom, 'o-', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 4.5, 'LineWidth', 1.4, 'DisplayName', 'Buck 合适幅度 Δ幅值 (dB)');
semilogx(ax1, swNom.f/1e3, e_ph_nom,  's--', 'Color', cBlue, 'MarkerFaceColor', 'w', 'MarkerSize', 4.5, 'LineWidth', 1.3, 'DisplayName', 'Buck 合适幅度 Δ相位 (°)');
semilogx(ax1, swTL.f/1e3,  e_mag_tl,  '^-', 'Color', cOrange, 'MarkerFaceColor', cOrange, 'MarkerSize', 4.5, 'LineWidth', 1.3, 'DisplayName', 'TL431 A点 Δ幅值 (dB)');
yline(ax1, 0, ':', 'Color', cGray, 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim(ax1, [0.06 42]); ylim(ax1, [-1.5 1.5]);
xlabel(ax1, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax1, '扫频偏差 (dB 或 °)', 'FontName', fn, 'FontSize', 10.0);
title(ax1, 'A. 正确注入点扫频值与解析传函残差', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax1, 'XScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax1, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 7.8);

ax2 = nexttile(tl, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
loglog(ax2, swNom.f/1e3, swNom.Vx_mV, 'o-', 'Color', cGreen, 'MarkerFaceColor', cGreen, 'MarkerSize', 4.3, 'LineWidth', 1.4, 'DisplayName', '合适幅度 |V_x| (mV)');
loglog(ax2, swNom.f/1e3, swNom.Vy_mV, 's--', 'Color', cBlue, 'MarkerFaceColor', 'w', 'MarkerSize', 4.3, 'LineWidth', 1.3, 'DisplayName', '合适幅度 |V_y| (mV)');
loglog(ax2, swSmall.f/1e3, swSmall.Vx_mV, 'x:', 'Color', cOrange, 'MarkerSize', 5.5, 'LineWidth', 1.2, 'DisplayName', '1.5 mV 激励 |V_x| (mV)');
loglog(ax2, swSmall.f/1e3, swSmall.Vy_mV, '^:', 'Color', cRed, 'MarkerSize', 4.5, 'LineWidth', 1.2, 'DisplayName', '1.5 mV 激励 |V_y| (mV)');
xlim(ax2, [0.2 42]); ylim(ax2, [0.025 200]);
xlabel(ax2, '频率 (kHz)', 'FontName', fn, 'FontSize', 10.0);
ylabel(ax2, '基波峰值 (mV)', 'FontName', fn, 'FontSize', 10.0);
title(ax2, 'B. 比较两路基波幅度，观察弱信号端', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
set(ax2, 'XScale', 'log', 'YScale', 'log', 'FontName', fn, 'FontSize', 9.0);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 2, 'Box', 'off', 'FontSize', 7.6);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
