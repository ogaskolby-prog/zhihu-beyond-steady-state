function simRes = verify_col2_03_simulink()
%VERIFY_COL2_03_SIMULINK Column 2 Article 03 Simulink R2024a verification & figures 6..8
%   Runs 19 nonlinear Simulink simulations (open-loop inverse dip, A/B/C/D load steps at
%   Vin=12 V and 9 V, closed-loop ref step inverse dip, and 50/25/10 ns convergence check),
%   checks single-pulse-per-period PWM, exports fig06..fig08 (250 dpi), saves
%   part03_simulink_data.mat, and closes bss_col2_03_boost_rhpz.slx cleanly.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'bss_col2_03_boost_rhpz';
modelPath = fullfile(root, [mdl '.slx']);
if ~isfile(modelPath)
    build_col2_03_boost_rhpz(false);
end
data = load(fullfile(root, 'part03_analytical_data.mat'));
p = data.results.p;
ops_b = data.results.ops_base;
ops_d = data.results.ops_D;

wasLoaded = bdIsLoaded(mdl);
if ~wasLoaded
    load_system(modelPath);
    cleanupMdl = onCleanup(@() close_system(mdl, 0)); %#ok<NASGU>
end
mw = get_param(mdl, 'ModelWorkspace');

% Export clean Simulink model block diagram BEFORE changing parameters
fig06Path = fullfile(figDir, 'fig06_simulink_model_part03.png');
set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fig06Path);
fprintf('Exported %s\n', fig06Path);

runCount = 0;

%% 1. Open-Loop +0.08 Duty Step at Vin = 12 V (avg & 100 kHz sw)
r_ol_avg = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 1, 0, 50e-9, 3.0e-3, 0.08, 0.0, 0.0); runCount = runCount + 1;
r_ol_sw  = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 1, 1, 50e-9, 3.0e-3, 0.08, 0.0, 0.0); runCount = runCount + 1;

% Verify Simulink averaged OL matches ode45 analytical curve (< 1 mV)
t_ol_sim = r_ol_avg.t - 0.5e-3;
mask_ol = t_ol_sim >= 0 & t_ol_sim <= 2.4e-3;
vo_ode = interp1(data.results.ol.t, data.results.ol.vo_nl, t_ol_sim(mask_ol));
ol_match_err_mV = max(abs(r_ol_avg.vo(mask_ol) - vo_ode)) * 1e3;
assert(ol_match_err_mV < 1.0, 'Simulink OL avg vs ode45 mismatch: %.3f mV', ol_match_err_mV);
ol_dip_avg_mV = (min(r_ol_avg.vo(mask_ol)) - p.Vo) * 1e3;
ol_dip_sw_mV  = (min(r_ol_sw.vo(mask_ol))  - p.Vo) * 1e3;
fprintf('OL +0.08 duty step (12V): avg dip=%.2f mV (vs ode45 err=%.3f mV), sw min dip=%.2f mV, sw final=%.2f V\n', ...
    ol_dip_avg_mV, ol_match_err_mV, ol_dip_sw_mV, mean(r_ol_sw.vo(r_ol_sw.t > 2.8e-3)));

%% 2. Closed-Loop +1 A Load Step at Vin = 12 V (A, B, C, D — avg 15.5 ms for exact fixed-band settling)
ls12_A_avg = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 0, 0, 50e-9, 15.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_A_sw  = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_B_avg = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 0, 50e-9, 15.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_B_sw  = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_C_avg = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_C, data.Gci_base, 0, 0, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_C_sw  = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_C, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_D_avg = runSim(mdl, mw, p, ops_d{2}, p.L_D,    p.RL_D,    data.Gcv_D, data.Gci_D,    0, 0, 50e-9, 15.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls12_D_sw  = runSim(mdl, mw, p, ops_d{2}, p.L_D,    p.RL_D,    data.Gcv_D, data.Gci_D,    0, 1, 50e-9, 4.0e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;

%% 3. Closed-Loop +1 A Load Step at Vin = 9 V (Worst-Case Corner: A sw, B avg/sw, C avg/sw)
ls9_A_sw   = runSim(mdl, mw, p, ops_b{3}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls9_B_avg  = runSim(mdl, mw, p, ops_b{3}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 0, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls9_B_sw   = runSim(mdl, mw, p, ops_b{3}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
runSim(mdl, mw, p, ops_b{3}, p.L_base, p.RL_base, data.Gcv_C, data.Gci_base, 0, 0, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
ls9_C_sw   = runSim(mdl, mw, p, ops_b{3}, p.L_base, p.RL_base, data.Gcv_C, data.Gci_base, 0, 1, 50e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;

%% 4. Closed-Loop +1 V Reference Step (24 -> 25 V) at Vin = 12 V (Case A — inverse dip in closed loop!)
ref12_A_avg = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 0, 0, 50e-9, 4.0e-3, 0.0, 0.0, 1.0); runCount = runCount + 1;
ref12_A_sw  = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_A, data.Gci_base, 0, 1, 50e-9, 4.0e-3, 0.0, 0.0, 1.0); runCount = runCount + 1;

%% 5. Fixed-Step Convergence Check (Case B switching +1 A load step at Vin = 12 V: 50 / 25 / 10 ns)
conv_25ns = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 1, 25e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;
conv_10ns = runSim(mdl, mw, p, ops_b{2}, p.L_base, p.RL_base, data.Gcv_B, data.Gci_base, 0, 1, 10e-9, 5.5e-3, 0.0, 1.0, 0.0); runCount = runCount + 1;

fprintf('Total Simulink simulations executed: %d\n', runCount);

%% 6. Single-Pulse-Per-Period PWM Check (t in [0.35, 0.45] ms => 10 cycles @ 100 kHz)
p_A = countPulses(ls12_A_sw, 0.35e-3, 0.45e-3);
p_B = countPulses(ls12_B_sw, 0.35e-3, 0.45e-3);
p_D = countPulses(ls12_D_sw, 0.35e-3, 0.45e-3);
p_B9 = countPulses(ls9_B_sw, 0.35e-3, 0.45e-3);
assert(p_A == 10 && p_B == 10 && p_D == 10 && p_B9 == 10, ...
    'Double-pulsing detected! Pulses in 10 cycles: A=%d, B=%d, D=%d, B9=%d', p_A, p_B, p_D, p_B9);
fprintf('Steady-state PWM single-pulse check (10 cycles): A=%d, B=%d, D=%d, B@9V=%d (PASS)\n', p_A, p_B, p_D, p_B9);

%% 7. Compute & Print Metrics Table
m12_A_avg = calcLoadMetrics(ls12_A_avg, p.Vo, 0.5e-3);
m12_A_sw  = calcLoadMetrics(ls12_A_sw,  p.Vo, 0.5e-3);
m12_B_avg = calcLoadMetrics(ls12_B_avg, p.Vo, 0.5e-3);
m12_B_sw  = calcLoadMetrics(ls12_B_sw,  p.Vo, 0.5e-3);
m12_C_avg = calcLoadMetrics(ls12_C_avg, p.Vo, 0.5e-3);
m12_C_sw  = calcLoadMetrics(ls12_C_sw,  p.Vo, 0.5e-3);
m12_D_avg = calcLoadMetrics(ls12_D_avg, p.Vo, 0.5e-3);
m12_D_sw  = calcLoadMetrics(ls12_D_sw,  p.Vo, 0.5e-3);

m9_A_sw   = calcLoadMetrics(ls9_A_sw,  p.Vo, 0.5e-3);
m9_B_avg  = calcLoadMetrics(ls9_B_avg, p.Vo, 0.5e-3);
m9_B_sw   = calcLoadMetrics(ls9_B_sw,  p.Vo, 0.5e-3);
m9_C_sw_tail = ls9_C_sw.t >= 2.0e-3;
c9_v_min = min(ls9_C_sw.vo(m9_C_sw_tail));
c9_v_max = max(ls9_C_sw.vo(m9_C_sw_tail));
c9_i_min = min(ls9_C_sw.iL(m9_C_sw_tail));
c9_i_max = max(ls9_C_sw.iL(m9_C_sw_tail));

m25 = calcLoadMetrics(conv_25ns, p.Vo, 0.5e-3);
m10 = calcLoadMetrics(conv_10ns, p.Vo, 0.5e-3);

% Reference step inverse dip (Case A @ 12V, t in [0.5, 0.8] ms)
rm_avg = ref12_A_avg.t >= 0.5e-3 & ref12_A_avg.t <= 0.8e-3;
rm_sw  = ref12_A_sw.t  >= 0.5e-3 & ref12_A_sw.t  <= 0.8e-3;
t_ra = ref12_A_avg.t(rm_avg) - 0.5e-3; v_ra = ref12_A_avg.vo(rm_avg);
t_rs = ref12_A_sw.t(rm_sw)   - 0.5e-3; v_rs = ref12_A_sw.vo(rm_sw);
[vmina, ia_d] = min(v_ra); [vmins, is_d] = min(v_rs);
ref_dip_avg_mV = (vmina - p.Vo) * 1e3; t_ref_dip_avg_us = t_ra(ia_d) * 1e6;
ref_dip_sw_mV  = (vmins - p.Vo) * 1e3; t_ref_dip_sw_us  = t_rs(is_d) * 1e6;
ref_ov_avg_pct = max(0, (max(ref12_A_avg.vo) - (p.Vo + 1.0)) * 100);

% Steady-state inductor ripple (t in [0.35, 0.45] ms)
rip_A = calcRipple(ls12_A_sw, 0.35e-3, 0.45e-3);
rip_D = calcRipple(ls12_D_sw, 0.35e-3, 0.45e-3);

% Dominant oscillation freq for Case C @ 9V switching (2..5.5 ms)
f_osc_C9 = calcDomFreq(ls9_C_sw.t(m9_C_sw_tail), ls9_C_sw.vo(m9_C_sw_tail));
f_ring_B9 = calcDomFreq(ls9_B_avg.t(ls9_B_avg.t >= 0.6e-3 & ls9_B_avg.t <= 3.0e-3), ...
                        ls9_B_avg.vo(ls9_B_avg.t >= 0.6e-3 & ls9_B_avg.t <= 3.0e-3));

fprintf('\n=== Simulink +1 A Load Step Metrics (Vin = 12 V, dt = 50 ns) ===\n');
fprintf('A (150uH,  600Hz): avg drop=%6.1f mV, over=%5.1f mV, ts50=%.2f ms | sw drop=%6.1f mV, over=%5.1f mV | iLpp=%.2f A\n', ...
    m12_A_avg.drop_mV, m12_A_avg.over_mV, m12_A_avg.ts50_ms, m12_A_sw.drop_mV, m12_A_sw.over_mV, rip_A.iL_pp);
fprintf('B (150uH, 1500Hz): avg drop=%6.1f mV, over=%5.1f mV, ts50=%.2f ms | sw drop=%6.1f mV, over=%5.1f mV\n', ...
    m12_B_avg.drop_mV, m12_B_avg.over_mV, m12_B_avg.ts50_ms, m12_B_sw.drop_mV, m12_B_sw.over_mV);
fprintf('C (150uH, 3000Hz): avg drop=%6.1f mV, over=%5.1f mV, ts50=%.2f ms | sw drop=%6.1f mV, over=%5.1f mV\n', ...
    m12_C_avg.drop_mV, m12_C_avg.over_mV, m12_C_avg.ts50_ms, m12_C_sw.drop_mV, m12_C_sw.over_mV);
fprintf('D ( 47uH, 1800Hz): avg drop=%6.1f mV, over=%5.1f mV, ts50=%.2f ms | sw drop=%6.1f mV, over=%5.1f mV | iLpp=%.2f A\n', ...
    m12_D_avg.drop_mV, m12_D_avg.over_mV, m12_D_avg.ts50_ms, m12_D_sw.drop_mV, m12_D_sw.over_mV, rip_D.iL_pp);

fprintf('\n=== Worst-Case Vin = 9 V (+1 A Load Step, dt = 50 ns) ===\n');
fprintf('A @ 9V sw: drop=%6.1f mV, over=%5.1f mV\n', m9_A_sw.drop_mV, m9_A_sw.over_mV);
fprintf('B @ 9V avg: drop=%6.1f mV, over=%5.1f mV (ring ~%.2f kHz) | sw: drop=%6.1f mV, over=%5.1f mV\n', ...
    m9_B_avg.drop_mV, m9_B_avg.over_mV, f_ring_B9/1e3, m9_B_sw.drop_mV, m9_B_sw.over_mV);
fprintf('C @ 9V sw (2..5.5 ms): Vo=[%.2f, %.2f] V (%.2f Vpp), iL=[%.2f, %.2f] A, f_osc=%.2f kHz\n', ...
    c9_v_min, c9_v_max, c9_v_max - c9_v_min, c9_i_min, c9_i_max, f_osc_C9/1e3);

fprintf('\n=== Ref Step 24->25 V (Case A @ 12V) & Convergence (Case B @ 12V sw) ===\n');
fprintf('Ref step: avg dip=%.2f mV @ %.1f us, avg overshoot=%.2f%% | sw dip=%.2f mV @ %.1f us\n', ...
    ref_dip_avg_mV, t_ref_dip_avg_us, ref_ov_avg_pct, ref_dip_sw_mV, t_ref_dip_sw_us);
fprintf('Step conv B@12V sw: 50ns=[%.1f, %.1f] mV | 25ns=[%.1f, %.1f] mV | 10ns=[%.1f, %.1f] mV\n', ...
    m12_B_sw.drop_mV, m12_B_sw.over_mV, m25.drop_mV, m25.over_mV, m10.drop_mV, m10.over_mV);

% Sanity assertions
assert(m12_D_sw.drop_mV < 0.55 * m12_A_sw.drop_mV, 'Fix D should cut droop by > 45%% vs A');
assert(c9_v_max - c9_v_min > 1.0, 'Case C @ 9V must enter large-amplitude oscillation');
assert(ref_dip_avg_mV < -5.0, 'Closed-loop ref step must exhibit inverse dip');

%% 8. Export Figures 7 & 8 (250 dpi PNG)
fontName = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cGray   = [95 107 122] / 255;
cBorder = [180 190 202] / 255;

drawFig07(fullfile(figDir, 'fig07_switching_openloop_and_bandwidth_wall.png'), p, ...
    r_ol_avg, r_ol_sw, ol_dip_avg_mV, ls9_A_sw, ls9_B_sw, ls9_C_sw, ...
    c9_v_min, c9_v_max, c9_i_min, c9_i_max, f_osc_C9, fontName, cBlue, cOrange, cRed, cGray, cBorder);

drawFig08(fullfile(figDir, 'fig08_switching_fix_D_vs_A_and_ref_step.png'), p, ...
    ls12_A_avg, ls12_A_sw, ls12_D_avg, ls12_D_sw, m12_A_sw, m12_D_sw, rip_A, rip_D, ...
    ref12_A_avg, ref12_A_sw, ref_dip_avg_mV, fontName, cBlue, cGreen, cOrange, cRed, cGray, cBorder);

%% 9. Save Summary & Close Model (Avoid .slx File Lock!)
simRes = struct( ...
    'runCount', runCount, 'ol_match_err_mV', ol_match_err_mV, ...
    'ol_dip_avg_mV', ol_dip_avg_mV, 'ol_dip_sw_mV', ol_dip_sw_mV, ...
    'm12_A_avg', m12_A_avg, 'm12_A_sw', m12_A_sw, ...
    'm12_B_avg', m12_B_avg, 'm12_B_sw', m12_B_sw, ...
    'm12_C_avg', m12_C_avg, 'm12_C_sw', m12_C_sw, ...
    'm12_D_avg', m12_D_avg, 'm12_D_sw', m12_D_sw, ...
    'm9_A_sw', m9_A_sw, 'm9_B_avg', m9_B_avg, 'm9_B_sw', m9_B_sw, ...
    'f_ring_B9', f_ring_B9, ...
    'c9_v_min', c9_v_min, 'c9_v_max', c9_v_max, 'c9_i_min', c9_i_min, 'c9_i_max', c9_i_max, ...
    'f_osc_C9', f_osc_C9, ...
    'conv_50ns', m12_B_sw, 'conv_25ns', m25, 'conv_10ns', m10, ...
    'ref_dip_avg_mV', ref_dip_avg_mV, 'ref_dip_sw_mV', ref_dip_sw_mV, 'ref_ov_avg_pct', ref_ov_avg_pct, ...
    'rip_A', rip_A, 'rip_D', rip_D, ...
    'pulses', struct('A', p_A, 'B', p_B, 'D', p_D, 'B9', p_B9));

save(fullfile(root, 'part03_simulink_data.mat'), 'simRes');
fprintf('Saved %s\n', fullfile(root, 'part03_simulink_data.mat'));
fprintf('Finished verify_col2_03_simulink cleanly.\n');
end

%% ===== Helpers =====
function r = runSim(mdl, mw, p, op, Lval, RLval, Gcv, Gci, olMode, simMode, dt, tStop, dStep, iStep, vrefStep)
[Av, Bv, Cv, Dv, x0_v] = makeCompSS(Gcv, op.IL);
[Ai, Bi, Ci, Di, x0_i] = makeCompSS(Gci, op.D);
alpha = p.Rload / (p.Rload + p.Resr);

assignin(mw, 'Vin', op.Vin);
assignin(mw, 'Vref', p.Vo);
assignin(mw, 'L', Lval);
assignin(mw, 'RL', RLval);
assignin(mw, 'C', p.C_base);
assignin(mw, 'Resr', p.Resr);
assignin(mw, 'Rload', p.Rload);
assignin(mw, 'alpha_r', alpha);
assignin(mw, 'IL0', op.IL);
assignin(mw, 'VC0', p.Vo);
assignin(mw, 'D_init', op.D);
assignin(mw, 'd_step_amp', dStep);
assignin(mw, 'ol_mode', olMode);
assignin(mw, 'sim_mode', simMode);
assignin(mw, 'dt_sim', dt);
assignin(mw, 'i_step_amp', iStep);
assignin(mw, 'vref_step_amp', vrefStep);
assignin(mw, 'Av', Av); assignin(mw, 'Bv', Bv); assignin(mw, 'Cv', Cv); assignin(mw, 'Dv', Dv); assignin(mw, 'x0_v', x0_v);
assignin(mw, 'Ai', Ai); assignin(mw, 'Bi', Bi); assignin(mw, 'Ci', Ci); assignin(mw, 'Di', Di); assignin(mw, 'x0_i', x0_i);

set_param(mdl, 'StopTime', num2str(tStop, '%.6g'));
out = sim(mdl);
r = struct('t', out.tout, 'vo', out.vo_log, 'iL', out.iL_log, 'd', out.d_log, 'u', out.u_log);
end

function [Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, y0)
sys = ss(minreal(Gc));
Ac = sys.A; Bc = sys.B; Cc = sys.C; Dc = sys.D;
v0 = null(Ac);
x0_c = v0 * (y0 / (Cc * v0));
end

function n = countPulses(r, t1, t2)
m = r.t >= t1 & r.t <= t2;
u = r.u(m);
n = sum(u(1:end-1) < 0.5 & u(2:end) >= 0.5);
end

function m = calcLoadMetrics(r, Vo, tStep)
mask = r.t >= tStep;
tt = r.t(mask) - tStep;
vv = r.vo(mask);
drop_mV = (Vo - min(vv)) * 1e3;
over_mV = max(0, max(vv) - Vo) * 1e3;
idx_out = find(abs(vv - Vo) > 0.050, 1, 'last');
if isempty(idx_out)
    ts50_ms = 0;
elseif idx_out == numel(tt)
    ts50_ms = NaN;
else
    ts50_ms = tt(idx_out + 1) * 1e3;
end
m = struct('drop_mV', drop_mV, 'over_mV', over_mV, 'ts50_ms', ts50_ms);
end

function rp = calcRipple(r, t1, t2)
m = r.t >= t1 & r.t <= t2;
rp = struct('iL_pp', max(r.iL(m)) - min(r.iL(m)), 'vo_pp_mV', (max(r.vo(m)) - min(r.vo(m))) * 1e3);
end

function fpk = calcDomFreq(t, y)
dt = median(diff(t));
yc = y - mean(y);
n = 2^nextpow2(numel(yc) * 4);
win = 0.5 * (1 - cos(2*pi*(0:numel(yc)-1)' / max(numel(yc)-1, 1)));
Y = abs(fft(yc .* win, n));
f = (0:n/2-1) / (n * dt);
valid = f >= 200 & f <= 20e3;
fv = f(valid); Yv = Y(1:numel(f)); Yv = Yv(valid);
[~, ix] = max(Yv);
fpk = fv(ix);
end

function drawFig07(outPath, p, r_ol_avg, r_ol_sw, ol_dip_avg_mV, ls9A, ls9B, ls9C, vMin, vMax, iMin, iMax, fOsc, fn, cBlue, cOrange, cRed, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: 100 kHz Switching Open-Loop +0.08 duty step (inverse dip + iL)
ax1 = nexttile(tl, 1);
hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
t_sw_ms = (r_ol_sw.t - 0.5e-3) * 1e3;
t_av_ms = (r_ol_avg.t - 0.5e-3) * 1e3;
s_ds = 1:4:numel(t_sw_ms);
plot(ax1, t_sw_ms(s_ds), r_ol_sw.vo(s_ds), '-', 'Color', [229 145 145]/255, 'LineWidth', 0.85, 'DisplayName', '100 kHz 开关 V_o (dt=50 ns)');
plot(ax1, t_av_ms, r_ol_avg.vo, '-', 'Color', cRed, 'LineWidth', 2.0, 'DisplayName', '非线性平均 V_o');
yline(ax1, p.Vo, '-.', 'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlim(ax1, [-0.1 1.6]); ylim(ax1, [23.7 32.0]);
xlabel(ax1, '阶跃后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 100 kHz 开关级开环阶跃 (+0.08, V_{in}=12 V)', 'FontName', fn, 'FontSize', 11.5, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.2);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.5, 'Box', 'off');

% Inset zoom showing switching inverse dip (0..0.24 ms)
axIn = axes(fig, 'Position', [0.27 0.20 0.19 0.30]);
hold(axIn, 'on'); grid(axIn, 'on'); box(axIn, 'on');
plot(axIn, t_sw_ms, r_ol_sw.vo, '-', 'Color', [225 120 120]/255, 'LineWidth', 0.8);
plot(axIn, t_av_ms, r_ol_avg.vo, '-', 'Color', cRed, 'LineWidth', 1.8);
yline(axIn, p.Vo, '-.', 'Color', cGray, 'LineWidth', 0.8);
xlim(axIn, [-0.01 0.22]); ylim(axIn, [23.82 24.36]);
xticks(axIn, [0 0.1 0.2]);
text(axIn, 0.055, 23.848, sprintf('平均跌 %.1f mV', ol_dip_avg_mV), 'FontName', fn, 'FontSize', 7.8, 'Color', cRed, 'FontWeight', 'bold');
title(axIn, '前 0.22 ms 放大', 'FontName', fn, 'FontSize', 8.2);
set(axIn, 'FontName', fn, 'FontSize', 7.8);

% Panel B: Vin = 9 V worst-case switching load step (A vs B vs C)
ax2 = nexttile(tl, 2);
hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
ds9 = 1:6:numel(ls9A.t);
plot(ax2, (ls9C.t(ds9) - 0.5e-3)*1e3, ls9C.vo(ds9), '-', 'Color', cRed,    'LineWidth', 1.0, 'DisplayName', sprintf('C: 3.0 kHz (失稳, %.1f kHz)', fOsc/1e3));
plot(ax2, (ls9B.t(ds9) - 0.5e-3)*1e3, ls9B.vo(ds9), '-', 'Color', cOrange, 'LineWidth', 1.4, 'DisplayName', 'B: 1.5 kHz (PM=53.4°, M_s=3.54)');
plot(ax2, (ls9A.t(ds9) - 0.5e-3)*1e3, ls9A.vo(ds9), '-', 'Color', cBlue,   'LineWidth', 1.7, 'DisplayName', 'A: 0.6 kHz (PM=86.2°, M_s=1.55)');
yline(ax2, p.Vo, '-.', 'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
yl_lo = min(15.5, floor(vMin) - 1.5);
yl_hi = max(35.5, ceil(vMax) + 1.5);
xlim(ax2, [-0.1 5.0]); ylim(ax2, [yl_lo yl_hi]);
xlabel(ax2, '阶跃后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 最坏输入 V_{in}=9 V 开关级 +1 A 阶跃：跨过 2.88 A 边界', 'FontName', fn, 'FontSize', 11.2, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'NumColumns', 2, 'FontName', fn, 'FontSize', 8.1, 'Box', 'off');
text(ax2, 0.05, yl_lo + 0.04*(yl_hi - yl_lo), ...
    sprintf('C 尾段 (阶跃后 1.5–5.0 ms): V_o = %.1f～%.1f V, i_L = %.1f～%.1f A (含同步反向电流，无限流)', vMin, vMax, iMin, iMax), ...
    'FontName', fn, 'FontSize', 7.5, 'Color', cRed, 'HorizontalAlignment', 'left', ...
    'BackgroundColor', [1 1 1 0.90], 'EdgeColor', cBorder, 'Margin', 2);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end

function drawFig08(outPath, p, ls12A_avg, ls12A_sw, ls12D_avg, ls12D_sw, mA, mD, ripA, ripD, refAvg, refSw, refDipAvg, fn, cBlue, cGreen, cOrange, cRed, cGray, cBorder)
fig = figure('Color', 'w', 'Position', [80 80 1280 510], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel A: Fix D (L=47 uH) vs Case A (L=150 uH) switching +1 A load step @ 12 V
ax1 = nexttile(tl, 1);
hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
dsA = 1:4:numel(ls12A_sw.t);
dsD = 1:4:numel(ls12D_sw.t);
plot(ax1, (ls12A_sw.t(dsA) - 0.5e-3)*1e3, ls12A_sw.vo(dsA), '-', 'Color', [150 185 225]/255, 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(ax1, (ls12D_sw.t(dsD) - 0.5e-3)*1e3, ls12D_sw.vo(dsD), '-', 'Color', [130 205 160]/255, 'LineWidth', 0.8, 'HandleVisibility', 'off');
plot(ax1, (ls12A_avg.t - 0.5e-3)*1e3, ls12A_avg.vo, '-', 'Color', cBlue,  'LineWidth', 2.0, ...
    'DisplayName', sprintf('A 平均 (L=150\\muH, 0.6 kHz, 开关跌 %.0f mV)', mA.drop_mV));
plot(ax1, (ls12D_avg.t - 0.5e-3)*1e3, ls12D_avg.vo, '-', 'Color', cGreen, 'LineWidth', 2.0, ...
    'DisplayName', sprintf('D 平均 (L=47\\muH, 1.8 kHz, 开关跌 %.0f mV)', mD.drop_mV));
yline(ax1, p.Vo, '-.', 'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlim(ax1, [-0.1 3.2]); ylim(ax1, [22.15 24.35]);
xlabel(ax1, '阶跃后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax1, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax1, 'A. 100 kHz 开关级 +1 A 阶跃：A vs D (V_{in}=12 V)', 'FontName', fn, 'FontSize', 11.4, 'FontWeight', 'bold');
set(ax1, 'FontName', fn, 'FontSize', 9.2);
legend(ax1, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.2, 'Box', 'off');

% Inset: steady-state inductor current ripple (30 us)
axIn1 = axes(fig, 'Position', [0.265 0.19 0.19 0.27]);
hold(axIn1, 'on'); grid(axIn1, 'on'); box(axIn1, 'on');
ma = ls12A_sw.t >= 0.35e-3 & ls12A_sw.t <= 0.38e-3;
md = ls12D_sw.t >= 0.35e-3 & ls12D_sw.t <= 0.38e-3;
plot(axIn1, (ls12A_sw.t(ma) - 0.35e-3)*1e6, ls12A_sw.iL(ma), '-', 'Color', cBlue,  'LineWidth', 1.4);
plot(axIn1, (ls12D_sw.t(md) - 0.35e-3)*1e6, ls12D_sw.iL(md), '-', 'Color', cGreen, 'LineWidth', 1.4);
xlim(axIn1, [0 30]); ylim(axIn1, [3.2 5.0]);
xlabel(axIn1, 'μs', 'FontName', fn, 'FontSize', 7.5);
title(axIn1, sprintf('电感纹波: %.2f vs %.2f A', ripA.iL_pp, ripD.iL_pp), 'FontName', fn, 'FontSize', 7.8);
set(axIn1, 'FontName', fn, 'FontSize', 7.6);

% Panel B: Closed-loop 24 -> 25 V reference step (still dips!)
ax2 = nexttile(tl, 2);
hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
dsR = 1:4:numel(refSw.t);
plot(ax2, (refSw.t(dsR) - 0.5e-3)*1e3, refSw.vo(dsR), '-', 'Color', [245 190 130]/255, 'LineWidth', 0.85, 'DisplayName', '100 kHz 开关 V_o');
plot(ax2, (refAvg.t - 0.5e-3)*1e3, refAvg.vo, '-', 'Color', cOrange, 'LineWidth', 2.1, 'DisplayName', '平均包络 V_o');
yline(ax2, 24.0, '-.', 'Color', cGray, 'LineWidth', 0.85, 'HandleVisibility', 'off');
yline(ax2, 25.0, ':',  'Color', cGray, 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlim(ax2, [-0.1 2.8]); ylim(ax2, [23.68 25.25]);
xlabel(ax2, '阶跃后时间 t − 0.5 ms (ms)', 'FontName', fn, 'FontSize', 10.5);
ylabel(ax2, '输出电压 V_o (V)', 'FontName', fn, 'FontSize', 10.5);
title(ax2, 'B. 闭环参考阶跃 (24 → 25 V, 方案 A)：依然先跌后升', 'FontName', fn, 'FontSize', 11.4, 'FontWeight', 'bold');
set(ax2, 'FontName', fn, 'FontSize', 9.2);
legend(ax2, 'Location', 'northoutside', 'Orientation', 'horizontal', 'FontName', fn, 'FontSize', 8.5, 'Box', 'off');

% Inset zoom on closed-loop inverse dip
axIn2 = axes(fig, 'Position', [0.745 0.21 0.20 0.30]);
hold(axIn2, 'on'); grid(axIn2, 'on'); box(axIn2, 'on');
plot(axIn2, (refSw.t - 0.5e-3)*1e3, refSw.vo, '-', 'Color', [240 175 105]/255, 'LineWidth', 0.85);
plot(axIn2, (refAvg.t - 0.5e-3)*1e3, refAvg.vo, '-', 'Color', cOrange, 'LineWidth', 1.8);
yline(axIn2, 24.0, '-.', 'Color', cGray, 'LineWidth', 0.8);
xlim(axIn2, [-0.01 0.20]); ylim(axIn2, [23.72 24.22]);
xticks(axIn2, [0 0.1 0.2]);
text(axIn2, 0.082, 23.765, sprintf('平均跌 %.1f mV', refDipAvg), 'FontName', fn, 'FontSize', 7.8, ...
    'Color', cRed, 'FontWeight', 'bold', 'BackgroundColor', [1 1 1 0.88], 'EdgeColor', cBorder, 'Margin', 1);
title(axIn2, '前 0.20 ms 放大', 'FontName', fn, 'FontSize', 8.2);
set(axIn2, 'FontName', fn, 'FontSize', 7.8);

exportgraphics(fig, outPath, 'Resolution', 250);
close(fig);
end
