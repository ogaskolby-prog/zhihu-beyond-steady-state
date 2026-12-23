function results = verify_loop_sweep_analysis()
%VERIFY_LOOP_SWEEP_ANALYSIS Column 2 Article 08 analytical reference & MNA verification
%   Reuses exact circuit parameters from Article 01 (24V->5V/3A CCM VMC Buck + Type III)
%   and Article 06 (48V->12V/3A CCM PCMC Flyback + TL431 + Optocoupler).
%   Verifies:
%     1. Middlebrook voltage-injection exact relation Tv = T*(1 + Zo/Zi) + Zo/Zi
%     2. Buck Point A (Vo node, |Zo/Zi| <= 2.6e-4) vs Wrong Point B (FB pin, 2 MHz op-amp MNA, |Zo/Zi| ~ 493 @ 8 kHz)
%     3. Time-domain sine-injection verification of Wrong Point B via equivalent closed-loop LTI responses (lsim)
%     4. TL431 Point A (before fast/slow split) vs Wrong Point B (38 kOhm branch only: Tv = Tslow/(1+Tfast))
%     5. Buck operating-point shifts (24V/3A, 12V/3A, 24V/0.3A) and TL431 R_inj DC bias shift
%   Saves part08_analytical_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

%% 1. Locked Article 01 Buck + Type III Parameters
s = tf('s');
pb = struct();
pb.Vin = 24.0; pb.Vo = 5.0; pb.Io = 3.0;
pb.Rload = pb.Vo / pb.Io;           % 1.6667 Ohm
pb.L = 47e-6; pb.C = 100e-6; pb.Resr = 5e-3;
pb.fsw = 100e3; pb.D0 = pb.Vo / pb.Vin;
pb.dv_ripple_pp = 11.14e-3;         % Exact periodic ripple from Article 01 (5 mOhm MLCC)

% Type III exact RC realization from Article 01 (fc = 8.0 kHz at 24 V / 3 A)
pb.fz1 = 1.50e3; pb.fz2 = 1.85e3; pb.fp1 = 50.0e3; pb.fp2 = 50.0e3;
wz1 = 2*pi*pb.fz1; wz2 = 2*pi*pb.fz2; wp1 = 2*pi*pb.fp1; wp2 = 2*pi*pb.fp2;
makeGvd = @(Vi, Rl) Vi * (1 + s*pb.C*pb.Resr) / ...
    (pb.L*pb.C*(1 + pb.Resr/Rl)*s^2 + (pb.L/Rl + pb.C*pb.Resr)*s + 1);
Gvd_nom = makeGvd(pb.Vin, pb.Rload);
Gc3_u = (1 + s/wz1)*(1 + s/wz2) / (s*(1 + s/wp1)*(1 + s/wp2));
pb.K3 = 1 / abs(evalfr(Gvd_nom * Gc3_u, 1j*2*pi*8e3));
Gc3_ideal = pb.K3 * Gc3_u;

pb.R1 = 10e3; pb.Rbot = 10e3; % Vref = 2.5 V -> Vo = 5.0 V
Csum = 1/(pb.K3 * pb.R1);
pb.C2 = Csum * wz1 / wp1;
pb.C1 = Csum - pb.C2;
pb.R2 = 1 / (wz1 * pb.C1);
pb.R3 = pb.R1 / (wp2/wz2 - 1);
pb.C3 = 1 / (wp2 * pb.R3);
pb.A0_oa = 1e5; pb.GBW_oa = 2e6; % Realistic 2 MHz error op-amp for FB-pin MNA analysis

% Fine frequency grid (30 Hz .. 100 kHz)
f = logspace(1.48, 5.0, 4000);
w = 2*pi*f; jw = 1j*w;

% Ideal-op-amp Buck analytical reference (matches Simulink nonlinear Buck model)
T_buck_ideal = squeeze(freqresp(Gvd_nom * Gc3_ideal, w)).';
Gc_buck_fr   = squeeze(freqresp(Gc3_ideal, w)).';
[fc_id, pm_id, gm_id] = calcMargin(f, T_buck_ideal);

% Realistic 2 MHz op-amp exact MNA for Point A (Vo) vs Wrong Point B (FB pin)
Zo_buck_tf = minreal(1 / (1/(s*pb.L) + 1/(pb.Resr + 1/(s*pb.C)) + 1/pb.Rload));
Zo_buck_fr = squeeze(freqresp(Zo_buck_tf, w)).';
Gvd_fr     = squeeze(freqresp(Gvd_nom, w)).';
Aol        = pb.A0_oa ./ (1 + 1j*f / (pb.GBW_oa / pb.A0_oa));
Z_up       = 1 ./ (1/pb.R1 + 1./(pb.R3 + 1./(jw*pb.C3)));
Z_f        = 1 ./ (1./(pb.R2 + 1./(jw*pb.C1)) + jw*pb.C2);

Y_fb       = 1./Z_up + 1/pb.Rbot + (1 + Aol)./Z_f;
H_fb_vx    = (1./Z_up) ./ Y_fb;
Gc_oa_fr   = Aol .* H_fb_vx;
Zi_A_fr    = Z_up ./ (1 - H_fb_vx);
T_buck_oa  = (Gvd_fr .* Gc_oa_fr) .* Zi_A_fr ./ (Zo_buck_fr + Zi_A_fr);
Tv_buck_A  = T_buck_oa .* (1 + Zo_buck_fr./Zi_A_fr) + Zo_buck_fr./Zi_A_fr;

% Exact MNA at Wrong Point B (injection between divider junction v_yB and op-amp '-' pin v_xB)
Tv_buck_B  = zeros(size(w));
Zo_B_fr    = zeros(size(w));
Zi_B_fr    = Z_f ./ (1 + Aol);
for k = 1:numel(w)
    M = [1 + Zo_buck_fr(k)/Z_up(k),  -Zo_buck_fr(k)/Z_up(k); ...
         -1/Z_up(k),                  1/Z_up(k) + 1/pb.Rbot];
    rhs = [-Gvd_fr(k)*Aol(k); -(1 + Aol(k))/Z_f(k)];
    sol = M \ rhs;
    Tv_buck_B(k) = -sol(2);
    solZ = M \ [0; 1];
    Zo_B_fr(k) = solZ(2);
end

% Exact time-domain sine-injection verification of Wrong Point B (15 frequencies) via exact closed-loop LTI state-space
% Closed-loop from v_inj_B (where v_xB - v_yB = v_inj_B):
%   v_yB / v_inj_B = -Tv_B / (1 + Tv_B),  v_xB / v_inj_B = 1 / (1 + Tv_B)
% Let's assemble exact state-space of Buck + 2 MHz op-amp Type III using tf/ss for true time-domain sine injection!
Aol_tf = pb.A0_oa / (1 + s/(2*pi*pb.GBW_oa/pb.A0_oa));
Zup_tf = minreal(1 / (1/pb.R1 + 1/(pb.R3 + 1/(s*pb.C3))));
Zf_tf  = minreal(1 / (1/(pb.R2 + 1/(s*pb.C1)) + s*pb.C2));
% From 2x2 algebraic elimination (exact symbolic rational functions):
% Let Z_par = (Zup_tf + Zo_buck_tf) || Rbot = passive Zo_B
% Exact Tv_B_tf = (Gvd_nom*Aol_tf/(Zup_tf + Zo_buck_tf) + (1+Aol_tf)/Zf_tf) * Zo_B_tf ... let's verify against Tv_buck_B!
ZoB_tf = minreal(1 / (1/(Zup_tf + Zo_buck_tf) + 1/pb.Rbot));
Tv_B_tf = minreal(ZoB_tf * (Gvd_nom*Aol_tf/(Zup_tf + Zo_buck_tf) + (1 + Aol_tf)/Zf_tf));
chkB = max(abs(squeeze(freqresp(Tv_B_tf, w)).' - Tv_buck_B) ./ abs(Tv_buck_B));
assert(chkB < 1e-8, 'Tv_B_tf mismatch: %.2e', chkB);

Hy_B_ss = ss(minreal(-Tv_B_tf / (1 + Tv_B_tf)));
Hx_B_ss = ss(minreal(1 / (1 + Tv_B_tf)));
f_sw_B = logspace(log10(200), log10(40e3), 15);
Tv_B_td = zeros(size(f_sw_B));
for k = 1:numel(f_sw_B)
    fk = f_sw_B(k);
    Tcyc = 1/fk;
    nSet = max(6, ceil(2e-3 * fk));
    nMeas = max(4, ceil(1e-3 * fk));
    dt_k = min(Tcyc / 80, 0.5e-6);
    nPerCyc = round(Tcyc / dt_k);
    dt_k = Tcyc / nPerCyc;
    t_k = (0 : (nSet + nMeas)*nPerCyc - 1).' * dt_k;
    u_k = 0.02 * sin(2*pi*fk*t_k); % 20 mV peak injection at FB pin
    vy_k = lsim(Hy_B_ss, u_k, t_k);
    vx_k = lsim(Hx_B_ss, u_k, t_k);
    idx_m = (nSet*nPerCyc + 1) : numel(t_k);
    ek = exp(-1j*2*pi*fk*t_k(idx_m));
    Vy = (2/numel(idx_m)) * sum(vy_k(idx_m) .* ek);
    Vx = (2/numel(idx_m)) * sum(vx_k(idx_m) .* ek);
    Tv_B_td(k) = -Vy / Vx;
end
err_B_td = max(abs(20*log10(abs(Tv_B_td ./ interp1(f, Tv_buck_B, f_sw_B)))));
assert(err_B_td < 0.05, 'Point B time-domain sweep mismatch: %.3f dB', err_B_td);

[fc_oa, pm_oa, gm_oa] = calcMargin(f, T_buck_oa);
[fc_A,  pm_A,  gm_A]  = calcMargin(f, Tv_buck_A);
fprintf('=== Article 01 Buck Analytical & MNA Summary ===\n');
fprintf('  Ideal Type III Buck     | fc=%5.2f kHz | PM=%5.2f deg | GM=%5.2f dB\n', fc_id/1e3, pm_id, gm_id);
fprintf('  2 MHz Op-Amp True T     | fc=%5.2f kHz | PM=%5.2f deg | GM=%5.2f dB\n', fc_oa/1e3, pm_oa, gm_oa);
fprintf('  Point A (Vo, |Zo/Zi|<=%.1e) | fc=%5.2f kHz | PM=%5.2f deg | GM=%5.2f dB\n', ...
    max(abs(Zo_buck_fr(f>=100 & f<=50e3)./Zi_A_fr(f>=100 & f<=50e3))), fc_A/1e3, pm_A, gm_A);
fprintf('  Point B (FB pin) @ 8kHz | |Zo/Zi|=%.1f (+%.1f dB) | |Tv_B|=+%.1f dB (TD max err %.3f dB)\n', ...
    abs(interp1(f, Zo_B_fr./Zi_B_fr, 8e3)), 20*log10(abs(interp1(f, Zo_B_fr./Zi_B_fr, 8e3))), ...
    20*log10(abs(interp1(f, Tv_buck_B, 8e3))), err_B_td);

%% 2. Buck Operating-Point Analytical Curves (24V/3A, 12V/3A, 24V/0.3A)
ops = struct('name', {'24 V / 3 A (标称满载)', '12 V / 3 A (低压输入)', '24 V / 0.3 A (轻载高 Q)'}, ...
             'Vin', {24.0, 12.0, 24.0}, 'Io', {3.0, 3.0, 0.3});
for k = 1:numel(ops)
    Rl = pb.Vo / ops(k).Io;
    Gk = makeGvd(ops(k).Vin, Rl);
    Tk = squeeze(freqresp(Gk * Gc3_ideal, w)).';
    [fck, pmk, gmk] = calcMargin(f, Tk);
    [~, z] = damp(Gk);
    ops(k).T = Tk; ops(k).fc_kHz = fck/1e3; ops(k).PM = pmk; ops(k).GM = gmk; ops(k).Q = 1/(2*z(1));
    fprintf('  OpPoint %-20s | Q=%5.2f | fc=%5.2f kHz | PM=%5.2f deg | GM=%5.2f dB\n', ...
        ops(k).name, ops(k).Q, ops(k).fc_kHz, ops(k).PM, ops(k).GM);
end

%% 3. Locked Article 06 Flyback + TL431 + Opto Parameters (Self-Contained)
p6 = struct();
p6.Vin = 48.0; p6.Vo = 12.0; p6.Io = 3.0; p6.Rload = p6.Vo / p6.Io;
p6.n = 2.0; p6.Lp = 120e-6; p6.Ls = p6.Lp / p6.n^2;
p6.RL = 0.020; p6.Co = 470e-6; p6.Resr = 0.025;
p6.fsw = 100e3; p6.Tsw = 1 / p6.fsw; p6.Rcs = 0.25; p6.ma_ratio = 0.25;
p6.Dp = (p6.Vin/p6.n - p6.RL*p6.Io) / (p6.Vin/p6.n + p6.Vo);
p6.D = 1 - p6.Dp; p6.ILs = p6.Io / p6.Dp;
p6.m1_p = p6.Vin / p6.Lp;
p6.m2_p = (p6.n * (p6.Vo + p6.RL * p6.ILs)) / p6.Lp;
p6.ma_p = p6.ma_ratio * p6.m2_p;
p6.mc = 1 + p6.ma_p / p6.m1_p;
p6.Qp = 1 / (pi * (p6.mc * p6.Dp - 0.5));
p6.wn = pi * p6.fsw;
alpha6 = p6.Rload / (p6.Rload + p6.Resr);
A_p = [ -(p6.Dp*p6.RL + p6.Dp^2 * alpha6 * p6.Resr) / p6.Ls,  -p6.Dp * alpha6 / p6.Ls; ...
         p6.Dp * alpha6 / p6.Co,                              -alpha6 / (p6.Rload * p6.Co) ];
B_p = [ (p6.Vin/p6.n + p6.Vo + p6.RL*p6.ILs + p6.Dp*alpha6*p6.Resr*p6.ILs) / p6.Ls; -alpha6 * p6.ILs / p6.Co ];
B_load = [ p6.Dp * alpha6 * p6.Resr / p6.Ls; -alpha6 / p6.Co ];
C_p = [ p6.Dp * alpha6 * p6.Resr, alpha6 ];
D_p = -alpha6 * p6.Resr * p6.ILs; D_load = -alpha6 * p6.Resr;
m1_s = p6.m1_p * p6.n; Rcs_s = p6.Rcs / p6.n; Fm = 1 / (p6.mc * m1_s * p6.Tsw * Rcs_s);

p6_ss = struct();
p6_ss.A_cl = A_p - B_p * [Fm * Rcs_s, 0];
p6_ss.B_cl = B_p * Fm;
p6_ss.C_cl = C_p - D_p * [Fm * Rcs_s, 0];
p6_ss.D_cl = D_p * Fm;
p6_ss.wn = p6.wn; p6_ss.Qp = p6.Qp;
p6_ss.Rtop = 38e3; p6_ss.Rbot = 10e3; p6_ss.Rled = 750; p6_ss.Cc = 22e-9; p6_ss.Rpull = 2200;

Hshape = 1 ./ (1 + jw/(p6.wn*p6.Qp) + (jw/p6.wn).^2);
Gvc6_fr = zeros(size(w)); Zo6_fr = zeros(size(w));
for k = 1:numel(w)
    invM = (jw(k)*eye(2) - p6_ss.A_cl) \ eye(2);
    Gvc6_fr(k) = (p6_ss.C_cl * (invM * p6_ss.B_cl) + p6_ss.D_cl) * Hshape(k);
    Zo6_fr(k)  = -(p6_ss.C_cl * (invM * B_load) + D_load);
end
% Ideal TL431, v_REF(ac)=0. K moves with the slow integrator.
Zi_A6 = 1 ./ (1/p6_ss.Rtop + (1 + 1./(jw*p6_ss.Rtop*p6_ss.Cc))/p6_ss.Rled);
z6 = Zo6_fr ./ Zi_A6;
assert(max(abs(z6(f>=60 & f<=25e3)))<0.01,'Check TL431 input admittance');

tl_cases = struct('tag', {'nom', 'deg'}, ...
    'name', {'标称 (CTR=1.0, fp=10 kHz)', '劣化角点 (CTR=1.6, fp=3 kHz)'}, ...
    'CTR', {1.0, 1.6}, 'fp_opto', {10e3, 3e3});
fprintf('\n=== Article 06 TL431 + Opto Analytical Summary ===\n');
for k = 1:2
    Hopto = 1 ./ (1 + jw/(2*pi*tl_cases(k).fp_opto));
    Tf = Gvc6_fr .* (tl_cases(k).CTR * p6_ss.Rpull / p6_ss.Rled) .* Hopto;
    Ts = Gvc6_fr .* (tl_cases(k).CTR * p6_ss.Rpull / p6_ss.Rled) .* (1 ./ (jw * p6_ss.Cc * p6_ss.Rtop)) .* Hopto;
    Tfull = Tf + Ts;
    % Tfull is the unloaded Article 06 reference. Account for port load only once.
    Tloaded = Tfull ./ (1 + z6);
    TvA = Tfull + z6;
    tl_cases(k).T_loaded = Tloaded;
    TvW = Ts ./ (1 + Tf);
    [fcF, pmF, gmF] = calcMargin(f, Tfull);
    [fcW, pmW, gmW] = calcMargin(f, TvW);
    tl_cases(k).T_full = Tfull; tl_cases(k).Tv_A = TvA; tl_cases(k).Tv_wrong = TvW;
    tl_cases(k).fc_true_kHz = fcF/1e3; tl_cases(k).PM_true = pmF; tl_cases(k).GM_true = gmF;
    tl_cases(k).fc_wrong_Hz = fcW;     tl_cases(k).PM_wrong = pmW; tl_cases(k).GM_wrong = gmW;
    fprintf('  %-28s | True: fc=%5.2f kHz, PM=%5.2f deg | Wrong 38k: fc=%5.1f Hz, PM=%5.2f deg\n', ...
        tl_cases(k).name, fcF/1e3, pmF, fcW, pmW);
end

% TL431 R_inj DC operating-point voltage shift (using Article 06 DC bias table: Vpull=5V, Vfb=2.5V, CTR_dc=60%)
% I_div = 12 V / (38k + 10k) = 0.25 mA; I_led = ((5 - 2.5)/Rpull) / 0.60
Rinj_vec = [10, 22, 51, 100, 220, 500];
I_div = 12.0 / (p6_ss.Rtop + p6_ss.Rbot);        % 0.250 mA
I_led_2k2 = ((5.0 - 2.5) / 2200) / 0.60;         % 1.894 mA
I_led_1k0 = ((5.0 - 2.5) / 1000) / 0.60;         % 4.167 mA
I_dc_2k2 = I_div + I_led_2k2;                    % 2.144 mA
I_dc_1k0 = I_div + I_led_1k0;                    % 4.417 mA
dVo_2k2_mV = I_dc_2k2 * Rinj_vec * 1e3;
dVo_1k0_mV = I_dc_1k0 * Rinj_vec * 1e3;
fprintf('\n=== Article 06 TL431 R_inj DC drop (secondary disconnected, fixed LED + divider current) ===\n');
for k = 1:numel(Rinj_vec)
    fprintf('  R_inj=%3d Ohm | 2.2k pullup (%.2f mA): +%.1f mV | 1k pullup (%.2f mA): +%.1f mV\n', ...
        Rinj_vec(k), I_dc_2k2*1e3, dVo_2k2_mV(k), I_dc_1k0*1e3, dVo_1k0_mV(k));
end

%% 4. Save Analytical MAT
results = struct();
results.f = f;
results.pb = pb;
results.T_buck_ideal = T_buck_ideal;
results.Gc_buck_fr = Gc_buck_fr;
results.T_buck_oa = T_buck_oa;
results.Tv_buck_A = Tv_buck_A;
results.Tv_buck_B = Tv_buck_B;
results.Zo_buck_fr = Zo_buck_fr;
results.Zi_A_fr = Zi_A_fr;
results.Zo_B_fr = Zo_B_fr;
results.Zi_B_fr = Zi_B_fr;
results.f_sw_B = f_sw_B;
results.Tv_B_td = Tv_B_td;
results.buck_margins = struct('fc_id', fc_id, 'pm_id', pm_id, 'gm_id', gm_id, ...
    'fc_oa', fc_oa, 'pm_oa', pm_oa, 'gm_oa', gm_oa, 'fc_A', fc_A, 'pm_A', pm_A, 'gm_A', gm_A);
results.ops = ops;
results.p6_ss = p6_ss;
results.Gvc6_fr = Gvc6_fr;
results.Zo6_fr = Zo6_fr;
results.Zi_A6 = Zi_A6;
results.tl_cases = tl_cases;
results.rinj_dc = struct('Rinj', Rinj_vec, 'I_dc_2k2', I_dc_2k2, 'I_dc_1k0', I_dc_1k0, ...
    'dVo_2k2_mV', dVo_2k2_mV, 'dVo_1k0_mV', dVo_1k0_mV);

save(fullfile(root, 'part08_analytical_data.mat'), 'results', '-v7');
fprintf('Saved %s successfully.\n', fullfile(root, 'part08_analytical_data.mat'));
end

function [fc, pm, gm] = calcMargin(f, T)
mag = abs(T);
ph = unwrap(angle(T)) * 180 / pi;
while ph(1) > 0, ph = ph - 360; end
idx = find(mag(1:end-1) >= 1 & mag(2:end) < 1, 1, 'last');
if isempty(idx)
    fc = NaN; pm = NaN;
else
    fc = interp1(log10(mag(idx:idx+1)), f(idx:idx+1), 0);
    phc = interp1(f(idx:idx+1), ph(idx:idx+1), fc);
    pm = 180 + phc;
end
idxg = find(ph(1:end-1) >= -180 & ph(2:end) < -180, 1, 'first');
if isempty(idxg)
    gm = Inf;
else
    fg = interp1(ph(idxg:idxg+1), f(idxg:idxg+1), -180);
    gm = -20*log10(interp1(f(idxg:idxg+1), mag(idxg:idxg+1), fg));
end
end
