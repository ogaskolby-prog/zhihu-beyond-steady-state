function modelPaths = build_col2_08_sweep_models(overwrite)
%BUILD_COL2_08_SWEEP_MODELS Build two flat, zero-algebraic-loop Simulink R2024a sine-sweep models:
%   1. bss_col2_08_buck_sweep.slx  : Art 01 Buck (24V->5V/3A, 5mOhm MLCC, Type III, duty sat [0.02, 0.95])
%                                    + real 100 kHz switching ripple + seeded CH_A/CH_B noise + v_inj(t)
%   2. bss_col2_08_tl431_sweep.slx : Art 06 Flyback (48V->12V/3A) + TL431 + Opto fast/slow split
%                                    + switchable inj_mode (1=Point A before split, 2=Point B 38k only)

if nargin < 1, overwrite = false; end
root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end

matFile = fullfile(root, 'part08_analytical_data.mat');
if ~isfile(matFile), verify_loop_sweep_analysis(); end
data = load(matFile);
pb = data.results.pb;
p6 = data.results.p6_ss;

mdl1 = 'bss_col2_08_buck_sweep';
mdl2 = 'bss_col2_08_tl431_sweep';
p1 = buildBuckSweepModel(root, mdl1, pb, overwrite);
p2 = buildTL431SweepModel(root, mdl2, p6, overwrite);

% Export combined clean Simulink architecture screenshot (fig_app1)
tmp1 = fullfile(figDir, '_tmp_buck_mdl.png');
tmp2 = fullfile(figDir, '_tmp_tl431_mdl.png');
load_system(p1); set_param(mdl1, 'ZoomFactor', 'FitSystem');
print(['-s' mdl1], '-dpng', '-r140', tmp1);
close_system(mdl1, 0);

load_system(p2); set_param(mdl2, 'ZoomFactor', 'FitSystem');
print(['-s' mdl2], '-dpng', '-r140', tmp2);
close_system(mdl2, 0);

im1 = imread(tmp1); im2 = imread(tmp2);
delete(tmp1); delete(tmp2);
fn = 'Microsoft YaHei';
fig = figure('Color', 'w', 'Position', [40 40 1320 920], 'Visible', 'off');
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, '附图 1  Simulink R2024a 逐频正弦注入扫频模型（零代数环，平衡初值初始化）', 'FontName', fn, 'FontSize', 12.5, 'FontWeight', 'bold');
ax1 = nexttile(tl, 1); imshow(im1, 'Parent', ax1);
title(ax1, 'A. 第 01 篇 Buck 扫频模型（含占空比限幅 [0.02, 0.95]、100 kHz 开关纹波与双通道测量噪声）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
ax2 = nexttile(tl, 2); imshow(im2, 'Parent', ax2);
title(ax2, 'B. 第 06 篇隔离反激 TL431 + 光耦扫频模型（inj\_mode=1 分叉前正确注入 / inj\_mode=2 仅 38 kΩ 支路误注）', 'FontName', fn, 'FontSize', 10.2, 'FontWeight', 'bold');
exportgraphics(fig, fullfile(figDir, 'fig_app1_simulink_sweep_models.png'), 'Resolution', 250);
close(fig);

modelPaths = struct('buck', p1, 'tl431', p2);
fprintf('Built and verified both Simulink sweep models successfully.\n');
end

function modelPath = buildBuckSweepModel(root, mdl, pb, overwrite)
modelPath = fullfile(root, [mdl '.slx']);
if bdIsLoaded(mdl)
    if ~overwrite, error('Model %s is already loaded.', mdl); end
    close_system(mdl, 0);
end
if isfile(modelPath)
    if ~overwrite, error('Model file %s already exists.', modelPath); end
    delete(modelPath);
end

load_system('simulink');
new_system(mdl);
mw = get_param(mdl, 'ModelWorkspace');

wz1 = 2*pi*pb.fz1; wz2 = 2*pi*pb.fz2; wp1 = 2*pi*pb.fp1; wp2 = 2*pi*pb.fp2;
vars = struct( ...
    'Vin_dc', pb.Vin, 'Vo_ref', pb.Vo, 'Rload', pb.Rload, ...
    'L_buck', pb.L, 'C_buck', pb.C, 'Resr_buck', pb.Resr, ...
    'K_gc', pb.K3, 'wz1', wz1, 'wz2', wz2, 'wp1', wp1, 'wp2', wp2, ...
    'D0', pb.D0, 'IL0', pb.Io, 'vC0', pb.Vo, ...
    'A_inj', 0.03, 'f_inj', 8000.0, 't_inj', 0.2e-3, ...
    'ripple_en', 1.0, 'ripple_amp', pb.dv_ripple_pp / 2, 'fsw_rip', pb.fsw, ...
    'noise_en', 1.0, 'noise_std', 3.0e-3, 'dt_sim', 1.0e-6);
fnm = fieldnames(vars);
for k = 1:numel(fnm), assignin(mw, fnm{k}, vars.(fnm{k})); end

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '4.0e-3', 'EnableMultiTasking', 'off', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
cont = 'simulink/Continuous/';
disc = 'simulink/Discontinuities/';
rte  = 'simulink/Signal Routing/';
udf  = 'simulink/User-Defined Functions/';
snk  = 'simulink/Sinks/';

% Power Stage (top row)
blk(src, 'Constant', 'Vin_src', [20 46 72 74], 'Value', 'Vin_dc');
blk(mat, 'Product', 'Prod_dVin', [118 52 150 88], 'Inputs', '**');
blk(rte, 'Mux', 'iL_mux', [190 54 196 102], 'Inputs', '2', 'ShowName', 'off');
blk(udf, 'Fcn', 'diL_dt', [220 62 316 92], 'Expr', '(u(1) - u(2)) / L_buck');
blk(cont, 'Integrator', 'Int_iL', [344 62 378 92], 'InitialCondition', 'IL0');

blk(rte, 'Mux', 'Vo_mux', [432 54 438 102], 'Inputs', '2', 'ShowName', 'off');
blk(udf, 'Fcn', 'Vo_node', [462 62 580 94], 'Expr', '(Rload/(Rload+Resr_buck)) * (u(1) + Resr_buck*u(2))');

blk(rte, 'Mux', 'vC_mux', [432 134 438 180], 'Inputs', '2', 'ShowName', 'off');
blk(udf, 'Fcn', 'dvC_dt', [462 142 580 172], 'Expr', '(u(1) - u(2)/Rload) / C_buck');
blk(cont, 'Integrator', 'Int_vC', [612 142 646 172], 'InitialCondition', 'vC0');

% Switching Ripple (100 kHz triangular, 11.14 mVpp) + Sine Injection + Channel Noise
blk(src, 'Clock', 'Sim_Clock', [670 18 702 44]);
blk(udf, 'Fcn', 'Sw_Ripple_100k', [734 14 856 48], ...
    'Expr', 'ripple_en * ripple_amp * (2/pi) * asin(sin(2*pi*fsw_rip*u(1)))');
blk(mat, 'Sum', 'Vo_with_rip', [896 58 924 96], 'Inputs', '|++', 'ShowName', 'off');

blk(udf, 'Fcn', 'Sine_Inj_Src', [734 114 870 148], ...
    'Expr', '(u(1) >= t_inj) * A_inj * sin(2*pi*f_inj*(u(1) - t_inj))');
blk(mat, 'Sum', 'Inj_Sum', [946 112 974 150], 'Inputs', '|++', 'ShowName', 'off');

% Seeded measurement noise on CH_B (v_y) and CH_A (v_x)
blk(src, 'Band-Limited White Noise', 'Noise_CHB', [896 186 938 214], ...
    'Cov', 'noise_en * (noise_std^2) * dt_sim', 'Ts', 'dt_sim', 'seed', '1081');
blk(src, 'Band-Limited White Noise', 'Noise_CHA', [896 236 938 264], ...
    'Cov', 'noise_en * (noise_std^2) * dt_sim', 'Ts', 'dt_sim', 'seed', '2082');
blk(mat, 'Sum', 'Meas_vy_sum', [996 58 1024 96], 'Inputs', '|++', 'ShowName', 'off');
blk(mat, 'Sum', 'Meas_vx_sum', [996 154 1024 192], 'Inputs', '|++', 'ShowName', 'off');

% Sinks
blk(snk, 'To Workspace', 'Log_vy',   [1060 64 1138 90],  'VariableName', 'vy_log',   'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_vx',   [1060 160 1138 186], 'VariableName', 'vx_log',   'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_duty', [20 264 98 290],    'VariableName', 'duty_log', 'SaveFormat', 'Array', 'BlockMirror', 'on');

% Bottom Row: Type III Compensator (Equilibrium Initialized) + Duty Saturation
blk(src, 'Constant', 'Vref_const', [946 292 998 320], 'Value', 'Vo_ref', 'BlockMirror', 'on');
blk(mat, 'Sum', 'Err_sum', [876 288 904 326], 'Inputs', '|+-', 'BlockMirror', 'on', 'ShowName', 'off');
blk(mat, 'Gain', 'Gc_K', [796 292 848 324], 'Gain', 'K_gc', 'BlockMirror', 'on');
blk(cont, 'Integrator', 'Gc_Int', [730 292 766 324], 'InitialCondition', 'D0', 'BlockMirror', 'on');
blk(cont, 'State-Space', 'LeadLag_1', [592 288 700 328], ...
    'A', '-wp1', 'B', 'wp1', 'C', '1-wp1/wz1', 'D', 'wp1/wz1', 'X0', 'D0', 'BlockMirror', 'on');
blk(cont, 'State-Space', 'LeadLag_2', [456 288 564 328], ...
    'A', '-wp2', 'B', 'wp2', 'C', '1-wp2/wz2', 'D', 'wp2/wz2', 'X0', 'D0', 'BlockMirror', 'on');
blk(disc, 'Saturation', 'Duty_Sat', [146 292 188 324], 'UpperLimit', '0.95', 'LowerLimit', '0.02', 'BlockMirror', 'on');

% Wiring
wire('Vin_src/1', 'Prod_dVin/1');
wire('Duty_Sat/1', 'Prod_dVin/2');
wire('Prod_dVin/1', 'iL_mux/1');
wire('Vo_node/1', 'iL_mux/2');
wire('iL_mux/1', 'diL_dt/1');
wire('diL_dt/1', 'Int_iL/1');

wire('Int_vC/1', 'Vo_mux/1');
wire('Int_iL/1', 'Vo_mux/2');
wire('Vo_mux/1', 'Vo_node/1');

wire('Int_iL/1', 'vC_mux/1');
wire('Vo_node/1', 'vC_mux/2');
wire('vC_mux/1', 'dvC_dt/1');
wire('dvC_dt/1', 'Int_vC/1');

wire('Sim_Clock/1', 'Sw_Ripple_100k/1');
wire('Sim_Clock/1', 'Sine_Inj_Src/1');
wire('Vo_node/1', 'Vo_with_rip/1');
wire('Sw_Ripple_100k/1', 'Vo_with_rip/2');

wire('Vo_with_rip/1', 'Inj_Sum/1');
wire('Sine_Inj_Src/1', 'Inj_Sum/2');

wire('Vo_with_rip/1', 'Meas_vy_sum/1');
wire('Noise_CHB/1', 'Meas_vy_sum/2');
wire('Meas_vy_sum/1', 'Log_vy/1');

wire('Inj_Sum/1', 'Meas_vx_sum/1');
wire('Noise_CHA/1', 'Meas_vx_sum/2');
wire('Meas_vx_sum/1', 'Log_vx/1');

wire('Vref_const/1', 'Err_sum/1');
wire('Inj_Sum/1', 'Err_sum/2');
wire('Err_sum/1', 'Gc_K/1');
wire('Gc_K/1', 'Gc_Int/1');
wire('Gc_Int/1', 'LeadLag_1/1');
wire('LeadLag_1/1', 'LeadLag_2/1');
wire('LeadLag_2/1', 'Duty_Sat/1');
wire('Duty_Sat/1', 'Log_duty/1');

save_system(mdl, modelPath);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, modelPath);
close_system(mdl, 0);

function h = blk(libPath, btype, name, pos, varargin)
    h = add_block([libPath btype], [mdl '/' name], 'Position', pos, varargin{:});
end
function wire(srcPort, dstPort)
    add_line(mdl, srcPort, dstPort, 'autorouting', 'smart');
end
end

function modelPath = buildTL431SweepModel(root, mdl, p6, overwrite)
modelPath = fullfile(root, [mdl '.slx']);
if bdIsLoaded(mdl)
    if ~overwrite, error('Model %s is already loaded.', mdl); end
    close_system(mdl, 0);
end
if isfile(modelPath)
    if ~overwrite, error('Model file %s already exists.', modelPath); end
    delete(modelPath);
end

load_system('simulink');
new_system(mdl);
mw = get_param(mdl, 'ModelWorkspace');

% Hshape = 1 / (1 + s/(wn*Qp) + (s/wn)^2) in controllable canonical SS
wn = p6.wn; Qp = p6.Qp;
Ah = [0, 1; -wn^2, -wn/Qp]; Bh = [0; wn^2]; Ch = [1, 0]; Dh = 0;

vars = struct( ...
    'A_cl', p6.A_cl, 'B_cl', p6.B_cl, 'C_cl', p6.C_cl, 'D_cl', p6.D_cl, ...
    'Ah', Ah, 'Bh', Bh, 'Ch', Ch, 'Dh', Dh, ...
    'Rtop', p6.Rtop, 'Rled', p6.Rled, 'Cc', p6.Cc, 'Rpull', p6.Rpull, ...
    'CTR', 1.0, 'wp_opto', 2*pi*10e3, 'inj_mode', 1.0, ...
    'A_inj', 0.02, 'f_inj', 4000.0, 't_inj', 0.2e-3, 'dt_sim', 1.0e-6);
fnm = fieldnames(vars);
for k = 1:numel(fnm), assignin(mw, fnm{k}, vars.(fnm{k})); end

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '6.0e-3', 'EnableMultiTasking', 'off', ...
    'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
cont = 'simulink/Continuous/';
rte  = 'simulink/Signal Routing/';
udf  = 'simulink/User-Defined Functions/';
snk  = 'simulink/Sinks/';

% Top Row: Flyback PCMC Plant (Gvc = Gvc_base * Hshape)
blk(cont, 'State-Space', 'Flyback_PCMC', [120 46 250 96], ...
    'A', 'A_cl', 'B', 'B_cl', 'C', 'C_cl', 'D', 'D_cl', 'X0', '[0;0]');
blk(cont, 'State-Space', 'HF_Sampling_Shape', [300 46 430 96], ...
    'A', 'Ah', 'B', 'Bh', 'C', 'Ch', 'D', 'Dh', 'X0', '[0;0]');

% Sine Injection between v_y (Vo) and v_x (downstream)
blk(src, 'Clock', 'Sim_Clock', [480 12 512 38]);
blk(udf, 'Fcn', 'Sine_Inj_Src', [540 8 680 42], ...
    'Expr', '(u(1) >= t_inj) * A_inj * sin(2*pi*f_inj*(u(1) - t_inj))');
blk(mat, 'Sum', 'Inj_Sum', [730 52 758 90], 'Inputs', '|++', 'ShowName', 'off');

% Sinks
blk(snk, 'To Workspace', 'Log_vy', [820 12 900 38], 'VariableName', 'vy_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_vx', [820 58 900 84], 'VariableName', 'vx_log', 'SaveFormat', 'Array');

% Bottom Row: Fast Lane (750 Ohm) + Slow Lane (38k + 22nF) + Optocoupler Pole
% Switch selects whether Fast Lane sees v_x (inj_mode=1, Point A) or bypasses v_inj via v_y (inj_mode=2, Point B)
blk(src, 'Constant', 'Inj_Mode_Const', [630 144 688 170], 'Value', 'inj_mode', 'BlockMirror', 'on');
blk(rte, 'Switch', 'Fast_Lane_Sel', [550 126 588 192], ...
    'Criteria', 'u2 > Threshold', 'Threshold', '1.5', 'BlockMirror', 'on');
blk(mat, 'Gain', 'Fast_1_Rled', [416 144 494 176], 'Gain', '1/Rled', 'BlockMirror', 'on');

blk(mat, 'Gain', 'Slow_Gain', [550 228 656 260], 'Gain', '1/(Cc*Rtop*Rled)', 'BlockMirror', 'on');
blk(cont, 'Integrator', 'TL431_Cc_Int', [438 228 476 260], 'InitialCondition', '0', 'BlockMirror', 'on');

blk(mat, 'Sum', 'LED_Curr_Sum', [340 166 368 206], 'Inputs', '|++', 'BlockMirror', 'on', 'ShowName', 'off');
blk(cont, 'State-Space', 'Opto_Pole', [194 166 300 206], ...
    'A', '-wp_opto', 'B', 'wp_opto', 'C', '1', 'D', '0', 'X0', '0', 'BlockMirror', 'on');
blk(mat, 'Gain', 'Opto_Neg_Gain', [60 170 156 202], 'Gain', '-CTR*Rpull', 'BlockMirror', 'on');

% Wiring
wire('Flyback_PCMC/1', 'HF_Sampling_Shape/1');
wire('Sim_Clock/1', 'Sine_Inj_Src/1');
wire('HF_Sampling_Shape/1', 'Inj_Sum/1');
wire('Sine_Inj_Src/1', 'Inj_Sum/2');

wire('HF_Sampling_Shape/1', 'Log_vy/1');
wire('Inj_Sum/1', 'Log_vx/1');

% Fast lane selector: port1 = v_y (when inj_mode > 1.5, Point B bypass!), port3 = v_x (when inj_mode <= 1.5, Point A)
wire('HF_Sampling_Shape/1', 'Fast_Lane_Sel/1');
wire('Inj_Mode_Const/1', 'Fast_Lane_Sel/2');
wire('Inj_Sum/1', 'Fast_Lane_Sel/3');
wire('Fast_Lane_Sel/1', 'Fast_1_Rled/1');

% Slow lane always sees v_x
wire('Inj_Sum/1', 'Slow_Gain/1');
wire('Slow_Gain/1', 'TL431_Cc_Int/1');

wire('Fast_1_Rled/1', 'LED_Curr_Sum/1');
wire('TL431_Cc_Int/1', 'LED_Curr_Sum/2');
wire('LED_Curr_Sum/1', 'Opto_Pole/1');
wire('Opto_Pole/1', 'Opto_Neg_Gain/1');
wire('Opto_Neg_Gain/1', 'Flyback_PCMC/1');

save_system(mdl, modelPath);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, modelPath);
close_system(mdl, 0);

function h = blk(libPath, btype, name, pos, varargin)
    h = add_block([libPath btype], [mdl '/' name], 'Position', pos, varargin{:});
end
function wire(srcPort, dstPort)
    add_line(mdl, srcPort, dstPort, 'autorouting', 'smart');
end
end
