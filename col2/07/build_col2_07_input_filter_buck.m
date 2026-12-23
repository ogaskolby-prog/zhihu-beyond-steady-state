function modelPath = build_col2_07_input_filter_buck(overwrite)
%BUILD_COL2_07_INPUT_FILTER_BUCK Build flat nonlinear averaged Simulink R2024a model
%   Coupled Input LC EMI Filter + switchable Parallel RC Damper (Cd, Rd)
%   + Nonlinear Averaged CCM VMC Buck (d*v_bus and d*i_L products, duty clamped [0.02, 0.95])
%   + Type III Voltage Compensator. Zero algebraic loops. Fixed-step ode4.

if nargin < 1, overwrite = false; end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_07_input_filter_buck';
modelPath = fullfile(root, [mdl '.slx']);

if bdIsLoaded(mdl)
    if strcmp(get_param(mdl, 'Dirty'), 'on'), error('Model %s has unsaved changes.', mdl); end
    if ~overwrite, error('Model %s is already loaded.', mdl); end
    close_system(mdl, 0);
end
if isfile(modelPath)
    if ~overwrite, error('Model file %s already exists.', modelPath); end
    delete(modelPath);
end

matFile = fullfile(root, 'part07_analytical_data.mat');
if ~isfile(matFile), verify_input_filter_stability(); end
data = load(matFile);
p = data.results.p;

load_system('simulink');
new_system(mdl);
mw = get_param(mdl, 'ModelWorkspace');

% Each lead/lag uses x' = wp*(u-x), y = k*u+(1-k)*x, k = wp/wz.
% Initialize x = u = D0 on both sections. No spurious duty saturation.
wz1 = 2*pi*p.fz1; wz2 = 2*pi*p.fz2; wp1 = 2*pi*p.fp1; wp2 = 2*pi*p.fp2;
IoPre = p.Io-1;
VsDefault = p.Vin_nom + p.RLf*p.Pin/p.Vin_nom;
Ppre = IoPre*(p.Vo+p.RL*IoPre);
v_bus0 = (VsDefault+sqrt(VsDefault^2-4*p.RLf*Ppre))/2;
Iin0 = Ppre/v_bus0;
D0 = (p.Vo+IoPre*p.RL)/v_bus0;

vars = struct( ...
    'Vin_dc', VsDefault, 'Vo_ref', p.Vo, 'Rload', p.Rload, ...
    'L_buck', p.L, 'RL_buck', p.RL, 'Co_buck', p.Co, 'Re_buck', p.Re, ...
    'Lf_in', p.Lf, 'RLf_in', p.RLf, 'Cf_in', p.Cf, 'RCf_in', p.RCf, ...
    'Cd_in', p.Cd, 'Gd_in', 0.0, 'filt_en', 1.0, ...
    'K_gc', p.K_gc, 'wz1', wz1, 'wz2', wz2, 'wp1', wp1, 'wp2', wp2, ...
    'D0', D0, 'IL0', IoPre, 'vCo0', p.Vo, 'iLf0', Iin0, 'vbus0', v_bus0, ...
    't_step', 1.0e-3, 'i_step_pre', -1.0, 'i_step_post', 0.0, 'dt_sim', 1.0e-6);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '25.0e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
cont = 'simulink/Continuous/';
disc = 'simulink/Discontinuities/';
rte  = 'simulink/Signal Routing/';
udf  = 'simulink/User-Defined Functions/';
snk  = 'simulink/Sinks/';

%% --- Top Row: Input Source + Nonlinear LC EMI Filter & Parallel RC Damper ---
blk(src, 'Constant', 'Vin_src', [20 52 72 80], 'Value', 'Vin_dc');
blk(src, 'Step', 'Load_step', [640 24 700 52], 'Time', 't_step', 'Before', 'i_step_pre', 'After', 'i_step_post');

% Explicit bus-node algebraic solver via Fcn block (zero algebraic loop: depends only on states & d!)
% u = [i_Lf, v_Cf, v_Cd, i_in] -> v_bus_filt = (i_Lf - i_in + v_Cf/RCf + Gd*v_Cd) / (1/RCf + Gd)
blk(rte, 'Mux', 'Bus_mux', [220 112 228 192], 'Inputs', '4', 'ShowName', 'off');
blk(udf, 'Fcn', 'Bus_node_KCL', [256 136 392 168], ...
    'Expr', '(u(1) - u(4) + u(2)/RCf_in + Gd_in*u(3)) / (1/RCf_in + Gd_in)');
blk(rte, 'Switch', 'Filter_Bypass', [432 82 468 156], ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
blk(src, 'Constant', 'Filt_Enable', [368 106 410 130], 'Value', 'filt_en', 'ShowName', 'off');

% Input filter integrators: i_Lf, v_Cf, v_Cd
blk(udf, 'Fcn', 'diLf_dt', [100 52 192 80], 'Expr', '(u(1) - RLf_in*u(2) - u(3)) / Lf_in');
blk(rte, 'Mux', 'iLf_mux', [84 52 90 80], 'Inputs', '3', 'ShowName', 'off');
blk(cont, 'Integrator', 'Int_iLf', [216 52 250 80], 'InitialCondition', 'iLf0');

blk(udf, 'Fcn', 'dvCf_dt', [100 112 192 140], 'Expr', '(u(1) - u(2)) / (Cf_in * RCf_in)');
blk(rte, 'Mux', 'vCf_mux', [84 112 90 140], 'Inputs', '2', 'ShowName', 'off');
blk(cont, 'Integrator', 'Int_vCf', [216 218 250 246], 'InitialCondition', 'vbus0');

blk(udf, 'Fcn', 'dvCd_dt', [100 172 192 200], 'Expr', 'Gd_in * (u(1) - u(2)) / Cd_in');
blk(rte, 'Mux', 'vCd_mux', [84 172 90 200], 'Inputs', '2', 'ShowName', 'off');
blk(cont, 'Integrator', 'Int_vCd', [216 274 250 302], 'InitialCondition', 'vbus0');

%% --- Middle Right: Nonlinear Buck Power Stage (d*v_bus, d*i_L) ---
blk(mat, 'Product', 'Prod_dvbus', [524 106 556 142], 'Inputs', '**');
blk(mat, 'Product', 'Prod_diL',   [524 226 556 262], 'Inputs', '**');

% Buck inductor: diL/dt = (d*v_bus - RL*i_L - v_o) / L
blk(rte, 'Mux', 'iL_mux', [600 114 606 164], 'Inputs', '3', 'ShowName', 'off');
blk(udf, 'Fcn', 'diL_dt', [628 124 720 154], 'Expr', '(u(1) - RL_buck*u(2) - u(3)) / L_buck');
blk(cont, 'Integrator', 'Int_iL', [748 124 782 154], 'InitialCondition', 'IL0');

% Output node: v_o = (Rload/(Rload+Re))*(v_Co + Re*(i_L - i_step))
blk(rte, 'Mux', 'Vo_mux', [830 88 836 144], 'Inputs', '3', 'ShowName', 'off');
blk(udf, 'Fcn', 'Vo_node', [860 100 960 132], ...
    'Expr', '(Rload/(Rload + Re_buck)) * (u(1) + Re_buck*(u(2) - u(3)))');

% Output capacitor: dvCo/dt = (i_L - i_step - v_o/Rload) / Co
blk(rte, 'Mux', 'vCo_mux', [830 176 836 226], 'Inputs', '3', 'ShowName', 'off');
blk(udf, 'Fcn', 'dvCo_dt', [860 186 960 216], 'Expr', '(u(1) - u(2) - u(3)/Rload) / Co_buck');
blk(cont, 'Integrator', 'Int_vCo', [988 186 1022 216], 'InitialCondition', 'vCo0');

%% --- Bottom Row: Type III Voltage Compensator (Strict Proper, Equilibrium Initialized) ---
blk(src, 'Constant', 'Vref_const', [960 326 1010 354], 'Value', 'Vo_ref', 'BlockMirror', 'on');
blk(mat, 'Sum', 'Err_sum', [896 322 924 362], 'Inputs', '|+-', 'BlockMirror', 'on', 'ShowName', 'off');
blk(mat, 'Gain', 'Gc_K', [816 326 868 358], 'Gain', 'K_gc', 'BlockMirror', 'on');
blk(cont, 'Integrator', 'Gc_Int', [750 326 786 358], 'InitialCondition', 'D0', 'BlockMirror', 'on');
blk(cont, 'State-Space', 'LeadLag_1', [612 322 720 362], ...
    'A', '-wp1', 'B', 'wp1', 'C', '1-wp1/wz1', 'D', 'wp1/wz1', 'X0', 'D0', 'BlockMirror', 'on');
blk(cont, 'State-Space', 'LeadLag_2', [476 322 584 362], ...
    'A', '-wp2', 'B', 'wp2', 'C', '1-wp2/wz2', 'D', 'wp2/wz2', 'X0', 'D0', 'BlockMirror', 'on');
blk(disc, 'Saturation', 'Duty_Sat', [404 326 444 358], 'UpperLimit', '0.95', 'LowerLimit', '0.02', 'BlockMirror', 'on');

%% --- Sinks ---
blk(snk, 'To Workspace', 'Log_vo',   [1020 102 1094 128], 'VariableName', 'vo_log',   'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_vbus', [514  36  588  62],  'VariableName', 'vbus_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_iL',   [820  36  894  62],  'VariableName', 'iL_log',   'SaveFormat', 'Array');

%% --- Wiring ---
blk(snk, 'To Workspace', 'Log_duty', [246 326 338 358], 'VariableName', 'duty_log', 'SaveFormat', 'Array', 'BlockMirror', 'on');
% Input filter bypass switch: port1=v_bus_filt (when filt_en>0.5), port3=Vin_dc (standalone)
wire('Bus_node_KCL/1', 'Filter_Bypass/1');
wire('Filt_Enable/1',  'Filter_Bypass/2');
wire('Vin_src/1',      'Filter_Bypass/3');

% iLf dynamics
wire('Vin_src/1',       'iLf_mux/1');
wire('Int_iLf/1',       'iLf_mux/2');
wire('Filter_Bypass/1', 'iLf_mux/3');
wire('iLf_mux/1',       'diLf_dt/1');
wire('diLf_dt/1',       'Int_iLf/1');

% vCf dynamics
wire('Filter_Bypass/1', 'vCf_mux/1');
wire('Int_vCf/1',       'vCf_mux/2');
wire('vCf_mux/1',       'dvCf_dt/1');
wire('dvCf_dt/1',       'Int_vCf/1');

% vCd dynamics
wire('Filter_Bypass/1', 'vCd_mux/1');
wire('Int_vCd/1',       'vCd_mux/2');
wire('vCd_mux/1',       'dvCd_dt/1');
wire('dvCd_dt/1',       'Int_vCd/1');

% Bus_node_KCL inputs: [i_Lf, v_Cf, v_Cd, i_in]
wire('Int_iLf/1',  'Bus_mux/1');
wire('Int_vCf/1',  'Bus_mux/2');
wire('Int_vCd/1',  'Bus_mux/3');
wire('Prod_diL/1', 'Bus_mux/4');
wire('Bus_mux/1',  'Bus_node_KCL/1');

% Nonlinear Buck products
wire('Filter_Bypass/1', 'Prod_dvbus/1');
wire('Duty_Sat/1',      'Prod_dvbus/2');
wire('Duty_Sat/1',      'Prod_diL/1');
wire('Int_iL/1',        'Prod_diL/2');

% Buck iL dynamics
wire('Prod_dvbus/1', 'iL_mux/1');
wire('Int_iL/1',     'iL_mux/2');
wire('Vo_node/1',    'iL_mux/3');
wire('iL_mux/1',     'diL_dt/1');
wire('diL_dt/1',     'Int_iL/1');

% Buck Vo node & vCo dynamics
wire('Int_vCo/1',   'Vo_mux/1');
wire('Int_iL/1',    'Vo_mux/2');
wire('Load_step/1', 'Vo_mux/3');
wire('Vo_mux/1',    'Vo_node/1');

wire('Int_iL/1',    'vCo_mux/1');
wire('Load_step/1', 'vCo_mux/2');
wire('Vo_node/1',   'vCo_mux/3');
wire('vCo_mux/1',   'dvCo_dt/1');
wire('dvCo_dt/1',   'Int_vCo/1');

% Voltage feedback loop
wire('Vref_const/1', 'Err_sum/1');
wire('Vo_node/1',    'Err_sum/2');
wire('Err_sum/1',    'Gc_K/1');
wire('Gc_K/1',       'Gc_Int/1');
wire('Gc_Int/1',     'LeadLag_1/1');
wire('LeadLag_1/1',  'LeadLag_2/1');
wire('LeadLag_2/1',  'Duty_Sat/1');

% Logs
wire('Duty_Sat/1', 'Log_duty/1');
wire('Vo_node/1',       'Log_vo/1');
wire('Filter_Bypass/1', 'Log_vbus/1');
wire('Int_iL/1',        'Log_iL/1');

save_system(mdl, modelPath);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, modelPath);
fprintf('Built and updated %s successfully (zero algebraic loops).\n', modelPath);

function h = blk(libPath, btype, name, pos, varargin)
    h = add_block([libPath btype], [mdl '/' name], 'Position', pos, varargin{:});
end
function wire(srcPort, dstPort)
    add_line(mdl, srcPort, dstPort, 'autorouting', 'smart');
end
end
