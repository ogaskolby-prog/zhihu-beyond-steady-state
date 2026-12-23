function modelPath = build_col2_03_boost_rhpz(overwrite)
%BUILD_COL2_03_BOOST_RHPZ Build flat Simulink R2024a synchronous CCM Boost model
%   Exact nonlinear bilinear Boost plant (pure math + Integrator blocks, no algebraic loops),
%   Average CMC (strictly proper Gcv & Gci), switchable open-loop duty step (ol_mode=1),
%   switchable 100 kHz rising-sawtooth PWM (sim_mode=1) vs averaged duty (sim_mode=0).
%   Zero algebraic loops guaranteed: both compensators have D == 0 and states come from Integrators.

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_03_boost_rhpz';
modelPath = fullfile(root, [mdl '.slx']);

if bdIsLoaded(mdl)
    if strcmp(get_param(mdl, 'Dirty'), 'on') && ~overwrite
        error('Model %s has unsaved changes. Save first or pass overwrite=true.', mdl);
    end
    if ~overwrite
        error('Model %s is already loaded. Pass overwrite=true to rebuild.', mdl);
    end
    close_system(mdl, 0);
end
if isfile(modelPath)
    if ~overwrite
        error('Model file %s already exists. Pass overwrite=true to rebuild.', modelPath);
    end
    delete(modelPath);
end

matFile = fullfile(root, 'part03_analytical_data.mat');
if ~isfile(matFile)
    verify_boost_rhpz_stability();
end
data = load(matFile);
p = data.results.p;
op12 = data.results.ops_base{2};

[Av, Bv, Cv, Dv, x0_v] = makeCompSS(data.Gcv_A, op12.IL);
[Ai, Bi, Ci, Di, x0_i] = makeCompSS(data.Gci_base, op12.D);
assert(abs(Dv) < 1e-12 && abs(Di) < 1e-12, 'Compensators must be strictly proper (D == 0).');

load_system('simulink');
new_system(mdl);

mw = get_param(mdl, 'ModelWorkspace');
alpha = p.Rload / (p.Rload + p.Resr);
vars = struct( ...
    'Vin', p.Vin_nom, 'Vref', p.Vo, 'Tsw', p.Tsw, 'dt_sim', 50e-9, ...
    'L', p.L_base, 'RL', p.RL_base, 'C', p.C_base, 'Resr', p.Resr, ...
    'Rload', p.Rload, 'alpha_r', alpha, ...
    'IL0', op12.IL, 'VC0', p.Vo, 'D_init', op12.D, 'd_step_amp', 0.08, ...
    'ol_mode', 0, 'sim_mode', 1, ...
    't_step', 0.5e-3, 'i_step_amp', 1.0, ...
    't_vref_step', 0.5e-3, 'vref_step_amp', 0.0, ...
    'Av', Av, 'Bv', Bv, 'Cv', Cv, 'Dv', Dv, 'x0_v', x0_v, ...
    'Ai', Ai, 'Bi', Bi, 'Ci', Ci, 'Di', Di, 'x0_i', x0_i);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '4.0e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off', 'SampleTimeColors', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
lim  = 'simulink/Discontinuities/';
cont = 'simulink/Continuous/';
log  = 'simulink/Logic and Bit Operations/';
sig  = 'simulink/Signal Attributes/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

%% --- Row 1: Reference & Cascaded Average CMC Forward Path ---
blk(src, 'Constant', 'Vref_base', [20 82 68 110], 'Value', 'Vref');
blk(src, 'Step',     'Vref_step', [20 128 68 156], 'Time', 't_vref_step', 'Before', '0', 'After', 'vref_step_amp');
blk(mat, 'Sum',      'Vref_sum',  [98 92 126 126], 'Inputs', '++', 'NamePlacement', 'alternate');

blk(mat,  'Sum',         'Voltage_error', [156 90 186 128], 'Inputs', '|+-', 'NamePlacement', 'alternate');
blk(cont, 'State-Space', 'Outer_Gcv',     [218 82 312 136], 'A', 'Av', 'B', 'Bv', 'C', 'Cv', 'D', 'Dv', 'X0', 'x0_v');
blk(lim,  'Saturation',  'Iref_limit',    [340 94 388 124], 'UpperLimit', '12', 'LowerLimit', '0');

blk(mat,  'Sum',         'Current_error', [420 90 450 128], 'Inputs', '|+-', 'NamePlacement', 'alternate');
blk(cont, 'State-Space', 'Inner_Gci',     [480 82 574 136], 'A', 'Ai', 'B', 'Bi', 'C', 'Ci', 'D', 'Di', 'X0', 'x0_i');
blk(lim,  'Saturation',  'Duty_limit',    [602 94 650 124], 'UpperLimit', '0.85', 'LowerLimit', '0.05');

%% --- Open-loop / Closed-loop Selector ---
blk(src, 'Constant', 'OL_D_base', [520 198 568 224], 'Value', 'D_init');
blk(src, 'Step',     'OL_D_step', [520 236 568 262], 'Time', 't_step', 'Before', '0', 'After', 'd_step_amp');
blk(mat, 'Sum',      'OL_D_sum',  [596 206 624 242], 'Inputs', '++');
blk(src, 'Constant', 'OL_mode',   [602 152 652 178], 'Value', 'ol_mode');
blk(rte, 'Switch',   'OL_or_CL',  [684 102 722 162], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

%% --- 100 kHz Rising-Sawtooth PWM Modulator ---
blk(src,  'Clock',                'Sim_clock',     [602 288 634 314]);
blk(src,  'Constant',             'Tsw_const',     [602 328 640 354], 'Value', 'Tsw');
blk(mat,  'Math Function',        'Mod_Tsw',       [668 292 714 344], 'Operator', 'rem');
blk(mat,  'Gain',                 'Norm_ramp',     [738 302 786 334], 'Gain', '1/Tsw');
blk(log,  'Relational Operator',  'PWM_cmp',       [756 174 790 218], 'Operator', '>');
blk(sig,  'Data Type Conversion', 'PWM_to_double', [814 180 864 212], 'OutDataTypeStr', 'double');
blk(src,  'Constant',             'Mode_ctrl',     [814 128 864 154], 'Value', 'sim_mode');
blk(rte,  'Switch',               'Sw_or_Avg',     [894 114 932 172], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

%% --- Nonlinear Bilinear CCM Boost Plant (Zero Algebraic Loops) ---
% Row A (y ~ 115..160): u_bar = 1 - u, i_diode = u_bar * iL, i_net = i_diode - i_step
blk(src,  'Constant', 'One_const',   [960 72 992 98],   'Value', '1');
blk(mat,  'Sum',      'Sum_ubar',    [1018 82 1044 116], 'Inputs', '+-');
blk(mat,  'Product',  'Prod_idiode', [1082 92 1114 130], 'Inputs', '**');
blk(src,  'Step',     'Load_step',   [1018 232 1068 260], 'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(mat,  'Sum',      'Sum_inet',    [1146 104 1172 142], 'Inputs', '+-');

% Capacitor & Vo algebraic output (using Integrator vC, safe for Resr >= 0)
blk(mat,  'Gain', 'Gain_Resr',    [1208 82 1254 110],  'Gain', 'Resr');
blk(mat,  'Sum',  'Sum_vo',       [1284 90 1310 128],  'Inputs', '++');
blk(mat,  'Gain', 'Gain_alpha_v', [1338 94 1384 124],  'Gain', 'alpha_r');

blk(mat,  'Gain',       'Gain_invR',    [1208 164 1254 192], 'Gain', '1/Rload');
blk(mat,  'Sum',        'Sum_ic',       [1284 148 1310 186], 'Inputs', '+-');
blk(mat,  'Gain',       'Gain_alpha_i', [1338 152 1384 182], 'Gain', 'alpha_r');
blk(mat,  'Gain',       'Gain_invC',    [1408 152 1450 182], 'Gain', '1/C');
blk(cont, 'Integrator', 'Int_vC',       [1474 152 1510 182], 'InitialCondition', 'VC0');

% Inductor branch (bottom of plant)
blk(src,  'Constant',   'Vin_const', [1146 276 1188 304], 'Value', 'Vin');
blk(mat,  'Product',    'Prod_uvo',  [1146 328 1178 364], 'Inputs', '**');
blk(mat,  'Gain',       'Gain_RL',   [1146 382 1188 410], 'Gain', 'RL');
blk(mat,  'Sum',        'Sum_vL',    [1224 322 1252 378], 'Inputs', '+--');
blk(mat,  'Gain',       'Gain_invL', [1284 336 1326 366], 'Gain', '1/L');
blk(cont, 'Integrator', 'Int_iL',    [1352 336 1388 366], 'InitialCondition', 'IL0');

% Internal Goto/From tags inside plant keep diagram crisp (no tangled internal wires)
blk(rte, 'Goto', 'Goto_ubar', [1060 36 1118 58], 'GotoTag', 'u_bar', 'TagVisibility', 'local');
blk(rte, 'Goto', 'Goto_vo',   [1414 58 1468 80], 'GotoTag', 'vo_sig', 'TagVisibility', 'local');
blk(rte, 'Goto', 'Goto_vC',   [1536 156 1588 178], 'GotoTag', 'vC_sig', 'TagVisibility', 'local');
blk(rte, 'Goto', 'Goto_iL',   [1414 340 1466 362], 'GotoTag', 'iL_sig', 'TagVisibility', 'local');

blk(rte, 'From', 'From_iL_d',  [998 134 1048 156], 'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vC_vo', [1208 122 1258 144], 'GotoTag', 'vC_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_ubar',  [1078 330 1128 352], 'GotoTag', 'u_bar',  'ShowName', 'off');
blk(rte, 'From', 'From_vo_L',  [1078 358 1128 380], 'GotoTag', 'vo_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_iL_RL', [1078 386 1128 408], 'GotoTag', 'iL_sig', 'ShowName', 'off');

%% --- Logging Sinks ---
blk(snk, 'To Workspace', 'Log_vo', [1496 96 1568 122], 'VariableName', 'vo_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_iL', [1496 312 1568 338], 'VariableName', 'iL_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_d',  [756 38 824 64],    'VariableName', 'd_log',  'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_u',  [960 22 1028 48],   'VariableName', 'u_log',  'SaveFormat', 'Array');

%% --- Connections: Forward Path ---
wire('Vref_base/1',      'Vref_sum/1');
wire('Vref_step/1',      'Vref_sum/2');
wire('Vref_sum/1',       'Voltage_error/1');
wire('Voltage_error/1',  'Outer_Gcv/1');
wire('Outer_Gcv/1',      'Iref_limit/1');
wire('Iref_limit/1',     'Current_error/1');
wire('Current_error/1',  'Inner_Gci/1');
wire('Inner_Gci/1',      'Duty_limit/1');

wire('OL_D_base/1',      'OL_D_sum/1');
wire('OL_D_step/1',      'OL_D_sum/2');
wire('OL_D_sum/1',       'OL_or_CL/1');
wire('OL_mode/1',        'OL_or_CL/2');
wire('Duty_limit/1',     'OL_or_CL/3');

wire('OL_or_CL/1',       'Log_d/1');
wire('OL_or_CL/1',       'Sw_or_Avg/3');
wire('OL_or_CL/1',       'PWM_cmp/1');

wire('Sim_clock/1',      'Mod_Tsw/1');
wire('Tsw_const/1',      'Mod_Tsw/2');
wire('Mod_Tsw/1',        'Norm_ramp/1');
wire('Norm_ramp/1',      'PWM_cmp/2');
wire('PWM_cmp/1',        'PWM_to_double/1');
wire('PWM_to_double/1',  'Sw_or_Avg/1');
wire('Mode_ctrl/1',      'Sw_or_Avg/2');

wire('Sw_or_Avg/1',      'Log_u/1');
wire('One_const/1',      'Sum_ubar/1');
wire('Sw_or_Avg/1',      'Sum_ubar/2');

%% --- Connections: Plant Internal ---
wire('Sum_ubar/1',     'Goto_ubar/1');
wire('Sum_ubar/1',     'Prod_idiode/1');
wire('From_iL_d/1',    'Prod_idiode/2');
wire('Prod_idiode/1',  'Sum_inet/1');
wire('Load_step/1',    'Sum_inet/2');

wire('Sum_inet/1',     'Gain_Resr/1');
wire('Gain_Resr/1',    'Sum_vo/1');
wire('From_vC_vo/1',   'Sum_vo/2');
wire('Sum_vo/1',       'Gain_alpha_v/1');
wire('Gain_alpha_v/1', 'Goto_vo/1');
wire('Gain_alpha_v/1', 'Log_vo/1');

wire('Sum_inet/1',     'Sum_ic/1');
wire('From_vC_vo/1',   'Gain_invR/1');
wire('Gain_invR/1',    'Sum_ic/2');
wire('Sum_ic/1',       'Gain_alpha_i/1');
wire('Gain_alpha_i/1', 'Gain_invC/1');
wire('Gain_invC/1',    'Int_vC/1');
wire('Int_vC/1',       'Goto_vC/1');

wire('Vin_const/1',    'Sum_vL/1');
wire('From_ubar/1',    'Prod_uvo/1');
wire('From_vo_L/1',    'Prod_uvo/2');
wire('Prod_uvo/1',     'Sum_vL/2');
wire('From_iL_RL/1',   'Gain_RL/1');
wire('Gain_RL/1',      'Sum_vL/3');
wire('Sum_vL/1',       'Gain_invL/1');
wire('Gain_invL/1',    'Int_iL/1');
wire('Int_iL/1',       'Goto_iL/1');
wire('Int_iL/1',       'Log_iL/1');

%% --- Clean Outer & Inner Feedback Return Wires (Right-to-Left, Zero Crossings) ---
l_iL = add_line(mdl, 'Int_iL/1', 'Current_error/2', 'autorouting', 'off');
set_param(l_iL, 'Points', [1400 351; 1400 442; 435 442; 435 128]);

l_vo = add_line(mdl, 'Gain_alpha_v/1', 'Voltage_error/2', 'autorouting', 'off');
set_param(l_vo, 'Points', [1400 109; 1400 12; 1605 12; 1605 474; 171 474; 171 128]);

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

function [Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, y0)
sys = ss(minreal(Gc));
Ac = sys.A; Bc = sys.B; Cc = sys.C; Dc = sys.D;
v0 = null(Ac);
assert(size(v0, 2) == 1 && abs(Cc * v0) > 1e-12, ...
    'Compensator must have exactly one integrator mode.');
x0_c = v0 * (y0 / (Cc * v0));
assert(norm(Ac * x0_c) < 1e-8 && abs(Cc * x0_c - y0) < 1e-10, ...
    'Compensator equilibrium init failed.');
end
