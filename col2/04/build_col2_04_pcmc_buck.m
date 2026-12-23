function modelPath = build_col2_04_pcmc_buck(overwrite)
%BUILD_COL2_04_PCMC_BUCK Build flat Simulink R2024a synchronous CCM Buck PCMC model
%   Fixed-frequency 100 kHz clock + true reset-dominant RS latch (Unit Delay Ts=dt_sim)
%   + 250 ns leading-edge blanking (LEB) + D_max=0.92 clamp + slope compensation ramp ma*tau.
%   Zero algebraic loops guaranteed. Supports ol_mode=1 (fixed I_cmd) & ol_mode=0 (Type II outer loop).

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_04_pcmc_buck';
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

matFile = fullfile(root, 'part04_analytical_data.mat');
if ~isfile(matFile)
    verify_pcmc_subharmonic();
end
data = load(matFile);
p = data.results.p;
Gc = data.Gcvs{5}; % default: ma = 0.75*m2 Type II
[Av, Bv, Cv, Dv, x0_v] = makeCompSS(Gc, p.Ipk_ss + 0.75*p.m2*p.D*p.Tsw);

load_system('simulink');
new_system(mdl);

mw = get_param(mdl, 'ModelWorkspace');
alpha = p.Rload / (p.Rload + p.Resr);
vars = struct( ...
    'Vin', p.Vin, 'Vref', p.Vo, 'Tsw', p.Tsw, 'dt_sim', 50e-9, ...
    'L', p.L, 'RL', p.RL, 'C', p.C, 'Resr', p.Resr, ...
    'Rload', p.Rload, 'alpha_r', alpha, ...
    'IL0', p.Ival_ss, 'VC0', p.Vo, ...
    'ma_slope', 0.75 * p.m2, ...
    'I_cmd_ol', p.Ipk_ss + 0.75 * p.m2 * p.D * p.Tsw, ...
    'ol_mode', 1, 't_step', 0.5e-3, 'i_step_amp', 0.0, ...
    't_set', 150e-9, 't_blank', 250e-9, 'd_max', 0.92, ...
    'Av', Av, 'Bv', Bv, 'Cv', Cv, 'Dv', Dv, 'x0_v', x0_v);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '0.5e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
lim  = 'simulink/Discontinuities/';
cont = 'simulink/Continuous/';
disc = 'simulink/Discrete/';
log  = 'simulink/Logic and Bit Operations/';
sig  = 'simulink/Signal Attributes/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

%% --- Row 1: Outer Voltage Loop & Command Selector ---
blk(src,  'Constant',    'Vref_const',    [20 72 70 100],   'Value', 'Vref');
blk(mat,  'Sum',         'Voltage_error', [106 68 136 108], 'Inputs', '|+-', 'NamePlacement', 'alternate');
blk(cont, 'State-Space', 'Outer_TypeII',  [172 60 272 116], 'A', 'Av', 'B', 'Bv', 'C', 'Cv', 'D', 'Dv', 'X0', 'x0_v');
blk(lim,  'Saturation',  'Icmd_limit',    [304 72 354 104], 'UpperLimit', '12', 'LowerLimit', '0', 'ShowName', 'off');

blk(src,  'Constant', 'Icmd_ol_const', [216 144 288 170], 'Value', 'I_cmd_ol', 'ShowName', 'off');
blk(src,  'Constant', 'OL_mode_const', [304 114 358 140], 'Value', 'ol_mode', 'ShowName', 'off');
blk(rte,  'Switch',   'Cmd_select',    [390 88 430 148],  'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

%% --- Row 2: 100 kHz Clock, Ramp, LEB, Dmax & True Reset-Dominant RS Latch ---
blk(src, 'Clock',    'Sim_clock', [30 238 64 266]);
blk(src, 'Constant', 'Tsw_const', [30 280 74 306], 'Value', 'Tsw');
blk(mat, 'Math Function', 'Mod_Tsw', [108 242 158 298], 'Operator', 'rem');

blk(mat, 'Gain', 'Slope_ramp', [218 202 276 234], 'Gain', 'ma_slope', 'ShowName', 'off');
blk(mat, 'Sum',  'I_sensed',   [312 192 342 232], 'Inputs', '++', 'ShowName', 'off');
blk(log, 'Relational Operator', 'Cmp_Ipk', [468 158 504 202], 'Operator', '>=');

blk(src, 'Constant', 'Tset_const',   [192 252 246 276], 'Value', 't_set', 'ShowName', 'off');
blk(log, 'Relational Operator', 'Set_pulse', [284 244 320 282], 'Operator', '<', 'ShowName', 'off');

blk(src, 'Constant', 'Tblk_const',   [192 296 246 320], 'Value', 't_blank', 'ShowName', 'off');
blk(log, 'Relational Operator', 'LEB_gate',  [284 288 320 326], 'Operator', '>=', 'ShowName', 'off');

blk(src, 'Constant', 'Tmax_const',   [192 340 258 364], 'Value', 'd_max*Tsw', 'ShowName', 'off');
blk(log, 'Relational Operator', 'Dmax_rst',  [284 332 320 370], 'Operator', '>=', 'ShowName', 'off');

% Reset = (Cmp_Ipk & LEB_gate) | Dmax_rst
blk(log, 'Logical Operator', 'And_rst', [540 202 574 242], 'Operator', 'AND');
blk(log, 'Logical Operator', 'Or_rst',  [606 218 640 258], 'Operator', 'OR');
blk(log, 'Logical Operator', 'Not_rst', [670 218 704 256], 'Operator', 'NOT');
% Q_next = (~Reset) & (Set | Q_prev)
blk(log, 'Logical Operator', 'Or_sq',   [670 282 704 322], 'Operator', 'OR');
blk(log, 'Logical Operator', 'And_q',   [738 242 772 286], 'Operator', 'AND');
blk(disc, 'Unit Delay',      'RS_latch',[804 248 844 282], 'InitialCondition', '1', 'SampleTime', 'dt_sim');
blk(sig, 'Data Type Conversion', 'Q_to_double', [878 248 930 280], 'OutDataTypeStr', 'double');

%% --- Synchronous CCM Buck Power Stage (Zero Algebraic Loops) ---
blk(mat,  'Gain',       'Vin_bridge',  [966 248 1020 280], 'Gain', 'Vin', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_RL',     [1002 312 1044 340], 'Gain', 'RL');
blk(mat,  'Sum',        'Sum_vL',      [1082 246 1112 308], 'Inputs', '+--', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_invL',   [1140 262 1184 292], 'Gain', '1/L');
blk(cont, 'Integrator', 'Int_iL',      [1212 262 1248 292], 'InitialCondition', 'IL0');

blk(src,  'Step',       'Load_step',   [1082 146 1134 174], 'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(mat,  'Sum',        'Sum_inet',    [1168 128 1196 172], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_Resr',   [1230 100 1276 128], 'Gain', 'Resr', 'ShowName', 'off');
blk(mat,  'Sum',        'Sum_vo',      [1308 106 1336 146], 'Inputs', '++', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_alpha_v',[1364 110 1412 140], 'Gain', 'alpha_r');

blk(mat,  'Gain',       'Gain_invR',   [1230 186 1276 214], 'Gain', '1/Rload');
blk(mat,  'Sum',        'Sum_ic',      [1308 164 1336 204], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_alpha_i',[1364 168 1412 198], 'Gain', 'alpha_r');
blk(mat,  'Gain',       'Gain_invC',   [1438 168 1482 198], 'Gain', '1/C');
blk(cont, 'Integrator', 'Int_vC',      [1508 168 1544 198], 'InitialCondition', 'VC0');

% Clean local tags inside plant
blk(rte, 'Goto', 'Goto_iL', [1282 266 1332 288], 'GotoTag', 'iL_sig', 'TagVisibility', 'local', 'ShowName', 'off');
blk(rte, 'Goto', 'Goto_vC', [1568 172 1618 194], 'GotoTag', 'vC_sig', 'TagVisibility', 'local', 'ShowName', 'off');
blk(rte, 'Goto', 'Goto_vo', [1442 66 1492 88],   'GotoTag', 'vo_sig', 'TagVisibility', 'local', 'ShowName', 'off');

blk(rte, 'From', 'From_iL_s',  [218 170 268 192], 'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_iL_RL', [936 314 986 336], 'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_iL_n',  [1082 110 1132 132],'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vo_L',  [1002 286 1052 308],'GotoTag', 'vo_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vC_p',  [1230 144 1280 166],'GotoTag', 'vC_sig', 'ShowName', 'off');

%% --- Logging Sinks ---
blk(snk, 'To Workspace', 'Log_vo', [1508 112 1580 138], 'VariableName', 'vo_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_iL', [1364 294 1436 320], 'VariableName', 'iL_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_u',  [966 202 1034 228],  'VariableName', 'u_log',  'SaveFormat', 'Array');

%% --- Wiring ---
wire('Vref_const/1',    'Voltage_error/1');
wire('Voltage_error/1', 'Outer_TypeII/1');
wire('Outer_TypeII/1',  'Icmd_limit/1');
wire('Icmd_limit/1',    'Cmd_select/3');
wire('Icmd_ol_const/1', 'Cmd_select/1');
wire('OL_mode_const/1', 'Cmd_select/2');

wire('Sim_clock/1',     'Mod_Tsw/1');
wire('Tsw_const/1',     'Mod_Tsw/2');
wire('Mod_Tsw/1',       'Slope_ramp/1');
wire('From_iL_s/1',     'I_sensed/1');
wire('Slope_ramp/1',    'I_sensed/2');
wire('Cmd_select/1',    'Cmp_Ipk/2');
wire('I_sensed/1',      'Cmp_Ipk/1');

wire('Mod_Tsw/1',       'Set_pulse/1');
wire('Tset_const/1',    'Set_pulse/2');
wire('Mod_Tsw/1',       'LEB_gate/1');
wire('Tblk_const/1',    'LEB_gate/2');
wire('Mod_Tsw/1',       'Dmax_rst/1');
wire('Tmax_const/1',    'Dmax_rst/2');

wire('Cmp_Ipk/1',       'And_rst/1');
wire('LEB_gate/1',      'And_rst/2');
wire('And_rst/1',       'Or_rst/1');
wire('Dmax_rst/1',      'Or_rst/2');
wire('Or_rst/1',        'Not_rst/1');

wire('Set_pulse/1',     'Or_sq/1');
wire('Not_rst/1',       'And_q/1');
wire('Or_sq/1',         'And_q/2');
wire('And_q/1',         'RS_latch/1');
l_qfb = add_line(mdl, 'RS_latch/1', 'Or_sq/2', 'autorouting', 'off');
set_param(l_qfb, 'Points', [856 265; 856 350; 652 350; 652 312; 670 312]);

wire('RS_latch/1',      'Q_to_double/1');
wire('Q_to_double/1',   'Log_u/1');
wire('Q_to_double/1',   'Vin_bridge/1');

wire('Vin_bridge/1',    'Sum_vL/1');
wire('From_vo_L/1',     'Sum_vL/2');
wire('From_iL_RL/1',    'Gain_RL/1');
wire('Gain_RL/1',       'Sum_vL/3');
wire('Sum_vL/1',        'Gain_invL/1');
wire('Gain_invL/1',     'Int_iL/1');
wire('Int_iL/1',        'Goto_iL/1');
wire('Int_iL/1',        'Log_iL/1');

wire('From_iL_n/1',     'Sum_inet/1');
wire('Load_step/1',     'Sum_inet/2');
wire('Sum_inet/1',      'Gain_Resr/1');
wire('Gain_Resr/1',     'Sum_vo/1');
wire('From_vC_p/1',     'Sum_vo/2');
wire('Sum_vo/1',        'Gain_alpha_v/1');
wire('Gain_alpha_v/1',  'Goto_vo/1');
wire('Gain_alpha_v/1',  'Log_vo/1');

wire('Sum_inet/1',      'Sum_ic/1');
wire('From_vC_p/1',     'Gain_invR/1');
wire('Gain_invR/1',     'Sum_ic/2');
wire('Sum_ic/1',        'Gain_alpha_i/1');
wire('Gain_alpha_i/1',  'Gain_invC/1');
wire('Gain_invC/1',     'Int_vC/1');
wire('Int_vC/1',        'Goto_vC/1');

% Clean outer voltage feedback return wire around top edge
l_vo = add_line(mdl, 'Gain_alpha_v/1', 'Voltage_error/2', 'autorouting', 'off');
set_param(l_vo, 'Points', [1428 125; 1428 24; 121 24; 121 68]);

save_system(mdl, modelPath);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl, modelPath);
fprintf('Built and updated %s successfully.\n', modelPath);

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
x0_c = v0 * (y0 / (Cc * v0));
end
