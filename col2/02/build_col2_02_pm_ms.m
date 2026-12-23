function modelPath = build_col2_02_pm_ms(overwrite)
%BUILD_COL2_02_PM_MS Build flat Simulink R2024a Buck model (1-stage & 2-stage + split sensing)
%   Supports sim_mode=1 (100 kHz rising-sawtooth PWM) and sim_mode=0 (averaged duty),
%   additive 1 A load step, reference step, and switchable AC/DC split-sensing feedback.
%   Zero algebraic loop: plant Dp(:,1) == 0.

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_02_pm_ms';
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

matFile = fullfile(root, 'part02_analytical_data.mat');
if ~isfile(matFile)
    verify_pm_vs_ms_stability();
end
data = load(matFile);
p = data.results.p;
Gc = data.GcA;

% Default loaded configuration: 1-stage System A
a1 = p.Rload / (p.Rload + p.Resr);
Ap = [-a1*p.Resr/p.L, -a1/p.L; a1/p.C, -a1/(p.Rload*p.C)];
Bp = [1/p.L, a1*p.Resr/p.L; 0, -a1/p.C];
Cp = [1, 0; a1*p.Resr, a1; a1*p.Resr, a1];
Dp = [0, 0; 0, -a1*p.Resr; 0, -a1*p.Resr];
x0_p = [p.Vo / p.Rload; p.Vo];
[Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, p.D);

load_system('simulink');
new_system(mdl);

mw = get_param(mdl, 'ModelWorkspace');
vars = struct( ...
    'Vin', p.Vin, 'Vref', p.Vo, 'Tsw', p.Tsw, 'dt_sim', 50e-9, ...
    'sim_mode', 1, 'split_en', 0, ...
    't_step', 0.5e-3, 'i_step_amp', 1.0, ...
    't_vref_step', 0.5e-3, 'vref_step_amp', 0.0, ...
    'Ap', Ap, 'Bp', Bp, 'Cp', Cp, 'Dp', Dp, 'x0_p', x0_p, ...
    'Ac', Ac, 'Bc', Bc, 'Cc', Cc, 'Dc', Dc, 'x0_c', x0_c, ...
    'Af', -1/p.tau_split, 'Bf', [1/p.tau_split, -1/p.tau_split], ...
    'Cf', 1, 'Df', [0, 1], 'x0_f', 0);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '2.5e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off', 'SampleTimeColors', 'on');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
lim  = 'simulink/Discontinuities/';
cont = 'simulink/Continuous/';
log  = 'simulink/Logic and Bit Operations/';
sig  = 'simulink/Signal Attributes/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

% Reference + step
blk(src, 'Constant', 'Vref_base', [25 75 75 105], 'Value', 'Vref');
blk(src, 'Step', 'Vref_step', [25 125 75 155], 'Time', 't_vref_step', 'Before', '0', 'After', 'vref_step_amp');
blk(mat, 'Sum', 'Vref_sum', [108 82 138 118], 'Inputs', '++', 'ShowName', 'on', 'NamePlacement', 'normal');

% Error & compensator
blk(mat,  'Sum', 'Voltage_error', [178 82 212 122], 'Inputs', '|+-', 'NamePlacement', 'alternate');
blk(cont, 'State-Space', 'Compensator_Gc', [258 74 368 130], ...
    'A', 'Ac', 'B', 'Bc', 'C', 'Cc', 'D', 'Dc', 'X0', 'x0_c');
blk(lim,  'Saturation', 'Duty_limit', [412 85 468 120], 'UpperLimit', '1', 'LowerLimit', '0');

% 100 kHz rising-sawtooth PWM comparator
blk(src, 'Clock', 'Sim_clock', [295 190 330 218]);
blk(src, 'Constant', 'Tsw_const', [295 235 335 262], 'Value', 'Tsw');
blk(mat, 'Math Function', 'Mod_Tsw', [372 195 426 248], 'Operator', 'rem');
blk(mat, 'Gain', 'Norm_ramp', [455 205 510 238], 'Gain', '1/Tsw');
blk(log, 'Relational Operator', 'PWM_cmp', [545 148 582 194], 'Operator', '>');
blk(sig, 'Data Type Conversion', 'PWM_to_double', [612 154 668 188], 'OutDataTypeStr', 'double');

% Switching / averaged selector & bridge
blk(src, 'Constant', 'Mode_ctrl', [612 96 668 124], 'Value', 'sim_mode');
blk(rte, 'Switch', 'Sw_or_Avg', [705 84 745 144], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
blk(mat, 'Gain', 'Vin_bridge', [782 95 842 132], 'Gain', 'Vin');

% Load disturbance
blk(src, 'Step', 'Load_step', [782 200 842 232], 'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(rte, 'Mux', 'Plant_inputs', [882 94 892 232], 'Inputs', '2');

% Unified plant (1-stage or 2-stage): outputs [iL1; vo1; vo_out]
blk(cont, 'State-Space', 'Buck_plant', [932 120 1042 205], ...
    'A', 'Ap', 'B', 'Bp', 'C', 'Cp', 'D', 'Dp', 'X0', 'x0_p');
blk(rte, 'Demux', 'Plant_outputs', [1082 118 1092 208], 'Outputs', '3');

% Feedback sensing selector (mirrored right-to-left flow underneath plant!)
blk(rte, 'Mux', 'Fb_pair', [920 288 930 344], 'Inputs', '2', 'Orientation', 'left');
blk(cont, 'State-Space', 'Split_filter', [780 292 872 340], ...
    'A', 'Af', 'B', 'Bf', 'C', 'Cf', 'D', 'Df', 'X0', 'x0_f', 'Orientation', 'left');
blk(src, 'Constant', 'Split_ctrl', [792 358 852 384], 'Value', 'split_en', 'Orientation', 'left');
blk(rte, 'Switch', 'Fb_mode', [665 302 705 362], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'Orientation', 'left');

% Logging sinks
blk(snk, 'To Workspace', 'Log_iL1', [1148 100 1226 126], 'VariableName', 'iL1_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_vo1', [1148 148 1226 174], 'VariableName', 'vo1_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_vo',  [1148 196 1226 222], 'VariableName', 'vo_log',  'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_d',   [492  28  570  54],  'VariableName', 'd_log',   'SaveFormat', 'Array');

% Connections
wire('Vref_base/1',      'Vref_sum/1');
wire('Vref_step/1',      'Vref_sum/2');
wire('Vref_sum/1',       'Voltage_error/1');
wire('Voltage_error/1',  'Compensator_Gc/1');
wire('Compensator_Gc/1', 'Duty_limit/1');
wire('Duty_limit/1',     'Sw_or_Avg/3');
wire('Duty_limit/1',     'PWM_cmp/1');
wire('Duty_limit/1',     'Log_d/1');
wire('Sim_clock/1',      'Mod_Tsw/1');
wire('Tsw_const/1',      'Mod_Tsw/2');
wire('Mod_Tsw/1',        'Norm_ramp/1');
wire('Norm_ramp/1',      'PWM_cmp/2');
wire('PWM_cmp/1',        'PWM_to_double/1');
wire('PWM_to_double/1',  'Sw_or_Avg/1');
wire('Mode_ctrl/1',      'Sw_or_Avg/2');
wire('Sw_or_Avg/1',      'Vin_bridge/1');
wire('Vin_bridge/1',     'Plant_inputs/1');
wire('Load_step/1',      'Plant_inputs/2');
wire('Plant_inputs/1',   'Buck_plant/1');
wire('Buck_plant/1',     'Plant_outputs/1');
wire('Plant_outputs/1',  'Log_iL1/1');
wire('Plant_outputs/2',  'Log_vo1/1');
wire('Plant_outputs/3',  'Log_vo/1');

% Clean right-to-left outer feedback routing along bottom edge (ZERO crossings!)
l_vo2 = add_line(mdl, 'Plant_outputs/3', 'Fb_pair/1', 'autorouting', 'off');
set_param(l_vo2, 'Points', [1128 194; 1128 302; 930 302]);
l_vo1 = add_line(mdl, 'Plant_outputs/2', 'Fb_pair/2', 'autorouting', 'off');
set_param(l_vo1, 'Points', [1106 162; 1106 330; 930 330]);

wire('Fb_pair/1',      'Split_filter/1');
wire('Split_filter/1', 'Fb_mode/1');
wire('Split_ctrl/1',   'Fb_mode/2');
l_direct = add_line(mdl, 'Plant_outputs/3', 'Fb_mode/3', 'autorouting', 'off');
set_param(l_direct, 'Points', [1128 302; 1128 408; 742 408; 742 352; 705 352]);
l_fb = add_line(mdl, 'Fb_mode/1', 'Voltage_error/2', 'autorouting', 'off');
set_param(l_fb, 'Points', [665 332; 195 332; 195 122]);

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

function [Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, d0)
sys = ss(minreal(Gc));
Ac = sys.A; Bc = sys.B; Cc = sys.C; Dc = sys.D;
v0 = null(Ac);
assert(size(v0, 2) == 1 && abs(Cc * v0) > 1e-12, ...
    'Compensator must have exactly one integrator mode.');
x0_c = v0 * (d0 / (Cc * v0));
assert(norm(Ac * x0_c) < 1e-8 && abs(Cc * x0_c - d0) < 1e-10, ...
    'Compensator equilibrium init failed.');
end
