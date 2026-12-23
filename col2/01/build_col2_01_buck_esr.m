function modelPath = build_col2_01_buck_esr(overwrite)
%BUILD_COL2_01_BUCK_ESR Build flat Simulink R2024a VMC Buck model (pure core blocks)
%   build_col2_01_buck_esr(false) refuses to overwrite an existing SLX or discard
%   unsaved changes. Pass overwrite = true only when intentionally rebuilding.
%   Supports sim_mode=1 (100 kHz rising-sawtooth PWM) and sim_mode=0 (averaged duty).
%   Zero algebraic loop: D_out(2,1) = 0 (v_o does not depend directly on v_sw).

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_01_buck_esr';
modelPath = fullfile(root, [mdl '.slx']);

if bdIsLoaded(mdl)
    if strcmp(get_param(mdl, 'Dirty'), 'on') && ~overwrite
        error('Model %s has unsaved changes. Save first or call with overwrite=true.', mdl);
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

% Load analytical parameters if available, else compute inline
matFile = fullfile(root, 'part01_analytical_data.mat');
if ~isfile(matFile)
    verify_buck_esr_stability();
end
data = load(matFile);
p = data.results.p;
Gc = data.Gc2; % Default loaded configuration: Type II + 300 mOhm
Resr = p.Resr_old;

[Ap, Bp, Cp, Dp, x0_p] = makePlantSS(p.Rload, Resr, p.L, p.C, p.Vo);
[Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, p.D);

load_system('simulink');
new_system(mdl);

% Populate Model Workspace with clean default values
mw = get_param(mdl, 'ModelWorkspace');
vars = struct( ...
    'Vin', p.Vin, ...
    'Vref', p.Vo, ...
    'Tsw', p.Tsw, ...
    'dt_sim', 0.05e-6, ...
    'sim_mode', 1, ...
    't_step', 1.0e-3, ...
    'i_step_amp', 1.0, ...
    'Ap', Ap, 'Bp', Bp, 'Cp', Cp, 'Dp', Dp, 'x0_p', x0_p, ...
    'Ac', Ac, 'Bc', Bc, 'Cc', Cc, 'Dc', Dc, 'x0_c', x0_c);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

% Solver setup: Fixed-step ode4 at 50 ns (200 steps per 100 kHz switching cycle)
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'dt_sim', ...
    'StartTime', '0', ...
    'StopTime', '4.0e-3', ...
    'EnableMultiTasking', 'off', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', ...
    'SaveOutput', 'off', ...
    'SampleTimeColors', 'on');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
lim  = 'simulink/Discontinuities/';
cont = 'simulink/Continuous/';
log  = 'simulink/Logic and Bit Operations/';
sig  = 'simulink/Signal Attributes/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

% Top row: forward control & power path
blk(src,  'Constant',            'Vref_5V',        [35  95  95 130],  'Value', 'Vref');
blk(mat,  'Sum',                 'Voltage_error',  [140 93 175 133],  'Inputs', '|+-', 'NamePlacement', 'alternate');
blk(cont, 'State-Space',         'Compensator_Gc', [225 85 335 140],  ...
    'A', 'Ac', 'B', 'Bc', 'C', 'Cc', 'D', 'Dc', 'X0', 'x0_c');
blk(lim,  'Saturation',          'Duty_limit',     [385 95 445 130],  'UpperLimit', '1', 'LowerLimit', '0');

% PWM 100 kHz sawtooth comparator (below forward path)
blk(src,  'Clock',               'Sim_clock',      [270 198 310 228]);
blk(src,  'Constant',            'Tsw_const',      [270 245 315 272], 'Value', 'Tsw');
blk(mat,  'Math Function',       'Mod_Tsw',        [355 202 415 256], 'Operator', 'rem');
blk(mat,  'Gain',                'Norm_ramp',      [445 212 505 246], 'Gain', '1/Tsw');
blk(log,  'Relational Operator', 'PWM_cmp',        [545 152 585 200], 'Operator', '>');
blk(sig,  'Data Type Conversion','PWM_to_double',  [615 158 675 194], 'OutDataTypeStr', 'double');

% Mode switch: sim_mode == 1 -> 100 kHz PWM; 0 -> averaged continuous duty
blk(src,  'Constant',            'Mode_ctrl',      [615 103 675 131], 'Value', 'sim_mode');
blk(rte,  'Switch',              'Sw_or_Avg',      [715  92 755 152], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
blk(mat,  'Gain',                'Vin_bridge',     [795 103 860 141], 'Gain', 'Vin');

% Load disturbance input
blk(src,  'Step',                'Load_step',      [795 208 855 242], ...
    'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(rte,  'Mux',                 'Plant_inputs',   [900 102 910 240], 'Inputs', '2');

% Physical Buck LC + ESR plant
blk(cont, 'State-Space',         'Buck_plant',     [955 128 1070 212], ...
    'A', 'Ap', 'B', 'Bp', 'C', 'Cp', 'D', 'Dp', 'X0', 'x0_p');
blk(rte,  'Demux',               'Plant_outputs',  [1110 128 1120 212], 'Outputs', '2');

% Signal logging sinks
blk(snk,  'To Workspace',        'Log_iL',         [1175 110 1255 136], 'VariableName', 'iL_log',    'SaveFormat', 'Array');
blk(snk,  'To Workspace',        'Log_vo',         [1175 170 1255 196], 'VariableName', 'vo_log',    'SaveFormat', 'Array');
blk(snk,  'To Workspace',        'Log_d',          [475   34 555   60], 'VariableName', 'd_log',     'SaveFormat', 'Array');
blk(snk,  'To Workspace',        'Log_vsw',        [915   34 995   60], 'VariableName', 'vsw_log',   'SaveFormat', 'Array');

% Forward & PWM connections
wire('Vref_5V/1',        'Voltage_error/1');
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
wire('Vin_bridge/1',     'Log_vsw/1');
wire('Load_step/1',      'Plant_inputs/2');
wire('Plant_inputs/1',   'Buck_plant/1');
wire('Buck_plant/1',     'Plant_outputs/1');
wire('Plant_outputs/1',  'Log_iL/1');
wire('Plant_outputs/2',  'Log_vo/1');

% Clean outer-perimeter feedback line from v_o to Voltage_error/2 (no label overlap)
lh = add_line(mdl, 'Plant_outputs/2', 'Voltage_error/2', 'autorouting', 'off');
set_param(lh, 'Points', [1142 190; 1142 320; 157 320; 157 133]);

% Save & validate compile (no algebraic loops)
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

function [Ap, Bp, Cp, Dp, x0_p] = makePlantSS(Rload, Resr, L, C, Vo)
alpha = Rload / (Rload + Resr);
Ap = [-alpha * Resr / L, -alpha / L; ...
       alpha / C,        -alpha / (Rload * C)];
Bp = [1 / L, alpha * Resr / L; ...
      0,    -alpha / C];
Cp = [1, 0; ...
      alpha * Resr, alpha];
Dp = [0, 0; ...
      0, -alpha * Resr];
x0_p = [Vo / Rload; Vo];
end

function [Ac, Bc, Cc, Dc, x0_c] = makeCompSS(Gc, d0)
sys = ss(minreal(Gc));
Ac = sys.A; Bc = sys.B; Cc = sys.C; Dc = sys.D;
v0 = null(Ac);
assert(size(v0, 2) == 1 && abs(Cc * v0) > 1e-12, ...
    'Compensator must have exactly one integrator mode for equilibrium initialization.');
x0_c = v0 * (d0 / (Cc * v0));
assert(norm(Ac * x0_c) < 1e-8 && abs(Cc * x0_c - d0) < 1e-10, ...
    'Equilibrium initial condition verification failed.');
end
