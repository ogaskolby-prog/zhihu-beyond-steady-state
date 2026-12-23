function modelPath = build_col2_06_tl431_opto_loop(overwrite)
%BUILD_COL2_06_TL431_OPTO_LOOP Build flat Simulink R2024a TL431+Opto isolated Flyback model
%   Uses an approximate averaged CCM PCMC Flyback state-space (iLs, vC) linearized around 48V->12V/3A
%   with secondary RL, ESR + empirical shaping + explicit TL431 Fast-Lane / Slow-Lane + Opto Pole.
%   Zero algebraic loops. Fixed-step ode4.

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_06_tl431_opto_loop';
modelPath = fullfile(root, [mdl '.slx']);

if bdIsLoaded(mdl)
    if strcmp(get_param(mdl, 'Dirty'), 'on')
        error('Model %s has unsaved changes.', mdl);
    end
    if ~overwrite
        error('Model %s is already loaded.', mdl);
    end
    close_system(mdl, 0);
end
if isfile(modelPath)
    if ~overwrite
        error('Model file %s already exists.', modelPath);
    end
    delete(modelPath);
end

matFile = fullfile(root, 'part06_analytical_data.mat');
if ~isfile(matFile)
    verify_tl431_opto_loop();
end
data = load(matFile);
r = data.results; p = r.p; c = r.orig;

load_system('simulink');
new_system(mdl);

mw = get_param(mdl, 'ModelWorkspace');
% Closed-loop plant state-space (linearized small-signal perturbation around Vo=12 V, Io=3 A)
% Input u = [v_ctrl_hat; i_load_hat], output y = vo_hat
A_p = r.A_cl;
B_all = [r.B_cl, r.B_load];
C_all = r.C_cl;
D_all = [r.D_cl, r.D_load];

vars = struct( ...
    'A_fly', A_p, 'B_fly', B_all, 'C_fly', C_all, 'D_fly', D_all, ...
    'wn_he', p.wn, 'Qp_he', p.Qp, ...
    'K0_fb', (c.CTR * c.Rpull) / c.Rled, ...
    'Ki_slow', 1 / (p.Rtop * c.Cc), ...
    'Kp_slow', c.Rc / p.Rtop, ...
    'fast_en', 1, ...
    'tau_opto', 1 / (2 * pi * c.fp_opto), ...
    't_step', 0.5e-3, 'i_step_amp', 1.0, 'ref_step_amp', 0.0, 'dt_sim', 1e-6);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '4.0e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
cont = 'simulink/Continuous/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

%% --- Row 1: Error -> TL431 Fast-Lane + Slow-Lane -> Opto Gain & Pole ---
blk(src,  'Step',     'Vref_hat',  [20 96 64 124], 'Time', 't_step', 'Before', '0', 'After', 'ref_step_amp');
blk(mat,  'Sum',      'Err_sum',   [96 92 126 132], 'Inputs', '|+-', 'ShowName', 'off');

% Fast lane: artificial common error input -> 1 (switchable via fast_en)
blk(mat,  'Gain',     'Fast_lane', [168 58 228 90], 'Gain', 'fast_en');

% Slow lane: Kp_slow + Ki_slow / s
blk(mat,  'Gain',       'Slow_P',  [168 122 228 154], 'Gain', 'Kp_slow');
blk(cont, 'Integrator', 'Slow_I',  [168 174 206 204], 'InitialCondition', '0');
blk(mat,  'Gain',       'Slow_Ki', [224 174 282 204], 'Gain', 'Ki_slow');
blk(mat,  'Sum',        'Slow_sum',[302 128 330 172], 'Inputs', '++', 'ShowName', 'off');

blk(mat,  'Sum',        'Lane_sum',[362 76 392 128], 'Inputs', '++', 'ShowName', 'off');
blk(mat,  'Gain',       'Opto_K0', [420 84 486 118], 'Gain', 'K0_fb');

% Optocoupler single pole: (u - y)/tau_opto -> Integrator
blk(mat,  'Sum',        'Opto_sum',[520 84 544 122], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Opto_inv',[562 88 612 118], 'Gain', '1/tau_opto', 'ShowName', 'off');
blk(cont, 'Integrator', 'Opto_int',[630 88 666 118], 'InitialCondition', '0', 'ShowName', 'off');

%% --- Row 1 Right: HF shape + CCM PCMC Flyback (with RHPZ & Load Disturbance) ---
blk(cont, 'Transfer Fcn', 'HF_shape', [712 82 812 124], ...
    'Numerator', '[1]', 'Denominator', '[1/wn_he^2 1/(wn_he*Qp_he) 1]');

blk(src,  'Step', 'Load_step', [734 156 786 184], 'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(rte,  'Mux',  'Fly_mux',   [842 92 850 158], 'Inputs', '2', 'ShowName', 'off');
blk(cont, 'State-Space', 'Flyback_Gvc', [884 94 1004 156], ...
    'A', 'A_fly', 'B', 'B_fly', 'C', 'C_fly', 'D', 'D_fly', 'X0', '[0; 0]');

blk(snk, 'To Workspace', 'Log_vo', [1052 112 1124 138], 'VariableName', 'vo_hat_log', 'SaveFormat', 'Array');

%% --- Wiring ---
wire('Vref_hat/1',  'Err_sum/1');
wire('Err_sum/1',   'Fast_lane/1');
wire('Err_sum/1',   'Slow_P/1');
wire('Err_sum/1',   'Slow_I/1');
wire('Slow_I/1',    'Slow_Ki/1');
wire('Slow_P/1',    'Slow_sum/1');
wire('Slow_Ki/1',   'Slow_sum/2');
wire('Fast_lane/1', 'Lane_sum/1');
wire('Slow_sum/1',  'Lane_sum/2');
wire('Lane_sum/1',  'Opto_K0/1');
wire('Opto_K0/1',   'Opto_sum/1');
wire('Opto_sum/1',  'Opto_inv/1');
wire('Opto_inv/1',  'Opto_int/1');
l_opfb = add_line(mdl, 'Opto_int/1', 'Opto_sum/2', 'autorouting', 'off');
set_param(l_opfb, 'Points', [678 103; 678 46; 506 46; 506 112; 520 112]);

wire('Opto_int/1',    'HF_shape/1');
wire('HF_shape/1',   'Fly_mux/1');
wire('Load_step/1',   'Fly_mux/2');
wire('Fly_mux/1',     'Flyback_Gvc/1');
wire('Flyback_Gvc/1', 'Log_vo/1');

% Clean outer feedback wire along bottom edge
l_fb = add_line(mdl, 'Flyback_Gvc/1', 'Err_sum/2', 'autorouting', 'off');
set_param(l_fb, 'Points', [1024 125; 1024 238; 111 238; 111 132]);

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
