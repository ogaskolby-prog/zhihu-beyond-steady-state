function modelPath = build_col2_05_board_phase_budget(overwrite)
%BUILD_COL2_05_BOARD_PHASE_BUDGET Build flat Simulink R2024a VMC Buck board phase-budget model
%   Synchronous CCM Buck (Vin=24 V, Vo=5 V, fsw=100 kHz, 0-1 V sawtooth carrier).
%   Includes switchable voltage-sense RC filter, op-amp/driver pole, and propagation delay
%   (all cleanly bypassed when disabled to avoid stiffness/zero-delay artifacts).
%   Zero algebraic loops. Fixed-step ode4.

if nargin < 1
    overwrite = false;
end
root = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_05_board_phase_budget';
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

matFile = fullfile(root, 'part05_analytical_data.mat');
if ~isfile(matFile)
    verify_board_phase_budget();
end
data = load(matFile);
p = data.results.p;
[Ac, Bc, Cc, Dc, x0_c] = makeCompSS(data.Gc_nom, (p.Vo+p.RL*p.Io) / p.Vin);

load_system('simulink');
new_system(mdl);

mw = get_param(mdl, 'ModelWorkspace');
alpha = p.Rload / (p.Rload + p.Resr);
vars = struct( ...
    'Vin', p.Vin, 'Vref', p.Vo, 'Tsw', p.Tsw, 'dt_sim', 50e-9, ...
    'L', p.L_nom, 'RL', p.RL, 'C', p.C_nom, 'Resr', p.Resr, ...
    'Rload', p.Rload, 'alpha_r', alpha, ...
    'IL0', p.Io, 'VC0', p.Vo, 'Vo0_D', (p.Vo + p.RL*p.Io)/p.Vin, ...
    'tau_rc', 1/(2*pi*p.frc_bad), 'rc_en', 0, ...
    'tau_op', 1/(2*pi*p.fop),     'op_en', 0, ...
    'td_sim', p.td,               'td_en', 0, ...
    't_step', 1.0e-3, 'i_step_amp', 2.0, ...
    'Ac', Ac, 'Bc', Bc, 'Cc', Cc, 'Dc', Dc, 'x0_c', x0_c);
fnames = fieldnames(vars);
for k = 1:numel(fnames)
    assignin(mw, fnames{k}, vars.(fnames{k}));
end

set_param(mdl, ...
    'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'dt_sim', ...
    'StartTime', '0', 'StopTime', '2.2e-3', ...
    'EnableMultiTasking', 'off', 'ReturnWorkspaceOutputs', 'on', ...
    'SaveTime', 'on', 'SaveOutput', 'off');

src  = 'simulink/Sources/';
mat  = 'simulink/Math Operations/';
lim  = 'simulink/Discontinuities/';
cont = 'simulink/Continuous/';
log  = 'simulink/Logic and Bit Operations/';
sig  = 'simulink/Signal Attributes/';
rte  = 'simulink/Signal Routing/';
snk  = 'simulink/Sinks/';

%% --- Row 1: Sense Filter + Type III + Op-Amp Pole + Delay + PWM ---
blk(src,  'Constant',    'Vref_const', [20 78 68 106], 'Value', 'Vref');
blk(mat,  'Sum',         'Error_sum',  [104 74 134 114], 'Inputs', '|+-', 'ShowName', 'off');
blk(cont, 'State-Space', 'TypeIII_SS', [168 66 268 122], 'A', 'Ac', 'B', 'Bc', 'C', 'Cc', 'D', 'Dc', 'X0', 'x0_c');

% Op-amp/driver single pole (initialized at D0) with clean bypass & extra vertical headroom
blk(mat,  'Sum',        'Op_sum', [304 34 328 66], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Op_inv', [338 36 370 64], 'Gain', '1/tau_op', 'ShowName', 'off');
blk(cont, 'Integrator', 'Op_int', [378 36 404 64], 'InitialCondition', 'Vo0_D', 'ShowName', 'off');
blk(src,  'Constant',   'Op_en',  [308 86 358 108], 'Value', 'op_en', 'ShowName', 'off');
blk(rte,  'Switch',     'Op_sw',  [424 58 458 124], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'ShowName', 'off');

blk(lim,  'Saturation',   'Duty_sat', [478 76 514 108], 'UpperLimit', '0.92', 'LowerLimit', '0.02', 'ShowName', 'off');

% Sawtooth PWM comparator
blk(src, 'Clock',         'Sim_clock', [384 156 416 184], 'ShowName', 'off');
blk(src, 'Constant',      'Tsw_const', [384 196 426 220], 'Value', 'Tsw', 'ShowName', 'off');
blk(mat, 'Math Function', 'Mod_Tsw',   [448 160 494 214], 'Operator', 'rem', 'ShowName', 'off');
blk(mat, 'Gain',          'Norm_ramp', [514 172 560 202], 'Gain', '1/Tsw', 'ShowName', 'off');
blk(log, 'Relational Operator', 'PWM_cmp', [586 84 622 134], 'Operator', '>=');
blk(sig, 'Data Type Conversion', 'PWM_dbl', [646 92 696 124], 'OutDataTypeStr', 'double', 'ShowName', 'off');

% Propagation delay with clean bypass
blk(cont, 'Transport Delay', 'Prop_td', [726 62 770 96], 'DelayTime', 'td_sim', 'InitialOutput', '0', 'ShowName', 'off');
blk(src,  'Constant',        'Td_en',   [726 104 770 126], 'Value', 'td_en', 'ShowName', 'off');
blk(rte,  'Switch',          'Td_sw',   [802 74 838 134], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'ShowName', 'off');

%% --- Synchronous CCM Buck Power Stage (Zero Algebraic Loops) ---
blk(mat,  'Gain',       'Vin_bridge', [876 88 926 120], 'Gain', 'Vin', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_RL',    [906 160 946 188], 'Gain', 'RL', 'ShowName', 'off');
blk(mat,  'Sum',        'Sum_vL',     [980 94 1010 156], 'Inputs', '+--', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_invL',  [1036 110 1078 140], 'Gain', '1/L', 'ShowName', 'off');
blk(cont, 'Integrator', 'Int_iL',     [1106 110 1142 140], 'InitialCondition', 'IL0');

blk(src,  'Step',       'Load_step',  [980 236 1030 264], 'Time', 't_step', 'Before', '0', 'After', 'i_step_amp');
blk(mat,  'Sum',        'Sum_inet',   [1066 222 1094 266], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_Resr',  [1126 196 1172 224], 'Gain', 'Resr', 'ShowName', 'off');
blk(mat,  'Sum',        'Sum_vo',     [1204 202 1232 242], 'Inputs', '++', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_alp_v', [1258 206 1306 236], 'Gain', 'alpha_r', 'ShowName', 'off');

blk(mat,  'Gain',       'Gain_invR',  [1126 276 1172 304], 'Gain', '1/Rload', 'ShowName', 'off');
blk(mat,  'Sum',        'Sum_ic',     [1204 256 1232 296], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_alp_i', [1258 260 1306 290], 'Gain', 'alpha_r', 'ShowName', 'off');
blk(mat,  'Gain',       'Gain_invC',  [1332 260 1374 290], 'Gain', '1/C', 'ShowName', 'off');
blk(cont, 'Integrator', 'Int_vC',     [1402 260 1438 290], 'InitialCondition', 'VC0');

% Sense RC anti-aliasing filter (initialized at VC0) returning cleanly along bottom
blk(mat,  'Sum',        'RC_sum', [802 276 824 308], 'Inputs', '+-', 'ShowName', 'off');
blk(mat,  'Gain',       'RC_inv', [760 278 792 306], 'Gain', '1/tau_rc', 'ShowName', 'off');
blk(cont, 'Integrator', 'RC_int', [720 278 748 306], 'InitialCondition', 'VC0', 'ShowName', 'off');
set_param([mdl '/RC_sum'], 'Orientation', 'left');
set_param([mdl '/RC_inv'], 'Orientation', 'left');
set_param([mdl '/RC_int'], 'Orientation', 'left');
blk(src,  'Constant',   'RC_en',  [746 318 798 340], 'Value', 'rc_en', 'ShowName', 'off');
blk(rte,  'Switch',     'RC_sw',  [664 282 700 342], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5', 'ShowName', 'off');
set_param([mdl '/RC_sw'], 'Orientation', 'left');

% Local tags
blk(rte, 'Goto', 'Goto_iL', [1174 114 1222 136], 'GotoTag', 'iL_sig', 'TagVisibility', 'local', 'ShowName', 'off');
blk(rte, 'Goto', 'Goto_vC', [1464 264 1512 286], 'GotoTag', 'vC_sig', 'TagVisibility', 'local', 'ShowName', 'off');
blk(rte, 'Goto', 'Goto_vo', [1338 158 1386 180], 'GotoTag', 'vo_sig', 'TagVisibility', 'local', 'ShowName', 'off');

blk(rte, 'From', 'From_iL_RL', [842 162 890 184], 'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_iL_n',  [980 202 1028 224], 'GotoTag', 'iL_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vo_L',  [906 116 954 138], 'GotoTag', 'vo_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vC_p',  [1126 234 1174 256], 'GotoTag', 'vC_sig', 'ShowName', 'off');
blk(rte, 'From', 'From_vo_fb', [844 284 892 306], 'GotoTag', 'vo_sig', 'ShowName', 'off');

% Sinks
blk(snk, 'To Workspace', 'Log_vo', [1402 206 1472 232], 'VariableName', 'vo_log', 'SaveFormat', 'Array');
blk(snk, 'To Workspace', 'Log_iL', [1258 110 1328 136], 'VariableName', 'iL_log', 'SaveFormat', 'Array');

%% --- Wiring ---
wire('Vref_const/1', 'Error_sum/1');
wire('Error_sum/1',  'TypeIII_SS/1');
wire('TypeIII_SS/1', 'Op_sum/1');
wire('Op_sum/1',     'Op_inv/1');
wire('Op_inv/1',     'Op_int/1');
l_opfb = add_line(mdl, 'Op_int/1', 'Op_sum/2', 'autorouting', 'off');
set_param(l_opfb, 'Points', [412 50; 412 16; 290 16; 290 58; 304 58]);
wire('TypeIII_SS/1', 'Op_sw/3');
wire('Op_int/1',     'Op_sw/1');
wire('Op_en/1',      'Op_sw/2');
wire('Op_sw/1',      'Duty_sat/1');

wire('Sim_clock/1',  'Mod_Tsw/1');
wire('Tsw_const/1',  'Mod_Tsw/2');
wire('Mod_Tsw/1',    'Norm_ramp/1');
wire('Duty_sat/1',   'PWM_cmp/1');
wire('Norm_ramp/1',  'PWM_cmp/2');
wire('PWM_cmp/1',    'PWM_dbl/1');

wire('PWM_dbl/1',    'Prop_td/1');
wire('PWM_dbl/1',    'Td_sw/3');
wire('Prop_td/1',    'Td_sw/1');
wire('Td_en/1',      'Td_sw/2');
wire('Td_sw/1',      'Vin_bridge/1');

wire('Vin_bridge/1', 'Sum_vL/1');
wire('From_vo_L/1',  'Sum_vL/2');
wire('From_iL_RL/1', 'Gain_RL/1');
wire('Gain_RL/1',    'Sum_vL/3');
wire('Sum_vL/1',     'Gain_invL/1');
wire('Gain_invL/1',  'Int_iL/1');
wire('Int_iL/1',     'Goto_iL/1');
wire('Int_iL/1',     'Log_iL/1');

wire('From_iL_n/1',  'Sum_inet/1');
wire('Load_step/1',  'Sum_inet/2');
wire('Sum_inet/1',   'Gain_Resr/1');
wire('Gain_Resr/1',  'Sum_vo/1');
wire('From_vC_p/1',  'Sum_vo/2');
wire('Sum_vo/1',     'Gain_alp_v/1');
wire('Gain_alp_v/1', 'Goto_vo/1');
wire('Gain_alp_v/1', 'Log_vo/1');

wire('Sum_inet/1',   'Sum_ic/1');
wire('From_vC_p/1',  'Gain_invR/1');
wire('Gain_invR/1',  'Sum_ic/2');
wire('Sum_ic/1',     'Gain_alp_i/1');
wire('Gain_alp_i/1', 'Gain_invC/1');
wire('Gain_invC/1',  'Int_vC/1');
wire('Int_vC/1',     'Goto_vC/1');

% Sense RC feedback loop returning cleanly along bottom-left outer edge
wire('From_vo_fb/1', 'RC_sum/1');
wire('RC_sum/1',     'RC_inv/1');
wire('RC_inv/1',     'RC_int/1');
l_rcf = add_line(mdl, 'RC_int/1', 'RC_sum/2', 'autorouting', 'off');
set_param(l_rcf, 'Points', [712 292; 712 264; 834 264; 834 300; 824 300]);
wire('RC_int/1',     'RC_sw/1');
l_rcb = add_line(mdl, 'From_vo_fb/1', 'RC_sw/3', 'autorouting', 'off');
set_param(l_rcb, 'Points', [838 295; 838 356; 718 356; 718 330; 700 330]);
wire('RC_en/1',      'RC_sw/2');
l_fb = add_line(mdl, 'RC_sw/1', 'Error_sum/2', 'autorouting', 'off');
set_param(l_fb, 'Points', [650 312; 119 312; 119 114]);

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
