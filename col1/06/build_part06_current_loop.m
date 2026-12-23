function modelPath = build_part06_current_loop()
% Build a flat top-level Simulink model. Target: MATLAB/Simulink R2024a.
% No Control System Toolbox, Simscape or custom S-functions required.
% Explicit sampling boundaries (Ref_sample, ADC_sample) at Ts; math blocks inherit (-1).
% The generated SLX is never silently overwritten.
root = fileparts(mfilename('fullpath'));
mdl = 'bss_part06_current_loop';
modelPath = fullfile(root,[mdl '.slx']);
if isfile(modelPath) || bdIsLoaded(mdl)
    error('Model already exists or is loaded. Rename/close it before rebuilding.');
end
load_system('simulink');
new_system(mdl);
mw = get_param(mdl,'ModelWorkspace');
L=2e-3; R=0.2; Ts=50e-6;
a=exp(-R*Ts/L); b=-expm1(-R*Ts/L)/R;
z=exp(2i*pi*800*Ts); S=abs(z-1)/b;
p=struct('L',L,'R',R,'Ts',Ts,'Kp',a*S,'Ki',(1-a)*S/Ts, ...
    'Kaw',0,'Umax',1e6,'use_delay',1,'ref_before',0,'ref_after',1, ...
    'ref_time',0,'dist_after',0,'dist_time',0);
names=fieldnames(p);
for k=1:numel(names), assignin(mw,names{k},p.(names{k})); end
set_param(mdl,'SolverType','Fixed-step','Solver','ode4', ...
    'FixedStep','Ts/50','EnableMultiTasking','off','StartTime','0','StopTime','0.02', ...
    'SampleTimeColors','on','ReturnWorkspaceOutputs','on','SaveTime','off','SaveOutput','off');

src='simulink/Sources/'; math='simulink/Math Operations/';
disc='simulink/Discrete/'; sinks='simulink/Sinks/';

% Continuous reference + explicit 50 us input sampling boundary
blk(src,'Step','Reference',[30 88 65 122], ...
    'Time','ref_time','Before','ref_before','After','ref_after','SampleTime','0');
blk(disc,'Zero-Order Hold','Ref_sample',[105 88 160 122],'SampleTime','Ts');

% Discrete PI controller (flat top-level; Sum/Gain/Saturation inherit SampleTime = -1)
blk(math,'Sum','Error',[215 90 245 120],'Inputs','|+-','NamePlacement','alternate');
blk(math,'Gain','P',[300 88 365 122],'Gain','Kp');
blk(math,'Gain','I_increment',[300 198 365 232],'Gain','Ki*Ts');
blk(math,'Sum','I_try',[405 200 435 230],'Inputs','|++','NamePlacement','alternate');
blk(math,'Sum','Raw',[505 90 535 120],'Inputs','|++','NamePlacement','alternate');
blk('simulink/Discontinuities/','Saturation','Limit',[600 88 660 122], ...
    'UpperLimit','Umax','LowerLimit','-Umax');

% Back-calculation anti-windup and integral state memory (right-to-left return row)
blk(math,'Sum','Residual',[705 320 735 350],'Orientation','left','Inputs','+-|');
blk(math,'Gain','AW_gain',[595 318 660 352],'Orientation','left','Gain','Kaw*Ts');
blk(math,'Sum','I_next',[525 320 555 350],'Orientation','left','Inputs','++|');
blk(disc,'Unit Delay','I_old',[435 318 495 352], ...
    'Orientation','left','SampleTime','Ts','InitialCondition','0');

% PWM shadow-register load delay switch and continuous RL plant
blk(disc,'Unit Delay','PWM_load_delay',[765 55 830 89], ...
    'SampleTime','Ts','InitialCondition','0');
blk(src,'Constant','Select_delay',[765 135 830 165],'Value','use_delay');
blk('simulink/Signal Routing/','Switch','Delay_or_direct',[885 62 935 148], ...
    'Criteria','u2 >= Threshold','Threshold','0.5');
blk(disc,'Zero-Order Hold','PWM_hold',[985 88 1045 122],'SampleTime','Ts');
blk(src,'Step','Disturbance',[1030 22 1065 52], ...
    'Time','dist_time','Before','0','After','dist_after','SampleTime','Ts');
blk(math,'Sum','Plant_input',[1105 90 1135 120],'Inputs','++|');
blk('simulink/Continuous/','Transfer Fcn','RL_plant',[1185 88 1280 122], ...
    'Numerator','1','Denominator','[L R]');
blk(disc,'Zero-Order Hold','ADC_sample',[1340 88 1405 122],'SampleTime','Ts');

% Forward & internal controller wiring
wire('Reference/1','Ref_sample/1');
wire('Ref_sample/1','Error/1');
wire('Error/1','P/1');
wire('Error/1','I_increment/1');
wire('I_increment/1','I_try/1');
wire('I_old/1','I_try/2');
wire('P/1','Raw/1');
wire('I_try/1','Raw/2');
wire('Raw/1','Limit/1');
wire('Limit/1','Residual/1');
% Clean right-entry loop for Raw -> Residual/2 (- port at 3 o'clock)
pcRaw = get_param([mdl '/Raw'],'PortConnectivity');
pcRes = get_param([mdl '/Residual'],'PortConnectivity');
add_line(mdl,[pcRaw(3).Position; 568 105; 568 275; 765 275; 765 335; pcRes(2).Position]);
wire('Residual/1','AW_gain/1');
wire('I_try/1','I_next/1');
wire('AW_gain/1','I_next/2');
wire('I_next/1','I_old/1');

% Load-delay switch & plant wiring
wire('Limit/1','PWM_load_delay/1');
wire('PWM_load_delay/1','Delay_or_direct/1');
wire('Select_delay/1','Delay_or_direct/2');
pcLim = get_param([mdl '/Limit'],'PortConnectivity');
pcSw  = get_param([mdl '/Delay_or_direct'],'PortConnectivity');
add_line(mdl,[pcLim(2).Position; 740 105; 740 190; 860 190; 860 pcSw(3).Position(2); pcSw(3).Position]);
wire('Delay_or_direct/1','PWM_hold/1');
wire('Disturbance/1','Plant_input/1');
wire('PWM_hold/1','Plant_input/2');
wire('Plant_input/1','RL_plant/1');
wire('RL_plant/1','ADC_sample/1');

% Outer-perimeter bottom feedback return (ADC_sample -> Error/2)
pcAdc = get_param([mdl '/ADC_sample'],'PortConnectivity');
pcErr = get_param([mdl '/Error'],'PortConnectivity');
add_line(mdl,[pcAdc(2).Position; 1430 105; 1430 435; pcErr(2).Position(1) 435; pcErr(2).Position]);

% Signal logging (To Workspace)
logsig('ADC_sample/1','il_sampled',[1465 90 1560 120],'Ts');
logsig('Limit/1','u_sat',[685 15 775 43],'Ts');
logsig('PWM_hold/1','u_active',[1075 185 1170 215],'Ts');
blk(sinks,'To Workspace','x_old',[290 320 380 350],'VariableName','x_old', ...
    'SaveFormat','Timeseries','SampleTime','Ts','MaxDataPoints','inf','Orientation','left');
wire('I_old/1','x_old/1');
logsig('Ref_sample/1','i_ref',[195 15 280 43],'Ts');
logsig('Disturbance/1','v_dist',[1155 22 1245 52],'Ts');
logsig('RL_plant/1','il_dense',[1330 185 1425 215],'Ts/50');

save_system(mdl,modelPath);
open_system(mdl);
fprintf('Created %s\n',modelPath);

    function blk(lib,type,name,pos,varargin)
        add_block([lib type],[mdl '/' name],'Position',pos,varargin{:});
    end
    function wire(from,to)
        add_line(mdl,from,to,'autorouting','on');
    end
    function logsig(from,name,pos,st)
        blk(sinks,'To Workspace',name,pos,'VariableName',name, ...
            'SaveFormat','Timeseries','SampleTime',st,'MaxDataPoints','inf');
        wire(from,[name '/1']);
    end
end
