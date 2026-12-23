function modelPath = build_part07_pr_voltage_loop()
% Flat Simulink nominal quasi-PR LC voltage loop (R2024a target).
% Physical LC_plant outputs 3 sensor channels [i_L; v_o; i_load]; controller has
% no hardcoded Rload and uses switchable ff_en (1 = with i_load ff, 0 = without).
root = fileparts(mfilename('fullpath'));
mdl = 'bss_part07_pr_voltage_loop';
modelPath = fullfile(root,[mdl '.slx']);
if isfile(modelPath) || bdIsLoaded(mdl)
    error('Model exists or is loaded; rename or close it before rebuilding.');
end

load_system('simulink');
new_system(mdl);
mw = get_param(mdl,'ModelWorkspace');
Ts = 50e-6;
L = 2e-3;
R = 0.2;
C = 20e-6;
Rload = 230^2/4000;
w0 = 2*pi*50;
wc = 2*pi;
Kr = 1.5;
alpha = w0/tan(w0*Ts/2);
D0 = alpha^2+2*wc*alpha+w0^2;

% Note: Rload lives ONLY inside physical LC_plant matrices Amat/Cmat, never in controller!
p = struct('Ts',Ts,'Vrms',230,'w0',w0,'Kp',0.05,'Kpi',10,'Vdc',400,'ff_en',1, ...
    'g',2*Kr*wc*alpha/D0,'a1',2*(w0^2-alpha^2)/D0,'a2',(alpha^2-2*wc*alpha+w0^2)/D0, ...
    'Amat',[-R/L,-1/L;1/C,-1/(Rload*C)],'Bmat',[1/L;0], ...
    'Cmat',[1,0;0,1;0,1/Rload],'Dmat',zeros(3,1));
keys = fieldnames(p);
for k = 1:numel(keys)
    assignin(mw,keys{k},p.(keys{k}));
end

set_param(mdl,'SolverType','Fixed-step','Solver','ode4','FixedStep','Ts/50', ...
    'EnableMultiTasking','off','StartTime','0','StopTime','0.5', ...
    'ReturnWorkspaceOutputs','on','SaveTime','off','SaveOutput','off', ...
    'SampleTimeColors','on');

src = 'simulink/Sources/';
mat = 'simulink/Math Operations/';
dis = 'simulink/Discrete/';
route = 'simulink/Signal Routing/';
lim = 'simulink/Discontinuities/';

% Continuous reference generator + explicit 50 us input sampling boundary
blk(src,'Sine Wave','Sine_ref',[30 75 85 115],'Amplitude','sqrt(2)*Vrms','Frequency','w0','SampleTime','0');
blk(src,'Ramp','Soft_ramp',[30 160 85 200],'slope','10');
blk(lim,'Saturation','Ramp_0_to_1',[130 160 185 200],'UpperLimit','1','LowerLimit','0');
blk(mat,'Product','Ramp_times_sine',[230 85 270 130]);
blk(dis,'Zero-Order Hold','Reference_sample',[315 85 375 130],'SampleTime','Ts');

% Outer quasi-PR voltage controller (50 us discrete)
from('v_s','V_feedback',[315 190 375 218]);
blk(mat,'Sum','Voltage_error',[425 88 460 128],'Inputs','|+-');
blk(mat,'Gain','Voltage_P',[515 55 585 95],'Gain','Kp');
blk(dis,'Discrete Transfer Fcn','Resonator',[510 145 605 195], ...
    'Numerator','[g 0 -g]','Denominator','[1 a1 a2]','SampleTime','Ts');
blk(mat,'Sum','Current_correction',[655 88 690 128],'Inputs','|++');

% Switchable physical load-current feedforward (ff_en = 1 or 0)
from('iload_s','Iload_sensor',[515 250 590 278]);
blk(mat,'Gain','Load_ff_enable',[630 245 695 283],'Gain','ff_en');
blk(mat,'Sum','Current_reference',[755 88 790 128],'Inputs','|++');

% Inner P inductor-current loop + sampled output-voltage feedforward
from('i_s','I_feedback',[755 190 825 218]);
blk(mat,'Sum','Current_error',[865 88 900 128],'Inputs','|+-');
blk(mat,'Gain','Current_P',[945 88 1015 128],'Gain','Kpi');
from('v_s','V_for_voltage_ff',[940 190 1015 218]);
blk(mat,'Sum','Bridge_command',[1065 88 1100 128],'Inputs','|++');

% Actuator saturation + 1-sample PWM shadow-register load delay + ZOH hold
blk(lim,'Saturation','Bridge_limit',[1150 88 1215 128],'UpperLimit','Vdc','LowerLimit','-Vdc');
blk(dis,'Unit Delay','PWM_load_delay',[1265 88 1330 128],'SampleTime','Ts','InitialCondition','0');
blk(dis,'Zero-Order Hold','PWM_hold',[1380 88 1440 128],'SampleTime','Ts');

% Continuous physical LC + resistive load plant & 3-channel ADC sampling boundary
blk('simulink/Continuous/','State-Space','LC_plant',[1495 75 1595 140], ...
    'A','Amat','B','Bmat','C','Cmat','D','Dmat');
blk(dis,'Zero-Order Hold','ADC_sample',[1645 88 1705 128],'SampleTime','Ts');
blk(route,'Demux','ADC_channels',[1750 42 1760 174],'Outputs','3');
goto('i_s','I_sample_tag',[1805 40 1895 66]);
goto('v_s','V_sample_tag',[1805 94 1895 120]);
goto('iload_s','Iload_sample_tag',[1805 148 1895 174]);

% Signal wiring
wire('Sine_ref/1','Ramp_times_sine/1');
wire('Soft_ramp/1','Ramp_0_to_1/1');
wire('Ramp_0_to_1/1','Ramp_times_sine/2');
wire('Ramp_times_sine/1','Reference_sample/1');
wire('Reference_sample/1','Voltage_error/1');
wire('V_feedback/1','Voltage_error/2');
wire('Voltage_error/1','Voltage_P/1');
wire('Voltage_error/1','Resonator/1');
wire('Voltage_P/1','Current_correction/1');
wire('Resonator/1','Current_correction/2');
wire('Iload_sensor/1','Load_ff_enable/1');
wire('Current_correction/1','Current_reference/1');
wire('Load_ff_enable/1','Current_reference/2');
wire('Current_reference/1','Current_error/1');
wire('I_feedback/1','Current_error/2');
wire('Current_error/1','Current_P/1');
wire('Current_P/1','Bridge_command/1');
wire('V_for_voltage_ff/1','Bridge_command/2');
wire('Bridge_command/1','Bridge_limit/1');
wire('Bridge_limit/1','PWM_load_delay/1');
wire('PWM_load_delay/1','PWM_hold/1');
wire('PWM_hold/1','LC_plant/1');
wire('LC_plant/1','ADC_sample/1');
wire('ADC_sample/1','ADC_channels/1');
wire('ADC_channels/1','I_sample_tag/1');
wire('ADC_channels/2','V_sample_tag/1');
wire('ADC_channels/3','Iload_sample_tag/1');

% 8 sampled diagnostic logs
logsig('Reference_sample/1','v_ref',[315 335 415 365]);
logsig('Current_reference/1','i_ref',[760 335 860 365]);
logsig('Bridge_command/1','u_raw',[1030 335 1130 365]);
logsig('Bridge_limit/1','u_sat',[1195 335 1295 365]);
logsig('PWM_hold/1','u_active',[1365 335 1465 365]);
logsig('ADC_channels/2','v_out',[1805 220 1905 250]);
logsig('ADC_channels/1','i_l',[1805 275 1905 305]);
logsig('ADC_channels/3','i_load',[1805 330 1905 360]);

save_system(mdl,modelPath);
open_system(mdl);
fprintf('Created %s\n',modelPath);

    function blk(lib,type,name,pos,varargin)
        add_block([lib type],[mdl '/' name],'Position',pos,varargin{:});
    end
    function from(tag,name,pos)
        blk(route,'From',name,pos,'GotoTag',tag);
    end
    function goto(tag,name,pos)
        blk(route,'Goto',name,pos,'GotoTag',tag,'TagVisibility','local');
    end
    function wire(a,b)
        add_line(mdl,a,b,'autorouting','on');
    end
    function logsig(a,name,pos)
        blk('simulink/Sinks/','To Workspace',name,pos, ...
            'VariableName',name,'SaveFormat','Timeseries','SampleTime','Ts','MaxDataPoints','inf');
        wire(a,[name '/1']);
    end
end
