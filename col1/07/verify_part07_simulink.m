function maxError = verify_part07_simulink()
% Verify compiled sample times and compare continuous-LC Simulink model against
% exact ZOH analytical oracle for BOTH ff_en=1 (with i_load sensor ff) and ff_en=0.
root = fileparts(mfilename('fullpath'));
mdl = 'bss_part07_pr_voltage_loop';
path = fullfile(root,[mdl '.slx']);
if ~isfile(path)
    build_part07_pr_voltage_loop();
end
if bdIsLoaded(mdl)
    assert(strcmp(get_param(mdl,'FileName'),path),'A different same-named model is loaded.');
else
    load_system(path);
end

% 1. Check compiled sample-time boundaries
feval(mdl,[],[],[],'compile'); %#ok<FVAL>
try
    cont_blks = {'Sine_ref','Ramp_0_to_1','Ramp_times_sine','LC_plant'};
    for k = 1:numel(cont_blks)
        st = get_param([mdl '/' cont_blks{k}],'CompiledSampleTime');
        assert(~iscell(st) && st(1)==0,'Expected continuous sample time on %s',cont_blks{k});
    end
    disc_blks = {'Voltage_error','Voltage_P','Resonator','Current_correction', ...
        'Load_ff_enable','Current_reference','Current_error','Current_P', ...
        'Bridge_command','Bridge_limit','PWM_load_delay','PWM_hold'};
    for k = 1:numel(disc_blks)
        st = get_param([mdl '/' disc_blks{k}],'CompiledSampleTime');
        assert(~iscell(st) && abs(st(1)-50e-6)<1e-12,'Expected 50 us discrete time on %s',disc_blks{k});
    end
    feval(mdl,[],[],[],'term'); %#ok<FVAL>
catch ME
    feval(mdl,[],[],[],'term'); %#ok<FVAL>
    rethrow(ME);
end
fprintf('CompiledSampleTime check passed: continuous plant/sources [0,0], discrete controller [50 us,0].\n');

% 2. Compare 8 sampled channels for ff_en = 1 (r(2)) and ff_en = 0 (r(4))
r = verify_pr_voltage_loop();
close all;
names = {'v_ref','v_out','i_l','u_raw','i_ref','u_sat','u_active','i_load'};
mw = get_param(mdl,'ModelWorkspace');
maxError = zeros(2,numel(names));
cases = [1, 2; 0, 4];
for c = 1:size(cases,1)
    ff_val = cases(c,1);
    ref_idx = cases(c,2);
    assignin(mw,'ff_en',ff_val);
    t = r(ref_idx).t;
    y = r(ref_idx).y;
    simOut = sim(mdl,'StopTime','0.5','ReturnWorkspaceOutputs','on');
    for k = 1:numel(names)
        ts = simOut.get(names{k});
        assert(isa(ts,'timeseries') && numel(ts.Time)==numel(t),'Missing samples: %s',names{k});
        assert(max(abs(ts.Time(:)-t))<1e-10,'Sample grid mismatch: %s',names{k});
        maxError(c,k) = max(abs(ts.Data(:)-y(:,k)));
    end
    sel = t>=0.4 & t<0.5;
    vo = simOut.get('v_out').Data(:);
    vr = simOut.get('v_ref').Data(:);
    err_pct = 100*sqrt(mean((vr(sel)-vo(sel)).^2))/230;
    fprintf('Simulink ff_en=%d: steady-state 50 Hz error %.4f%%, max oracle diff %.4g\n', ...
        ff_val,err_pct,max(maxError(c,:)));
end
assignin(mw,'ff_en',1);
assert(all(maxError(:)<1e-8),'Simulink and analytical ZOH reference mismatch.');
fprintf('Both ff_en=1 and ff_en=0 Simulink 8-channel sampled comparisons passed.\n');
end
