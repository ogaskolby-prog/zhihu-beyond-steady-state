function result = recheck_buck_windows()
% Independent supplemental check designed for the supplied R2024a model.
% Not executed in MATLAB here. Copy to the original project folder.
% First run verify_buck_esr_stability() to refresh the .mat file.
% Requires MATLAB, Simulink and Control System Toolbox. Does not rebuild the model.
here = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_01_buck_esr';
file = fullfile(here,[mdl '.slx']);
s = load(fullfile(here,'part01_analytical_data.mat'),'results','Gc2','Gc3');
p = s.results.p;
if ~bdIsLoaded(mdl)
    load_system(file);
end
assert(strcmpi(get_param(mdl,'FileName'),file),'A different copy of the model is loaded.');
assert(strcmp(get_param(mdl,'Dirty'),'off'),'Use the saved, unmodified model.');
rows = cell(0,12);
for dt = [50 25 10]*1e-9
    for label = 'ABC'
        r = p.Resr_new;
        if label=='A', r = p.Resr_old; end
        a = p.Rload/(p.Rload+r);
        ctrl = s.Gc2;
        if label=='C', ctrl = s.Gc3; end
        g = ss(minreal(ctrl));
        v = null(g.A);
        assert(size(v,2)==1);
        vars = struct('sim_mode',1,'i_step_amp',0,'dt_sim',dt,...
            'Vin',p.Vin,'Vref',p.Vo,'Tsw',p.Tsw,...
            'Ap',[-a*r/p.L -a/p.L; a/p.C -a/(p.Rload*p.C)],...
            'Bp',[1/p.L a*r/p.L; 0 -a/p.C],...
            'Cp',[1 0; a*r a],'Dp',[0 0; 0 -a*r],...
            'x0_p',[p.Vo/p.Rload;p.Vo],'Ac',g.A,'Bc',g.B,'Cc',g.C,'Dc',g.D,...
            'x0_c',v*(p.D/(g.C*v)));
        windows = [3.9 4];
        if label=='B', windows = [2 4; 10 15; 15 20; 10 20]; end
        si = Simulink.SimulationInput(mdl);
        si = si.setModelParameter('StopTime',sprintf('%.12g',windows(end,2)*1e-3),...
            'FixedStep',sprintf('%.12g',dt));
        fields = fieldnames(vars);
        for j=1:numel(fields)
            si = si.setVariable(fields{j},vars.(fields{j}),'Workspace',mdl);
        end
        y = sim(si);
        assert(abs(median(diff(y.tout))-dt)<dt*1e-6);
        m = round(p.Tsw/dt);
        for k=1:size(windows,1)
            limits = round(windows(k,:)*1e-3/dt);
            ix = (limits(1)+1):limits(2); % half-open time window
            voltage = y.vo_log(ix); voltage = voltage(:);
            current = y.iL_log(ix);
            u = y.d_log(ix); % limited command, not achieved duty
            duty = mean(reshape(y.vsw_log(ix)/p.Vin,m,[]),1);
            fHz=NaN;
            if label=='B'
                % Cycle means, Hann window, zero padding for peak localization.
                q = mean(reshape(voltage,m,[]),1).';
                N = numel(q);
                h = 0.5-0.5*cos(2*pi*(0:N-1)'/(N-1));
                nf = 2^nextpow2(32*N);
                sp = abs(fft((q-mean(q)).*h,nf));
                f = (0:nf-1)'/(nf*p.Tsw);
                band = find(f>=500 & f<=25000);
                [~,idx] = max(sp(band));
                fHz = f(band(idx));
            end
            rows(end+1,:) = {label,dt*1e9,windows(k,1),windows(k,2),...
                max(voltage)-min(voltage),fHz,min(current),max(current),...
                mean(u<=0),mean(u>=1),min(duty),max(duty)}; %#ok<AGROW>
        end
    end
end
result = cell2table(rows,'VariableNames',{'CaseID','dt_ns','start_ms','end_ms',...
    'Vpp','peak_Hz','Imin_A','Imax_A','cmdLowFraction','cmdHighFraction','minGridDuty','maxGridDuty'});
disp(result);
end
