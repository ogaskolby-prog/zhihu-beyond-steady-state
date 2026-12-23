function results = verify_part06_current_loop()
% Run the generated continuous/discrete model against an exact sampled reference.
% Includes compiled sample-time verification and Case 8 (continuous 50 Hz sine reference).
% Changes are made only to temporary COPIES of the .slx, not the original.
root=fileparts(mfilename('fullpath'));
source=fullfile(root,'bss_part06_current_loop.slx');
if ~isfile(source), build_part06_current_loop(); end
tmp=tempname; mkdir(tmp);
[~,tag]=fileparts(tmp);
mdl=['bss06_' regexprep(tag,'[^a-zA-Z0-9_]','_')];
path=fullfile(tmp,[mdl '.slx']);
copyfile(source,path);
cleanup=onCleanup(@() close_temp(mdl,tmp));
load_system(path);
mw=get_param(mdl,'ModelWorkspace');
L=2e-3; R=.2; Ts=50e-6;

% 1. Verify compiled sample times: explicit boundaries (Ref_sample, ADC_sample)
%    keep all inherited (-1) controller math/saturation blocks strictly at Ts.
assert_compiled_rates(mdl,Ts);

a=exp(-R*Ts/L); b=-expm1(-R*Ts/L)/R;
[kp,ki]=design(a,b,Ts,800,a);
[kpe,kie]=design(a,b,Ts,800,1/(1+2*pi*100*Ts));
base=struct('L',L,'R',R,'Ts',Ts,'Kp',kp,'Ki',ki,'Kaw',0, ...
    'Umax',1e6,'use_delay',1,'ref_before',0,'ref_after',1, ...
    'ref_time',0,'dist_after',0,'dist_time',0,'stop',.12);
cases=repmat(base,1,7);
labels={'Matched, direct','Matched, one delay','Enhanced, one delay', ...
    'Disturbance, matched','Disturbance, enhanced','Limit only','Back calculation'};
cases(1).use_delay=0;
cases(3).Kp=kpe; cases(3).Ki=kie;
for j=4:5
    cases(j).ref_after=0; cases(j).dist_after=-2;
end
cases(5).Kp=kpe; cases(5).Ki=kie;
for j=6:7
    cases(j).Kp=1; cases(j).Ki=200; cases(j).Umax=1;
    cases(j).ref_before=8; cases(j).ref_after=2; cases(j).ref_time=.04;
end
cases(7).Kaw=500;
results=repmat(struct('name','','t',[],'actual',[],'reference',[], ...
    'error',[],'dense_time',[],'dense_current',[],'dense_error',0),1,8);
vars={'il_sampled','u_sat','u_active','x_old','i_ref','v_dist'};
for j=1:7
    p=cases(j);
    keys=fieldnames(p);
    for k=1:numel(keys)
        if ~strcmp(keys{k},'stop'), assignin(mw,keys{k},p.(keys{k})); end
    end
    simOut=sim(mdl,'StopTime',num2str(p.stop,17),'ReturnWorkspaceOutputs','on');
    [t,expect]=oracle(p);
    [actual,err,td,denseData,denseErr]=check_run(simOut,p,t,expect,vars,labels{j});
    results(j).name=labels{j};
    results(j).t=t; results(j).actual=actual;
    results(j).reference=expect; results(j).error=err;
    results(j).dense_time=td; results(j).dense_current=denseData;
    results(j).dense_error=denseErr;
    fprintf('%s: max sampled error = %.3g; dense current error = %.3g\n',labels{j},max(err),denseErr);
end
assert(abs(results(1).actual(2,1)-.2506664671)<2e-6);
assert(abs(results(2).actual(2,1))<2e-6);
assert(abs(results(2).actual(3,1)-.2506664671)<2e-6);
assert(abs(max(results(3).actual(:,1))-1.0872103004)<2e-6);
assert(abs(min(results(4).actual(:,1))+.1910143886)<2e-6);
assert(abs(min(results(5).actual(:,1))+.1818747808)<2e-6);
k=round(.04/Ts)+1;
assert(abs(results(6).actual(k,4)-33.8904858)<2e-6);
assert(abs(results(7).actual(k,4)+.90013462)<2e-6);
idx=find(results(6).actual(k:end,2)<1-1e-9,1)+k-1;
assert(abs(results(6).t(idx)-.04-.0501)<1e-10);
assert(results(7).actual(k,3)==1 && results(7).actual(k,2)<1);

% Case 8: Replace Reference with a CONTINUOUS 50 Hz Sine Wave (SampleTime = '0')
%         and re-verify that Ref_sample isolates the controller at 50 us.
p8=cases(3); p8.stop=0.06;
keys=fieldnames(p8);
for kk=1:numel(keys)
    if ~strcmp(keys{kk},'stop'), assignin(mw,keys{kk},p8.(keys{kk})); end
end
posRef=get_param([mdl '/Reference'],'Position');
lhRef=get_param([mdl '/Reference'],'LineHandles');
if lhRef.Outport(1)~=-1, delete_line(lhRef.Outport(1)); end
delete_block([mdl '/Reference']);
add_block('simulink/Sources/Sine Wave',[mdl '/Reference'],'Position',posRef, ...
    'Amplitude','1','Frequency','2*pi*50','Phase','0','SampleTime','0');
add_line(mdl,'Reference/1','Ref_sample/1','autorouting','on');
assert_compiled_rates(mdl,Ts);
simOut8=sim(mdl,'StopTime',num2str(p8.stop,17),'ReturnWorkspaceOutputs','on');
[t8,expect8]=oracle_sine(p8,50);
[actual8,err8,td8,dense8,denseErr8]=check_run(simOut8,p8,t8,expect8,vars,'Continuous 50 Hz sine');
results(8).name='Continuous 50 Hz sine';
results(8).t=t8; results(8).actual=actual8;
results(8).reference=expect8; results(8).error=err8;
results(8).dense_time=td8; results(8).dense_current=dense8;
results(8).dense_error=denseErr8;
ssIdx=t8>=0.04;
ssPeakErr=max(abs(actual8(ssIdx,5)-actual8(ssIdx,1)));
fprintf('Continuous 50 Hz sine: max sampled error = %.3g; dense error = %.3g; steady-state 50 Hz tracking error peak = %.4f A\n', ...
    max(err8),denseErr8,ssPeakErr);
assert(ssPeakErr>0.01,'50 Hz PI steady-state tracking error should be non-zero.');

figure('Name','Part 06 - timing and tracking');
tiledlayout(2,2);
nexttile; plot(1e3*results(1).t,results(1).actual(:,1), ...
    1e3*results(2).t,results(2).actual(:,1)); grid on; xlim([0 2]);
xlabel('Time (ms)'); ylabel('Current (A)'); legend({'Direct','One delay'});
nexttile; plot(1e3*results(2).t,results(2).actual(:,1), ...
    1e3*results(3).t,results(3).actual(:,1)); grid on; xlim([0 5]);
xlabel('Time (ms)'); ylabel('Current (A)'); legend({'Matched','Enhanced'});
nexttile; plot(1e3*results(4).t,results(4).actual(:,1), ...
    1e3*results(5).t,results(5).actual(:,1)); grid on; xlim([0 40]);
xlabel('Time (ms)'); ylabel('Current (A)'); legend({'Matched','Enhanced'});
nexttile; plot(1e3*results(6).t,results(6).actual(:,1), ...
    1e3*results(7).t,results(7).actual(:,1)); grid on;
xlabel('Time (ms)'); ylabel('Current (A)'); legend({'Limit only','Back calculation'});
figure('Name','Part 06 - actuator and integrator');
tiledlayout(2,1);
nexttile; stairs(1e3*results(7).t,results(7).actual(:,2)); hold on;
stairs(1e3*results(7).t,results(7).actual(:,3)); grid on;
xlim([39.8 40.3]); xlabel('Time (ms)'); ylabel('Voltage (V)');
legend({'Limited command','Active voltage'});
nexttile; plot(1e3*results(6).t,results(6).actual(:,4), ...
    1e3*results(7).t,results(7).actual(:,4)); grid on;
xlabel('Time (ms)'); ylabel('Old integral (V)'); legend({'Limit only','Back calculation'});
figure('Name','Part 06 - continuous and sampled current');
tiledlayout(1,2);
nexttile; plot(1e6*results(3).dense_time,results(3).dense_current); hold on;
plot(1e6*results(3).t,results(3).reference(:,1),'o'); grid on;
xlim([0 500]); xlabel('Time (us)'); ylabel('Current (A)');
legend({'Continuous model','Exact sampled reference'});
nexttile; plot(1e3*results(3).t,results(3).actual(:,1)-results(3).reference(:,1));
grid on; xlim([0 2]); xlabel('Time (ms)'); ylabel('Current error (A)');
fprintf('All 8 cases, compiled sample-time checks, and sampled/dense assertions passed.\n');
end

function assert_compiled_rates(mdl,Ts)
inherited={'Error','P','I_increment','I_try','Raw','Limit','Residual','AW_gain','I_next'};
for k=1:numel(inherited)
    st=get_param([mdl '/' inherited{k}],'SampleTime');
    assert(strcmp(st,'-1'),'Block %s should keep inherited SampleTime = -1 (got %s).',inherited{k},st);
end
feval(mdl,[],[],[],'compile');
termCleanup=onCleanup(@() safe_term(mdl));
contSt=get_param([mdl '/RL_plant'],'CompiledSampleTime');
assert(isnumeric(contSt) && isequal(contSt,[0 0]),'RL_plant must compile to continuous [0 0].');
refSt=get_param([mdl '/Reference'],'CompiledSampleTime');
assert(isnumeric(refSt) && isequal(refSt,[0 0]),'Reference source must compile to continuous [0 0].');
ctrl=[inherited,{'Ref_sample','ADC_sample','I_old','PWM_load_delay','PWM_hold'}];
for k=1:numel(ctrl)
    cst=get_param([mdl '/' ctrl{k}],'CompiledSampleTime');
    if iscell(cst), cst=cst{end}; end
    assert(isnumeric(cst) && numel(cst)>=2 && abs(cst(1)-Ts)<1e-12 && abs(cst(2))<1e-12, ...
        'Controller block %s did not compile to [Ts, 0].',ctrl{k});
end
delete(termCleanup);
end

function safe_term(mdl)
if bdIsLoaded(mdl) && ~strcmp(get_param(mdl,'SimulationStatus'),'stopped')
    feval(mdl,[],[],[],'term');
end
end

function [actual,err,td,denseData,denseErr]=check_run(simOut,p,t,expect,vars,label)
actual=zeros(size(expect));
for k=1:numel(vars)
    ts=simOut.get(vars{k});
    assert(isa(ts,'timeseries'),'Expected scalar Timeseries for %s',vars{k});
    time=ts.Time(:); val=ts.Data(:);
    assert(numel(time)==numel(t),'Unexpected sample count for %s',vars{k});
    assert(max(abs(time-t))<1e-10,'Sample grid mismatch for %s',vars{k});
    actual(:,k)=val;
end
err=max(abs(actual-expect),[],1);
assert(all(err<2e-6),'Model/reference disagreement in case %s: %s',label,mat2str(err,5));
dense=simOut.get('il_dense');
assert(isa(dense,'timeseries'),'Expected dense current Timeseries.');
h=p.Ts/50; m=(0:round(p.stop/h))';
td=m*h; denseData=dense.Data(:);
assert(numel(dense.Time)==numel(td),'Unexpected dense sample count.');
assert(max(abs(dense.Time(:)-td))<1e-10,'Dense time grid mismatch.');
idx=floor(m/50)+1;
tau=mod(m,50)*h;
ad=exp(-p.R*tau/p.L); bd=-expm1(-p.R*tau/p.L)/p.R;
denseExpect=ad.*expect(idx,1)+bd.*(expect(idx,3)+expect(idx,6));
denseErr=max(abs(denseData-denseExpect));
assert(denseErr<2e-6,'Dense current mismatch in %s: %.3g',label,denseErr);
end

function [kp,ki]=design(a,b,Ts,fc,z0)
z=exp(2i*pi*fc*Ts);
S=abs((z-1)*(z-a))/(b*abs(z-z0));
kp=z0*S; ki=(1-z0)*S/Ts;
end

function [t,Y]=oracle(p)
n=round(p.stop/p.Ts);
t=(0:n)'*p.Ts; Y=zeros(n+1,6); i=0; x=0; prev=0;
a=exp(-p.R*p.Ts/p.L); b=-expm1(-p.R*p.Ts/p.L)/p.R;
for k=0:n
    r=p.ref_before;
    if k>=round(p.ref_time/p.Ts), r=p.ref_after; end
    vd=0;
    if k>=round(p.dist_time/p.Ts), vd=p.dist_after; end
    e=r-i; xt=x+p.Ki*p.Ts*e; raw=p.Kp*e+xt;
    sat=min(max(raw,-p.Umax),p.Umax);
    if p.use_delay, u=prev; else, u=sat; end
    Y(k+1,:)=[i,sat,u,x,r,vd];
    x=xt+p.Kaw*p.Ts*(sat-raw); prev=sat;
    i=a*i+b*(u+vd);
end
end

function [t,Y]=oracle_sine(p,f0)
n=round(p.stop/p.Ts);
t=(0:n)'*p.Ts; Y=zeros(n+1,6); i=0; x=0; prev=0;
a=exp(-p.R*p.Ts/p.L); b=-expm1(-p.R*p.Ts/p.L)/p.R;
for k=0:n
    r=sin(2*pi*f0*k*p.Ts);
    vd=0;
    e=r-i; xt=x+p.Ki*p.Ts*e; raw=p.Kp*e+xt;
    sat=min(max(raw,-p.Umax),p.Umax);
    if p.use_delay, u=prev; else, u=sat; end
    Y(k+1,:)=[i,sat,u,x,r,vd];
    x=xt+p.Kaw*p.Ts*(sat-raw); prev=sat;
    i=a*i+b*(u+vd);
end
end

function close_temp(mdl,tmp)
if bdIsLoaded(mdl)
    if ~strcmp(get_param(mdl,'SimulationStatus'),'stopped')
        feval(mdl,[],[],[],'term');
    end
    close_system(mdl,0);
end
if isfolder(tmp), rmdir(tmp,'s'); end
end
