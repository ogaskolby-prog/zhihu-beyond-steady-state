%% Part 05 v2: exact discrete PI design and input-disturbance rejection
% Base MATLAB only. Linear RL average model; incremental signals.
% One full command-update delay, ZOH exact plant, backward-Euler PI.
% Disturbance acts directly at plant input AFTER the command delay.
clear; close all; clc;
L=2e-3; R=0.2; Ts=50e-6; fs=1/Ts;
[a,b]=rl_coeff(L,R,Ts);
tc=(0:3000)'*Ts;
fprintf('a=%.10f, b=%.10f A/V\n',a,b);

%% Exact crossover design: columns [z0,S,Kp,Ki]
matched=zeros(3,4);
fc_list=[800 1500 2500];
for j=1:3
    matched(j,:)=pi_design(fc_list(j),NaN,a,b,Ts);
end
candidates=[matched(1,:); pi_design(800,80,a,b,Ts); ...
            pi_design(800,100,a,b,Ts); pi_design(800,120,a,b,Ts)];
C0=candidates(1,:); C100=candidates(3,:);
C700=pi_design(700,80,a,b,Ts);
assert(max(abs(C0(3:4)-[10.001612927295 1002.665868514432]))<1e-7);
assert(max(abs(C100(3:4)-[9.800386881988 6157.764686158235]))<1e-7);
assert(max(abs(C700(3:4)-[8.617759453461 4331.758366303406]))<1e-7);

%% Compare reference steps at matched zeros and three crossovers
y_ref=zeros(numel(tc),3); p_match=zeros(3,3);
for j=1:3
    [f_actual,pm,p]=analyze(matched(j,:),L,R,Ts,1);
    assert(abs(f_actual-fc_list(j))<1e-6);
    assert(abs(pm-(90-540*fc_list(j)*Ts))<1e-8);
    y_ref(:,j)=step_rl(matched(j,:),a,b,Ts,numel(tc),1,0);
    p_match(:,j)=p;
end
assert(max(abs(100*(max(y_ref)-1)-[0 21.3602056 71.03141566]))<1e-6);
figure('Name','Matched PI: reference steps and complete poles');
tiledlayout(1,2);
nexttile; plot(tc*1e3,y_ref,'LineWidth',1.4); grid on;
xlim([0 1.5]); xlabel('Time (ms)'); ylabel('Current (A)');
legend({'800 Hz','1500 Hz','2500 Hz'});
nexttile; hold on; ang=linspace(0,2*pi,400);
plot(cos(ang),sin(ang),'k--','HandleVisibility','off');
for j=1:3
    plot(real(p_match(:,j)),imag(p_match(:,j)),'x','MarkerSize',8);
end
axis equal; xlim([-1.2 1.2]); ylim([-1.2 1.2]); grid on;
xlabel('Re(z)'); ylabel('Im(z)'); legend({'800 Hz','1500 Hz','2500 Hz'});

%% Same actual 800 Hz crossover; vary the PI zero
% Columns: fc, PM, reference overshoot %, reference settling ms,
% peak disturbance magnitude A, disturbance settling ms, max pole modulus.
metrics=zeros(4,7);
yr=zeros(numel(tc),4); yd=zeros(numel(tc),4);
for j=1:4
    c=candidates(j,:);
    [f_actual,pm,p]=analyze(c,L,R,Ts,1);
    yr(:,j)=step_rl(c,a,b,Ts,numel(tc),1,0);
    yd(:,j)=step_rl(c,a,b,Ts,numel(tc),0,-2);
    metrics(j,:)=[f_actual,pm,100*(max(yr(:,j))-1), ...
        settle(yr(:,j),1,.02,Ts),max(abs(yd(:,j))), ...
        settle(yd(:,j),0,.01,Ts),max(abs(p))];
end
assert(max(abs(metrics(:,1)-800))<1e-6);
assert(max(abs(metrics(:,2)-[68.4;63.9230544559;62.5543760626;61.2020186661]))<1e-7);
assert(max(abs(metrics(:,6)-[30.1;5.85;4.65;3.85]))<1e-9);
assert(max(abs(metrics([1,3],3)-[0;8.721030043160627]))<1e-7);
assert(max(abs(metrics([1,3],4)-[.45;2.9]))<1e-9);
assert(max(abs(metrics([1,3],5)-[.1910143885865236;.18187478077231437]))<1e-10);
fprintf('\nCandidate [Kp, Ki]:\n'); disp(candidates(:,3:4));
fprintf('Metrics: [fc, PM, overshoot %%, reference settle ms, disturbance peak A, disturbance settle ms, max pole modulus]\n');
disp(metrics);
figure('Name','Matched PI: two input paths');
tiledlayout(1,2);
nexttile; plot(tc*1e3,yr(:,1),'LineWidth',1.5); hold on;
yline(.98,'--'); yline(1.02,'--'); xline(.45,':'); xlim([0 1.8]);
xlabel('Time (ms)'); ylabel('Reference response (A)'); grid on;
nexttile; plot(tc*1e3,yd(:,1),'LineWidth',1.5); hold on;
yline(-.01,'--'); yline(.01,'--'); xline(30.1,':'); xlim([0 45]);
xlabel('Time (ms)'); ylabel('Disturbance response (A)'); grid on;
figure('Name','Zero placement tradeoff');
tiledlayout(1,2);
lbl={'Matched','80 Hz','100 Hz','120 Hz'};
nexttile; bar(metrics(:,2)); hold on; yline(60,'--');
set(gca,'XTick',1:4,'XTickLabel',lbl); ylabel('Phase margin (deg)'); grid on;
nexttile; bar(metrics(:,6));
set(gca,'XTick',1:4,'XTickLabel',lbl); ylabel('Disturbance settling (ms)'); grid on;
figure('Name','Matched versus 100 Hz PI zero');
tiledlayout(1,2);
nexttile; plot(tc*1e3,yr(:,[1 3]),'LineWidth',1.5); xlim([0 6]); grid on;
xlabel('Time (ms)'); ylabel('Reference response (A)');
legend({'Matched','100 Hz zero'});
nexttile; plot(tc*1e3,yd(:,[1 3]),'LineWidth',1.5); xlim([0 45]); grid on;
xlabel('Time (ms)'); ylabel('Disturbance response (A)');
legend({'Matched','100 Hz zero'});

%% Exact sinusoidal input-disturbance gain at 50 Hz
z50=exp(1j*2*pi*50*Ts);
gd50=[abs(b/(z50-a)/(1+loop_gain(50,C0,a,b,Ts,1))), ...
      abs(b/(z50-a)/(1+loop_gain(50,C100,a,b,Ts,1)))];
assert(max(abs(gd50-[.09498944581687363 .04649525600943471]))<1e-10);
fprintf('50 Hz disturbance gains (A/V): %.8f %.8f\n',gd50);
%% Bode gain and true closed-loop bandwidth
f=logspace(1,log10(fs/2),1200).';
ol=loop_gain(f,C0,a,b,Ts,1);
cl=ol./(1+ol);
bw=fzero(@(fHz) abs(cl_gain(fHz,C0,a,b,Ts,1))-1/sqrt(2),[1 fs/2]);
assert(abs(bw-1468.7108085587467)<1e-5);
fprintf('Matched 800 Hz closed-loop bandwidth = %.5f Hz\n',bw);
figure('Name','Crossover versus closed-loop bandwidth');
tiledlayout(1,2);
nexttile; semilogx(f,20*log10(abs(ol)),'LineWidth',1.5);
hold on; yline(0,'--'); xline(800,':'); grid on;
xlabel('Frequency (Hz)'); ylabel('Open-loop gain (dB)');
nexttile; semilogx(f,20*log10(abs(cl)),'LineWidth',1.5);
hold on; yline(-20*log10(sqrt(2)),'--'); xline(bw,':'); grid on;
xlabel('Frequency (Hz)'); ylabel('Closed-loop gain (dB)');

%% Fixed controllers and changed plant/delay: full unmatched characteristic
cases=[L R 1; .0016 R 1; .0024 R 1; L .05 1; ...
       .0016 .05 1; L R 2; .0016 .05 2];
ctrl=[C0; C100; C700];
fc_rob=zeros(7,3); pm_rob=zeros(7,3); rho_rob=zeros(7,3);
for k=1:size(cases,1)
    for j=1:3
        [fc_rob(k,j),pm_rob(k,j),p]=analyze(ctrl(j,:), ...
            cases(k,1),cases(k,2),Ts,cases(k,3));
        rho_rob(k,j)=max(abs(p));
    end
end
expected=[68.4 62.55437606 65.98340623;
63.18724186 58.58071091 62.56454233;
71.78576830 64.73876176 67.83697781;
67.54588869 61.70139291 65.00746309;
62.33583590 57.72794757 61.58823652;
54 48.15437606 53.38340623;
44.30683926 39.74636620 45.85226451];
assert(max(abs(pm_rob(:)-expected(:)))<1e-6);
assert(all(pm_rob(1:5,3)>60));
assert(all(all(pm_rob(6:7,:)<60)));
assert(all(rho_rob(:)<1));
fprintf('\nActual crossover frequencies (Hz):\n'); disp(fc_rob);
fprintf('Phase margins (deg):\n'); disp(pm_rob);
fprintf('Maximum pole modulus:\n'); disp(rho_rob);
figure('Name','Fixed-controller parameter and delay robustness');
barh(pm_rob); hold on; xline(60,'--','60 deg target'); grid on;
set(gca,'YDir','reverse','YTick',1:7,'YTickLabel', ...
    {'Nominal','L -20%','L +20%','R=0.05','L -20%, R=0.05','d=2','L -20%, R=0.05, d=2'});
xlabel('Phase margin (deg)');
legend({'800 matched','800/100 Hz','700/80 Hz'},'Location','southoutside');

%% Unit conversion, fixed 400 V ideal average-bridge mapping
Vdc=400;
normalized=[C100(3:4),C100(4)*Ts]/Vdc;
fprintf('\nNormalized [Kp, Ki, Ki*Ts] at 400 V: %.8f, %.8f, %.8f\n',normalized);
assert(max(abs(normalized-[0.02450096720497 15.3944117153956 0.00076972058577]))<1e-8);
disp('All numerical checks passed.');

%% Local functions (MATLAB R2016b or newer)
function [a,b]=rl_coeff(L,R,Ts)
    a=exp(-R*Ts/L); b=-expm1(-R*Ts/L)/R;
end
function c=pi_design(fc,fz,a,b,Ts)
    if isnan(fz), z0=a; else, z0=1/(1+2*pi*fz*Ts); end
    zc=exp(1j*2*pi*fc*Ts);
    S=abs((zc-1)*(zc-a))/(b*abs(zc-z0));
    c=[z0 S z0*S (1-z0)*S/Ts];
end
function ol=loop_gain(f,c,a,b,Ts,d)
    z=exp(1j*2*pi*f*Ts);
    ol=b*c(2).*(z-c(1))./((z-1).*(z-a)).*z.^(-d);
end
function cl=cl_gain(f,c,a,b,Ts,d)
    ol=loop_gain(f,c,a,b,Ts,d); cl=ol./(1+ol);
end
function [fc,pm,p]=analyze(c,L,R,Ts,d)
    [a,b]=rl_coeff(L,R,Ts);
    ff=logspace(-3,log10(.499999/Ts),10000);
    assert(nnz(diff(double(abs(loop_gain(ff,c,a,b,Ts,d))>1)))==1);
    fc=fzero(@(f) abs(loop_gain(f,c,a,b,Ts,d))-1,[.001 .499999/Ts]);
    theta=2*pi*fc*Ts; z=exp(1j*theta);
    phase=angle(z-c(1))-angle(z-1)-angle(z-a)-d*theta;
    pm=180+phase*180/pi;
    coef=[conv([1 -1],[1 -a]) zeros(1,d)];
    coef(end-1:end)=coef(end-1:end)+b*c(2)*[1 -c(1)];
    p=roots(coef);
    assert(all(abs(p)<1));
end
function y=step_rl(c,a,b,Ts,N,r,vd)
    y=zeros(N,1); x=0; active=0;
    for k=1:N-1
        e=r-y(k); x=x+c(4)*Ts*e;
        new=c(3)*e+x;
        % d=1: the active command is from the preceding sample.
        y(k+1)=a*y(k)+b*(active+vd);
        active=new;
    end
end
function ms=settle(y,target,band,Ts)
    last=find(abs(y-target)>band,1,'last');
    if isempty(last), ms=0; else
        assert(last<numel(y)); ms=last*Ts*1000;
    end
end
