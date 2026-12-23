%% Beyond steady state | Digital control in power electronics, Part 04
% Base MATLAB R2024a compatible; no Control System Toolbox needed.
% Reproduce quantitative figures and check the stated numerical results.
clear; close all; clc;
Ts = 50e-6; kp = 1; ki = 200; gi = ki*Ts;
blue = [33 102 172]/255; orange = [198 83 41]/255;
green = [37 131 109]/255; gray = [102 112 133]/255;
colors = [orange;blue;green];
names = {'Output clip only','Conditional integration','Back-calculation'};
styles = {'-','--','-.'};

%% Fig. 2 - Three integration rules with zero history
e = [1;1;0.5;-0.5;0];
ep = [0;e(1:end-1)];
x = cumsum([gi*ep,gi*e,gi*(e+ep)/2],1);
ub = kp*e+x(:,2);
disp(table((0:4)',e,x(:,1),x(:,2),x(:,3),ub, ...
    'VariableNames',{'Sample','Error_A','Forward_V','Backward_V','Tustin_V','BE_Output_V'}));
figure('Name','Three integration rules','Color','w');
tiledlayout(1,2,'TileSpacing','compact');
nexttile;
stem(0:4,e,'filled','Color',blue); grid on; xlabel('Sample k'); ylabel('Error (A)');
title('Input sequence');
nexttile;
plot(0:4,x,'o-','LineWidth',1.6); grid on;
xlabel('Sample k'); ylabel('Integral state (V)');
legend('Forward Euler','Backward Euler','Tustin','Location','southeast');
title('Three integrations');
assert(max(abs(x(:,2)-[0.01;0.02;0.025;0.02;0.02]))<1e-12);
assert(max(abs(ub-[1.01;1.02;0.525;-0.48;0.02]))<1e-12);

%% Fig. 3 - Position and incremental equivalence, no saturation
k = (0:500)';
t = k*Ts;
e = 0.55+0.8*sin(2*pi*75*t)+0.35*sin(2*pi*420*t);
pos = kp*e+cumsum(gi*e);
inc = zeros(size(e)); eprev=0; uprev=0;
for n = 1:numel(e)
    inc(n) = uprev+kp*(e(n)-eprev)+gi*e(n);
    eprev=e(n); uprev=inc(n);
end
figure('Name','Position vs incremental','Color','w');
tiledlayout(1,2,'TileSpacing','compact');
nexttile; hold on;
plot(t*1e3,pos,'Color',blue,'LineWidth',1.6);
plot(t*1e3,inc,'--','Color',orange,'LineWidth',1.4); grid on;
xlabel('Time (ms)'); ylabel('Output (V)'); legend({'Position','Incremental'});
title('Unclipped BE PI');
nexttile;
plot(t*1e3,(inc-pos)*1e15,'Color',green);grid on;
xlabel('Time (ms)'); ylabel('Difference (10^{-15} V)'); title('Roundoff only');
assert(max(abs(inc-pos))<1e-12);

%% Figs. 5-6 - Windup comparison, exact RL + one extra sample delay
L = 2e-3; R = 0.2;
a = exp(-R*Ts/L); b = -expm1(-R*Ts/L)/R;
kaw = 500; k0 = 800; N = 2401;
k = (0:N-1)'; t = k*Ts;
ref = 2*ones(N,1); ref(k<k0)=8;
i = zeros(N,3); xsave = zeros(N,3); raw = zeros(N,3);
cmd = zeros(N,3);
for m = 1:3
    integ = 0; active = 0;
    for n = 1:N
        e = ref(n)-i(n,m);
        di = gi*e;
        itry = integ+di;
        ur = kp*e+itry;
        if m==2 && ((ur>1 && di>0) || (ur< -1 && di<0))
            itry = integ;
            ur = kp*e+itry;
        end
        us = min(1,max(-1,ur));
        integ = itry;
        if m==3
            integ = itry+kaw*Ts*(us-ur);
        end
        xsave(n,m) = integ;
        raw(n,m) = ur;
        cmd(n,m) = us;
        if n<N
            i(n+1,m) = a*i(n,m)+b*active;
        end
        active = us;
    end
end
figure('Name','Current recovery','Color','w');
tiledlayout(2,1,'TileSpacing','compact');
for panel=1:2
    nexttile; hold on;
    drawThree(t*1e3,i,names,colors,styles);
    stairs(t*1e3,ref,':','Color',gray,'LineWidth',1.3,'DisplayName','Reference');
    xline(40,'--','HandleVisibility','off'); grid on;
    if panel==1
        xlim([0 120]); ylim([0 8.65]); title('Entire response');
        legend('Location','northeast','NumColumns',2);
    else
        xlim([39 115]); ylim([1.4 5.25]); title('Recovery after reference change');
    end
    xlabel('Time (ms)'); ylabel('Current (A)');
end
figure('Name','Integral and commands','Color','w');
tiledlayout(3,1,'TileSpacing','compact');
values = {xsave,raw,cmd};
labels = {'Integrator state (V)','Raw output (V)','Limited command (V)'};
for panel=1:3
    nexttile; hold on; drawThree(t*1e3,values{panel},names,colors,styles);
    xline(40,'--','HandleVisibility','off');grid on; xlabel('Time (ms)');ylabel(labels{panel});
    if panel==1, legend('Location','northeast','NumColumns',3); end
end
% MATLAB index k0+1 corresponds to mathematical sample k0.
release_ms = NaN(1,3);
for m=1:3
    ind = find(cmd(k0+1:end,m)<1-1e-12,1,'first');
    if ~isempty(ind), release_ms(m) = (ind-1)*Ts*1e3; end
end
disp(table(names',xsave(k0,:)',i(k0+1,:)',raw(k0+1,:)',cmd(k0+1,:)',release_ms', ...
    'VariableNames',{'Mode','IntegralBefore_V','SwitchCurrent_A','RawAtSwitch_V','CommandAtSwitch_V','Release_ms'}));

%% Assertions for numerical agreement with article
assert(max(abs(i(1:k0+1,1)-i(1:k0+1,:)),[],'all')<1e-12);
assert(max(abs(i(k0+1,:)-4.907962767946393))<1e-10);
assert(max(abs(xsave(k0,:)-[33.89048579956906,0,-0.9001346208158348]))<1e-9);
assert(abs(raw(k0+1,1)-30.953443403943204)<1e-9);
assert(isequal(cmd(k0+1,:),[1,-1,-1]));
assert(max(abs(release_ms-[50.1,0,0]))<1e-10);
assert(all(abs(cmd)<=1,'all'));
fprintf('All numerical checks passed.\n');

function drawThree(t,y,names,colors,styles)
    for m=1:3
        plot(t,y(:,m),'Color',colors(m,:),'LineStyle',styles{m}, ...
            'LineWidth',1.6,'DisplayName',names{m});
    end
end
