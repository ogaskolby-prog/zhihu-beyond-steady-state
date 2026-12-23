%% Beyond steady state | Digital control in power electronics, Part 03
% Reproduce the quantitative diagrams and closed-loop numerical checks.
% MATLAB R2024a syntax; no Control System Toolbox required.
% This is a mathematical model, not firmware or a real switching inverter.
clear; close all; clc;
Ts = 50e-6;
fs = 1/Ts;
L = 2e-3;
R = 0.2;
fc = 2500;
colors = [33 102 172; 37 131 109; 198 83 41]/255;
gray = [102 112 133]/255;

%% Fig. 2 - Unit Delay vs ZOH (zero initial output)
k = 0:4;
u0 = [2,3,1,2.5,1.5];
ud = [0,u0(1:end-1)];
figure('Name','Unit Delay and ZOH','Color','w');
tiledlayout(3,1,'TileSpacing','compact');
nexttile;
stem(k*Ts*1e6,u0,'filled','Color',colors(1,:)); grid on;
xlim([0 250]); ylim([0 3.5]); ylabel('Command');
title('Original discrete sequence');
nexttile;
stem(k*Ts*1e6,ud,'filled','Color',colors(3,:)); grid on;
xlim([0 250]); ylim([0 3.5]); ylabel('Command');
title('Unit Delay (zero initial output)');
nexttile;
stairs((0:5)*Ts*1e6,[u0,u0(end)],'LineWidth',1.6,'Color',colors(2,:)); grid on;
xlim([0 250]); ylim([0 3.5]); ylabel('Command');
xlabel('Time (us)'); title('ZOH: no extra sample shift');

%% Fig. 3 - Normalized hold response
x = linspace(0,0.5,501);
mag = ones(size(x));
mag(2:end) = sin(pi*x(2:end))./(pi*x(2:end));
phase = -180*x;
figure('Name','ZOH properties','Color','w');
tiledlayout(1,3,'TileSpacing','compact');
nexttile; hold on;
patch([0 1 1 0],[0 0 1 1],colors(1,:),'FaceAlpha',0.15,'EdgeColor','none');
plot([-0.2 0 0 1 1 1.25],[0 0 1 1 0 0],'Color',colors(1,:),'LineWidth',1.8);
xline(0.5,'--'); xlabel('t/Ts'); ylabel('Ts h(t)');
title('Normalized hold impulse'); ylim([-0.05 1.2]); grid on;
nexttile;
plot(x,mag,'LineWidth',1.8,'Color',colors(1,:)); grid on; yline(1,'--');
xlabel('f/fs'); ylabel('Normalized magnitude'); title('ZOH magnitude');
nexttile;
plot(x,phase,'LineWidth',1.8,'Color',colors(1,:)); grid on;
xlabel('f/fs'); ylabel('Phase (deg)'); title('ZOH phase');

%% Fig. 4 - timing assumptions in microseconds
sample_us = [0;25;0];
write_us = [8;33;55];
load_us = [50;50;100];
hold_us = 50*ones(3,1);
delayCtrl_us = load_us-sample_us;
delayEq_us = delayCtrl_us+hold_us/2;
timing = table(sample_us,write_us,load_us,delayCtrl_us,delayEq_us);
disp('Timing assumptions (us):'); disp(timing);
assert(isequal(delayEq_us,[75;50;125]));

%% Fig. 5 - Phase budget for integrator + pure delay approximation
ratio = linspace(0,0.25,501);
delaySamples = [0.5,1,1.5,2.5];
phaseLoss = 360*ratio(:)*delaySamples;
pmApprox = 90-phaseLoss;
figure('Name','Phase budget','Color','w');
tiledlayout(1,2,'TileSpacing','compact');
nexttile;
plot(ratio,phaseLoss,'LineWidth',1.6); grid on;
xlabel('f/fs'); ylabel('Lag (deg)'); title('Pure delay phase lag');
legend('0.5 Ts','1 Ts','1.5 Ts','2.5 Ts','Location','northwest');
nexttile;
plot(ratio,pmApprox,'LineWidth',1.6); grid on;
yline(0); yline(60,'--');
xlabel('fc/fs'); ylabel('Approx. PM (deg)'); title('Integrator + pure delay');
legend('0.5 Ts','1 Ts','1.5 Ts','2.5 Ts','Location','southwest');
fc60 = (90-60)/(360*1.5*Ts);
fprintf('Approximate fc for PM=60 deg, Td=1.5Ts: %.4f Hz\n',fc60);

%% Fig. 7 - Exact RL sampled plant and fixed additional delay
a = exp(-R*Ts/L);
b = -expm1(-R*Ts/L)/R;
zc = exp(1j*2*pi*fc*Ts);
Kp = abs(zc-a)/b;
N = 41;
t = (0:N-1)'*Ts;
i = zeros(N,3);
u = zeros(N,3);
p = cell(1,3);
pm = zeros(1,3);
radius = zeros(1,3);

for n = 1:N-1
    for d = 0:2
        col = d+1;
        u(n,col) = Kp*(1-i(n,col));
        idx = n-d;
        if idx >= 1
            uact = u(idx,col);
        else
            uact = 0;
        end
        i(n+1,col) = a*i(n,col)+b*uact;
    end
end

% Exact loop L(z) = Kp*b/(z-a)*z^(-d).
% Characteristic polynomial z^(d+1)-a*z^d+b*Kp.
theta = linspace(0,2*pi,361);
figure('Name','Current response and poles','Color','w');
tiledlayout(3,2,'TileSpacing','compact');
for d = 0:2
    col = d+1;
    coeff = zeros(1,d+2);
    coeff(1:2) = [1,-a];
    coeff(end) = coeff(end)+b*Kp;
    p{col} = roots(coeff);
    radius(col) = max(abs(p{col}));
    pm(col) = 180-angle(zc-a)*180/pi-360*fc*Ts*d;
    nexttile; hold on;
    plot(t*1000,i(:,col),'o-','MarkerSize',3,'LineWidth',1.6,'Color',colors(col,:));
    yline(1,'--','Color',gray);
    xlim([0 2]); grid on;
    if d == 0
        ylim([-0.1 1.15]);
    elseif d == 1
        ylim([-0.25 1.85]);
    else
        ylim([-11 11]);
    end
    xlabel('Time (ms)'); ylabel('Current (A)');
    title(sprintf('Extra delay: %d samples',d));
    nexttile; hold on;
    plot(cos(theta),sin(theta),'--','Color',gray);
    xline(0); yline(0);
    plot(real(p{col}),imag(p{col}),'x','LineWidth',2,'MarkerSize',8,'Color',colors(col,:));
    axis equal; xlim([-1.28 1.28]); ylim([-1.28 1.28]); grid on;
    xlabel('Re(z)'); ylabel('Im(z)');
    title(sprintf('PM %.2f deg, max pole radius %.4f',pm(col),radius(col)));
end
fprintf('a = %.12f, b = %.12f A/V, Kp = %.9f V/A\n',a,b,Kp);
disp(table((0:2).',pm.',radius.','VariableNames',{'ExtraDelaySamples','PhaseMargin_deg','MaxPoleRadius'}));

%% Numerical assertions
assert(abs(Kp-30.61529597413734)<1e-8);
assert(max(abs(pm-[67.8458057006 22.8458057006 -22.1541942994]))<1e-8);
assert(max(abs(radius-[0.2315403507 0.8737689217 1.0627714023]))<1e-8);
assert(radius(1)<1 && radius(2)<1 && radius(3)>1);
assert(abs(sin(pi*0.1)/(pi*0.1)-0.983631643083466)<1e-12);
assert(abs(fc60-1111.1111111111)<1e-8);
% Crossover magnitude is independent of integer delay.
for d = 0:2
    loop = Kp*b/(zc-a)*zc^(-d);
    assert(abs(abs(loop)-1)<1e-12);
end

% Optional toolbox-independent model verification: direct polynomial roots above
% are sufficient. Hardware timing, limits and other dynamics are not modeled.
