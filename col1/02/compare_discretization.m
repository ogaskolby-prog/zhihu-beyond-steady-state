%% Beyond steady state | Digital control in power electronics, Part 02
% 基础 MATLAB（R2024a 语法）即可计算正文的核心波形。
% 选装 Control System Toolbox 时，最后额外核对 c2d 极点。
% 运行本文件前无需打开 Simulink，无需连接 DSP，不修改固件。
clear; close all; clc;
L = 2e-3; R = 0.2; C = 20e-6;
Ts = 50e-6; fs = 1/Ts; tau = L/R;
names = {'ZOH','Forward Euler','Backward Euler','Tustin'};
colors = [33 102 172; 198 83 41; 37 131 109; 128 85 165]/255;
styles = {'-','--','-.',':'};

%% Figure 1: area under rate
fig = figure('Name','Integration approximations','Color','w');
tl = tiledlayout(fig,1,4,'TileSpacing','compact');
x = linspace(0,1,300); g = 0.65+0.25*x+0.8*x.^2;
areaApprox = [g; repmat(g(1),1,numel(x)); ...
    repmat(g(end),1,numel(x)); linspace(g(1),g(end),numel(x))];
ttl = {'Exact area','Forward Euler','Backward Euler','Trapezoidal'};
for m = 1:4
    nexttile(tl); hold on;
    area(x,areaApprox(m,:),'FaceColor',colors(m,:),'FaceAlpha',0.2,'EdgeColor','none');
    plot(x,g,'Color',[0.4 0.45 0.5],'LineWidth',1.4);
    plot(x,areaApprox(m,:),'--','Color',colors(m,:),'LineWidth',1.6);
    xlim([0 1]); ylim([0 1.95]); title(ttl{m}); xlabel('Normalized time');
end
title(tl,'One-step integration');

%% Figure 2: RL response to a constant 0.4 V input
h = Ts/tau;
a = [exp(-h),1-h,1/(1+h),(1-h/2)/(1+h/2)];
k = (0:600).';
iRL = zeros(numel(k),4); iRL(1,:) = 1;
u = 0.4; iInf = u/R;
for n = 1:numel(k)-1
    iRL(n+1,:) = iInf + a.*(iRL(n,:)-iInf);
end
fig = figure('Name','RL response','Color','w');
tl = tiledlayout(fig,1,2,'TileSpacing','compact');
nexttile(tl); drawFour(k*Ts*1000,iRL,names,colors,styles);
xlabel('Time (ms)'); ylabel('Current (A)'); title('RL response');
nexttile(tl); drawFour(k*Ts*1000,1000*(iRL-iRL(:,1)),names,colors,styles);
xlabel('Time (ms)'); ylabel('Error vs ZOH (mA)'); title('Numerical error');

%% Figure 3: ideal LC zero-input response (same physical initial state)
omega0 = 1/sqrt(L*C); Z0 = sqrt(L/C); q = omega0*Ts;
p = [exp(1j*q),1+1j*q,1/(1-1j*q),(1+1j*q/2)/(1-1j*q/2)];
k = (0:50).'; t = k*Ts;
w = complex(zeros(numel(k),4)); w(1,:) = 1;
% w = i + j*vC/Z0; multiplying w by p advances one sample.
for n = 1:numel(k)-1
    w(n+1,:) = p.*w(n,:);
end
iLC = real(w); vC = Z0*imag(w);
E = L/2*iLC.^2 + C/2*vC.^2;
En = E./E(1,:);
fig = figure('Name','LC waveforms','Color','w');
tl = tiledlayout(fig,2,2,'TileSpacing','compact');
for m = 1:4
    nexttile(tl); hold on;
    plot(t*1000,iLC(:,m),'o-','MarkerSize',3,'Color',colors(m,:),'LineWidth',1.4);
    plot(t*1000,abs(w(:,m)),'--','Color',[0.4 0.45 0.5]);
    plot(t*1000,-abs(w(:,m)),'--','Color',[0.4 0.45 0.5]);
    if m == 2, ylim([-5 5]); else, ylim([-1.16 1.16]); end
    grid on; xlabel('Time (ms)'); ylabel('Current (A)');
    title(sprintf('%s: envelope %.4f A',names{m},abs(w(end,m))));
end

%% Figure 4: trajectories and energy
fig = figure('Name','LC state and energy','Color','w');
tl = tiledlayout(fig,1,2,'TileSpacing','compact');
nexttile(tl); hold on;
for m = 1:4
    plot(real(w(:,m)),imag(w(:,m)),styles{m},'Color',colors(m,:),'LineWidth',1.5,'DisplayName',names{m});
    plot(real(w(end,m)),imag(w(end,m)),'o','Color',colors(m,:),'HandleVisibility','off');
end
axis equal; xlim([-5 5]); ylim([-5 5]); grid on; legend('Location','northwest');
xlabel('i (A)'); ylabel('v_C/Z_0 (A)'); title('Complex state trajectories');
nexttile(tl); drawFour(t*1000,En,names,colors,styles);
set(gca,'YScale','log'); ylim([0.035 30]);
xlabel('Time (ms)'); ylabel('Energy / initial energy'); title('Energy comparison');

%% Figure 5: mapping the open continuous left half-plane
fig = figure('Name','Pole map','Color','w');
tl = tiledlayout(fig,2,2,'TileSpacing','compact');
th = linspace(0,2*pi,601);
for m = 1:4
    nexttile(tl); hold on;
    shade = [0.86 0.92 0.97];
    if m==1 || m==4
        fill(cos(th),sin(th),shade,'EdgeColor','none');
    elseif m==2
        patch([-1.4 1 1 -1.4],[-1.4 -1.4 1.4 1.4],shade,'EdgeColor','none');
        xline(1,'Color',colors(1,:));
    else
        fill(0.5+0.5*cos(th),0.5*sin(th),shade,'EdgeColor',colors(1,:));
    end
    plot(cos(th),sin(th),'--','Color',[0.4 0.45 0.5]);
    xline(0); yline(0);
    plot(real(p(m)),imag(p(m)),'o','MarkerFaceColor',colors(2,:),'Color',colors(2,:));
    plot(real(p(m)),-imag(p(m)),'o','MarkerFaceColor',colors(2,:),'Color',colors(2,:));
    if m==1 || m==3, plot(0,0,'o','Color',colors(1,:),'MarkerFaceColor','w'); end
    if m==4, plot(-1,0,'o','Color',colors(1,:),'MarkerFaceColor','w'); end
    axis equal; xlim([-1.4 1.4]); ylim([-1.4 1.4]); grid on;
    xlabel('Re(p)'); ylabel('Im(p)'); title(names{m});
end
title(tl,'Open left half-plane image (shaded)');

%% Figure 6: frequency warping and prewarping
f0 = omega0/(2*pi);
f = linspace(0,fs/2,501);
fd = fs/pi*atan(pi*f/fs);
fig = figure('Name','Tustin warping','Color','w');
tl = tiledlayout(fig,1,2,'TileSpacing','compact');
nexttile(tl); hold on;
plot(f/1000,f/1000,'--','Color',[0.4 0.45 0.5],'DisplayName','Identity');
plot(f/1000,fd/1000,'Color',colors(4,:),'LineWidth',1.8,'DisplayName','Tustin');
xlabel('Continuous frequency (kHz)'); ylabel('Mapped frequency (kHz)');
title('Frequency compression'); grid on; legend('Location','northwest');
nexttile(tl); hold on;
f = linspace(f0-14,f0+14,300);
fd = fs/pi*atan(pi*f/fs);
fp = fs/pi*atan((f/f0)*tan(pi*f0/fs));
plot(f,f,'--','Color',[0.4 0.45 0.5],'DisplayName','Identity');
plot(f,fd,'Color',colors(4,:),'LineWidth',1.8,'DisplayName','Tustin');
plot(f,fp,':','Color',colors(3,:),'LineWidth',2,'DisplayName','Prewarped');
xlabel('Continuous frequency (Hz)'); ylabel('Mapped frequency (Hz)');
title('Near LC resonance'); grid on; legend('Location','northwest');

%% Print numerical checks
fprintf('\nRL coefficients and max absolute error (mA):\n');
disp(table(names.',a.',max(abs(iRL-iRL(:,1)),[],1).'*1000, ...
    'VariableNames',{'Method','Pole','MaxError_mA'}));
fprintf('\nLC f0 = %.8f Hz, q = %.6f rad\n',f0,q);
disp(table(names.',p.',abs(p).',abs(w(end,:)).',En(end,:).',angle(p).'/(2*pi*Ts), ...
    'VariableNames',{'Method','Pole','PoleMagnitude','EnvelopeAt2p5ms_A','EnergyRatio','MappedFrequency_Hz'}));
assert(all(abs(a)<1));
assert(abs(abs(p(1))-1)<1e-12 && abs(abs(p(4))-1)<1e-12);
assert(abs(p(2))>1 && abs(p(3))<1);
assert(abs(abs(w(end,2))-4.55222236)<1e-7);
assert(max(abs(En(:,1)-1))<1e-11 && max(abs(En(:,4)-1))<1e-11);

%% Optional Control System Toolbox cross-check (poles only)
if license('test','Control_Toolbox') && exist('c2d','file')~=0
    A = [0 -1/L; 1/C 0]; B = [1/L; 0];
    plant = ss(A,B,eye(2),zeros(2,1));
    dz = c2d(plant,Ts,'zoh'); dt = c2d(plant,Ts,'tustin');
    opt = c2dOptions('Method','tustin','PrewarpFrequency',omega0);
    dp = c2d(plant,Ts,opt);
    fprintf('\nToolbox poles, ZOH / Tustin / Prewarped:\n');
    disp([pole(dz),pole(dt),pole(dp)]);
    % Compare unordered conjugate pairs rather than internal state values.
    zExact = [conj(p(1));p(1)]; zTustin = [conj(p(4));p(4)];
    zZOH = pole(dz); [~,ix] = sort(imag(zZOH));
    assert(max(abs(zZOH(ix)-zExact))<1e-10);
    zBil = pole(dt); [~,ix] = sort(imag(zBil));
    assert(max(abs(zBil(ix)-zTustin))<1e-10);
    zPre = pole(dp); [~,ix] = sort(imag(zPre));
    assert(max(abs(zPre(ix)-zExact))<1e-10);
end

function drawFour(x,y,names,colors,styles)
hold on;
for k = 1:4
    plot(x,y(:,k),styles{k},'Color',colors(k,:),'LineWidth',1.7,'DisplayName',names{k});
end
grid on; legend('Location','best');
end
