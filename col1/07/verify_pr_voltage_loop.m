function results = verify_pr_voltage_loop()
% R2024a target; basic MATLAB only. Exact ZOH averaged LC, explicit PWM delay.
% Verifies PI/PR/Ideal tracking, ff=1 vs ff=0 multi-crossing margins, closed-loop
% output impedance (unloaded source vs 4 kW incremental), format-short 4-decimal
% quantization, 108-corner linear pole check, and 405 ms crest load-step timeline.
p = struct('Ts',50e-6,'L',2e-3,'R',0.2,'C',20e-6,'Vdc',400, ...
    'Vref',230,'Kpi',10,'Kp',0.05,'Ki',0.05*2*pi*20,'Kr',1.5, ...
    'wc',2*pi,'w0',2*pi*50,'Rload',230^2/4000,'d',1,'ff',1);

[br,a] = resonator(p,p.wc,2*p.Kr*p.wc);
fprintf('Resonator: %.12g %.12g %.12g; denominator: %.12g %.12g %.12g\n',br,a);
assert(abs(max(abs(roots(a)))-0.999685902982229)<1e-10);

[A,B,H] = plant(p);
P50 = fr(A,B,H,p,50);
P200 = fr(A,B,H,p,200);
fprintf('Outer plant (ff=1, 4 kW): |P50| %.6f V/A, |P200| %.6f V/A\n',abs(P50),abs(P200));

kinds = {'PI','PR','Ideal'};
results = struct([]);
for j = 1:3
    [b,aj] = controller(p,kinds{j});
    poles = eig(closed(A,B,H,b,aj));
    rho = max(abs(poles));
    assert(rho<1);
    [t,y] = simulate(p,kinds{j},p.Rload,inf,p.Rload,inf);
    sel = t>=0.4 & t<0.5;
    e = y(sel,1)-y(sel,2);
    err = 100*sqrt(mean(e.^2))/p.Vref;
    vrms = sqrt(mean(y(sel,2).^2));
    th = (0:numel(aj)-1)*(-2i*pi*50*p.Ts);
    ar = sum(aj.*exp(th));
    brf = sum(b.*exp(th));
    S = ar/(ar+P50*brf);
    assert(abs(err-100*abs(S))<1e-6);
    assert(max(abs(y(:,4)))<p.Vdc);
    fprintf('%s: error %.8g%%, Vrms %.6f V, radius %.10f\n',kinds{j},err,vrms,rho);
    results(j).name = kinds{j};
    results(j).t = t;
    results(j).y = y;
    results(j).error = err;
    results(j).radius = rho;
    if j<3
        [fc,pm] = margin1(A,B,H,p,b,aj);
        fprintf('  fc %.6f Hz, PM %.6f deg\n',fc,pm);
    end
end
assert(abs(results(1).error-26.2744545684)<1e-6);
assert(abs(results(2).error-0.8731637355)<1e-6);
assert(results(3).error<1e-6);

% Load sweep with feedforward enabled (ff=1)
Rloads = [inf,26.45,13.225,10.58];
for r = Rloads
    q = p;
    q.Rload = r;
    [Aq,Bq,Hq] = plant(q);
    [b,aq] = controller(q,'PR');
    [fc,pm] = margin1(Aq,Bq,Hq,q,b,aq);
    fprintf('ff=1, Rload %.5g, fc %.3f Hz, PM %.3f deg\n',r,fc,pm);
    assert(max(abs(eig(closed(Aq,Bq,Hq,b,aq))))<1);
end

% No load-current feedforward (ff=0): report ALL unit-gain crossings + pole radius
p0 = p;
p0.ff = 0;
[A0,B0,H0] = plant(p0);
fprintf('Outer plant (ff=0, 4 kW): |P50| %.6f V/A, |P200| %.6f V/A\n', ...
    abs(fr(A0,B0,H0,p0,50)),abs(fr(A0,B0,H0,p0,200)));
ff_cases = [p.Rload,1,1.5; p.Rload,0,1.5; p.Rload,0,8.0; inf,0,8.0];
for idx = 1:size(ff_cases,1)
    q = p;
    q.Rload = ff_cases(idx,1);
    q.ff = ff_cases(idx,2);
    q.Kr = ff_cases(idx,3);
    [Aq,Bq,Hq] = plant(q);
    [b,aq] = controller(q,'PR');
    rho_q = max(abs(eig(closed(Aq,Bq,Hq,b,aq))));
    assert(rho_q<1);
    Pq50 = fr(Aq,Bq,Hq,q,50);
    zq50 = exp(-2i*pi*50*q.Ts);
    err_q = 100*abs(polyval(fliplr(aq),zq50)/(polyval(fliplr(aq),zq50)+Pq50*polyval(fliplr(b),zq50)));
    [fcs,pms,dirs] = margins_all(Aq,Bq,Hq,q,b,aq);
    fprintf('ff=%d, Rload=%6.5g, Kr=%.1f: err50=%.3f%%, rho=%.6f, crossings(%d):', ...
        q.ff,q.Rload,q.Kr,err_q,rho_q,numel(fcs));
    for m = 1:numel(fcs)
        fprintf(' [%s %.2f Hz, PM %.2f deg]',dirs{m},fcs(m),pms(m));
    end
    fprintf('\n');
    if idx==2
        assert(numel(fcs)==2 && abs(err_q-4.781023)<1e-3 && abs(fcs(2)-81.53)<0.1);
    elseif idx==3
        assert(numel(fcs)==2 && abs(err_q-0.956639)<1e-3 && abs(fcs(2)-227.41)<0.1);
    elseif idx==4
        assert(isscalar(fcs) && abs(pms(1)-28.30)<0.1 && rho_q<1);
    end
end
[~,y_ff0] = simulate(p0,'PR',p0.Rload,inf,p0.Rload,inf);
results(4).name = 'PR_no_ff';
results(4).t = results(2).t;
results(4).y = y_ff0;

% Closed-loop output impedance |Zo(f)|: unloaded source vs 4 kW incremental
zf_list = [50,150,250,350];
z_pi_unl = out_impedance(p,'PI',inf,1,zf_list);
z_pr_unl_ff1 = out_impedance(p,'PR',inf,1,zf_list);
z_pr_unl_ff0 = out_impedance(p,'PR',inf,0,zf_list);
z_pr_4kw_ff0 = out_impedance(p,'PR',p.Rload,0,zf_list);
fprintf('Zo unloaded PI (ff=1)       @ [50 150 250 350] Hz: [%.3f %.3f %.3f %.3f] Ohm\n',z_pi_unl);
fprintf('Zo unloaded PR (ff=1)       @ [50 150 250 350] Hz: [%.3f %.3f %.3f %.3f] Ohm\n',z_pr_unl_ff1);
fprintf('Zo unloaded PR (ff=0)       @ [50 150 250 350] Hz: [%.3f %.3f %.3f %.3f] Ohm\n',z_pr_unl_ff0);
fprintf('Zo 4kW incr PR (ff=0)       @ [50 150 250 350] Hz: [%.3f %.3f %.3f %.3f] Ohm\n',z_pr_4kw_ff0);
assert(z_pr_unl_ff1(1)<0.05 && z_pr_unl_ff0(2)>20 && z_pr_4kw_ff0(2)>8);

% Bandwidth parameter sweep (fb = 0.5, 1, 2 Hz)
for wh = [0.5,1,2]
    q = p;
    q.wc = 2*pi*wh;
    [Aq,Bq,Hq] = plant(q);
    [b,aq] = controller(q,'PR');
    [fc,pm] = margin1(Aq,Bq,Hq,q,b,aq);
    w = [49 50 51];
    P = fr(Aq,Bq,Hq,q,w);
    z = exp(-2i*pi*w*q.Ts);
    ar = polyval(fliplr(aq),z);
    brf = polyval(fliplr(b),z);
    fprintf('fb %.1f Hz, fc %.3f Hz, PM %.3f deg, error %% [%.3f %.3f %.3f]\n', ...
        wh,fc,pm,100*abs(ar./(ar+P.*brf)));
end

% 108-corner linear pole check
radii = zeros(108,1);
k = 0;
for l = p.L*[0.8 1 1.2]
    for c = p.C*[0.8 1 1.2]
        for r = Rloads
            for d = 0:2
                q = p;
                q.L = l;
                q.C = c;
                q.Rload = r;
                q.d = d;
                [Aq,Bq,Hq] = plant(q);
                [b,aq] = controller(q,'PR');
                k = k+1;
                radii(k) = max(abs(eig(closed(Aq,Bq,Hq,b,aq))));
            end
        end
    end
end
assert(k==108 && max(radii)<1);
fprintf('108 corners: max radius %.10f\n',max(radii));

% Extra PWM load delay scan
rhoi = zeros(1,9);
rho = zeros(1,9);
for d = 0:8
    q = p;
    q.d = d;
    [Aq,Bq,Hq] = plant(q);
    [b,aq] = controller(q,'PR');
    rhoi(d+1) = max(abs(eig(Aq)));
    rho(d+1) = max(abs(eig(closed(Aq,Bq,Hq,b,aq))));
end
assert(rhoi(8)>1 && rho(9)>1 && rho(2)<1);

% 4-decimal quantization (MATLAB format short copy-paste trap): pole angle vs mag peak
[br_nom,a_nom] = resonator(p,p.wc,2*p.Kr*p.wc);
aq = round(a_nom,4);
fquant_pole = abs(angle(roots(aq)))/(2*pi*p.Ts);
fquant_peak = fminbnd(@(f) -abs(polyval(fliplr(br_nom),exp(-2i*pi*f*p.Ts))/ ...
    polyval(fliplr(aq),exp(-2i*pi*f*p.Ts))),54,56);
g50_q = abs(polyval(fliplr(br_nom),exp(-2i*pi*50*p.Ts))/polyval(fliplr(aq),exp(-2i*pi*50*p.Ts)));
assert(abs(fquant_pole(1)-55.133577485)<1e-6);
assert(abs(fquant_peak-55.1419)<1e-3 && abs(g50_q-0.2731)<1e-3);
fprintf('4-decimal denominator: pole-angle %.4f Hz, mag-peak %.4f Hz, |Gr(50 Hz)| %.4f A/V\n', ...
    fquant_pole(1),fquant_peak,g50_q);

% Load step at 405 ms crest: exact sample timeline & simple voltage limiter
[t,y_lin] = simulate(p,'PR',26.45,0.405,13.225,inf);
[~,y_lim] = simulate(p,'PR',26.45,0.405,13.225,400);
assert(abs(max(abs(y_lin(:,4)))-449.15091747)<1e-5);
assert(sum(abs(y_lim(:,4))>400)==2);
k405 = round(0.405/p.Ts)+1;
vo_seq = y_lin(k405:k405+4,2)';
max_vo_diff = max(abs(y_lin(:,2)-y_lim(:,2)));
assert(abs(vo_seq(1)-325.19)<0.02 && abs(vo_seq(2)-297.47)<0.02 && abs(vo_seq(4)-273.10)<0.02);
assert(abs(y_lin(k405+1,2)-y_lim(k405+1,2))<1e-10 && abs(max_vo_diff-6.97)<0.02);
[~,yz] = simulate(p,'PR',26.45,0.4,13.225,inf);
assert(max(abs(yz(:,4)))<400);
fprintf('Crest step %.6f V; 0..200 us vo_lin=[%.2f %.2f %.2f %.2f %.2f] V; max same-instant delta %.2f V\n', ...
    max(abs(y_lin(:,4))),vo_seq,max_vo_diff);

figure('Name','07 - sampled voltage tracking');
tiledlayout(1,2);
nexttile;
plot(1e3*t,results(1).y(:,1),'k--',1e3*t,results(1).y(:,2),1e3*t,results(2).y(:,2));
xlim([460 500]);
grid on;
legend({'Reference','PI','Quasi PR'});
xlabel('Time (ms)');
ylabel('V');
nexttile;
plot(1e3*t,results(1).y(:,1)-results(1).y(:,2),1e3*t,results(2).y(:,1)-results(2).y(:,2));
xlim([460 500]);
grid on;
legend({'PI','Quasi PR'});
xlabel('Time (ms)');
ylabel('Error (V)');

figure('Name','07 - delay / saturation');
tiledlayout(1,2);
nexttile;
plot(0:8,rhoi,'o-',0:8,rho,'s-');
yline(1,'--');
grid on;
legend({'Inner only','Full loop'});
xlabel('Extra samples');
ylabel('Max pole magnitude');
nexttile;
stairs(1e3*t,y_lim(:,4));
hold on;
stairs(1e3*t,y_lim(:,6));
stairs(1e3*t,y_lim(:,7));
yline(400,'--');
xlim([404.5 408]);
grid on;
legend({'Raw','Limited','Active'});
xlabel('Time (ms)');
ylabel('Bridge voltage (V)');

fprintf('All numerical assertions passed.\n');
end

function [Ad,Bd] = zoh(p,rload)
G = 1/rload;
if isinf(rload), G = 0; end
A = [-p.R/p.L,-1/p.L;1/p.C,-G/p.C];
B = [1/p.L;0];
M = expm([A B;0 0 0]*p.Ts);
Ad = M(1:2,1:2);
Bd = M(1:2,3);
end

function [A,B,H] = plant(p)
[Ad,Bd] = zoh(p,p.Rload);
G = 1/p.Rload;
if isinf(p.Rload), G = 0; end
F = [-p.Kpi,1+p.Kpi*p.ff*G];
if p.d==0
    A = Ad+Bd*F;
    B = Bd*p.Kpi;
    H = [0 1];
    return;
end
n = 2+p.d;
A = zeros(n);
A(1:2,1:2) = Ad;
A(1:2,3) = Bd;
if p.d>1
    A(3:end-1,4:end) = eye(p.d-1);
end
A(end,1:2) = F;
B = zeros(n,1);
B(end) = p.Kpi;
H = zeros(1,n);
H(2) = 1;
end

function [br,a] = resonator(p,wc,gamma)
alpha = p.w0/tan(p.w0*p.Ts/2);
D = [alpha^2+2*wc*alpha+p.w0^2,2*(p.w0^2-alpha^2),alpha^2-2*wc*alpha+p.w0^2];
a = D/D(1);
br = (gamma*alpha/D(1))*[1 0 -1];
end

function [b,a] = controller(p,kind)
if strcmp(kind,'PI')
    b = [p.Kp+p.Ki*p.Ts,-p.Kp];
    a = [1 -1];
    return;
end
wc = p.wc;
if strcmp(kind,'Ideal')
    wc = 0;
end
[br,a] = resonator(p,wc,2*p.Kr*p.wc);
b = p.Kp*a+br;
end

function M = closed(A,B,H,b,a)
n = numel(a)-1;
J = zeros(n);
if n>1
    J(1:n-1,2:n) = eye(n-1);
end
U = zeros(1,n);
U(1) = 1;
Q = b(2:end)'-a(2:end)'*b(1);
M = [A-B*b(1)*H,B*U;-Q*H,J-a(2:end)'*U];
end

function P = fr(A,B,H,p,f)
P = zeros(size(f));
for j = 1:numel(f)
    z = exp(2i*pi*f(j)*p.Ts);
    P(j) = H*((z*eye(size(A))-A)\B);
end
end

function q = loop(A,B,H,p,b,a,f)
z = exp(-2i*pi*f*p.Ts);
q = fr(A,B,H,p,f).*polyval(fliplr(b),z)./polyval(fliplr(a),z);
end

function [fc,pm] = margin1(A,B,H,p,b,a)
[fcs,pms] = margins_all(A,B,H,p,b,a);
assert(isscalar(fcs));
fc = fcs(1);
pm = pms(1);
end

function [fcs,pms,dirs] = margins_all(A,B,H,p,b,a)
f = logspace(-2,log10(0.499999/p.Ts),8000);
q = loop(A,B,H,p,b,a,f);
ix = find(diff(abs(q)>1));
phase = unwrap(angle(q));
fcs = zeros(size(ix));
pms = zeros(size(ix));
dirs = cell(size(ix));
for m = 1:numel(ix)
    k = ix(m);
    if abs(q(k+1))>abs(q(k))
        dirs{m} = 'up';
    else
        dirs{m} = 'down';
    end
    fc = fzero(@(x) abs(loop(A,B,H,p,b,a,x))-1,f(k:k+1));
    phi = angle(loop(A,B,H,p,b,a,fc));
    phi = phi+2*pi*round((phase(k)-phi)/(2*pi));
    fcs(m) = fc;
    pms(m) = 180+phi*180/pi;
end
end

function Zmag = out_impedance(p,kind,rload,ff,freqs)
G = 1/rload;
if isinf(rload), G = 0; end
Ac = [-p.R/p.L,-1/p.L;1/p.C,-G/p.C];
Bcu = [1/p.L;0];
Bcd = [0;-1/p.C];
M = expm([Ac,Bcu,Bcd;zeros(2,4)]*p.Ts);
Ad = M(1:2,1:2);
Bdu = M(1:2,3);
Bdd = M(1:2,4);
q = p;
q.ff = ff;
[b,a] = controller(q,kind);
Zmag = zeros(size(freqs));
for m = 1:numel(freqs)
    z = exp(2i*pi*freqs(m)*p.Ts);
    Cz = polyval(fliplr(b),1/z)/polyval(fliplr(a),1/z);
    Smat = [z*eye(2)-Ad,-Bdu;p.Kpi,-(1+p.Kpi*ff*G-p.Kpi*Cz),z];
    sol = Smat\[Bdd;p.Kpi*ff];
    Zmag(m) = abs(sol(2));
end
end

function [t,Y] = simulate(p,kind,R1,tstep,R2,Umax)
[b,a] = controller(p,kind);
n = numel(a)-1;
J = zeros(n);
if n>1
    J(1:n-1,2:n) = eye(n-1);
end
state = zeros(n,1);
x = zeros(2,1);
queue = zeros(p.d,1);
t = (0:round(0.5/p.Ts))'*p.Ts;
Y = zeros(numel(t),8);
[A1,B1] = zoh(p,R1);
[A2,B2] = zoh(p,R2);
for k = 1:numel(t)
    if k-1>=round(tstep/p.Ts)
        A = A2; B = B2; rr = R2;
    else
        A = A1; B = B1; rr = R1;
    end
    iload = 0;
    if ~isinf(rr), iload = x(2)/rr; end
    ref = sqrt(2)*p.Vref*min(t(k)/0.1,1)*sin(p.w0*t(k));
    e = ref-x(2);
    cor = b(1)*e+state(1);
    state = J*state+b(2:end)'*e-a(2:end)'*cor;
    iref = cor+p.ff*iload;
    u = x(2)+p.Kpi*(iref-x(1));
    sat = min(max(u,-Umax),Umax);
    if p.d>0
        active = queue(1);
        queue = [queue(2:end);sat];
    else
        active = sat;
    end
    Y(k,:) = [ref,x(2),x(1),u,iref,sat,active,iload];
    x = A*x+B*active;
end
end
