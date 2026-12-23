function simRes = verify_col2_07_simulink()
%VERIFY_COL2_07_SIMULINK Column 2 Article 07 nonlinear Simulink R2024a verification & fig04, fig_app1
%   Runs coupled nonlinear averaged Input Filter + VMC Buck simulations (4 A -> 5 A = 60 W at t=1 ms,
%   so post-step load is exact pure resistive 2.4 Ohm / 60 W matching small-signal Bode/Nyquist):
%     24 V cases: Standalone, Undamped, Optimal (0.56 Ohm), High series resistance (12 Ohm)
%     18 V cases: Standalone, Undamped, Weak damping (7.5 Ohm, |Zo|>|Zi| yet stable), Optimal (0.56 Ohm), High series resistance (12 Ohm)
%     Plus step-size check (0.5 us vs 1.0 us on 18 V Rd=7.5 Ohm).
%   Exports fig04_nonlinear_simulink_oscillation_and_fix.png, fig_app1_simulink_model_part07.png,
%   part07_simulink_data.mat.

root = fileparts(mfilename('fullpath'));
figDir = fullfile(root, 'figures');
if ~isfolder(figDir), mkdir(figDir); end
mdl = 'bss_col2_07_input_filter_buck';
modelPath = fullfile(root, [mdl '.slx']);
if ~isfile(modelPath)
    build_col2_07_input_filter_buck(false);
    if bdIsLoaded(mdl), close_system(mdl, 0); end
end
data = load(fullfile(root, 'part07_analytical_data.mat'));
p = data.results.p;

assert(~bdIsLoaded(mdl), 'Close model before running.');
load_system(modelPath);
cleanupMdl = onCleanup(@() close_system(mdl, 0));
mw = get_param(mdl, 'ModelWorkspace');

set_param(mdl, 'ZoomFactor', 'FitSystem');
print(['-s' mdl], '-dpng', '-r250', fullfile(figDir, 'fig_app1_simulink_model_part07.png'));

% Cases: {tag, Vin, filt_en, Rd, tStop, dt}
cfg = {
    '24V_standalone',  24, 0, Inf,  35e-3, 1.0e-6;
    '24V_undamped',    24, 1, Inf,  35e-3, 1.0e-6;
    '24V_opt_0p56',    24, 1, 0.56, 35e-3, 1.0e-6;
    '24V_high_12',     24, 1, 12.0, 35e-3, 1.0e-6;
    '18V_standalone',  18, 0, Inf,  35e-3, 1.0e-6;
    '18V_undamped',    18, 1, Inf,  35e-3, 1.0e-6;
    '18V_border_7p5',  18, 1, 7.50, 65e-3, 1.0e-6;
    '18V_opt_0p56',    18, 1, 0.56, 35e-3, 1.0e-6;
    '18V_high_12',     18, 1, 12.0, 35e-3, 1.0e-6;
    '18V_border_0p5u', 18, 1, 7.50, 65e-3, 0.5e-6;
};

nR = size(cfg, 1);
runs = struct([]);
fprintf('=== Nonlinear Simulink R2024a Runs (4 A -> 5 A / 60 W at t = 1 ms) ===\n');
for k = 1:nR
    tag = cfg{k,1}; Vin = cfg{k,2}; fen = cfg{k,3}; Rd = cfg{k,4}; tStop = cfg{k,5}; dt = cfg{k,6};
    r = runCase(mdl, mw, p, Vin, fen, Rd, -1.0, 0.0, tStop, dt);
    pre = r.t < 0.99e-3;
    assert(max(abs(r.iL(pre)-4)) < 1e-4 && max(abs(r.vo(pre)-12)) < 1e-4 && ...
        max(abs(r.duty(pre)-r.D0)) < 1e-5 && max(abs(r.vbus(pre)-r.B0)) < 1e-4, ...
        'Non-equilibrium before the step: %s',tag);
    runs(k).Vs = r.Vs; runs(k).duty = r.duty;
    % Tail peak-to-peak (last 5 ms) & initial drop
    m_post = r.t >= 1.0e-3;
    m_tail = r.t >= (tStop - 5.0e-3);
    vo_drop = (p.Vo - min(r.vo(m_post))) * 1e3;
    vbus_pp_tail = max(r.vbus(m_tail)) - min(r.vbus(m_tail));
    vo_pp_tail = (max(r.vo(m_tail)) - min(r.vo(m_tail))) * 1e3;
    runs(k).tag = tag; runs(k).Vin = Vin; runs(k).Rd = Rd;
    runs(k).t = r.t; runs(k).vo = r.vo; runs(k).vbus = r.vbus; runs(k).iL = r.iL;
    runs(k).vo_drop_mV = vo_drop; runs(k).vbus_pp_tail_V = vbus_pp_tail; runs(k).vo_pp_tail_mV = vo_pp_tail;
    fprintf('  %-16s | Vo_drop=%6.1f mV | tail_vbus_pp=%5.2f V | tail_vo_pp=%7.1f mV\n', ...
        tag, vo_drop, vbus_pp_tail, vo_pp_tail);
end

% Nonlinear time-domain sanity assertions
assert(runs(2).vbus_pp_tail_V > 4.0, '24 V undamped must sustain large bus oscillation');
assert(runs(3).vbus_pp_tail_V < 0.05 && runs(8).vbus_pp_tail_V < 0.05, 'Optimal 0.56 Ohm must settle cleanly');
assert(runs(4).vbus_pp_tail_V < 0.20 && runs(9).vbus_pp_tail_V > 4.0, 'Rd=12 Ohm: 24 V stable vs 18 V unstable');
assert(runs(7).vbus_pp_tail_V < 0.50, '18 V Rd=7.5 Ohm must decay (stable despite |Zo|>|Zi|)');
assert(abs(runs(7).vo_drop_mV - runs(10).vo_drop_mV) < 0.5, 'Step-size check 1.0 us vs 0.5 us');

for j = [1 3 4 5 7 8 10]
    assert(abs(runs(j).vbus(end)-runs(j).Vin) < 0.05, 'Wrong final bus voltage');
end
assert(runs(7).vbus_pp_tail_V < 0.1 && runs(7).vo_drop_mV > 50, 'Review weak-damping transient');
%% Plot Figure 4 (Nonlinear Simulink Verification)
fn = 'Microsoft YaHei';
cBlue   = [33 102 172] / 255;
cRed    = [198 40 40] / 255;
cGreen  = [27 125 77] / 255;
cOrange = [215 110 20] / 255;
cPurple = [123 50 148] / 255;
cGray   = [95 107 122] / 255;

drawFig04Nonlinear(fullfile(figDir, 'fig04_nonlinear_simulink_oscillation_and_fix.png'), ...
    runs, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray);

simRes = struct('runs', runs, 'runCount', nR);
save(fullfile(root, 'part07_simulink_data.mat'), 'simRes', '-v7');
fprintf('Saved %s (%d nonlinear simulations complete).\n', fullfile(root, 'part07_simulink_data.mat'), nR);
end

function r = runCase(mdl, mw, p, Vin, filt_en, Rd, iPre, iPost, tStop, dt)
% Exact pre-step equilibrium at Io_pre = Vo/Rload + iPre (4 A / 48 W), stepping to exact 5 A / 60 W (2.4 Ohm)!
Io_pre = p.Vo / p.Rload + iPre;
Pin_pre = p.Vo * Io_pre + Io_pre^2 * p.RL;
if filt_en > 0.5
    % Vin denotes the post-step equilibrium bus voltage, including for unstable equilibria
    Vs = Vin + p.RLf*p.Pin/Vin;
    vbus0 = (Vs + sqrt(Vs^2-4*p.RLf*Pin_pre))/2;
    Iin0 = Pin_pre/vbus0;
else
    Vs = Vin; vbus0 = Vin;
    Iin0 = Pin_pre / Vin;
end
D0 = (p.Vo + Io_pre*p.RL) / vbus0;
if isinf(Rd), Gd = 0.0; else, Gd = 1.0 / Rd; end

assignin(mw, 'Vin_dc', Vs);
assignin(mw, 'filt_en', double(filt_en));
assignin(mw, 'Gd_in', Gd);
assignin(mw, 'D0', D0);
assignin(mw, 'IL0', Io_pre);
assignin(mw, 'iLf0', Iin0);
assignin(mw, 'vbus0', vbus0);
assignin(mw, 'i_step_pre', iPre);
assignin(mw, 'i_step_post', iPost);
assignin(mw, 'dt_sim', dt);
set_param(mdl, 'StopTime', sprintf('%.8g', tStop), 'FixedStep', sprintf('%.12g', dt));
out = sim(mdl);
r = struct('Vs',Vs,'B0',vbus0,'D0',D0,'duty',out.duty_log,'t', out.tout, 'vo', out.vo_log, 'vbus', out.vbus_log, 'iL', out.iL_log);
end

function drawFig04Nonlinear(outPath, runs, fn, cBlue, cRed, cGreen, cOrange, cPurple, cGray)
fig = figure('Color','w','Position',[40 40 1360 820],'Visible','off');
tl = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'图 4   4 A → 5 A 负载扰动  |  非线性平均模型，横轴零点为阶跃时刻','FontName',fn);
ids = {[2 3],[9 4],7,[5 8]};
colors = {{cRed,cGreen},{cPurple,cBlue},{cOrange},{cBlue,cGreen}};
names = {{'无附加阻尼','0.56 Ω'},{'18 V','24 V'},{'7.5 Ω'},{'单机','0.56 Ω'}};
head = {'A   24 V 母线  ·  未阻尼与并联 RC','B   同为 12 Ω  ·  两个工作点的母线偏差',...
        'C   18 V 母线  ·  7.5 Ω 弱阻尼','D   18 V 输出  ·  0.56 Ω 与单机对照'};
lab = {'母线电压 (V)','母线相对满载平衡点 (V)','母线电压 (V)','输出偏差 (mV)'};
windows = [-.5 34;-.5 34;-.5 64;-.015 .22];
for j=1:4
    ax = nexttile(tl,j); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    for k=1:numel(ids{j})
        q=runs(ids{j}(k)); tt=(q.t-.001)*1e3; yy=q.vbus;
        if j==2, yy=yy-q.Vin; elseif j==4, yy=1000*(q.vo-12); end
        style='-'; if k==2, style='--'; end
        plot(ax,tt,yy,style,'Color',colors{j}{k},'LineWidth',1.35,'DisplayName',names{j}{k});
    end
    xlim(ax,windows(j,:)); ylim(ax,'padded');
    title(ax,head{j},'FontName',fn); xlabel(ax,'阶跃后时间 (ms)'); ylabel(ax,lab{j});
    set(ax,'FontName',fn,'FontSize',10); legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
end
exportgraphics(fig,outPath,'Resolution',250);
close(fig);
end
