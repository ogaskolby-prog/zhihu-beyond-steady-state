function run_review05()
% In a fresh directory containing only the revised scripts. No overwrite of .slx.
folder = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_05_board_phase_budget';
assert(~bdIsLoaded(mdl) && ~isfile(fullfile(folder,[mdl '.slx'])), 'Start in a new directory with the original model closed.');
r=verify_board_phase_budget();
build_col2_05_board_phase_budget(false);
if bdIsLoaded(mdl), close_system(mdl,0); end
d=verify_col2_05_simulink(true);
assert(d.runCount==18 && size(d.fix10ns,1)==9);
assert(all(isnan(d.metrics([1 2 6 7],3))));
assert(d.metrics(5,3)>17 && d.metrics(5,3)<19);
disp('L_uH C_uF drop_mV over_mV bandPeak_kHz Imax_A t30_ms'); disp(d.fix10ns);
disp('Rows with lowest PM, maximum droop, maximum overshoot may differ.');
[m,k]=min(r.PM_fix(:)); [i,j]=ind2sub(size(r.PM_fix),k);
fprintf('PM min %.3f at L %.0f uH C %.0f uF\n',m,r.Lgrid(i)*1e6,r.Cgrid_fix(j)*1e6);
for k=[3 4 6]
    [value,w]=max(d.fix10ns(:,k));
    fprintf('Column %d maximum %.4f at L %.0f uH C %.0f uF\n',k,value,d.fix10ns(w,1),d.fix10ns(w,2));
end
end
