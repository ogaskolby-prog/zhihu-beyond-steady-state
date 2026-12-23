function run_review06()
%RUN_REVIEW06 Execute complete Article 06 V3 verification in MATLAB/Simulink R2024a.
%   Place all four .m files in a separate directory. No overwrite of model files.
folder = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_06_tl431_opto_loop';
assert(~bdIsLoaded(mdl) && ~isfile(fullfile(folder, [mdl '.slx'])), ...
    'Start in a fresh folder with the same-named model closed.');
r = verify_tl431_opto_loop();
assert(isnan(r.stats(2).fz_Hz) && abs(r.stats(3).fz_Hz - 361.72) < 0.1);
assert(abs(r.stats(4).fz_Hz - r.stats(1).fz_Hz) < 1e-6);
assert(r.five_tbl(2, 5) == 4);
build_col2_06_tl431_opto_loop(false);
if bdIsLoaded(mdl), close_system(mdl, 0); end
d = verify_col2_06_simulink();
assert(d.runCount == 100 && size(d.ablation, 1) == 5 && size(d.grid_1k22, 1) == 9);
assert(abs(d.grid_1k22(1, 4) - 189.9) < 1.5 && abs(d.grid_1k22(7, 3) - 56.7) < 0.3);
fprintf('V3 verification complete (100 simulations). slow0 last out-of-band sample: %.1f ms.\n', d.slow_ts_ms);
end
