function run_article08()
%RUN_ARTICLE08 Execute complete Column 2 Article 08 verification in MATLAB/Simulink R2024a.
folder = fileparts(mfilename('fullpath'));
m1 = 'bss_col2_08_buck_sweep';
m2 = 'bss_col2_08_tl431_sweep';
assert(~bdIsLoaded(m1) && ~bdIsLoaded(m2), 'Close open sweep models before running.');
r = verify_loop_sweep_analysis();
build_col2_08_sweep_models(true);
d = verify_col2_08_simulink_sweeps();
assert(d.sweepCount == 9 && numel(r.ops) == 3 && numel(r.tl_cases) == 2);
assert(~bdIsLoaded(m1) && ~bdIsLoaded(m2));
fprintf('Article 08 verification complete (9 full Simulink sine sweeps + FB-pin MNA TD sweep).\n');
end
