function run_article07()
%RUN_ARTICLE07 Execute complete Article 07 verification in MATLAB/Simulink R2024a.
folder = fileparts(mfilename('fullpath'));
mdl = 'bss_col2_07_input_filter_buck';
assert(~bdIsLoaded(mdl) && ~isfile(fullfile(folder, [mdl '.slx'])), ...
    'Start in a fresh folder with the same-named model closed.');
r = verify_input_filter_stability();
build_col2_07_input_filter_buck(false);
if bdIsLoaded(mdl), close_system(mdl, 0); end
d = verify_col2_07_simulink();
assert(d.runCount == 10 && size(r.summary, 1) == 12);
fprintf('Article 07 verification complete (12 freq cases + 10 nonlinear Simulink runs).\n');
end
