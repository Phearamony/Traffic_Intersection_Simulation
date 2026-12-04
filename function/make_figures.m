function make_figures(seed, kkmax, cfgs, points, arrive)
%MAKE_FIGURES  Every per-run figure of the paper, plus the multi-seed summary.
%
%   make_figures                 % every study configuration, both demand points,
%                                % representative seed per point from the main study
%   make_figures(107)            % a seed you choose (same seed for every point)
%   make_figures([], [], {'V2V_MPC', 'C4'})   % only some configurations
%   make_figures([], [], [], {0.30})          % only one demand point
%
%   Run AFTER run_ablation (the summary figures and the representative seed
%   need its CSV). Settings match the main study: constant demand per point,
%   arrivals for 360 s (arrive), then until empty (at most kkmax = 1600 steps).
%   Output in output/3_figures/:
%   1. demand_<point>/: one seed of every configuration, re-run with figures
%      on and logging off (no rows are added to the results CSVs):
%        EW_<fig>.png (trajectories), EW_<fig>_ac.png (accelerations),
%        fuel_<fig>.png
%   2. estimator_comparison_scatter.png, estimator_comparison_residuals.png
%      (first demand point, same seed)
%   3. ablation_summary_<point>.png and ablation_paired_<point>.png (all seeds)
%   Representative seed per point: the one whose C4 mean delay is closest to
%   the median over seeds, so the trajectory figures show a typical run.
%   gpr_model_diagnostics.png comes from train_estimators.

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = out_folder('figures');
runs_csv = out_folder('study', 'ablation_runs.csv');
if nargin < 1, seed = []; end
if nargin < 2 || isempty(kkmax), kkmax = 1600; end
if nargin < 3 || isempty(cfgs)
    cfgs = {'C1', 'V2V_MPC', 'V2V_YIELD', 'C2', 'C3', 'C4', 'C4_HOLD', 'C4_CONFIRM', ...
            'C4_NOYIELD', 'C4_NOGREEN', 'C4_NOFCFS', 'C4_NOECO', 'C4_NOUNC', 'C4_NOONLINE', ...
            'C4_SPEED', 'C4_STRICT', 'C4_SEQ', 'C4_NOADV', 'C4_ONCE'};
end
if nargin < 4 || isempty(points), points = {0.20, 0.30}; end
if nargin < 5 || isempty(arrive), arrive = 360; end
if ~iscell(points), points = num2cell(points); end
T = [];
if exist(runs_csv, 'file'), T = read_runs(runs_csv); end
if isempty(seed) && isempty(T)
    error('make_figures: %s not found. Run main_all.m (main study) first, or pass a seed.', runs_csv);
end

names = {'ABL_PLOT', 'ABL_LIVE', 'ABL_NOLOG', 'ABL_KKMAX', 'ABL_SEED', 'ABL_OUTDIR', ...
         'ABL_SCHED', 'ABL_DEMAND', 'ABL_TARR_END'};
old = cellfun(@getenv, names, 'UniformOutput', false);
oldVis = get(groot, 'DefaultFigureVisible');
c = onCleanup(@() restore(names, old, oldVis)); %#ok<NASGU>
set(groot, 'DefaultFigureVisible', 'off');

for ip = 1:numel(points)
    pv = points{ip};
    if ischar(pv), ptxt = pv; else, ptxt = sprintf('%.2f', pv); end
    sd = seed;
    if isempty(sd)
        P = T(T.label == "C4_proposed" & isfinite(T.delay_all_s), :);
        if ismember('point', P.Properties.VariableNames), P = P(P.point == ptxt, :); end
        if isempty(P), fprintf(2, 'make_figures: no C4 rows for demand %s, skipped.\n', ptxt); continue; end
        [~, k] = min(abs(P.delay_all_s - median(P.delay_all_s)));
        sd = P.seed(k);
    end
    od = fullfile(out, ['demand_' ptxt]);
    if ~exist(od, 'dir'), mkdir(od); end
    fprintf('##### demand %s: representative seed %d -> %s #####\n', ptxt, sd, od);
    abl_env_reset();
    setenv('ABL_PLOT', '1'); setenv('ABL_LIVE', '0'); setenv('ABL_NOLOG', '1');
    setenv('ABL_KKMAX', num2str(kkmax)); setenv('ABL_SEED', num2str(sd)); setenv('ABL_OUTDIR', od);
    setenv('ABL_TARR_END', num2str(arrive));
    if ischar(pv)
        setenv('ABL_SCHED', pv);
    else
        setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(pv));
    end
    S = abl_settings();
    for k = 1:numel(cfgs)
        fprintf('  [%d/%d] %s\n', k, numel(cfgs), cfgs{k});
        try
            sim_main(cfgs{k}, S);
        catch err
            fprintf(2, 'FAILED %s: %s\n', cfgs{k}, err.message);
        end
        close all force;
    end
    if ip == 1
        try
            S2 = S; S2.estcsv = fullfile(tempdir, 'est_tmp.csv'); S2.outdir = out;
            est_eval_run(S2);
        catch err
            fprintf(2, 'FAILED estimator comparison: %s\n', err.message);
        end
    end
end
if exist(runs_csv, 'file')
    plot_ablation_summary(runs_csv, out);
end
fprintf('\nFigures written to %s\n', out);
end

function restore(names, old, oldVis)
for i = 1:numel(names), setenv(names{i}, old{i}); end
set(groot, 'DefaultFigureVisible', oldVis);
end
