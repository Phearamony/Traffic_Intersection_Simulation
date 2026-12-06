function run_ablation(seeds, kkmax, with_estimator, cfgs, points, arrive, redo)
%RUN_ABLATION  Multi-seed ablation of every configuration.
%
%   run_ablation                       % default study (below)
%   run_ablation(101:105)              % quick check with 5 seeds
%   run_ablation(101:130, 1600, true)  % also the estimator comparison per seed
%   run_ablation(101:105, [], false, {'V2V_MPC', 'C4'})   % only some configurations
%   run_ablation(101:105, [], false, [], {0.20, 'staged'}) % other demand points
%   run_ablation([], [], false, [], [], [], {'C4', 'C4_HOLD'})  % redo these: their
%                                      % old rows are deleted first, the rest is kept
%
%   Default study: seeds 101:130; demand points 0.20 and 0.30 veh/s (constant,
%   east-west axis); arrivals for 360 s (arrive), then the run goes on until
%   every vehicle has left (at most kkmax = 1600 steps = 800 s), so every
%   configuration serves the same vehicles.
%
%   Configurations (sim/sim_config.m):
%     baselines   C1 human drivers | V2V_MPC (CAVs, no RSU) | V2V_YIELD
%                 (CAVs yield to turners on their own, no RSU) | C2 the
%                 method of [5] | C3 the SICE method
%     proposed    C4: advisory RSU (arrival-time messages, joint slot plan
%                 every 0.5 s, gap shaping, uncertainty margins; the turner's
%                 own gap check decides)
%     RSU command C4_HOLD (turner waits for its go time), C4_CONFIRM (the
%                 RSU's answer to a turner's request is a command)
%     core parts  C4_SPEED, C4_ONCE, C4_STRICT, C4_NOUNC, C4_SEQ (C4 with one
%                 part removed or replaced)
%     extras      C4_FULL (C4 + online learning, pull forward, eco arrival,
%                 green rule, courtesy yield, FCFS: the C4 of the first study),
%                 and C4_FULL without one extra: C4_NOONLINE, C4_NOADV,
%                 C4_NOECO, C4_NOGREEN, C4_NOYIELD, C4_NOFCFS
%   Also available: V2V_IDM, C2G, C3I (the factorial of the SICE paper), C4_KF.
%   All share the traffic of each seed and demand point. Output in
%   output/2_main_study/:
%     ablation_runs.csv     one row per (point, seed, configuration), every metric
%     estimator_runs.csv    estimator accuracy per seed (with_estimator)
%     ablation_stats.csv, ablation_pairs.csv   from summarize_ablation(), per point
%     ablation_errors.log   runs that failed (a failed run does not stop the study)
%   Seeds start at 101: the estimators are trained on seeds 1 to 20.
%   Train first (main/main_train.m). main_all.m with FRESH = true deletes
%   the old study before a new one. Finished (point, seed, configuration)
%   rows are skipped, so a stopped study can be started again.

if nargin < 1 || isempty(seeds), seeds = 101:130; end
if nargin < 2 || isempty(kkmax), kkmax = 1600; end
if nargin < 3 || isempty(with_estimator), with_estimator = false; end
if nargin < 4 || isempty(cfgs)
    cfgs = {'C1', 'V2V_MPC', 'V2V_YIELD', 'C2', 'C3', 'C4', 'C4_HOLD', 'C4_CONFIRM', ...
            'C4_SPEED', 'C4_ONCE', 'C4_STRICT', 'C4_NOSHAPE', 'C4_NOUNC', 'C4_SEQ', 'C4_ECO', ...
            'C4_FULL', 'C4_NOONLINE', 'C4_NOADV', 'C4_NOECO', 'C4_NOGREEN', 'C4_NOYIELD', 'C4_NOFCFS'};
end
if nargin < 7, redo = {}; end
if nargin < 5 || isempty(points), points = {0.20, 0.30}; end
if nargin < 6 || isempty(arrive), arrive = 360; end
if ~iscell(points), points = num2cell(points); end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = out_folder('study');
log_path = fullfile(out, 'ablation_errors.log');

names = {'ABL_SEED', 'ABL_KKMAX', 'ABL_PLOT', 'ABL_LIVE', 'ABL_NOLOG', 'ABL_STUDY', 'ABL_POINT', ...
         'ABL_OUTDIR', 'ABL_CSV', 'ABL_EST_CSV', 'ABL_SCHED', 'ABL_DEMAND', 'ABL_TARR_END'};
old = cellfun(@getenv, names, 'UniformOutput', false);
cleanupObj = onCleanup(@() restoreEnv(names, old)); %#ok<NASGU>
abl_env_reset();
setenv('ABL_PLOT', '0'); setenv('ABL_LIVE', '0'); setenv('ABL_NOLOG', '0');
setenv('ABL_KKMAX', num2str(kkmax));
setenv('ABL_OUTDIR', out); setenv('ABL_CSV', fullfile(out, 'ablation_runs.csv'));
setenv('ABL_EST_CSV', fullfile(out, 'estimator_runs.csv'));
setenv('ABL_STUDY', 'ablation');                 % rows of this study are marked
setenv('ABL_TARR_END', num2str(arrive));

done = containers.Map();                          % finished (point, seed, label): skip
csv = fullfile(out, 'ablation_runs.csv');
if ~isempty(redo) && exist(csv, 'file')           % delete the old rows of the configs to redo
    labs = cellfun(@config_map, redo, 'UniformOutput', false);
    T0 = read_runs(csv);
    drop = ismember(cellstr(T0.label), labs);
    copyfile(csv, fullfile(out, ['ablation_runs_before_redo_' datestr(now, 'yyyymmdd_HHMM') '.csv']));
    writetable(T0(~drop, :), csv);
    fprintf('run_ablation: removed %d old rows of %s (backup kept)\n', sum(drop), strjoin(labs, ', '));
end
if exist(csv, 'file')
    T0 = read_runs(csv);
    for r = 1:height(T0), done(char(strcat(T0.point(r), '|', string(T0.seed(r)), '|', T0.label(r)))) = true; end
end

t_all = tic; nAll = numel(points) * numel(seeds) * numel(cfgs); kRun = 0;
for ip = 1:numel(points)
    pv = points{ip};
    if ischar(pv)
        setenv('ABL_SCHED', pv); ptxt = pv;
    else
        setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(pv)); ptxt = sprintf('%.2f', pv);
    end
    setenv('ABL_POINT', ptxt);
    for s = seeds
        setenv('ABL_SEED', num2str(s));
        S = abl_settings();
        for k = 1:numel(cfgs)
            kRun = kRun + 1;
            if isKey(done, sprintf('%s|%d|%s', ptxt, s, config_map(cfgs{k}))), continue; end
            fprintf('##### [%d/%d] demand %s | seed %d | %s  (%.1f h so far) #####\n', ...
                    kRun, nAll, ptxt, s, cfgs{k}, toc(t_all) / 3600);
            try
                sim_main(cfgs{k}, S);
            catch err
                logErr(log_path, sprintf('demand %s seed %d %s', ptxt, s, cfgs{k}), err);
            end
            close all force;
        end
        if with_estimator && ip == 1
            try
                est_eval_run(S);
            catch err
                logErr(log_path, sprintf('seed %d estimator', s), err);
            end
        end
    end
end
fprintf('\nAll runs finished in %.1f h.\n', toc(t_all) / 3600);
summarize_ablation(fullfile(out, 'ablation_runs.csv'));
end

function logErr(p, what, err)
fprintf(2, 'FAILED %s: %s\n', what, err.message);
fid = fopen(p, 'a');
if fid > 0
    fprintf(fid, '%s %s: %s\n', datestr(now), what, getReport(err, 'extended', 'hyperlinks', 'off'));
    fclose(fid);
end
end

function restoreEnv(names, old)
for i = 1:numel(names), setenv(names{i}, old{i}); end
end
