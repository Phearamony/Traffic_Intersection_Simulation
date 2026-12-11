% MAIN_SEEDS100  How much better is C4, measured precisely?  (F5)
%
% The main study used 30 seeds. Single seeds swing by up to 20 s (a tiny
% change flips which gap a turner gets), so 30 seeds left the C4 vs
% V2V-MPC gap uncertain (-7.3 s in one run, -3.0 s in the next). This
% script runs the methods behind the main claim on 100 seeds per demand,
% with the current code and the retrained estimator (GP 1000 / 3000).
% Nothing else changes.
%
%   1. Retrains the estimator at GP size 1000 / 3000 if needed (minutes;
%      same training data, overwrites output/1_training/estimators.mat).
%   2. Model 1: C1, C3, V2V_MPC, V2V_YIELD, C4, C4_HOLD, C4_CONFIRM on seeds
%      101-200 at 0.20 and 0.30 veh/s (1,400 runs, about 15 h).
%   3. Models 2 and 3 (the two other GP fits of the stability test, same data,
%      different random subsets): C3 and C4 again (800 runs, about 9 h), so
%      their result does not hang on one model. They run last: you can stop
%      after step 2 and still have a complete result.
%
% Output: output/9_seeds100/runs.csv (the 'study' column says the model),
% summary.txt. Resumes if stopped: press F5 again. With every run saved,
% F5 only rewrites the summary (or set SUMMARY_ONLY). FRESH = true reruns
% everything and keeps the old results in 9_seeds100/archive_<date>/.
clear; close all;
FRESH        = false;   % false: keep runs.csv, run only what is missing (all done -> just the summary)
                        % true:  move the old runs.csv and summary.txt to 9_seeds100/archive_<date>/
                        %        and run all 2,200 again (about 19 h)
SUMMARY_ONLY = false;   % true: skip every run, only rewrite summary.txt from runs.csv
SEEDS   = 101:200;
POINTS  = [0.20, 0.30];
CONFIGS = {'C1', 'C3', 'V2V_MPC', 'V2V_YIELD', 'C4', 'C4_HOLD', 'C4_CONFIRM'};
MODELS  = 1:3;                      % 1 = output/1_training/estimators.mat; 2, 3 = stability test fits
MODEL_CONFIGS = {'C3', 'C4'};       % configurations that use the estimator, rerun with models 2 and 3
USES_EST = {'C3', 'C4', 'C4_HOLD', 'C4_CONFIRM'};   % configurations that plan from the estimator

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
od = out_folder('seeds100'); if ~exist(od, 'dir'), mkdir(od); end
rf = fullfile(od, 'runs.csv');
if FRESH && exist(rf, 'file')
    a = fullfile(od, ['archive_' datestr(now, 'yyyymmdd_HHMM')]); mkdir(a);
    movefile(rf, fullfile(a, 'runs.csv'));
    if exist(fullfile(od, 'summary.txt'), 'file'), movefile(fullfile(od, 'summary.txt'), fullfile(a, 'summary.txt')); end
    fprintf('[seeds100] old results moved to %s; running everything again.\n', a);
end

if ~SUMMARY_ONLY
% ---------- 1. estimator at GP size 1000 / 3000 ----------
ef = out_folder('training', 'estimators.mat');
E = load(ef);
if ~isfield(E.info, 'm') || E.info.m ~= 1000
    fprintf('[seeds100] retraining the estimator at GP size 1000 / 3000 ...\n');
    train_estimators(1:20, 4, 720, struct('reuse', true));
end
mfile = {ef, fullfile(out_folder('stability'), 'est_m1000_s2.mat'), fullfile(out_folder('stability'), 'est_m1000_s3.mat')};

% ---------- 2 and 3. runs ----------
done = containers.Map();
if exist(rf, 'file')
    T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
    for k = 1:height(T), done(sprintf('%s|%.2f|%d|%s', T.study(k), T.point(k), T.seed(k), T.label(k))) = true; end
end
jobs = {};
for m = MODELS
    if m == 1, cf = CONFIGS; else, cf = MODEL_CONFIGS; end
    for p = POINTS, for s = SEEDS, for c = 1:numel(cf)
        jobs(end+1, :) = {m, p, s, cf{c}}; %#ok<SAGROW>
    end, end, end
end
names = {'ABL_PLOT','ABL_LIVE','ABL_NOLOG','ABL_KKMAX','ABL_CSV','ABL_STUDY','ABL_TARR_END', ...
         'ABL_SCHED','ABL_DEMAND','ABL_POINT','ABL_SEED','ABL_OUTDIR','ABL_SAVELOG'};
t0 = tic;
for j = 1:size(jobs, 1)
    [m, p, s, cfg] = jobs{j, :};
    study = sprintf('model%d', m);
    key = sprintf('%s|%.2f|%d|%s', study, p, s, config_map(cfg));
    if isKey(done, key), continue; end
    fprintf('##### [%d/%d] model %d | demand %.2f | seed %d | %s  (%.1f h so far) #####\n', ...
        j, size(jobs, 1), m, p, s, cfg, toc(t0) / 3600);
    abl_env_reset();
    setenv('ABL_PLOT', '0'); setenv('ABL_LIVE', '0'); setenv('ABL_NOLOG', '0'); setenv('ABL_SAVELOG', '0');   % NOLOG 0: write the row
    setenv('ABL_KKMAX', '1600'); setenv('ABL_TARR_END', '360');
    setenv('ABL_OUTDIR', od); setenv('ABL_CSV', rf); setenv('ABL_STUDY', study);
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(p)); setenv('ABL_POINT', sprintf('%.2f', p));
    setenv('ABL_SEED', num2str(s));
    S = abl_settings(); S.estfile = mfile{m};
    try
        sim_main(cfg, S);
    catch err
        fprintf(2, 'run failed (%s): %s\n', key, err.message);
    end
    close all force;
    if ~exist(rf, 'file')   % stop at once if rows are not being written
        error('main_seeds100: no row was written to %s. Stop and tell Claude.', rf);
    end
end
abl_env_reset();
end   % ~SUMMARY_ONLY

% ---------- summary ----------
T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
fid = fopen(fullfile(od, 'summary.txt'), 'w');
out = @(varargin) both(fid, varargin{:});   % print to the screen and to summary.txt
out('===== %d seeds per demand (%s) =====\n', numel(SEEDS), datestr(now));
for p = POINTS
    out('\n--- %.2f veh/s ---\n', p);
    for c = 1:numel(CONFIGS)
        lab = config_map(CONFIGS{c});
        [d, n] = per_seed(T, p, lab, SEEDS, ismember(CONFIGS{c}, MODEL_CONFIGS));
        out('  %-12s mean delay %6.1f s  (%d seeds)  conflicts %d, overlaps %d\n', CONFIGS{c}, mean(d, 'omitnan'), n, ...
            sum(T.n_conflict(abs(T.point - p) < 1e-9 & T.label == lab)), sum(T.n_overlap(abs(T.point - p) < 1e-9 & T.label == lab)));
    end
    d4all = per_seed(T, p, config_map('C4'), SEEDS, true);    % C4, mean over the models run
    d4one = per_seed(T, p, config_map('C4'), SEEDS, false);   % C4, model 1 only
    for c = 1:numel(CONFIGS)
        if strcmp(CONFIGS{c}, 'C4'), continue; end
        avg = ismember(CONFIGS{c}, MODEL_CONFIGS);
        [d, ~] = per_seed(T, p, config_map(CONFIGS{c}), SEEDS, avg);
        % same model basis on both sides: averaged against averaged; a model-1-only
        % method that uses the estimator (hold, confirm) against C4 with model 1
        if avg || ~ismember(CONFIGS{c}, USES_EST), d4 = d4all; else, d4 = d4one; end
        x = d4 - d; x = x(~isnan(x));
        if numel(x) < 3, continue; end
        se = std(x) / sqrt(numel(x)); t = mean(x) / se; pv = erfc(abs(t) / sqrt(2));
        out('  C4 minus %-11s %+6.1f s  (95%% CI %+.1f to %+.1f, p %.3f, C4 better on %d of %d seeds)\n', ...
            CONFIGS{c}, mean(x), mean(x) - 1.96 * se, mean(x) + 1.96 * se, pv, sum(x < 0), numel(x));
    end
    % C4 against V2V-MPC with each model on its own (does the gain hang on one model?)
    dv = per_seed(T, p, config_map('V2V_MPC'), SEEDS, false);
    for mm = unique(T.study)'
        dm = per_seed(T, p, config_map('C4'), SEEDS, false, mm);
        x = dm - dv; x = x(~isnan(x));
        if numel(x) < 3, continue; end
        se = std(x) / sqrt(numel(x));
        out('  C4 (%s) minus V2V_MPC %+6.1f s  (95%% CI %+.1f to %+.1f)\n', mm, mean(x), mean(x) - 1.96 * se, mean(x) + 1.96 * se);
    end
    % other metrics, C4 (all models) against V2V-MPC
    mets = {'delay_rt_s', 'delay_str_s', 'gap_rt_s', 'fuel_L100km', 'stops_per_veh', 'jerk_rms'};
    for k = 1:numel(mets)
        a = per_seed(T, p, config_map('C4'), SEEDS, true, "", mets{k});
        b = per_seed(T, p, config_map('V2V_MPC'), SEEDS, false, "", mets{k});
        x = a - b; x = x(~isnan(x));
        if numel(x) < 3, continue; end
        se = std(x) / sqrt(numel(x));
        out('  %-14s C4 %.3f  V2V_MPC %.3f  diff %+.3f (95%% CI %+.3f to %+.3f)\n', mets{k}, ...
            mean(a, 'omitnan'), mean(b, 'omitnan'), mean(x), mean(x) - 1.96 * se, mean(x) + 1.96 * se);
    end
end
nm = numel(unique(T.study));
out('\nC3 and C4 are averaged over the models available per seed (%d model(s) in the file).\n', nm);
fclose(fid);
fprintf('\nTell Claude: done (summary in output/9_seeds100/summary.txt).\n');

function [d, n] = per_seed(T, p, lab, seeds, avgModels, model, metric)
% value per seed (default delay_all_s). avgModels: mean over the models run;
% otherwise model 1, or the model named in 'model' (e.g. "model2").
if nargin < 6 || strlength(string(model)) == 0, model = "model1"; end
if nargin < 7, metric = 'delay_all_s'; end
d = nan(numel(seeds), 1);
for i = 1:numel(seeds)
    m = abs(T.point - p) < 1e-9 & T.label == lab & T.seed == seeds(i);
    if ~avgModels, m = m & T.study == string(model); end
    if any(m), d(i) = mean(T.(metric)(m)); end
end
n = sum(~isnan(d));
end

function both(fid, varargin)
fprintf(1, varargin{:});
fprintf(fid, varargin{:});
end
