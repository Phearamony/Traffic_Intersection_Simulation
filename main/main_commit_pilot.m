% MAIN_COMMIT_PILOT  Test the commit point before adopting it.  (F5, about 3 h)
%
% Commit point (ABL_COMMITPT = 1, research log step 33): a turner rolling
% toward its waiting point on a "go" commits once it can no longer stop there
% at 3 m/s2, so a later "blocked" cannot make it brake hard at the line and
% then turn from rest in front of an oncoming car (the C4_CONFIRM conflict,
% 0.30 veh/s, seed 122, step 32).
%
% Runs C1, C3, V2V_MPC, C4, C4_HOLD and C4_CONFIRM on seeds 101-120 at 0.20
% and 0.30 veh/s with the commit point on (and the three safety rules, which
% are the default), plus C4_CONFIRM on seed 122 at 0.30. The comparison
% ('three_rules') is the final 100-seed study (9_seeds100, model 1), which the
% current code reproduces exactly; those rows are copied into this folder.
%
% Output: output/12_commit_pilot/runs.csv, summary.txt. Resumes if stopped.
clear; close all;
SEEDS   = 101:120;
POINTS  = [0.20, 0.30];
CONFIGS = {'C1', 'C3', 'V2V_MPC', 'C4', 'C4_HOLD', 'C4_CONFIRM'};
EXTRA   = {'C4_CONFIRM', 0.30, 122};

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = fileparts(out_folder('study'));
od = fullfile(out, '12_commit_pilot'); if ~exist(od, 'dir'), mkdir(od); end
rf = fullfile(od, 'runs.csv');
ef = out_folder('training', 'estimators.mat');
abl_env_reset();
C = geom_constants();
if ~(C.LANE_CLEAR == 1 && C.GAP_BUF > 0 && C.YLATCH == 1)
    error('main_commit_pilot: the first three safety rules are not all on.');
end
% Note: done on 17 Dec (step 34). The comparison rows were copied before the
% commit point became the default; the CSV keeps them, so F5 only rewrites
% the summary.

% comparison rows from the final 100-seed study (once)
labs = cellfun(@config_map, CONFIGS, 'UniformOutput', false);
if ~exist(rf, 'file')
    B = readtable(fullfile(out, '9_seeds100', 'runs.csv'), 'TextType', 'string', 'Delimiter', ',');
    k = B.study == "model1" & ismember(B.label, string(labs)) & ...
        ((ismember(B.seed, SEEDS) & ismember(round(B.point, 2), POINTS)) | ...
         (B.seed == EXTRA{3} & abs(B.point - EXTRA{2}) < 1e-9 & B.label == string(config_map(EXTRA{1}))));
    B = B(k, :); B.study(:) = "three_rules";
    writetable(B, rf);
end

T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
done = containers.Map();
for k = 1:height(T), done(sprintf('%s|%.2f|%d|%s', T.study(k), T.point(k), T.seed(k), T.label(k))) = true; end
jobs = {};
for p = POINTS, for s = SEEDS, for c = 1:numel(CONFIGS)
    jobs(end+1, :) = {p, s, CONFIGS{c}}; %#ok<SAGROW>
end, end, end
jobs(end+1, :) = {EXTRA{2}, EXTRA{3}, EXTRA{1}};
t0 = tic;
for j = 1:size(jobs, 1)
    [p, s, cfg] = jobs{j, :};
    key = sprintf('four_rules|%.2f|%d|%s', p, s, config_map(cfg));
    if isKey(done, key), continue; end
    fprintf('##### [%d/%d] demand %.2f | seed %d | %s  (%.1f h so far) #####\n', j, size(jobs, 1), p, s, cfg, toc(t0) / 3600);
    abl_env_reset();
    setenv('ABL_PLOT', '0'); setenv('ABL_LIVE', '0'); setenv('ABL_NOLOG', '0'); setenv('ABL_SAVELOG', '0');
    setenv('ABL_KKMAX', '1600'); setenv('ABL_TARR_END', '360');
    setenv('ABL_OUTDIR', od); setenv('ABL_CSV', rf); setenv('ABL_STUDY', 'four_rules');
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(p)); setenv('ABL_POINT', sprintf('%.2f', p));
    setenv('ABL_SEED', num2str(s)); setenv('ABL_COMMITPT', '1');
    S = abl_settings(); S.estfile = ef;
    try
        sim_main(cfg, S);
    catch err
        fprintf(2, 'run failed (%s): %s\n', key, err.message);
    end
    close all force;
end
abl_env_reset();

% ---------- summary ----------
T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
fid = fopen(fullfile(od, 'summary.txt'), 'w');
pr = @(varargin) both(fid, varargin{:});
pr('===== Commit point pilot, seeds %d-%d (%s) =====\n', SEEDS(1), SEEDS(end), datestr(now));
for p = POINTS
    pr('\n--- %.2f veh/s ---\n', p);
    for c = 1:numel(CONFIGS)
        lab = string(labs{c});
        d0 = per_seed(T, "three_rules", p, lab, SEEDS); d1 = per_seed(T, "four_rules", p, lab, SEEDS);
        x = d1 - d0; x = x(~isnan(x));
        pr('  %-10s', CONFIGS{c});
        for v = ["three_rules", "four_rules"]
            m = T.study == v & abs(T.point - p) < 1e-9 & T.label == lab & ismember(T.seed, SEEDS);
            pr(' | %s %.1f s, conflicts %d, overlaps %d, smallest PET %.2f s', v, mean(T.delay_all_s(m)), ...
                sum(T.n_conflict(m)), sum(T.n_overlap(m)), min(T.pet_min_s(m)));
        end
        pr(' | change %+.2f s (%d seeds changed)\n', mean(x), sum(abs(x) > 0.01));
    end
    for v = ["three_rules", "four_rules"]
        x = per_seed(T, v, p, "C4_proposed", SEEDS) - per_seed(T, v, p, "V2V_MPC", SEEDS); x = x(~isnan(x));
        se = std(x) / sqrt(numel(x));
        pr('  C4 minus V2V_MPC, %-12s %+.1f s (95%% CI %+.1f to %+.1f)\n', v, mean(x), mean(x) - 1.96 * se, mean(x) + 1.96 * se);
    end
end
m = T.label == string(config_map(EXTRA{1})) & T.seed == EXTRA{3} & abs(T.point - EXTRA{2}) < 1e-9;
pr('\nConflict case (%s, %.2f veh/s, seed %d):\n', EXTRA{1}, EXTRA{2}, EXTRA{3});
for v = ["three_rules", "four_rules"]
    k = m & T.study == v;
    if any(k), pr('  %-12s conflicts %d, smallest PET %.2f s, delay %.1f s\n', v, T.n_conflict(k), T.pet_min_s(k), T.delay_all_s(k)); end
end
fclose(fid);
fprintf('\nTell Claude: done (output/12_commit_pilot/summary.txt).\n');

function d = per_seed(A, study, p, lab, seeds)
d = nan(numel(seeds), 1);
for i = 1:numel(seeds)
    m = A.study == study & abs(A.point - p) < 1e-9 & A.label == lab & A.seed == seeds(i);
    if any(m), d(i) = A.delay_all_s(find(m, 1)); end
end
end

function both(fid, varargin)
fprintf(1, varargin{:});
fprintf(fid, varargin{:});
end
