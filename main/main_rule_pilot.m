% MAIN_RULE_PILOT  Test the two rule fixes of step 25 before any rerun.  (F5; about 2.5 h per variant)
%
% Fix A (ABL_LANECLEAR = 1): a vehicle ahead keeps blocking the approach lane
%   until its whole body has left the lane (s_lane: rear 6.0 m into a right
%   turn, 4.0 m into a left turn), not as soon as its rear passes the arc
%   start. Found from the C4_HOLD overlap (0.20 veh/s, seed 151).
% Fix B (ABL_GAPBUF = 0.1): a CAV turner's own gap check asks for
%   PET_MIN + 0.1 s, so a gap accepted at the limit cannot measure just under
%   the 1.5 s conflict limit (the C4 PET 1.4998 s run).
%
% Fix C (ABL_YLATCH = 1, step 28): at the start of the yellow each vehicle
%   decides once to stop or go (stop if it can at 3 m/s2) and keeps it; the
%   turners' gap check uses the same decision (the seed 113 conflict).
%
% Variants run here, on seeds 101-120 at 0.20 and 0.30 veh/s, for C1, C3,
% V2V_MPC, C4 and C4_HOLD, plus C4_HOLD on seed 151 at 0.20 (the overlap):
%   'laneclear'          fix A only
%   'laneclear_gapbuf'   fix A and fix B
%   'abc'                fix A, B and C
% The current rule is not rerun: it is taken from output/9_seeds100/runs.csv
% (model 1), which the current code reproduces exactly (step 24).
%
% Output: output/11_rule_pilot/runs.csv, summary.txt. Resumes if stopped, so
% runs already done (A, A+B) are skipped and only the new variant runs.
clear; close all;
SEEDS   = 101:120;
POINTS  = [0.20, 0.30];
CONFIGS = {'C1', 'C3', 'V2V_MPC', 'C4', 'C4_HOLD'};
VARIANTS = {'laneclear', '1', '0', '0'; 'laneclear_gapbuf', '1', '0.1', '0'; 'abc', '1', '0.1', '1'};   % name, ABL_LANECLEAR, ABL_GAPBUF, ABL_YLATCH
EXTRA   = {'C4_HOLD', 0.20, 151};                                    % the overlap case

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = fileparts(out_folder('study'));
od = fullfile(out, '11_rule_pilot'); if ~exist(od, 'dir'), mkdir(od); end
rf = fullfile(od, 'runs.csv');
ef = out_folder('training', 'estimators.mat');

done = containers.Map();
if exist(rf, 'file')
    T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
    for k = 1:height(T), done(sprintf('%s|%.2f|%d|%s', T.study(k), T.point(k), T.seed(k), T.label(k))) = true; end
end
jobs = {};
for v = 1:size(VARIANTS, 1)
    for p = POINTS, for s = SEEDS, for c = 1:numel(CONFIGS)
        jobs(end+1, :) = {v, p, s, CONFIGS{c}}; %#ok<SAGROW>
    end, end, end
    jobs(end+1, :) = {v, EXTRA{2}, EXTRA{3}, EXTRA{1}}; %#ok<SAGROW>
end
t0 = tic;
for j = 1:size(jobs, 1)
    [v, p, s, cfg] = jobs{j, :};
    key = sprintf('%s|%.2f|%d|%s', VARIANTS{v, 1}, p, s, config_map(cfg));
    if isKey(done, key), continue; end
    fprintf('##### [%d/%d] %s | demand %.2f | seed %d | %s  (%.1f h so far) #####\n', ...
        j, size(jobs, 1), VARIANTS{v, 1}, p, s, cfg, toc(t0) / 3600);
    abl_env_reset();
    setenv('ABL_PLOT', '0'); setenv('ABL_LIVE', '0'); setenv('ABL_NOLOG', '0'); setenv('ABL_SAVELOG', '0');
    setenv('ABL_KKMAX', '1600'); setenv('ABL_TARR_END', '360');
    setenv('ABL_OUTDIR', od); setenv('ABL_CSV', rf); setenv('ABL_STUDY', VARIANTS{v, 1});
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(p)); setenv('ABL_POINT', sprintf('%.2f', p));
    setenv('ABL_SEED', num2str(s));
    setenv('ABL_LANECLEAR', VARIANTS{v, 2}); setenv('ABL_GAPBUF', VARIANTS{v, 3}); setenv('ABL_YLATCH', VARIANTS{v, 4});
    S = abl_settings(); S.estfile = ef;
    try
        sim_main(cfg, S);
    catch err
        fprintf(2, 'run failed (%s): %s\n', key, err.message);
    end
    close all force;
    if ~exist(rf, 'file'), error('main_rule_pilot: no row was written to %s. Stop and tell Claude.', rf); end
end
abl_env_reset();

% ---------- summary (current rule from the 100-seed study, model 1) ----------
T = readtable(rf, 'TextType', 'string', 'Delimiter', ',');
B = readtable(fullfile(out, '9_seeds100', 'runs.csv'), 'TextType', 'string', 'Delimiter', ',');
B = B(B.study == "model1", :); B.study(:) = "current";
A = [B(:, {'study', 'point', 'seed', 'label', 'delay_all_s', 'n_conflict', 'n_overlap', 'pet_min_s', 'min_body_gap_m'}); ...
     T(:, {'study', 'point', 'seed', 'label', 'delay_all_s', 'n_conflict', 'n_overlap', 'pet_min_s', 'min_body_gap_m'})];
vars = ["current", string(VARIANTS(:, 1))'];
fid = fopen(fullfile(od, 'summary.txt'), 'w');
out_ = @(varargin) both(fid, varargin{:});
out_('===== Rule pilot, seeds %d-%d (%s) =====\n', SEEDS(1), SEEDS(end), datestr(now));
for p = POINTS
    out_('\n--- %.2f veh/s ---\n', p);
    for c = 1:numel(CONFIGS)
        lab = string(config_map(CONFIGS{c}));
        d0 = per_seed(A, "current", p, lab, SEEDS);
        out_('  %-8s', CONFIGS{c});
        for v = vars
            d = per_seed(A, v, p, lab, SEEDS);
            m = abs(A.point - p) < 1e-9 & A.label == lab & A.study == v & ismember(A.seed, SEEDS);
            x = d - d0; x = x(~isnan(x));
            out_(' | %s %.1f s (vs current %+.2f, %d seeds changed), overlaps %d, conflicts %d, PET<1.6 s in %d runs', ...
                v, mean(d, 'omitnan'), mean(x), sum(abs(x) > 0.01), sum(A.n_overlap(m)), sum(A.n_conflict(m)), sum(A.pet_min_s(m) < 1.6));
        end
        out_('\n');
    end
    for v = vars
        x = per_seed(A, v, p, "C4_proposed", SEEDS) - per_seed(A, v, p, "V2V_MPC", SEEDS); x = x(~isnan(x));
        se = std(x) / sqrt(numel(x));
        out_('  C4 minus V2V_MPC, %-17s %+.1f s (95%% CI %+.1f to %+.1f)\n', v, mean(x), mean(x) - 1.96 * se, mean(x) + 1.96 * se);
    end
end
m = A.label == "C4_hold" & A.seed == EXTRA{3} & abs(A.point - EXTRA{2}) < 1e-9;
out_('\nOverlap case (C4_HOLD, %.2f veh/s, seed %d):\n', EXTRA{2}, EXTRA{3});
for v = vars
    k = m & A.study == v;
    if any(k), out_('  %-17s overlaps %d, smallest body gap %.2f m, delay %.1f s\n', v, A.n_overlap(k), A.min_body_gap_m(k), A.delay_all_s(k)); end
end
fclose(fid);
fprintf('\nTell Claude: done (output/11_rule_pilot/summary.txt).\n');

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
