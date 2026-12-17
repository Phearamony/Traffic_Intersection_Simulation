% MAIN_RERUN_RULES  Rerun every result with the four safety rules.  (F5; about 2.5 days)
%
% The simulator uses four safety rules by default (research log steps 25 to
% 34; sim/geom_constants.m):
%   lane-clear rule   a vehicle ahead blocks the lane until its body has left it
%   gap buffer        a CAV turner asks for 1.6 s, the conflict limit stays 1.5 s
%   yellow decision   each vehicle decides stop or go once at the yellow
%   commit point      a turner rolling on a "go" commits once it cannot stop
%                     at its waiting point any more (added 17 Dec 2026)
% They change the traffic for every method, so every result is redone.
%
% What it does, in order. Each part resumes if stopped: press F5 again.
%   0. Moves the old results to output/archive_before_commit_point_<date>/
%      (once; nothing is deleted): 2_main_study, 3_figures, 4_scenarios,
%      5_stress_tests, 9_seeds100, and a copy of 1_training and the two
%      stability models.
%   1. Retrains the estimator on new training runs (same seeds 1-20, GP 1000 /
%      3000), and refits the two stability models (fit seeds 2 and 3) on the
%      same data. Minutes to about an hour.
%   2. 100-seed study (main_seeds100.m): the main table. About 19 h.
%   3. 30-seed main study with all ablations (run_ablation). About 20 h.
%   4. Figures of the representative seeds, scenarios A and B. About 1 h.
%   5. Stress tests (run_sweeps, seeds 201-210). About 15 h.
% Turn a part off with the DO_ switches below (for example to stop after the
% 100-seed study). Console log: output/main_rerun_rules_log.txt
clear; close all;
DO_TRAIN    = true;
DO_SEEDS100 = true;
DO_STUDY    = true;
DO_FIGURES  = true;
DO_SWEEPS   = true;

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
C = geom_constants();
if ~(C.LANE_CLEAR == 1 && C.GAP_BUF > 0 && C.YLATCH == 1 && C.COMMITPT == 1)
    error('main_rerun_rules: the safety rules are not all on (check ABL_LANECLEAR, ABL_GAPBUF, ABL_YLATCH, ABL_COMMITPT, or clear them with abl_env_reset).');
end
out = fileparts(out_folder('study'));
diary(fullfile(out, 'main_rerun_rules_log.txt')); diary on;
t0 = tic;

% ---------- 0. archive (once) ----------
if isempty(dir(fullfile(out, 'archive_before_commit_point_*')))
    a = fullfile(out, ['archive_before_commit_point_' datestr(now, 'yyyymmdd_HHMM')]); mkdir(a);
    for f = {'2_main_study', '3_figures', '4_scenarios', '5_stress_tests', '9_seeds100'}
        if exist(fullfile(out, f{1}), 'dir'), movefile(fullfile(out, f{1}), fullfile(a, f{1})); end
    end
    copyfile(fullfile(out, '1_training'), fullfile(a, '1_training'));
    st = out_folder('stability');
    mkdir(fullfile(a, '8_estimator_stability'));
    for k = 2:3
        f = fullfile(st, sprintf('est_m1000_s%d.mat', k));
        if exist(f, 'file'), copyfile(f, fullfile(a, '8_estimator_stability')); end
    end
    fprintf('[rerun_rules] old results moved to %s\n', a);
end

% ---------- 1. estimator ----------
if DO_TRAIN
    ef = out_folder('training', 'estimators.mat');
    E = load(ef);
    if ~isfield(E.info, 'rules') || ~isfield(E.info.rules, 'commit_point') || E.info.rules.commit_point ~= 1
        fprintf('[rerun_rules] training the estimator on new runs ...\n');
        train_estimators(1:20, 4, 720);
        E = load(ef);
    end
    st = out_folder('stability');
    for k = 2:3
        f = fullfile(st, sprintf('est_m1000_s%d.mat', k));
        redo = ~exist(f, 'file');
        if ~redo, S2 = load(f); redo = ~isfield(S2.info, 'rules') || ~isfield(S2.info.rules, 'commit_point') || S2.info.rules.commit_point ~= 1; end
        if redo
            fprintf('[rerun_rules] refitting stability model %d ...\n', k);
            train_estimators(1:20, 4, 720, struct('reuse', true, 'quiet', true, 'theta', E.theta, ...
                'm', 1000, 'n_opt', 3000, 'seed', k, 'outfile', f));
        end
    end
end

% ---------- 2. 100-seed study ----------
if DO_SEEDS100, run_script(fullfile(root, 'main', 'main_seeds100.m')); end

% ---------- 3. 30-seed study with ablations ----------
if DO_STUDY, run_ablation([], [], true); end

% ---------- 4. figures and scenarios ----------
if DO_FIGURES, make_figures([], 1600); run_scenarios(); end

% ---------- 5. stress tests ----------
if DO_SWEEPS, run_sweeps([], 201:210); end

fprintf('\nmain_rerun_rules finished in %.1f h. Tell Claude: done.\n', toc(t0) / 3600);
diary off;

function run_script(f)
% runs a main script in its own workspace (its "clear" does not touch ours)
run(f);
end
