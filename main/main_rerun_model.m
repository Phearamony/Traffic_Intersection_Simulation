% MAIN_RERUN_MODEL  Rerun everything that uses the estimator with the new model.  (F5)
% SUPERSEDED (14 Dec 2026): use main_rerun_rules.m, which reruns everything with the safety rules.
%
% The 30-seed main study and the stress tests (main_all, 7 to 8 Dec) used the
% old estimator (GP 400 / 1000). The estimator is now GP 1000 / 3000
% (output/1_training/estimators.mat, made by main_seeds100). Only the
% configurations that plan from the estimator change: C3 and every C4
% variant (labels starting with C3 or C4). C1, C2, V2V_MPC and V2V_YIELD do
% not use it, so their rows are kept as they are.
%
% What it does, in order (each part resumes if stopped; press F5 again):
%   0. Copies the current results to output/archive_model400_<date>/ (once).
%   1. Main study: removes the C3/C4 rows of ablation_runs.csv and the
%      estimator rows, then reruns them (30 seeds, 0.20 and 0.30 veh/s;
%      about 14 h). Statistics and summary figures are redrawn.
%   2. Figures of the representative seeds (about 30 min).
%   3. Scenarios A and B (minutes).
%   4. Stress tests: removes the C3/C4 rows of sweep_runs.csv and the
%      estimator rows, then reruns them (about 11 h). Figures redrawn.
% Console log: output/main_rerun_model_log.txt
clear; close all;
DO_STUDY   = true;
DO_FIGURES = true;
DO_SCEN    = true;
DO_SWEEPS  = true;

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = fileparts(out_folder('study'));
E = load(out_folder('training', 'estimators.mat'));
if ~isfield(E.info, 'm') || E.info.m ~= 1000
    error('main_rerun_model: estimators.mat is not the GP 1000 / 3000 model. Run main_seeds100.m first, or tell Claude.');
end
diary(fullfile(out, 'main_rerun_model_log.txt')); diary on;
t0 = tic;

% ---------- 0. archive (once) ----------
arch = dir(fullfile(out, 'archive_model400_*'));
if isempty(arch)
    a = fullfile(out, ['archive_model400_' datestr(now, 'yyyymmdd_HHMM')]); mkdir(a);
    for f = {'2_main_study', '3_figures', '4_scenarios', '5_stress_tests'}
        if exist(fullfile(out, f{1}), 'dir'), copyfile(fullfile(out, f{1}), fullfile(a, f{1})); end
    end
    fprintf('[rerun] old results copied to %s\n', a);
    first = true;
else
    first = false;   % resumed: the rows were already removed the first time
end

% ---------- 1. main study ----------
if DO_STUDY
    sd = out_folder('study');
    if first
        n = drop_rows(fullfile(sd, 'ablation_runs.csv'));
        fprintf('[rerun] removed %d C3/C4 rows from ablation_runs.csv\n', n);
        if exist(fullfile(sd, 'estimator_runs.csv'), 'file'), delete(fullfile(sd, 'estimator_runs.csv')); end
    end
    run_ablation([], [], true);   % default seeds, demands and all 22 configurations; kept rows are skipped
end

% ---------- 2. figures ----------
if DO_FIGURES, make_figures([], 1600); end

% ---------- 3. scenarios ----------
if DO_SCEN, run_scenarios(); end

% ---------- 4. stress tests ----------
if DO_SWEEPS
    wd = out_folder('sweeps');
    if first
        n = drop_rows(fullfile(wd, 'sweep_runs.csv'));
        fprintf('[rerun] removed %d C3/C4 rows from sweep_runs.csv\n', n);
        if exist(fullfile(wd, 'sweep_estimator.csv'), 'file'), delete(fullfile(wd, 'sweep_estimator.csv')); end
    end
    run_sweeps([], 201:210);      % reruns only the missing rows, then redraws the figures
end

fprintf('\nmain_rerun_model finished in %.1f h. Tell Claude: done.\n', toc(t0) / 3600);
diary off;

function n = drop_rows(f)
% remove every row whose label (4th column) starts with C3 or C4; keep the rest as written
if ~exist(f, 'file'), n = 0; return; end
L = splitlines(string(fileread(f)));
L = L(strlength(L) > 0);
keep = true(numel(L), 1);
for i = 2:numel(L)
    c = split(L(i), ',');
    if numel(c) >= 4 && (startsWith(c(4), "C3") || startsWith(c(4), "C4")), keep(i) = false; end
end
n = sum(~keep);
fid = fopen(f, 'w'); fprintf(fid, '%s\n', L(keep)); fclose(fid);
end
