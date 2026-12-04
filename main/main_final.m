%% MAIN_FINAL  Rerun the C4 family with the final (simplified) C4 (press F5).
%
% The first main study (4 Dec 2026) showed that six extras of C4 had no
% measurable effect, and eco arrival cost delay. C4 is now the simplified
% method (arrival-time messages, joint slot plan every 0.5 s, gap shaping,
% uncertainty margins; the turner decides). The old C4 is kept as C4_FULL.
%
% This script reruns only what depends on C4, on the same seeds and demand
% points as the main study, and keeps every other row:
%   C4, C4_HOLD, C4_CONFIRM, C4_SPEED, C4_ONCE, C4_STRICT, C4_NOUNC, C4_SEQ,
%   C4_FULL (= the old C4, rerun so it has its own label)
% Unchanged and kept: C1, V2V_MPC, V2V_YIELD, C2, C3, and C4_NOONLINE,
% C4_NOADV, C4_NOECO, C4_NOGREEN, C4_NOYIELD, C4_NOFCFS (each is C4_FULL
% without one extra, identical to the first study's rows).
% The old rows are deleted first (a backup of the CSV is kept in
% output/2_main_study/). About 5 h (9 configurations x 30 seeds x 2 demands).
% Then the summary tables and the summary figures are redone.

clear; close all;

% ---------------- settings ----------------
SEEDS  = 101:130;
REDO   = {'C4', 'C4_HOLD', 'C4_CONFIRM', 'C4_SPEED', 'C4_ONCE', 'C4_STRICT', 'C4_NOUNC', ...
          'C4_SEQ', 'C4_FULL'};
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
diary(fullfile(out_folder(''), 'main_final_log.txt'));
t0 = tic;
run_ablation(SEEDS, 1600, false, REDO, [], [], REDO);
plot_ablation_summary();
fprintf('\nmain_final done in %.1f h. Next: main_figures.m for the per-run figures.\n', toc(t0) / 3600);
diary off;
