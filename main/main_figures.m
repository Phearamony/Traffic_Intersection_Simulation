%% MAIN_FIGURES  Redraw the figures from results that already exist (press F5).
%
% Needs output/2_main_study/ablation_runs.csv (from main_all.m) and, for the
% stress-test figures, output/5_stress_tests/sweep_runs.csv. For each demand
% point, re-runs one representative seed of every study configuration for
% the trajectory, acceleration and fuel figures (no rows are added), with the
% main-study settings (arrivals for 360 s, then until empty). Figures go to
% output/3_figures/ (per-run figures in demand_<point>/) and
% output/5_stress_tests/. About 20 to 40 min for 19 configurations x 2 points.

clear; close all;

% ---------------- settings ----------------
SEED    = [];       % [] = representative seed per demand (C4 delay closest to the median)
KKMAX   = 1600;     % at most 800 s; runs stop when every vehicle has left
CONFIGS = {};       % {} = all 19 study configurations; e.g. {'V2V_MPC', 'C4'}
SUMMARY_ONLY = false;   % true = only the multi-seed summary figures (seconds)
SWEEPS = true;      % also redraw the stress-test figures
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
if SUMMARY_ONLY
    plot_ablation_summary();
else
    make_figures(SEED, KKMAX, CONFIGS);
end
if SWEEPS && exist(out_folder('sweeps', 'sweep_runs.csv'), 'file')
    plot_sweeps();
end
