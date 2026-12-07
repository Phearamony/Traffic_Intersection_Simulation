%% MAIN_STRESS  Stress tests with the main-study setup (press F5).
%
% Eight studies, each changing one setting (function/sweep_definitions.m):
% demand, right-turn share, latency, packet loss, CAV penetration, shaping
% limit, driver type, demand asymmetry. Seeds 201-210, base demand 0.30
% veh/s, arrivals for 360 s, then until every vehicle has left.
% Every study compares no RSU (V2V_MPC), RSU commands (C4_CONFIRM, where it
% applies), RSU advises (C4), the SICE method (C3) and human drivers (C1).
%
% The stress tests of the first run (4 Dec 2026) used the old setup (runs cut
% at 360 s). With FRESH = true their folder is renamed to
% 5_stress_tests_old_<date> first, so nothing from them is reused.
% Resumable: with FRESH = false, finished rows are skipped.
% About 1500 runs; expect 12 to 20 h. Figures and tables are made at the end.

clear; close all;

% ---------------- settings ----------------
FRESH   = false;          % true: set the old results aside and start over
SEEDS   = 201:210;
STUDIES = {};            % {} = all eight; e.g. {'latency', 'loss'}
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
d = out_folder('sweeps', '');
if FRESH && exist(d, 'dir') && ~isempty(dir(fullfile(d, '*.csv')))
    if d(end) == filesep, d = d(1:end-1); end
    old = [d '_old_' datestr(now, 'yyyymmdd_HHMM')];
    movefile(d, old);
    fprintf('Old stress tests moved to %s\n', old);
end
diary(fullfile(out_folder(''), 'main_stress_log.txt'));
t0 = tic;
run_sweeps(STUDIES, SEEDS);
fprintf('\nmain_stress done in %.1f h.\n', toc(t0) / 3600);
diary off;
