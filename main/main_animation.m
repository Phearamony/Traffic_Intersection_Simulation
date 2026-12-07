%% MAIN_ANIMATION  Watch configurations as a live animation (press F5).
%
% Plays each configuration in CONFIGS one after another on the same
% traffic (same seed), so you can compare what they do. Nothing is saved.
% Cars are drawn at their real position and heading, so turns are visible:
% right-turners purple, left-turners gray, human drivers with a thick
% outline; a waiting right-turner has a yellow dot (cyan once the RSU has
% given it a slot). The window title shows the configuration and time.
% Close the figure window to skip to the next configuration.
%
% Configurations of the final study:
%   baselines      C1 (human), V2V_MPC, V2V_YIELD (CAVs, no RSU), C2 ([5]), C3 (SICE)
%   proposed       C4 (advisory RSU)
%   RSU commands   C4_HOLD, C4_CONFIRM
%   core parts     C4_SPEED, C4_ONCE, C4_STRICT, C4_NOSHAPE, C4_NOUNC, C4_SEQ
%   old full C4    C4_FULL (and its extras: C4_NOONLINE, C4_NOADV, C4_NOECO,
%                  C4_NOGREEN, C4_NOYIELD, C4_NOFCFS)
% 'ALL' plays the 14 of the main comparison (not the extras).

clear; close all;

% ---------------- settings ----------------
CONFIGS = {'C1', 'V2V_MPC', 'C3', 'C4'};   % or 'ALL' for the 14 of the main comparison
SEED    = 123;          % 123 at 0.30 shows C4's gap shaping clearly (101 = typical)
KKMAX   = 720;          % steps (720 x 0.5 s = 360 s of arrivals); 240 = first 120 s only
VIEW    = 60;           % half-width of the view [m]; 150 = whole road
TRAFFIC = '';           % '' = normal traffic; 'scenarioA' or 'scenarioB' = fixed scenarios
DEMAND  = 0.30;         % main-study traffic: constant demand [veh/s] (0.20 or 0.30); [] = old default traffic
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
if ischar(CONFIGS) && strcmpi(CONFIGS, 'ALL')
    CONFIGS = {'C1', 'V2V_MPC', 'V2V_YIELD', 'C2', 'C3', 'C4', 'C4_HOLD', 'C4_CONFIRM', ...
               'C4_SPEED', 'C4_ONCE', 'C4_STRICT', 'C4_NOSHAPE', 'C4_NOUNC', 'C4_FULL'};
end
if ischar(CONFIGS), CONFIGS = {CONFIGS}; end
extra = {'ABL_KKMAX', num2str(KKMAX), 'VIEW', VIEW};
if ~isempty(TRAFFIC)
    extra = [extra, {'ABL_SCHED', TRAFFIC}];
elseif ~isempty(DEMAND)   % same traffic as the main study (run_ablation)
    extra = [extra, {'ABL_SCHED', 'const', 'ABL_DEMAND', num2str(DEMAND), 'ABL_TARR_END', '360'}];
end
for k = 1:numel(CONFIGS)
    try
        watch_main(CONFIGS{k}, SEED, extra{:});
    catch err
        fprintf(2, '%s stopped: %s\n', CONFIGS{k}, err.message);   % e.g. window closed
    end
    close all;
end
