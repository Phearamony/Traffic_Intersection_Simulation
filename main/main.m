% MAIN  The whole study in one script. Press F5.
%
% Set the switches below and run. Every long step resumes where it stopped,
% so if MATLAB is closed or the PC restarts, just press F5 again.
%
%   STUDY      the full pipeline, in order:
%              1. train the arrival-time estimators         (minutes)
%              2. main study: 22 configurations x 30 seeds x 0.20 and 0.30 veh/s
%              3. figures (summary, paired, per-run, estimator comparison)
%              4. scenarios A and B
%              5. stress tests (8 studies x 10 seeds) and their figures
%              6. old vs new: C4's lead before and after the geometry fix
%              Total about 1.5 days.
%   OLD_CHECK  how often car bodies overlapped with the old right-turn path
%              (radius 6 m): C1, C3, V2V-MPC, C4, 10 seeds, 0.30 veh/s (about 1 h)
%   WATCH      live animation, nothing saved
%   DEMO       side-by-side video for slides (output/demo_videos)
%   ONE        one run with its figures (output/single_runs)
%
% Results go to output/ (see output/README.md and the output folder guide).
% Before the first STUDY run with the current geometry, everything already
% in output/ is moved to output_archive_<date>/ (nothing is deleted).
% The geometry in use is written to output/geometry.txt; as long as it
% matches, a new F5 resumes instead of starting over.

clear; close all;

% ======================= what to run =======================
STUDY     = true;
OLD_CHECK = false;
WATCH     = false;
DEMO      = false;
ONE       = false;

% ======================= settings ==========================
% STUDY
STUDY_SEEDS = 101:130;      % main study seeds
SWEEP_SEEDS = 201:210;      % stress-test seeds
FIG_SEED    = [];           % per-run figures: [] = median seed per demand; 123 shows the shaping at 0.30
% WATCH
W_CONFIGS = {'C1', 'V2V_MPC', 'C3', 'C4'};   % or 'ALL' (the 14 of the main comparison)
W_SEED    = 123;            % 123 at 0.30 shows C4's gap shaping clearly
W_DEMAND  = 0.30;           % constant demand [veh/s], as in the main study
W_TRAFFIC = '';             % '' = main-study traffic; 'scenarioA' or 'scenarioB'
W_KKMAX   = 720;            % steps (720 x 0.5 s = 360 s)
W_VIEW    = 60;             % half-width of the view [m]; 150 = whole road
% DEMO
D_CONFIGS = {'C1', 'V2V_MPC', 'C3', 'C4', 'C4_CONFIRM'};   % 1 to 6 panels
D_TRAFFIC = 'scenarioB';    % 'scenarioA', 'scenarioB', or '' = random traffic
D_SEED    = 101;
D_WINDOW  = [55 100];       % part of the run to record [s]
% ONE
O_CONFIG  = 'C4';
O_SEED    = 101;
O_DEMAND  = 0.30;
% ============================================================

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
abl_env_reset();
C = geom_constants();

if STUDY
    out = prepare_output(root, C.R_RIGHT);
    diary(fullfile(out, 'main_log.txt'));
    t0 = tic;
    steps = {
        'estimator training', @() train_if_needed(out)
        'main study',         @() run_ablation(STUDY_SEEDS, 1600, true, {})
        'figures',            @() make_figures(FIG_SEED, 1600)
        'scenarios',          @() fresh_scenarios()
        'stress tests',       @() run_sweeps({}, SWEEP_SEEDS)
        'old vs new',         @() compare_old_new(root)
    };
    for k = 1:size(steps, 1)
        fprintf('\n==================== %s (%.1f h so far) ====================\n', steps{k, 1}, toc(t0) / 3600);
        try
            steps{k, 2}();
        catch err
            fprintf(2, 'STEP FAILED: %s\n%s\n', steps{k, 1}, getReport(err, 'extended', 'hyperlinks', 'off'));
        end
        close all force;
    end
    fprintf('\nSTUDY finished in %.1f h.\n', toc(t0) / 3600);
    diary off;
end

if OLD_CHECK, old_geometry_check(root); end

if WATCH
    cfgs = W_CONFIGS;
    if ischar(cfgs) && strcmpi(cfgs, 'ALL')
        cfgs = {'C1', 'V2V_MPC', 'V2V_YIELD', 'C2', 'C3', 'C4', 'C4_HOLD', 'C4_CONFIRM', ...
                'C4_SPEED', 'C4_ONCE', 'C4_STRICT', 'C4_NOSHAPE', 'C4_NOUNC', 'C4_FULL'};
    end
    if ischar(cfgs), cfgs = {cfgs}; end
    extra = {'ABL_KKMAX', num2str(W_KKMAX), 'VIEW', W_VIEW};
    if ~isempty(W_TRAFFIC)
        extra = [extra, {'ABL_SCHED', W_TRAFFIC}];
    else
        extra = [extra, {'ABL_SCHED', 'const', 'ABL_DEMAND', num2str(W_DEMAND), 'ABL_TARR_END', '360'}];
    end
    for k = 1:numel(cfgs)
        try
            watch_main(cfgs{k}, W_SEED, extra{:});
        catch err
            fprintf(2, '%s stopped: %s\n', cfgs{k}, err.message);   % e.g. window closed
        end
        close all;
    end
end

if DEMO
    D = struct('configs', {D_CONFIGS}, 'traffic', D_TRAFFIC, 'seed', D_SEED, 't_win', D_WINDOW, ...
               'view', 40, 'speed', 2, 'fps', 30, 'width', 1920, 'height', 1080, 'name', '');
    file = record_demo(D);
    fprintf('Video written: %s\n', file);
end

if ONE
    abl_env_reset();
    setenv('ABL_SEED', num2str(O_SEED)); setenv('ABL_KKMAX', '1600');
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(O_DEMAND)); setenv('ABL_TARR_END', '360');
    setenv('ABL_LIVE', '1'); setenv('ABL_PLOT', '1'); setenv('ABL_SAVELOG', '1');
    S = abl_settings();
    [R, M] = sim_main(O_CONFIG, S);
    fprintf('%s seed %d: delay %.1f s, conflicts %d, body overlaps %d\n', O_CONFIG, O_SEED, ...
            M.delay_all_s, M.n_conflict, M.n_overlap);
    abl_env_reset();
end

% ======================= helpers ===========================
function out = prepare_output(root, radius)
% Move older results aside once; afterwards resume.
out = fullfile(root, 'output');
tag = sprintf('right-turn radius %.2f m', radius);
marker = fullfile(out, 'geometry.txt');
same = false;
if exist(marker, 'file'), same = strcmp(strtrim(fileread(marker)), tag); end
if ~same && exist(out, 'dir') && numel(dir(out)) > 2
    arch = fullfile(root, ['output_archive_' datestr(now, 'yyyymmdd_HHMM')]);
    movefile(out, arch);
    fprintf('Older results moved to %s (nothing deleted).\n', arch);
end
if ~exist(out, 'dir'), mkdir(out); end
if ~same
    fid = fopen(marker, 'w'); fprintf(fid, '%s\n', tag); fclose(fid);
end
end

function train_if_needed(out)
if exist(fullfile(out, '1_training', 'estimators.mat'), 'file')
    fprintf('Estimators already trained for this geometry: kept.\n');
else
    train_estimators(1:20, 4, 720);
end
end

function fresh_scenarios()
d = out_folder('scenarios', '');
if exist(d, 'dir'), rmdir(d, 's'); end      % short step: always redone in full
run_scenarios();
end

function compare_old_new(root)
% C4 minus each baseline, old geometry (newest archive) vs current
A = dir(fullfile(root, 'output_archive_*'));
newf = fullfile(root, 'output', '2_main_study', 'ablation_runs.csv');
if isempty(A) || ~exist(newf, 'file'), fprintf('No archive to compare with.\n'); return; end
[~, k] = max([A.datenum]);
oldf = fullfile(A(k).folder, A(k).name, '2_main_study', 'ablation_runs.csv');
if ~exist(oldf, 'file'), fprintf('No old main study in %s.\n', A(k).name); return; end
To = read_runs(oldf); Tn = read_runs(newf);
fid = fopen(fullfile(root, 'output', 'old_vs_new.txt'), 'w');
pr = @(varargin) [fprintf(varargin{:}), fprintf(fid, varargin{:})];
pr('C4 minus other, mean delay [s] (95%% CI), same seeds; old = %s\n', A(k).name);
for pt = ["0.20", "0.30"]
    pr('\ndemand %s veh/s           old geometry              new geometry\n', pt);
    for other = ["C1_human", "C2_idm_rsu", "C3_mpc_rsu_gpr", "V2V_MPC", "V2V_yield", "C4_hold", "C4_confirm"]
        [mo, co] = lead(To, pt, other); [mn, cn] = lead(Tn, pt, other);
        pr('  vs %-16s %+6.1f (%+5.1f to %+5.1f)    %+6.1f (%+5.1f to %+5.1f)\n', other, mo, mo-co, mo+co, mn, mn-cn, mn+cn);
    end
end
if ismember('n_overlap', Tn.Properties.VariableNames)
    pr('\nBody overlaps in the new main study (all configurations): %d\n', sum(Tn.n_overlap));
end
fclose(fid);
end

function [m, ci] = lead(T, pt, other)
m = NaN; ci = NaN;
a = T(T.point == pt & T.label == "C4_proposed", :); b = T(T.point == pt & T.label == other, :);
[s, ia, ib] = intersect(a.seed, b.seed);
if isempty(s), return; end
d = a.delay_all_s(ia) - b.delay_all_s(ib);
m = mean(d); ci = 1.96 * std(d) / sqrt(numel(d));
end

function old_geometry_check(root)
% Old right-turn path (radius 6 m): how often did car bodies overlap?
out = fullfile(root, 'output', '7_old_geometry_check');
if ~exist(out, 'dir'), mkdir(out); end
f = fullfile(out, 'old_geometry_runs.csv');
setenv('ABL_RRIGHT', '6');
c = onCleanup(@() setenv('ABL_RRIGHT', ''));
for sd = 101:110
    for cfg = {'C1', 'C3', 'V2V_MPC', 'C4'}
        abl_env_reset(); setenv('ABL_RRIGHT', '6');
        setenv('ABL_SEED', num2str(sd)); setenv('ABL_KKMAX', '1600');
        setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', '0.30'); setenv('ABL_TARR_END', '360');
        setenv('ABL_LIVE', '0'); setenv('ABL_PLOT', '0'); setenv('ABL_CSV', f);
        setenv('ABL_STUDY', 'old_geometry'); setenv('ABL_POINT', '0.30');
        S = abl_settings();
        [~, M] = sim_main(cfg{1}, S);
        fprintf('radius 6 | seed %d | %-8s overlaps %d (opposing right turns %d), closest bodies %.2f m\n', ...
                sd, cfg{1}, M.n_overlap, M.n_overlap_rr, M.body_gap_min_m);
    end
end
abl_env_reset();
end
