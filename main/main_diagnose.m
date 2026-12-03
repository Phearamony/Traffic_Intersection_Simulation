 %% MAIN_DIAGNOSE  Why does C4 not beat V2V_MPC? (press F5)
%
% Runs V2V_MPC, C4 and C4_ORACLE on the same traffic, for each demand level
% in DEMANDS. Arrivals stop after ARRIVE_S and the run goes on until every
% vehicle has left, so every trip is counted. Writes to
% output/6_diagnosis/demand_<d>/:
%   diag_runs.csv     one row per (seed, configuration), the usual metrics
%   plan_log.csv      one row per RSU planning step, planned right-turner and
%                     candidate slot: the gap the turner needs, the gap that
%                     is there, how much the RSU may change it and why not
%                     (columns explained in sim/rsu_plan.m, function planLog)
%   vehicle_log.csv   one row per vehicle: movement, arrival, exit, delay and
%                     where it stood still (gap wait, red, queue)
%   summary.txt       the short summary printed at the end
%
% C4_ORACLE is C4 with the shaping limits removed (no 2 s cap, no 40 m rule,
% no queue rule, no uncertainty margin). It is NOT realistic and is never a
% paper result; it only shows the best a gap-shaping optimizer could do on
% this traffic.
%   oracle >> V2V_MPC   the limits of the method are the problem
%   oracle ~= V2V_MPC   the traffic and metrics hide the effect
%
% Time: 3 configurations x 10 seeds per demand level, roughly 1-2 hours each.
% The trained model output/1_training/estimators.mat must exist.

clear; close all;

% ---------------- settings ----------------
SEEDS    = 101:110;
CONFIGS  = {'V2V_MPC', 'V2V_YIELD', 'C4'};   % C4 = advisory RSU (frozen); also 'C4_HOLD', 'C4_CONFIRM', 'C4_KF', 'C4_NOFCFS', 'C4_NOYIELD', 'C4_NOECO', 'C4_NOGREEN', 'C4_ORACLE'
DEMANDS  = [0.20, 0.30];    % east-west flow [veh/s, both approaches], constant
                            % 'staged' = the main-study schedule (light/medium/heavy)
ARRIVE_S = 360;             % arrivals during the first 360 s ...
KKMAX    = 1600;            % ... then run until every vehicle has left (at most 800 s)
TAG      = '_v2vy';        % added to the folder name (demand_0.20_yield), so older results stay
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
for d = 1:numel(DEMANDS)
    if ischar(DEMANDS), D = DEMANDS; name = DEMANDS; else, D = DEMANDS(d); name = sprintf('demand_%.2f%s', D, TAG); end
    diagOnce(fullfile(out_folder('diagnosis'), name), name, SEEDS, CONFIGS, D, ARRIVE_S, KKMAX);
    if ischar(DEMANDS), break; end
end

% ======================================================================
function diagOnce(out, name, SEEDS, CONFIGS, DEMAND, ARRIVE_S, KKMAX)
% one diagnosis study (all seeds and configurations) for one demand level
if ~exist(out, 'dir'), mkdir(out); end
fRuns = fullfile(out, 'diag_runs.csv');
fPlan = fullfile(out, 'plan_log.csv');
fVeh  = fullfile(out, 'vehicle_log.csv');
for f = {fRuns, fPlan, fVeh}
    if exist(f{1}, 'file'), delete(f{1}); end
end

PLOG_COLS = {'t', 'app', 'turner_id', 'turner_cav', 'turner_dist', 'turner_v', 'n_turners', ...
    'slot', 'n_slots', 'lo_k', 'usable_alone', 'chosen', 'mb_id', 'mb_cav', 'lo_mb', 'Db', ...
    'ma_id', 'ma_cav', 'lo_ma', 'Da', 'have', 'short', 'shape_ma', 'pull_mb', 'why_ma', 'why_mb', ...
    'dexit_mb', 'dent_k', 'u_mb', 'tclr_k', 'dent_ma', 'u_ma', 'pet', 'turner_moving', ...
    'sd_ma', 'sd_mb', 'v_ma', 'd_ma', 'v_mb', 'd_mb'};
VEH_COLS = {'id', 'app', 'mov', 'cav', 't_arr', 't_exit', 'exited', 'delay', ...
    'idle_gap', 'idle_red', 'idle_other', 'nstops', 'entry_wait'};

abl_env_reset();
if ischar(DEMAND)
    setenv('ABL_SCHED', DEMAND);
else
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(DEMAND));
end
setenv('ABL_TARR_END', num2str(ARRIVE_S));
setenv('ABL_KKMAX', num2str(KKMAX)); setenv('ABL_PLOT', '0'); setenv('ABL_LIVE', '0');
setenv('ABL_NOLOG', '0'); setenv('ABL_CSV', fRuns); setenv('ABL_OUTDIR', out);
setenv('ABL_STUDY', 'diagnosis'); setenv('ABL_POINT', '-');

PLOG = zeros(0, 2 + numel(PLOG_COLS));
VEH = zeros(0, 2 + numel(VEH_COLS));
NY = zeros(0, 2);                                  % [config, yields] per run
NQ = zeros(0, 3);                                  % [config, requests, answered go] per run
t_all = tic;
for s = SEEDS
    setenv('ABL_SEED', num2str(s));
    S = abl_settings();
    for k = 1:numel(CONFIGS)
        try
            cfg = sim_config(CONFIGS{k});
            fprintf('\n===== %s | seed %d =====\n', cfg.label, s);
            R = sim_run(CONFIGS{k}, S, struct('live', false));
            M = metrics_compute(R);
            metrics_write(M, cfg.label, S);
            ny = R.count.yield; if ~isempty(R.est) && isfield(R.est, 'n_yield'), ny = ny + R.est.n_yield; end
            fprintf('[%s] delay %.1f s, RT delay %.1f s, gap wait %.1f s, shaped %d, pulled %d, yields %d\n', ...
                cfg.label, M.delay_all_s, M.delay_rt_s, M.gap_rt_s, M.n_shaped, M.n_pulled, ny);
            NY(end + 1, :) = [k, ny]; %#ok<AGROW>
            nreq = 0; nacc = 0;
            if ~isempty(R.est) && isfield(R.est, 'reqlog') && ~isempty(R.est.reqlog)
                nreq = size(R.est.reqlog, 1); nacc = sum(R.est.reqlog(:, 4) <= 0.25);
                fprintf('[%s] requests %d, answered go %d (%.0f %%), corrections %d\n', cfg.label, ...
                        nreq, nacc, 100 * nacc / nreq, size(R.est.kf, 1));
            end
            NQ(end + 1, :) = [k, nreq, nacc]; %#ok<AGROW>
            if ~isempty(R.est) && isfield(R.est, 'plog') && ~isempty(R.est.plog)
                pl = R.est.plog;
                PLOG = [PLOG; [repmat([s, k], size(pl, 1), 1), pl]]; %#ok<AGROW>
            end
            VEH = [VEH; [repmat([s, k], numel(R.veh), 1), vehRows(R)]]; %#ok<AGROW>
        catch err
            fprintf(2, 'FAILED seed %d %s: %s\n', s, CONFIGS{k}, err.message);
        end
    end
    writeCsv(fPlan, PLOG, PLOG_COLS, CONFIGS);     % saved after every seed
    writeCsv(fVeh, VEH, VEH_COLS, CONFIGS);
    fprintf('##### seed %d done (%.1f min so far) #####\n', s, toc(t_all) / 60);
end
abl_env_reset();

% ---------------- summary ----------------
fid = fopen(fullfile(out, 'summary.txt'), 'w');
pr2(fid, '\nDIAGNOSIS SUMMARY  %s  (%d seeds, arrivals for %d s, then run until empty)\n', name, numel(SEEDS), ARRIVE_S);

% A. the usual metrics
pr2(fid, '\nA. Metrics (mean over seeds)\n');
pr2(fid, '%-12s %10s %10s %10s %8s %8s %8s %8s %8s\n', 'config', 'delay', 'RT delay', 'gap wait', 'shaped', 'pulled', 'yields', 'requests', 'go %');
Tr = readtable(fRuns);
for k = 1:numel(CONFIGS)
    cfgk = sim_config(CONFIGS{k}); lab = cfgk.label;
    q = strcmp(Tr.label, lab);
    qq = NQ(:, 1) == k;
    pr2(fid, '%-12s %10.1f %10.1f %10.1f %8.1f %8.1f %8.1f %8.1f %8.0f\n', lab, mean(Tr.delay_all_s(q)), ...
       mean(Tr.delay_rt_s(q)), mean(Tr.gap_rt_s(q)), mean(Tr.n_shaped(q)), mean(Tr.n_pulled(q)), ...
       mean(NY(NY(:, 1) == k, 2)), mean(NQ(qq, 2)), 100 * sum(NQ(qq, 3)) / max(sum(NQ(qq, 2)), 1));
end

% B. where the delay of finished trips comes from
pr2(fid, '\nB. Finished trips: where the time is lost (mean per vehicle, s)\n');
pr2(fid, '%-12s %6s %8s %8s %8s %8s %8s %10s %10s\n', 'config', 'type', 'n', 'delay', 'gap', ...
   'red', 'other', 'stopGap%', 'delayShare');
vc = @(n) 2 + find(strcmp(VEH_COLS, n));
for k = 1:numel(CONFIGS)
    cfgk = sim_config(CONFIGS{k}); lab = cfgk.label;
    V = VEH(VEH(:, 2) == k & VEH(:, vc('exited')) == 1, :);
    tot = sum(V(:, vc('delay')), 'omitnan');
    for mv = [3, 1]                               % right-turners, straight
        q = V(:, vc('mov')) == mv;
        nm = 'RT'; if mv == 1, nm = 'str'; end
        pr2(fid, '%-12s %6s %8d %8.1f %8.1f %8.1f %8.1f %10.0f %10.2f\n', lab, nm, sum(q), ...
           mean(V(q, vc('delay')), 'omitnan'), mean(V(q, vc('idle_gap'))), ...
           mean(V(q, vc('idle_red'))), mean(V(q, vc('idle_other'))), ...
           100 * mean(V(q, vc('idle_gap')) > 0.5), sum(V(q, vc('delay')), 'omitnan') / max(tot, eps));
    end
    A = VEH(VEH(:, 2) == k, :);
    pr2(fid, '%-12s right-turners finished %d of %d; vehicles still inside or waiting at the end: %d of %d\n', ...
       '', sum(A(:, vc('mov')) == 3 & A(:, vc('exited')) == 1), sum(A(:, vc('mov')) == 3), ...
       sum(A(:, vc('exited')) == 0), size(A, 1));
end

% C. the gaps the planner saw
pc = @(n) 2 + find(strcmp(PLOG_COLS, n));
whyNames = {'can be shaped', 'human', 'within d_cmd', 'queued (slow)', 'past stop line', ...
            'right-turner', 'strict rule'};
for k = 1:numel(CONFIGS)
    P = PLOG(PLOG(:, 2) == k, :);
    if isempty(P), continue; end
    cfgk = sim_config(CONFIGS{k}); lab = cfgk.label;
    pr2(fid, '\nC. %s: the gaps the RSU planner saw (%d rows)\n', lab, size(P, 1));
    g = P(isfinite(P(:, pc('short'))), :);         % slots with a vehicle after them
    sh = g(:, pc('short'));
    pull = g(:, pc('pull_mb')); pull(~isfinite(pull)) = 0;     % slot 1: no vehicle before
    cover = g(:, pc('shape_ma')) + max(pull, 0);
    tooShort = sh > 0;
    pr2(fid, '  candidate gaps already long enough:          %5.1f %%\n', 100 * mean(~tooShort));
    pr2(fid, '  too short, but shaping could cover it:       %5.1f %%\n', 100 * mean(tooShort & cover >= sh));
    pr2(fid, '  too short, shaping cannot cover it:          %5.1f %%\n', 100 * mean(tooShort & cover < sh));
    pr2(fid, '  too short: median shortfall %.1f s, median shaping allowed %.1f s\n', ...
       median(sh(tooShort)), median(cover(tooShort)));
    pr2(fid, '  why the vehicle after a too-short gap cannot be shaped:\n');
    w = g(tooShort, pc('why_ma'));
    for c = 0:6
        if any(w == c), pr2(fid, '     %-16s %5.1f %%\n', whyNames{c + 1}, 100 * mean(w == c)); end
    end
    % the needed gap between two oncoming vehicles and its parts (slots p >= 2)
    b = g(g(:, pc('slot')) >= 2, :);
    if ~isempty(b)
        need = b(:, pc('Db')) + b(:, pc('Da'));
        have = b(:, pc('lo_ma')) - b(:, pc('lo_mb'));
        pr2(fid, '  gap between two oncoming vehicles: needed %.1f s (median), there %.1f s (median)\n', ...
           median(need), median(have));
        pr2(fid, '  parts of the needed gap (mean, s): turner clears %.1f, oncoming leaves %.1f, ' , ...
           mean(b(:, pc('tclr_k'))), mean(b(:, pc('dexit_mb'))));
        pr2(fid, 'turner enters -%.1f, oncoming enters -%.1f, PET 2 x %.1f, uncertainty %.1f + %.1f\n', ...
           mean(b(:, pc('dent_k'))), mean(b(:, pc('dent_ma'))), mean(b(:, pc('pet'))), ...
           mean(b(:, pc('u_mb'))), mean(b(:, pc('u_ma'))));
        pr2(fid, '  turner already moving at its waiting point in %.0f %% of rows\n', ...
           100 * mean(b(:, pc('turner_moving'))));
    end
    % per planning event (one turner at one step): best option
    [~, ~, ev] = unique(P(:, [1, pc('t'), pc('turner_id')]), 'rows');
    nE = max(ev);
    evg = ev(isfinite(P(:, pc('short'))));
    okNow = accumarray(evg, double(sh <= 0), [nE, 1], @max) > 0;
    okShape = accumarray(evg, double(cover >= sh), [nE, 1], @max) > 0;
    pr2(fid, '  planning events %d: a usable gap before the last oncoming vehicle %.1f %%, ' , nE, 100 * mean(okNow));
    pr2(fid, 'one that shaping could create %.1f %%, neither %.1f %%\n', ...
       100 * mean(okShape & ~okNow), 100 * mean(~okShape & ~okNow));
end
fclose(fid);
fprintf('\nResults in %s\n', out);
end

% ======================================================================
function pr2(fid, varargin)
% print to the Command Window and to summary.txt
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

% ======================================================================
function A = vehRows(R)
% one row per vehicle, columns VEH_COLS
G = R.G; C = G.C; v = R.veh; n = numel(v);
A = nan(n, 13);
for k = 1:n
    P = G.P(v(k).p);
    dl = NaN;
    if v(k).exited
        tff = sum(C.DS ./ min(v(k).Vd, P.vcurve));      % as metrics_compute
        dl = v(k).t_exit - v(k).t_arr - tff;
    end
    A(k, :) = [v(k).id, find('EWNS' == v(k).app, 1), find('SLR' == v(k).mov, 1), v(k).isCAV, ...
               v(k).t_arr, v(k).t_exit, v(k).exited, dl, v(k).idle_gap, v(k).idle_red, ...
               v(k).idle_other, v(k).nstops, v(k).t_spawn - v(k).t_arr];
end
end

function writeCsv(f, A, cols, configs)
% matrix [seed, config index, cols...] -> CSV with the configuration name
if isempty(A), return; end
T = array2table(A(:, 3:end), 'VariableNames', cols);
T = addvars(T, A(:, 1), reshape(configs(A(:, 2)), [], 1), 'Before', 1, ...
            'NewVariableNames', {'seed', 'config'});
writetable(T, f);
end
