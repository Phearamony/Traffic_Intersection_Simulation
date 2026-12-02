%% MAIN_COMPARE  Why does one configuration lose to another on one seed? (press F5)
%
% Runs two configurations on exactly the same traffic (same seed, so the
% same vehicles with the same ids) and shows where the difference comes from:
%   1. totals of both runs
%   2. the vehicles that lose the most time in CFG_A compared with CFG_B,
%      with where they stood still (gap wait, red, queue)
%   3. right-turners held by their RSU go time while their own gap check
%      would already have let them go (CFG_A only, if it uses the RSU)
%   4. a figure: vehicles inside the network over time for both runs, and
%      the extra delay of CFG_A building up; the worst window is marked
%   5. optionally, both runs as animation up to the end of that window
%      (watch the window title for the time), and the turners' gap checks
%      printed inside the window
% Writes output/7_compare/compare_<A>_vs_<B>_seed<seed>.png and .csv.

clear; close all;

% ---------------- settings ----------------
CFG_A    = 'C4';         % the one that loses
CFG_B    = 'V2V_MPC';    % the one it loses to
SEED     = 109;
DEMAND   = 0.30;         % east-west flow [veh/s]; or 'staged'
ARRIVE_S = 360;          % arrivals during the first 360 s, then run until empty
KKMAX    = 1600;         % at most 800 s
ANIMATE  = true;         % play both runs up to the end of the worst window
DEBUG    = true;         % print the turners' gap checks of CFG_A inside the window
VIEW     = 60;           % half-width of the animation view [m]
WINDOW   = [];           % [t0 t1] to look at instead of the worst window, e.g. [195 265]
% ------------------------------------------

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
set(groot, 'DefaultFigureVisible', 'on');      % in case an earlier script left figures hidden
out = fullfile(root, 'output', '7_compare');
if ~exist(out, 'dir'), mkdir(out); end

abl_env_reset();
env = {'ABL_SEED', num2str(SEED), 'ABL_TARR_END', num2str(ARRIVE_S), 'ABL_KKMAX', num2str(KKMAX), ...
       'ABL_PLOT', '0', 'ABL_LIVE', '0', 'ABL_NOLOG', '1'};
if ischar(DEMAND), env = [env, {'ABL_SCHED', DEMAND}];
else, env = [env, {'ABL_SCHED', 'const', 'ABL_DEMAND', num2str(DEMAND)}]; end
for i = 1:2:numel(env), setenv(env{i}, env{i+1}); end
S = abl_settings();
cA = sim_config(CFG_A); cB = sim_config(CFG_B);
fprintf('\nRunning %s and %s on seed %d ...\n', cA.label, cB.label, SEED);
RA = sim_run(CFG_A, S, struct('live', false));
RB = sim_run(CFG_B, S, struct('live', false));
A = vehTable(RA); B = vehTable(RB);

% ---- 1. totals ----
fprintf('\n1. Totals (finished trips)\n');
fprintf('%-14s %8s %10s %10s %10s %10s\n', 'config', 'trips', 'delay [s]', 'RT delay', 'str delay', 'end [s]');
for X = {{cA.label, A, RA}, {cB.label, B, RB}}
    x = X{1}; T = x{2}; d = T.exited == 1;
    fprintf('%-14s %8d %10.1f %10.1f %10.1f %10.0f\n', x{1}, sum(d), mean(T.delay(d), 'omitnan'), ...
        mean(T.delay(d & T.mov == 3), 'omitnan'), mean(T.delay(d & T.mov == 1), 'omitnan'), x{3}.t_end);
end

% ---- 2. the vehicles that lose most ----
[~, ia, ib] = intersect(A.id, B.id);
D = A(ia, :); Bm = B(ib, :);
D.delayB = Bm.delay; D.gapB = Bm.idle_gap; D.redB = Bm.idle_red; D.otherB = Bm.idle_other; D.exitB = Bm.t_exit;
D.extra = D.delay - D.delayB;
D = sortrows(D, 'extra', 'descend', 'MissingPlacement', 'last');
movs = 'SLR'; apps = 'EWNS';
fprintf('\n2. Vehicles that lose most in %s vs %s (extra delay; idle time split gap / red / other)\n', cA.label, cB.label);
fprintf('%5s %4s %4s %4s %7s %8s | %7s %5s %5s %5s | %7s %5s %5s %5s\n', 'id', 'app', 'mov', 'CAV', 't_arr', 'extra', ...
        'delayA', 'gap', 'red', 'oth', 'delayB', 'gap', 'red', 'oth');
for r = 1:min(15, height(D))
    fprintf('%5d %4s %4s %4d %7.1f %8.1f | %7.1f %5.1f %5.1f %5.1f | %7.1f %5.1f %5.1f %5.1f\n', D.id(r), ...
        apps(D.app(r)), movs(D.mov(r)), D.cav(r), D.t_arr(r), D.extra(r), D.delay(r), D.idle_gap(r), ...
        D.idle_red(r), D.idle_other(r), D.delayB(r), D.gapB(r), D.redB(r), D.otherB(r));
end
fprintf('Sum of extra delay: %.0f veh-s (%.0f from the 15 above). Vehicles that lose > 10 s: %d, gain > 10 s: %d\n', ...
    sum(D.extra, 'omitnan'), sum(D.extra(1:min(15, height(D))), 'omitnan'), sum(D.extra > 10), sum(D.extra < -10));

% ---- 3. turners held by their go time ----
if isfield(RA, 'held_go') && ~isempty(RA.held_go)
    H = sortrows(RA.held_go, -2);
    fprintf('\n3. %s: right-turners held by their RSU go time although their own gap check said go\n', cA.label);
    fprintf('   %d turners, %.0f s in total. Largest:\n', size(H, 1), sum(H(:, 2)));
    for r = 1:min(8, size(H, 1))
        fprintf('   turner %d: held %.1f s (from t = %.1f s)\n', H(r, 1), H(r, 2), H(r, 3));
    end
else
    fprintf('\n3. %s: no turner was held by a go time while it had a gap\n', cA.label);
end

% ---- 4. vehicles in the network over time ----
tt = 0:1:max([RA.t_end, RB.t_end]);
nA = arrayfun(@(x) sum(A.t_arr <= x & ~(A.exited == 1 & A.t_exit <= x)), tt);
nB = arrayfun(@(x) sum(B.t_arr <= x & ~(B.exited == 1 & B.t_exit <= x)), tt);
cum = cumsum(nA - nB);                  % extra vehicle-seconds of CFG_A up to t
gap = nA - nB;
[~, kmax] = max(movmean(gap, 31));      % worst 30 s window
w0 = max(0, tt(kmax) - 30); w1 = tt(kmax) + 30;
if ~isempty(WINDOW), w0 = WINDOW(1); w1 = WINDOW(2); end
fprintf('\n4. Worst window: t = %.0f to %.0f s (up to %d more vehicles inside the network in %s)\n', ...
        w0, w1, max(gap), cA.label);
fig = figure('Color', 'w', 'Position', [100 100 900 600]);
subplot(2, 1, 1); hold on; box on; grid on;
patch([w0 w1 w1 w0], [0 0 1 1] * max([nA nB]) * 1.1, [1 0.93 0.8], 'EdgeColor', 'none');
plot(tt, nA, 'LineWidth', 1.6, 'Color', [0.06 0.48 0.42]); plot(tt, nB, 'LineWidth', 1.6, 'Color', [0.76 0.25 0.16]);
ylabel('vehicles in network'); legend({'worst window', cA.label, cB.label}, 'Location', 'northwest', 'Interpreter', 'none');
title(sprintf('Seed %d, demand %s', SEED, num2str(DEMAND)));
subplot(2, 1, 2); hold on; box on; grid on;
plot(tt, cum, 'k', 'LineWidth', 1.6);
xlabel('time [s]'); ylabel(sprintf('extra veh-s of %s', cA.label), 'Interpreter', 'none');
tag = sprintf('compare_%s_vs_%s_seed%d', cA.label, cB.label, SEED);
exportgraphics(fig, fullfile(out, [tag '.png']), 'Resolution', 150);
writetable(D, fullfile(out, [tag '.csv']));
fprintf('Saved %s.png and .csv in %s\n', tag, out);

% ---- 5. animation and gap checks in the window ----
abl_env_reset();
if DEBUG
    fprintf('\n5. %s: turners whose gap check failed inside the window (who blocked them):\n', cA.label);
    for i = 1:2:numel(env), setenv(env{i}, env{i+1}); end
    setenv('ABL_KKMAX', num2str(ceil(w1 / 0.5)));
    sim_run(CFG_A, abl_settings(), struct('live', false, 'debug_turn', [w0 w1]));
    abl_env_reset();
end
if ANIMATE
    fprintf('\nAnimation of both runs up to t = %.0f s; the worst window is %.0f to %.0f s (time in the window title).\n', w1, w0, w1);
    extra = [env(3:4), {'ABL_KKMAX', num2str(ceil(w1 / 0.5)), 'VIEW', VIEW}, env(13:end)];
    for X = {CFG_A, CFG_B}
        try
            watch_main(X{1}, SEED, extra{:});
        catch err
            fprintf(2, '%s stopped: %s\n', X{1}, err.message);
        end
        close all;
    end
end

% ======================================================================
function T = vehTable(R)
% one row per vehicle: id, app (1 E 2 W 3 N 4 S), mov (1 S 2 L 3 R), cav,
% t_arr, t_exit, exited, delay, idle_gap, idle_red, idle_other
G = R.G; C = G.C; v = R.veh; n = numel(v);
A = nan(n, 11);
for k = 1:n
    P = G.P(v(k).p); dl = NaN;
    if v(k).exited
        dl = v(k).t_exit - v(k).t_arr - sum(C.DS ./ min(v(k).Vd, P.vcurve));
    end
    A(k, :) = [v(k).id, find('EWNS' == v(k).app, 1), find('SLR' == v(k).mov, 1), v(k).isCAV, ...
               v(k).t_arr, v(k).t_exit, v(k).exited, dl, v(k).idle_gap, v(k).idle_red, v(k).idle_other];
end
T = array2table(A, 'VariableNames', {'id', 'app', 'mov', 'cav', 't_arr', 't_exit', 'exited', 'delay', ...
                                     'idle_gap', 'idle_red', 'idle_other'});
end
