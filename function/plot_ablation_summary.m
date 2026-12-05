function plot_ablation_summary(csv_path, out_dir)
%PLOT_ABLATION_SUMMARY  Journal figures from the main study (one set per demand point).
%
%   plot_ablation_summary()       % output/2_main_study/ablation_runs.csv -> output/3_figures/
%   plot_ablation_summary(csv_path, out_dir)
%
%   For each demand point P of the study (for example 0.20 and 0.30 veh/s):
%
%   ablation_summary_P.png
%       One panel per metric: delay of all vehicles, of right-turners and of
%       straight vehicles, gap wait of right-turners, fuel per distance and
%       per right-turner, smallest PET, conflicts per run, stops, jerk.
%       Each configuration: one light dot per seed, and the mean with its
%       95% confidence interval (t distribution). Configurations are grouped:
%       baselines | RSU commands | C4 ablations | C4.
%
%   ablation_paired_P.png
%       Paired differences per seed (B minus A, same seed = same traffic)
%       for delay of all vehicles, delay of right-turners and fuel. Dot per
%       seed, mean with 95% CI, dashed line at zero. Left of zero: C4 (or the
%       part being tested) is better. A CI that does not cross zero is a
%       consistent effect across seeds.
%
%   Needs the Statistics and Machine Learning Toolbox (tinv).

if nargin < 1 || isempty(csv_path), csv_path = out_folder('study', 'ablation_runs.csv'); end
if nargin < 2 || isempty(out_dir),  out_dir  = out_folder('figures'); end
if ~exist(csv_path, 'file')
    error('plot_ablation_summary: %s not found. Run run_ablation first.', csv_path);
end

T0 = read_runs(csv_path);   % last row per (point, seed, configuration)
if ismember('study', T0.Properties.VariableNames) && any(T0.study == "ablation")
    T0 = T0(T0.study == "ablation", :);         % only rows written by run_ablation
end
if ~ismember('point', T0.Properties.VariableNames), T0.point = repmat("-", height(T0), 1); end
pts = unique(T0.point, 'stable');
for ip = 1:numel(pts)
    T = T0(T0.point == pts(ip), :);
    tag = char(pts(ip)); if strcmp(tag, '-') || isempty(tag), tag = 'all'; end
    plotPoint(T, out_dir, tag);
end
end

function plotPoint(T, out_dir, tag)
rng(0);   % fixed jitter, so the figure is the same every time it is made

% configurations, in groups (gap in the axis between groups)
grp = { {'C1_human', 'V2V_IDM', 'V2V_MPC', 'V2V_yield', 'C2_idm_rsu', 'C2G_idm_rsu_gpr', ...
         'C3I_mpc_rsu', 'C3_mpc_rsu_gpr'}, ...
        {'C4_hold', 'C4_confirm'}, ...
        {'C4_speed_adv', 'C4_once', 'C4_strict', 'C4_noshape', 'C4_no_unc', 'C4_seq', 'C4_kf'}, ...
        {'C4_eco', 'C4_full', 'C4_no_online', 'C4_no_adv', 'C4_noeco', 'C4_nogreen', 'C4_noyield', 'C4_nofcfs'}, ...
        {'C4_proposed'} };
nmap = containers.Map( ...
    {'C1_human', 'V2V_IDM', 'V2V_MPC', 'V2V_yield', 'C2_idm_rsu', 'C2G_idm_rsu_gpr', 'C3I_mpc_rsu', ...
     'C3_mpc_rsu_gpr', 'C4_hold', 'C4_confirm', 'C4_speed_adv', 'C4_once', 'C4_strict', 'C4_no_unc', ...
     'C4_no_online', 'C4_noyield', 'C4_noeco', 'C4_nogreen', 'C4_nofcfs', 'C4_seq', 'C4_no_adv', ...
     'C4_kf', 'C4_full', 'C4_eco', 'C4_noshape', 'C4_proposed'}, ...
    {'C1 human', 'V2V-IDM', 'V2V-MPC', 'V2V-yield', 'C2 [5]', 'C2G', 'C3I', 'C3 SICE', ...
     'C4-hold', 'C4-confirm', '-arrival time', '-replanning', '-shaping', '-uncertainty', ...
     'full -online', 'full -yield', 'full -eco', 'full -green', 'full -FCFS', '-joint', 'full -pull', '+Kalman', 'C4 full', 'C4 +eco mode', '-slowing', 'C4'});
have = cellstr(unique(T.label));
cfg = {}; xpos = []; x = 0; bounds = [];
for g = 1:numel(grp)
    c = grp{g}(ismember(grp{g}, have));
    if isempty(c), continue; end
    if ~isempty(cfg), x = x + 0.8; bounds(end+1) = x; x = x + 0.2; end %#ok<AGROW>
    for i = 1:numel(c), x = x + 1; cfg{end+1} = c{i}; xpos(end+1) = x; end %#ok<AGROW>
end
names = cellfun(@(c) nmap(c), cfg, 'UniformOutput', false);

col_dot  = [0.72 0.72 0.72];
col_mean = [0.10 0.10 0.10];
col_prop = [0.80 0.25 0.10];    % proposed configuration C4
fs = 11;
n_seeds = numel(unique(T.seed));

% ---------------- Figure 1: per-configuration summary ----------------
mets   = {'delay_all_s', 'delay_rt_s', 'delay_str_s', 'gap_rt_s', 'fuel_L100km', ...
          'fuel_rt_mL', 'pet_min_s', 'n_conflict', 'stops_per_veh', 'jerk_rms'};
labels = {'Mean delay, all vehicles [s]', 'Mean delay, right-turners [s]', ...
          'Mean delay, straight [s]', 'Gap wait of right-turners [s]', ...
          'Fuel, all vehicles [L/100 km]', 'Fuel per right-turner [mL]', ...
          'Smallest PET per run [s]', 'Turn conflicts per run (PET < 1.5 s)', ...
          'Stops per vehicle', 'RMS jerk [m/s^3]'};
ok = ismember(mets, T.Properties.VariableNames);
mets = mets(ok); labels = labels(ok);

f1 = figure('Color', 'w', 'Position', [50 50 2200 820]);
tl = tiledlayout(f1, 2, 5, 'TileSpacing', 'compact', 'Padding', 'compact');
for m = 1:numel(mets)
    ax = nexttile(tl); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
    for i = 1:numel(cfg)
        v = T.(mets{m})(T.label == cfg{i});
        v = v(isfinite(v));
        if isempty(v), continue; end
        jit = (rand(size(v)) - 0.5) * 0.30;
        scatter(ax, xpos(i) + jit, v, 12, col_dot, 'filled', 'MarkerFaceAlpha', 0.7);
        [mu, hw] = meanCI(v);
        c = col_mean; if strcmp(cfg{i}, 'C4_proposed'), c = col_prop; end
        errorbar(ax, xpos(i), mu, hw, 'o', 'Color', c, 'MarkerFaceColor', c, ...
                 'MarkerSize', 5, 'LineWidth', 1.5, 'CapSize', 6);
    end
    for b = bounds, xline(ax, b, '-', 'Color', [0.55 0.55 0.55]); end
    if strcmp(mets{m}, 'pet_min_s'), yline(ax, 1.5, '--', 'PET 1.5 s', 'Color', [0.4 0.4 0.4]); end
    xlim(ax, [0.4, max(xpos) + 0.6]);
    set(ax, 'XTick', xpos, 'XTickLabel', names, 'FontSize', fs - 1, 'XTickLabelRotation', 60);
    ylabel(ax, labels{m}, 'FontSize', fs);
end
title(tl, sprintf(['Demand %s veh/s: mean with 95%% CI over %d seeds (gray: one dot per seed). ' ...
      'Groups: baselines | RSU commands | C4 core parts | extras (C4 full) | C4'], tag, n_seeds), 'FontSize', fs + 1);
exportgraphics(f1, fullfile(out_dir, sprintf('ablation_summary_%s.png', tag)), 'Resolution', 300);
close(f1);

% ---------------- Figure 2: paired differences ----------------
cmp = { 'C1_human',        'C4_proposed',  'C4 vs human drivers (C1)';
        'C2_idm_rsu',      'C4_proposed',  'C4 vs method of [5] (C2)';
        'C3_mpc_rsu_gpr',  'C4_proposed',  'C4 vs SICE method (C3)';
        'V2V_MPC',         'C4_proposed',  'C4 vs V2V-MPC (no RSU)';
        'V2V_yield',       'C4_proposed',  'C4 vs V2V-yield (no RSU)';
        'C4_hold',         'C4_proposed',  'Advise vs command: hold';
        'C4_confirm',      'C4_proposed',  'Advise vs command: confirm';
        'C4_speed_adv',    'C4_proposed',  'Arrival time vs speed advice';
        'C4_once',         'C4_proposed',  'Replanning every 0.5 s';
        'C4_strict',       'C4_proposed',  'Commit + slow (strict)';
        'C4_noshape',      'C4_proposed',  'Slowing beyond natural';
        'C4_no_unc',       'C4_proposed',  'Uncertainty margins';
        'C4_seq',          'C4_proposed',  'Joint vs successive slots';
        'C4_eco',          'C4_proposed',  'Eco mode in light traffic';
        'C4_full',         'C4_proposed',  'C4 vs C4 with all extras';
        'C4_no_online',    'C4_full',      'Extra: online learning';
        'C4_no_adv',       'C4_full',      'Extra: pulling forward';
        'C4_noeco',        'C4_full',      'Extra: eco arrival';
        'C4_nogreen',      'C4_full',      'Extra: green rule';
        'C4_noyield',      'C4_full',      'Extra: courtesy yield';
        'C4_nofcfs',       'C4_full',      'Extra: FCFS in a lane' };
cmp = cmp(ismember(cmp(:,1), have) & ismember(cmp(:,2), have), :);
pm  = {'delay_all_s', 'delay_rt_s', 'fuel_L100km'};
pl  = {'\Delta delay, all vehicles [s]', '\Delta delay, right-turners [s]', '\Delta fuel [L/100 km]'};
nC = size(cmp, 1);

f2 = figure('Color', 'w', 'Position', [50 50 1700 120 + 38 * nC]);
tl2 = tiledlayout(f2, 1, numel(pm), 'TileSpacing', 'compact', 'Padding', 'compact');
for m = 1:numel(pm)
    ax = nexttile(tl2); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
    for c = 1:nC
        y = nC + 1 - c;    % first comparison on top
        A = T(T.label == cmp{c,1}, :); B = T(T.label == cmp{c,2}, :);
        [~, iA, iB] = intersect(A.seed, B.seed);
        d = B.(pm{m})(iB) - A.(pm{m})(iA);
        d = d(isfinite(d));
        if isempty(d), continue; end
        jit = (rand(size(d)) - 0.5) * 0.30;
        scatter(ax, d, y + jit, 12, col_dot, 'filled', 'MarkerFaceAlpha', 0.7);
        [mu, hw] = meanCI(d);
        cc = col_mean; if mu + hw < 0, cc = col_prop; end    % consistent gain: colored
        errorbar(ax, mu, y, hw, 'horizontal', 'o', 'Color', cc, 'MarkerFaceColor', cc, ...
                 'MarkerSize', 5, 'LineWidth', 1.5, 'CapSize', 6);
    end
    xline(ax, 0, '--', 'Color', [0.4 0.4 0.4]);
    for yb = nC + 1 - [5.5 7.5 13.5 15.5], yline(ax, yb, '-', 'Color', [0.55 0.55 0.55]); end
    ylim(ax, [0.4, nC + 0.6]);
    set(ax, 'YTick', 1:nC, 'FontSize', fs);
    if m == 1, set(ax, 'YTickLabel', flip(cmp(:,3))); else, set(ax, 'YTickLabel', []); end
    xlabel(ax, pl{m}, 'FontSize', fs);
end
title(tl2, sprintf(['Demand %s veh/s, paired differences (C4 minus other; extras: C4 full minus C4 full without it) over %d seeds, ' ...
      'mean with 95%% CI (red: CI fully below zero)'], tag, n_seeds), 'FontSize', fs + 1);
exportgraphics(f2, fullfile(out_dir, sprintf('ablation_paired_%s.png', tag)), 'Resolution', 300);
close(f2);

fprintf('[plot_ablation_summary] wrote ablation_summary_%s.png and ablation_paired_%s.png to %s\n', ...
        tag, tag, out_dir);
end

function [mu, hw] = meanCI(x)
mu = mean(x);
n  = numel(x);
if n > 1
    hw = tinv(0.975, n - 1) * std(x) / sqrt(n);
else
    hw = 0;
end
end
