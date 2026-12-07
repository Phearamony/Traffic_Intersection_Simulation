function plot_sweeps(out_dir)
%PLOT_SWEEPS  Figures and tables of the stress tests (run_sweeps.m).
%
%   plot_sweeps()            % reads and writes output/5_stress_tests/
%   plot_sweeps(out_dir)
%
%   For every study found in sweep_runs.csv:
%     sweep_<study>.png      8 panels against the swept setting: fuel per
%                            right-turner and per straight vehicle, gap wait,
%                            right-turn completion, mean delay, throughput,
%                            blocked arrivals, turn conflicts.
%                            Line per configuration: mean over seeds with
%                            95% CI; dashed line = reference configuration
%                            (C1 where the setting does not apply to it).
%   For studies with the estimator comparison (sweep_estimator.csv):
%     sweep_<study>_estimator.png   RMSE and mean absolute error of each
%                                   estimator on the common sample set.
%   Tables
%     sweep_stats.csv        study, point, label, metric, n, mean, std, ci95
%     sweep_limits.csv       for every study and configuration, the first
%                            point where each failure criterion is met:
%                              completion   mean right-turn completion falls below
%                                           80% of its value at the base point
%                                           (first point; 'nominal' for drivers)
%                              gap          mean gap wait > 120 s (one cycle)
%                              spillback    mean blocked arrivals >= 1 per run
%                              conflicts    mean number of turns with PET < 1.5 s
%                                           is at least 1 per run
%                            NaN = never met in the swept range.

if nargin < 1 || isempty(out_dir), out_dir = out_folder('sweeps'); end
runs_csv = fullfile(out_dir, 'sweep_runs.csv');
est_csv  = fullfile(out_dir, 'sweep_estimator.csv');
if ~exist(runs_csv, 'file')
    warning('plot_sweeps: %s not found.', runs_csv); return;
end
T = read_runs(runs_csv);
D = sweep_definitions();
E = [];
if exist(est_csv, 'file'), E = read_runs(est_csv); end

order  = {'C1_human', 'V2V_IDM', 'V2V_MPC', 'V2V_yield', 'C2_idm_rsu', 'C2G_idm_rsu_gpr', 'C3I_mpc_rsu', ...
          'C3_mpc_rsu_gpr', 'C4_confirm', 'C4_hold', 'C4_full', 'C4_strict', 'C4_seq', 'C4_eco', 'C4_proposed'};
short  = {'C1 human', 'V2V-IDM', 'V2V-MPC (no RSU)', 'V2V-yield', 'C2 [5]', 'C2G', 'C3I', 'C3 SICE', ...
          'C4-confirm (RSU commands)', 'C4-hold', 'C4 full', 'C4 (strict)', 'C4 (seq)', 'C4 + eco mode', 'C4 (RSU advises)'};
colors = [0.55 0.55 0.55; 0.55 0.35 0.65; 0.10 0.10 0.10; 0.10 0.65 0.65; 0.20 0.45 0.80; 0.35 0.70 0.35; ...
          0.90 0.60 0.10; 0.20 0.45 0.85; 0.85 0.60 0.10; 0.65 0.45 0.20; 0.95 0.55 0.45; 0.40 0.40 0.75; ...
          0.60 0.45 0.20; 0.35 0.65 0.30; 0.80 0.20 0.10];
markers = {'s', 'v', '^', '<', 'o', 'd', 'p', 'd', 'v', 'h', '>', 'x', '+', 's', 'o'};

mets  = {'delay_all_s', 'delay_rt_s', 'delay_str_s', 'gap_rt_s', 'fuel_L100km', 'fuel_rt_mL', ...
         'n_unfinished', 'n_conflict'};   % n_overlap, body_gap_min_m: sweep_stats.csv only
mlab  = {'Mean delay, all vehicles [s]', 'Mean delay, right-turners [s]', 'Mean delay, straight [s]', ...
         'Gap wait of right-turners [s]', 'Fuel, all vehicles [L/100 km]', 'Fuel per right-turner [mL]', ...
         'Vehicles not finished [veh]', 'Turn conflicts per run (PET < 1.5 s)'};
mscale = [1 1 1 1 1 1 1 1];

statRows = {}; limRows = {};
studies = unique(T.study, 'stable');
for si = 1:numel(studies)
    st = char(studies(si));
    if ~isfield(D, st), continue; end
    d = D.(st);
    vals = d.values; isCat = iscell(vals);
    if isCat, ptxt = vals; xs = 1:numel(vals); else, ptxt = arrayfun(@(v) sprintf('%g', v), vals, 'UniformOutput', false); xs = vals * d.xscale; end
    Ts = T(T.study == st, :);
    labs = intersect(order, cellstr(unique(Ts.label(Ts.point ~= "ref"))), 'stable');
    refl = intersect(order, cellstr(unique(Ts.label(Ts.point == "ref"))), 'stable');

    f = figure('Color', 'w', 'Position', [60 60 1500 700]);
    tl = tiledlayout(f, 2, 4, 'TileSpacing', 'compact', 'Padding', 'compact');
    % safety numbers without a panel: only in sweep_stats.csv
    for xm = {'n_overlap', 'body_gap_min_m', 'n_collision'}
        if ~ismember(xm{1}, Ts.Properties.VariableNames), continue; end
        for lab = unique([labs(:); refl(:)], 'stable')'
            for p = [ptxt(:)', {'ref'}]
                x = Ts.(xm{1})(Ts.label == lab{1} & Ts.point == p{1}); x = x(isfinite(x));
                if isempty(x), continue; end
                [mu0, hw0, nn0] = meanCI(x);
                statRows(end+1, :) = {st, p{1}, lab{1}, xm{1}, nn0, mu0, std(x), hw0}; %#ok<AGROW>
            end
        end
    end
    for m = 1:numel(mets)
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
        hs = gobjects(0); hn = {};
        for li = 1:numel(labs)
            lab = labs{li}; ci = find(strcmp(order, lab));
            mu = nan(size(xs)); hw = nan(size(xs)); nn = zeros(size(xs));
            for p = 1:numel(ptxt)
                x = mscale(m) * Ts.(mets{m})(Ts.label == lab & Ts.point == ptxt{p});
                x = x(isfinite(x));
                [mu(p), hw(p), nn(p)] = meanCI(x);
                statRows(end+1, :) = {st, ptxt{p}, lab, mets{m}, nn(p), mu(p), std(x), hw(p)}; %#ok<AGROW>
            end
            h = errorbar(ax, xs, mu, hw, ['-' markers{ci}], 'Color', colors(ci,:), ...
                         'MarkerFaceColor', colors(ci,:), 'MarkerSize', 5, 'LineWidth', 1.4, 'CapSize', 5);
            hs(end+1) = h; hn{end+1} = short{ci}; %#ok<AGROW>
        end
        for li = 1:numel(refl)
            lab = refl{li}; ci = find(strcmp(order, lab));
            x = mscale(m) * Ts.(mets{m})(Ts.label == lab & Ts.point == "ref");
            x = x(isfinite(x));
            [mu, hw, nn] = meanCI(x);
            statRows(end+1, :) = {st, 'ref', lab, mets{m}, nn, mu, std(x), hw}; %#ok<AGROW>
            if isfinite(mu)
                h = yline(ax, mu, '--', 'Color', colors(ci,:), 'LineWidth', 1.2);
                hs(end+1) = h; hn{end+1} = [short{ci} ' (reference)']; %#ok<AGROW>
            end
        end
        ylabel(ax, mlab{m});
        if isCat, set(ax, 'XTick', xs, 'XTickLabel', ptxt); xlim(ax, [0.5 numel(xs) + 0.5]); end
        if m > 4, xlabel(ax, d.xlabel); end
        if m == 1 && ~isempty(hs), legend(ax, hs, hn, 'Location', 'best', 'FontSize', 8); end
    end
    title(tl, sprintf('Study "%s": mean over seeds with 95%% CI', st), 'Interpreter', 'none');
    exportgraphics(f, fullfile(out_dir, ['sweep_' st '.png']), 'Resolution', 300);
    close(f);

    % ---- paired differences: C4 minus each other configuration, per seed ----
    % The curves above share one large spread between seeds (some traffic is
    % simply heavier), so differences of a few seconds hide inside the CIs.
    % Paired over the same seed, that spread cancels; this is the figure to
    % read for "is C4 better here?". Filled marker: CI fully below zero.
    if any(strcmp(labs, 'C4_proposed'))
        others = [reshape(setdiff(labs, {'C4_proposed'}, 'stable'), 1, []), reshape(refl, 1, [])];
        pm = {'delay_all_s', 'delay_rt_s', 'fuel_L100km'};
        pl = {'C4 minus other: delay, all vehicles [s]', 'C4 minus other: delay, right-turners [s]', ...
              'C4 minus other: fuel [L/100 km]'};
        fp = figure('Color', 'w', 'Position', [60 60 1500 430]);
        tp = tiledlayout(fp, 1, numel(pm), 'TileSpacing', 'compact', 'Padding', 'compact');
        for m = 1:numel(pm)
            ax = nexttile(tp); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
            hs = gobjects(0); hn = {};
            for oi = 1:numel(others)
                lab = others{oi}; ci = find(strcmp(order, lab)); isRef = any(strcmp(refl, lab));
                mu = nan(size(xs)); hw = nan(size(xs));
                for p = 1:numel(ptxt)
                    A = Ts(Ts.label == "C4_proposed" & Ts.point == ptxt{p}, :);
                    if isRef, B = Ts(Ts.label == lab & Ts.point == "ref", :);
                    else,     B = Ts(Ts.label == lab & Ts.point == ptxt{p}, :); end
                    [~, ia, ib2] = intersect(A.seed, B.seed);
                    dd = A.(pm{m})(ia) - B.(pm{m})(ib2);
                    [mu(p), hw(p)] = meanCI(dd(isfinite(dd)));
                end
                off = (oi - (numel(others) + 1) / 2) * 0.012 * (max(xs) - min(xs) + 1);   % small shift so bars do not overlap
                h = errorbar(ax, xs + off, mu, hw, ['-' markers{ci}], 'Color', colors(ci,:), ...
                             'MarkerFaceColor', 'w', 'MarkerSize', 6, 'LineWidth', 1.4, 'CapSize', 5);
                sig = mu + hw < 0;
                plot(ax, xs(sig) + off, mu(sig), markers{ci}, 'Color', colors(ci,:), ...
                     'MarkerFaceColor', colors(ci,:), 'MarkerSize', 6, 'HandleVisibility', 'off');
                hs(end+1) = h; %#ok<AGROW>
                nm = short{ci}; if isRef, nm = [nm ' (at default)']; end
                hn{end+1} = ['vs ' nm]; %#ok<AGROW>
            end
            yline(ax, 0, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 1);
            ylabel(ax, pl{m}); xlabel(ax, d.xlabel);
            if isCat, set(ax, 'XTick', xs, 'XTickLabel', ptxt); xlim(ax, [0.5 numel(xs) + 0.5]); end
            if m == 1, legend(ax, hs, hn, 'Location', 'southwest', 'FontSize', 8); end
        end
        title(tp, sprintf(['Study "%s": C4 minus each other configuration, paired over the same seeds, ' ...
              'mean with 95%% CI. Below zero = C4 better; filled = consistently better.'], st));
        exportgraphics(fp, fullfile(out_dir, ['sweep_' st '_paired.png']), 'Resolution', 300);
        close(fp);
    end

    % ---- failure limits ----
    % first point where: delay doubles from the base point, gap wait above
    % 120 s, vehicles left unfinished, conflicts appear (mean per run >= 1)
    ib = 1; if isCat && any(strcmp(ptxt, 'nominal')), ib = find(strcmp(ptxt, 'nominal'), 1); end
    for li = 1:numel(labs)
        lab = labs{li};
        crit = nan(1, 4);
        d0 = mean(Ts.delay_all_s(Ts.label == lab & Ts.point == ptxt{ib}), 'omitnan');
        for p = 1:numel(ptxt)
            sel = Ts.label == lab & Ts.point == ptxt{p};
            md = mean(Ts.delay_all_s(sel), 'omitnan');
            mg = mean(Ts.gap_rt_s(sel), 'omitnan');
            mu_ = mean(Ts.n_unfinished(sel), 'omitnan');
            mk = mean(Ts.n_conflict(sel), 'omitnan');
            hit = [md > 2 * d0, mg > 120, mu_ >= 1, mk >= 1];
            for c = 1:4
                if hit(c) && isnan(crit(c)), crit(c) = p; end
            end
        end
        pv = cell(1, 4);
        for c = 1:4
            if isnan(crit(c)), pv{c} = 'never'; else, pv{c} = ptxt{crit(c)}; end
        end
        limRows(end+1, :) = {st, lab, pv{1}, pv{2}, pv{3}, pv{4}}; %#ok<AGROW>
    end

    % ---- estimator accuracy ----
    if d.est && ~isempty(E)
        Es = E(E.study == st, :);
        if ~isempty(Es)
            f2 = figure('Color', 'w', 'Position', [60 60 1000 380]);
            tl2 = tiledlayout(f2, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
            names = {'idm', 'phys', 'gpr', 'pigpr', 'pigpr_on'};
            nlab = {'IDM forward sim.', 'Physics', 'GPR', 'PI-GPR', 'PI-GPR online'};
            ecol = [0.20 0.45 0.80; 0.55 0.55 0.55; 0.35 0.70 0.35; 0.90 0.50 0.10; 0.80 0.20 0.10];
            panels = {{'rmse_s', 'common', 'RMSE on common queries [s]'}, {'mae_s', 'common', 'Mean absolute error [s]'}};
            for pp = 1:2
                ax = nexttile(tl2); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
                hs = gobjects(0);
                for j = 1:numel(names)
                    mu = nan(size(xs)); hw = nan(size(xs));
                    for p = 1:numel(ptxt)
                        x = Es.(panels{pp}{1})(Es.estimator == names{j} & Es.set == panels{pp}{2} & Es.point == ptxt{p});
                        [mu(p), hw(p)] = meanCI(x(isfinite(x)));
                    end
                    hs(j) = errorbar(ax, xs, mu, hw, '-o', 'Color', ecol(j,:), 'MarkerFaceColor', ecol(j,:), ...
                                     'MarkerSize', 5, 'LineWidth', 1.4, 'CapSize', 5); %#ok<AGROW>
                end
                ylabel(ax, panels{pp}{3}); xlabel(ax, d.xlabel);
                if isCat, set(ax, 'XTick', xs, 'XTickLabel', ptxt); xlim(ax, [0.5 numel(xs) + 0.5]); end
                if pp == 1, legend(ax, hs, nlab, 'Location', 'best'); end
            end
            title(tl2, sprintf('Arrival-time estimators, study "%s"', st), 'Interpreter', 'none');
            exportgraphics(f2, fullfile(out_dir, ['sweep_' st '_estimator.png']), 'Resolution', 300);
            close(f2);
        end
    end
end

if ~isempty(statRows)
    writetable(cell2table(statRows, 'VariableNames', {'study', 'point', 'label', 'metric', 'n', 'mean', 'std', 'ci95'}), ...
               fullfile(out_dir, 'sweep_stats.csv'));
end
if ~isempty(limRows)
    L = cell2table(limRows, 'VariableNames', {'study', 'label', 'delay_doubles', ...
                   'gap_above_120s', 'unfinished', 'conflicts'});
    writetable(L, fullfile(out_dir, 'sweep_limits.csv'));
    disp(L);
end
fprintf('[plot_sweeps] figures and tables written to %s\n', out_dir);
end

function [mu, hw, n] = meanCI(x)
n = numel(x);
if n == 0, mu = NaN; hw = NaN; return; end
mu = mean(x);
if n > 1, hw = tinv(0.975, n - 1) * std(x) / sqrt(n); else, hw = 0; end
end
