% MAIN_TRAIN_STABILITY  Train the estimator until it gives consistent results.  (F5)
%
% Why: retraining PI-GPR on almost the same data (test RMSE 3.41 -> 3.44 s)
% changed C3 and C4 by up to 17 s on single seeds, while C1 and V2V-MPC
% (no estimator) did not move. The sparse GP fits its hyperparameters on a
% random subset of only 1,000 samples and uses 400 random inducing points,
% so a different subset gives a different model. A model is "consistent"
% when the subset no longer matters.
%
% Part A (minutes, no simulation): for each GP size below, train 3 models
% that differ only in the random subsets (fit seeds 1, 2, 3) on the same
% data, and measure how much their predictions disagree on the test seeds.
% Rule, fixed before looking at any delay: pick the smallest size whose
% models disagree by at most 0.5 s (mean) and 0.3 s (uncertainty), RMS
% over the test samples, without being less accurate than the current size.
%
% Part B (about 3 h): run C3 and C4 on seeds 101-110 at 0.30 veh/s with
% each of the 3 models, for the current size and the chosen size. The
% chosen size is consistent if the 3 models give mean delays within 1.5 s
% of each other. V2V-MPC is taken from the main study (it uses no model).
%
% Output: output/8_estimator_stability/ (stability_models.csv,
% stability_runs.csv, the model files). Resumes if stopped. Does not touch
% output/1_training/estimators.mat.
clear; close all;
SIZES   = [400 1000; 1000 3000; 2000 6000];   % [inducing points, hyperparameter subset]; row 1 = current
FITSEED = 1:3;
RUN_SIM = true;                % Part B
SEEDS   = 101:110;
DEMAND  = 0.30;
CONFIGS = {'C3', 'C4'};
TOL_MEAN = 0.5; TOL_SD = 0.3; TOL_RUN = 1.5;   % [s] the rules above

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
od = out_folder('stability');
tr = load(fullfile(out_folder('training'), 'estimators.mat'));   % reuse its physics parameters
base = struct('reuse', true, 'quiet', true, 'theta', tr.theta);

% ---------- Part A: model disagreement ----------
mf = fullfile(od, 'stability_models.csv');
fid = fopen(mf, 'w');
fprintf(fid, 'm,n_opt,fit_seed,test_rmse_pigpr,test_cov90_pigpr,test_rmse_gpr,test_cov90_gpr\n');
nS = size(SIZES, 1); dis = zeros(nS, 3); acc = zeros(nS, 1); chosen = 0;
for i = 1:nS
    mu = []; sd = [];
    for k = FITSEED
        f = base; f.m = SIZES(i, 1); f.n_opt = SIZES(i, 2); f.seed = k;
        f.outfile = fullfile(od, sprintf('est_m%d_s%d.mat', SIZES(i, 1), k));
        fprintf('[stability] size %d/%d, fit seed %d ...\n', SIZES(i, :), k);
        info = train_estimators(1:20, 4, 720, f);
        r = info.metrics.test_pigpr; g = info.metrics.test_gpr;
        fprintf(fid, '%d,%d,%d,%.3f,%.1f,%.3f,%.1f\n', SIZES(i, :), k, r.rmse, r.cov90, g.rmse, g.cov90);
        mu = [mu, info.test_mean_pigpr(:)]; sd = [sd, info.test_sd_pigpr(:)]; %#ok<AGROW>
        acc(i) = acc(i) + r.rmse / numel(FITSEED);
    end
    dm = 0; ds = 0;
    for a = 1:size(mu, 2)
        for b = a + 1:size(mu, 2)
            dm = max(dm, sqrt(mean((mu(:, a) - mu(:, b)).^2)));
            ds = max(ds, sqrt(mean((sd(:, a) - sd(:, b)).^2)));
        end
    end
    dis(i, :) = [dm, ds, acc(i)];
    if ~chosen && dm <= TOL_MEAN && ds <= TOL_SD && acc(i) <= acc(1) + 0.05, chosen = i; end
end
fclose(fid);
fprintf('\n===== Part A: do models trained on the same data agree? =====\n');
fprintf('  size (m / subset)   disagreement mean   disagreement sd   test RMSE (avg of 3)\n');
for i = 1:nS
    fprintf('  %4d / %4d          %5.2f s             %5.2f s           %5.2f s%s\n', SIZES(i, :), dis(i, :), ...
        ifelse(i == chosen, '   <- chosen', ''));
end
if ~chosen
    chosen = nS;
    fprintf('  No size met the rule; the largest is used for Part B. Tell Claude.\n');
end

% ---------- Part B: does the planner give the same result with each model? ----------
if ~RUN_SIM, return; end
rf = fullfile(od, 'stability_runs.csv');
done = {};
if exist(rf, 'file')
    T = readtable(rf, 'TextType', 'string');
    for k = 1:height(T), done{end+1} = sprintf('%d|%d|%d|%s', T.m(k), T.fit_seed(k), T.seed(k), T.config(k)); end %#ok<SAGROW>
else
    fid = fopen(rf, 'w'); fprintf(fid, 'm,fit_seed,seed,config,delay_all_s,n_conflict,n_overlap\n'); fclose(fid);
end
rows = unique([1, chosen]);
n = numel(rows) * numel(FITSEED) * numel(SEEDS) * numel(CONFIGS); k = 0; t0 = tic;
for i = rows
    for fs = FITSEED
        for sdd = SEEDS
            for c = 1:numel(CONFIGS)
                k = k + 1;
                key = sprintf('%d|%d|%d|%s', SIZES(i, 1), fs, sdd, CONFIGS{c});
                if any(strcmp(done, key)), continue; end
                fprintf('##### [%d/%d] size %d | model %d | seed %d | %s  (%.1f h so far) #####\n', ...
                    k, n, SIZES(i, 1), fs, sdd, CONFIGS{c}, toc(t0) / 3600);
                abl_env_reset();
                setenv('ABL_SEED', num2str(sdd)); setenv('ABL_KKMAX', '1600');
                setenv('ABL_LIVE', '0'); setenv('ABL_PLOT', '0'); setenv('ABL_SAVELOG', '0'); setenv('ABL_NOLOG', '1');
                setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(DEMAND)); setenv('ABL_TARR_END', '360');
                S = abl_settings();
                S.estfile = fullfile(od, sprintf('est_m%d_s%d.mat', SIZES(i, 1), fs));
                [~, M] = sim_main(CONFIGS{c}, S);
                fid = fopen(rf, 'a');
                fprintf(fid, '%d,%d,%d,%s,%.3f,%d,%d\n', SIZES(i, 1), fs, sdd, CONFIGS{c}, M.delay_all_s, M.n_conflict, M.n_overlap);
                fclose(fid);
            end
        end
    end
end
abl_env_reset();

% ---------- summary ----------
T = readtable(rf, 'TextType', 'string');
A = readtable(fullfile(out_folder('study'), 'ablation_runs.csv'), 'TextType', 'string');
mv = abs(A.point - DEMAND) < 1e-9 & A.label == "V2V_MPC" & ismember(A.seed, SEEDS);
v2v = sortrows([A.seed(mv), A.delay_all_s(mv)]);
fprintf('\n===== Part B: same seeds, same traffic, different model (%.2f veh/s, seeds %d-%d) =====\n', DEMAND, SEEDS(1), SEEDS(end));
for i = rows
    fprintf('\nsize %d / %d\n', SIZES(i, :));
    for c = 1:numel(CONFIGS)
        mus = zeros(1, numel(FITSEED)); per = zeros(numel(SEEDS), numel(FITSEED));
        for j = 1:numel(FITSEED)
            m = T.m == SIZES(i, 1) & T.fit_seed == FITSEED(j) & T.config == CONFIGS{c};
            x = sortrows([T.seed(m), T.delay_all_s(m)]);
            per(:, j) = x(:, 2); mus(j) = mean(x(:, 2));
        end
        spread = max(mus) - min(mus);
        fprintf('  %-3s mean delay per model: %s s | spread %.1f s | largest single-seed spread %.1f s', ...
            CONFIGS{c}, sprintf('%.1f ', mus), spread, max(max(per, [], 2) - min(per, [], 2)));
        if strcmp(CONFIGS{c}, 'C4')
            fprintf(' | C4 minus V2V-MPC per model: %s s', sprintf('%+.1f ', mus - mean(v2v(:, 2))));
        end
        if spread <= TOL_RUN, fprintf('  CONSISTENT\n'); else, fprintf('  NOT consistent\n'); end
    end
end
fprintf('\nTell Claude the output above.\n');

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
