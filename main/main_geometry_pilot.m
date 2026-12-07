% MAIN_GEOMETRY_PILOT  Does fixing the right-turn path change the results?  (F5)
%
% Opposing right-turners used to pass almost through the junction center
% (radius 6 m, paths 0.7 m apart), so their bodies could overlap, and the
% safety check never compared them. With radius 8.75 m each right turn
% passes 1.5 m inside the center (paths 3.0 m apart), as Japanese rules
% require, and no overlap is possible.
%
% This script runs C1, C3, V2V_MPC and C4 on the same seeds with both radii
% (main-study traffic, 0.30 veh/s), counts body overlaps of every vehicle
% pair, and prints C4's lead over each method for both geometries.
% Output: output/7_geometry_pilot/geometry_pilot.csv (resumes if stopped).
% Time: about 1.5 to 2 h for 10 seeds.

clear; close all;

SEEDS   = 101:110;
RADII   = [6, 8.75];                % old, fixed
CONFIGS = {'C1', 'C3', 'V2V_MPC', 'C4'};
DEMAND  = 0.30;

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
out = fullfile(out_folder('geometry'), 'geometry_pilot.csv');
hdr = 'radius,seed,config,delay_all_s,delay_rt_s,gap_rt_s,pet_min_s,n_conflict,n_collision,n_unfinished,overlap_pairs,overlap_rr,min_body_gap_m';
done = {};
if exist(out, 'file')
    T = readtable(out, 'TextType', 'string');
    for k = 1:height(T), done{end+1} = sprintf('%.2f|%d|%s', T.radius(k), T.seed(k), T.config(k)); end %#ok<SAGROW>
else
    fid = fopen(out, 'w'); fprintf(fid, '%s\n', hdr); fclose(fid);
end

n = numel(RADII) * numel(SEEDS) * numel(CONFIGS); k = 0; t0 = tic;
for r = RADII
    for sd = SEEDS
        for c = 1:numel(CONFIGS)
            k = k + 1;
            key = sprintf('%.2f|%d|%s', r, sd, CONFIGS{c});
            if any(strcmp(done, key)), continue; end
            fprintf('##### [%d/%d] radius %.2f | seed %d | %s  (%.1f h so far) #####\n', k, n, r, sd, CONFIGS{c}, toc(t0)/3600);
            abl_env_reset();
            setenv('ABL_SEED', num2str(sd)); setenv('ABL_KKMAX', '1600');
            setenv('ABL_LIVE', '0'); setenv('ABL_PLOT', '0'); setenv('ABL_SAVELOG', '0'); setenv('ABL_NOLOG', '1');
            setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(DEMAND)); setenv('ABL_TARR_END', '360');
            setenv('ABL_RRIGHT', num2str(r));
            S = abl_settings();
            [R, M] = sim_main(CONFIGS{c}, S);
            O = body_overlap(R, geom_build());
            fid = fopen(out, 'a');
            fprintf(fid, '%.2f,%d,%s,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%d,%.2f\n', r, sd, CONFIGS{c}, ...
                M.delay_all_s, M.delay_rt_s, M.gap_rt_s, M.pet_min_s, M.n_conflict, M.n_collision, ...
                M.n_unfinished, O.n_pairs, O.n_rr, O.min_gap);
            fclose(fid);
        end
    end
end
setenv('ABL_RRIGHT', ''); abl_env_reset();

% ---------- summary ----------
T = readtable(out, 'TextType', 'string');
fprintf('\n===== Geometry pilot (%d seeds, %.2f veh/s) =====\n', numel(SEEDS), DEMAND);
for r = RADII
    fprintf('\nradius %.2f m\n', r);
    for c = 1:numel(CONFIGS)
        m = T.radius == r & T.config == CONFIGS{c};
        fprintf('  %-8s delay %6.1f s | runs with a body overlap %d of %d (opposing right turns %d) | conflicts %d\n', ...
            CONFIGS{c}, mean(T.delay_all_s(m)), sum(T.overlap_pairs(m) > 0), sum(m), sum(T.overlap_rr(m)), sum(T.n_conflict(m)));
    end
    m4 = T.radius == r & T.config == "C4";
    for c = 1:numel(CONFIGS) - 1
        mo = T.radius == r & T.config == CONFIGS{c};
        [~, i4] = sort(T.seed(m4)); [~, io] = sort(T.seed(mo));
        a = T.delay_all_s(m4); b = T.delay_all_s(mo); d = a(i4) - b(io);
        ci = 1.96 * std(d) / sqrt(numel(d));
        fprintf('  C4 minus %-8s %+6.1f s  (95%% CI %+.1f to %+.1f)\n', CONFIGS{c}, mean(d), mean(d) - ci, mean(d) + ci);
    end
end
fprintf('\nCompare the two blocks: overlaps should be 0 with 8.75 m; C4''s lead should stay similar.\n');
