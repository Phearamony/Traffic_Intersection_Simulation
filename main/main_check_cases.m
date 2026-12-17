% MAIN_CHECK_CASES  Replay single runs that need a closer look.  (F5, a few minutes)
%
% Reruns each case below with the current code and estimator, saves its log
% and figures to output/10_case_checks/<case>/, and prints what happened:
% which vehicles overlapped (id, path, time) and the smallest PET.
%   1. C4_HOLD, 0.20 veh/s, seed 151: one body overlap in the 100-seed study
%      (not between opposing right-turners, no conflict, PET 2.57 s).
%   2. C4, demand study 0.10 veh/s, seed 202: one PET of 1.4998 s, just under
%      the 1.5 s conflict limit, at 100 % CAVs (stress tests).
%   3. V2V_MPC, 0.20 veh/s, seed 113, lane-clear rule on: the one conflict
%      (PET 1.336 s) that appeared in the rule pilot for C3, V2V_MPC, C4 and
%      C4_HOLD, with and without the gap buffer.
%   4. Same run with the old rules (no conflict), for comparison.
%   5. C4_CONFIRM, 0.30 veh/s, seed 122, first three safety rules: the one
%      conflict (PET 1.19 s) in the 100-seed study of 15 Dec.
% Rules column: 'old' = before 14 Dec (no lane-clear rule, gap buffer, yellow
% decision or commit point), 'lane' = lane-clear rule only, 'three' = the
% first three rules (14 to 17 Dec), 'all' = the current default (all four).
% Runs are deterministic, so the replay is the same run.
clear; close all;
RUN = 5;   % which cases to replay; 1:5 for all
CASES = {
    % name                    config        demand  seed  kkmax  tarr_end  rules
    'hold_020_s151',          'C4_HOLD',    0.20,   151,  1600,  360,      'old'
    'c4_demand010_s202',      'C4',         0.10,   202,  2400,  360,      'old'
    'v2v_lane_020_s113',      'V2V_MPC',    0.20,   113,  1600,  360,      'lane'
    'v2v_cur_020_s113',       'V2V_MPC',    0.20,   113,  1600,  360,      'old'
    'confirm_030_s122',       'C4_CONFIRM', 0.30,   122,  1600,  360,      'three'
};

root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'sim')); addpath(fullfile(root, 'function'));
base = fullfile(fileparts(out_folder('study')), '10_case_checks');
for k = RUN
    [nm, cfg, p, s, kk, ta, lc] = CASES{k, :};
    od = fullfile(base, nm); if ~exist(od, 'dir'), mkdir(od); end
    abl_env_reset();
    setenv('ABL_SEED', num2str(s)); setenv('ABL_KKMAX', num2str(kk));
    setenv('ABL_SCHED', 'const'); setenv('ABL_DEMAND', num2str(p)); setenv('ABL_TARR_END', num2str(ta));
    setenv('ABL_LIVE', '0'); setenv('ABL_PLOT', '1'); setenv('ABL_SAVELOG', '1'); setenv('ABL_NOLOG', '1');
    setenv('ABL_OUTDIR', od);
    switch lc
        case 'old',   setenv('ABL_LANECLEAR', '0'); setenv('ABL_GAPBUF', '0'); setenv('ABL_YLATCH', '0'); setenv('ABL_COMMITPT', '0');
        case 'lane',  setenv('ABL_LANECLEAR', '1'); setenv('ABL_GAPBUF', '0'); setenv('ABL_YLATCH', '0'); setenv('ABL_COMMITPT', '0');
        case 'three', setenv('ABL_COMMITPT', '0');
        % 'all': nothing set, the defaults hold all four rules
    end
    S = abl_settings();
    [R, M] = sim_main(cfg, S);
    O = body_overlap(R, R.G);
    G = R.G;
    fprintf('\n===== %s (%s, %.2f veh/s, seed %d) =====\n', nm, cfg, p, s);
    fprintf('  delay %.1f s | conflicts %d | smallest PET %.3f s | overlapping pairs %d | smallest body gap %.2f m\n', ...
        M.delay_all_s, M.n_conflict, M.pet_min_s, O.n_pairs, O.min_gap);
    for i = 1:size(O.list, 1)
        fprintf('  overlap at t = %.1f s: vehicle %d (%s) and vehicle %d (%s)\n', O.list(i, 1), ...
            O.list(i, 2), G.P(O.list(i, 4)).name, O.list(i, 3), G.P(O.list(i, 5)).name);
    end
    d = M.pet_detail; d = d(d(:, 3) < 2.0, :);
    for i = 1:size(d, 1)
        fprintf('  close turn: turner %d vs opposing %d, PET %.3f s (turner in zone %.1f-%.1f s, opposing %.1f-%.1f s)\n', d(i, :));
    end
    save(fullfile(od, 'case_result.mat'), 'M', 'O', 'R', '-v7');
end
abl_env_reset();
fprintf('\nTell Claude: done (output/10_case_checks/).\n');
