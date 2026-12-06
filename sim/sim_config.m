function cfg = sim_config(name)
%SIM_CONFIG  Switches that define each configuration.
%
%   Every configuration runs in the same engine (sim_run) with the same
%   roads, traffic, driver parameters, signals and metrics. Only these
%   switches differ.
%
%   ctrl    'idm' | 'mpc'      longitudinal controller of the CAVs
%   coord   'none'             all vehicles are human drivers (C1)
%           'v2v'              CAVs, no RSU; a right-turning CAV uses its own
%                              on-board / V2V gap check (earliest arrival,
%                              PET margin)
%           'rsu'              as v2v, plus the RSU slot planner
%   est     'idm' | 'gpr' | 'pigpr'   RSU arrival-time estimator
%   msg     'speed'            RSU sends a recommended speed: v = d / tau,
%                              used within 80 m of the stop line and never
%                              below 0.5 Vd
%           'time'             RSU sends target times: the MPC keeps the
%                              vehicle behind its point until then; an IDM
%                              CAV sets its desired speed to reach the point
%                              at that time (as in [5]); a turner leaves its
%                              waiting point at its go time
%   unc_z   z of the uncertainty term in the slot margins (0 = no uncertainty)
%   online  1 = PI-GPR learns from every observed arrival during the run
%   spat    1 = the controller knows the signal timing (V2I); 0 = only the
%           current light
%   slot    'opt' joint optimizer | 'seq' successive, as in [5] | 'strict'
%           existing gaps only (rsu_plan); every rule keeps the right-turn
%           priority of the Road Traffic Act (art. 37) and the same limits
%   plan    'rolling' every step | 'once' at the start of each green ([5], SICE)
%   margin  'geom' conflict-zone geometry + PET + uncertainty |
%           'fixed' 4 s safety gap and 2 s headway ([5], SICE)
%   adv     1 = the RSU may also ask CAVs to arrive earlier (up to the limit)
%   eco     1 = CAVs that have to wait anyway get their planned arrival time
%   green   1 = green rule in the slot optimizer: a vehicle that can still
%           make its green is never planned after the green ends (rsu_plan)
%   yield   1 = courtesy yield: a moving oncoming CAV with nobody close behind
%           may slow a little more so a turner goes first (rsu_plan)
%   gomode  what a turner does when its own gap check says go but its RSU
%           go time is still ahead:
%           'hold'    wait for the go time ([5], SICE, C4_HOLD)
%           'advice'  go at once, the go time is advice only (C4)
%           'confirm' wait and send its measurements of the oncoming
%                     vehicles to the RSU, which corrects its prediction
%                     (measurement update) and replans; the new go time is
%                     a command (C4, request-confirm protocol)
%   askahead 1 = a turner that has sent a request keeps rolling toward its
%           waiting point until the answer can be there, if it could still
%           stop there after that; it brakes only on "wait" (C4)
%   fcfs    1 = first come, first served within a lane: a turner with another
%           turner behind it in its lane takes its earliest usable slot (C4)
%   kfall   1 = continuous measurement update: every step the CAVs send what
%           their sensors measure of the human drivers around them, and the
%           RSU corrects its predictions with it before planning (C4_KF)
%   turnlo  earliest time of a CAV turner in the slot optimizer: 'est' from
%           the estimator ([5], SICE), 'kin' kinematic (C4; the estimate of a
%           commanded turner repeats the slow approach the RSU asked for)
%   cavwin  1 = every CAV reports its earliest arrival with its state; the RSU
%           uses it for turners and commanded CAVs instead of predicting
%           them (C4)
%   oracle  1 = diagnosis only (C4_ORACLE): the shaping limits of rsu_init
%           are removed to see the best a gap-shaping optimizer could do on
%           this traffic; speeds may be unrealistic, never a paper result
%   label   results label;  fig  suffix of the figure names
%
%   Reference methods, rebuilt in this engine with the same traffic, the
%   same legal limits and the same metrics:
%     C2  [5] Hasan et al.: IDM vehicles that track their target crossing
%         times, IDM forward simulation, fixed 4 s gap, planned once per
%         green, turners one after another
%     C3  SICE (conference paper): as C2 with GPR estimator and QP-MPC

c = struct('ctrl', 'idm', 'coord', 'none', 'est', 'idm', 'msg', 'speed', ...
           'unc_z', 0, 'online', 0, 'spat', 0, 'slot', 'opt', 'plan', 'rolling', ...
           'margin', 'geom', 'adv', 0, 'eco', 0, 'oracle', 0, 'green', 0, 'yield', 0, 'gomode', 'hold', 'turnlo', 'est', 'cavwin', 0, 'askahead', 0, 'fcfs', 0, 'kfall', 0, 'eco_n', 8, 'dmax', NaN, 'label', '', 'fig', '', 'name', name);
ref = {'coord', 'rsu'; 'spat', 1; 'msg', 'time'; 'slot', 'seq'; 'plan', 'once'; ...
       'margin', 'fixed'; 'eco', 1};
switch upper(name)
    case 'C1'
        c.label = 'C1_human';        c.fig = 'human';
    case 'V2V_IDM'
        c.coord = 'v2v';             c.label = 'V2V_IDM';        c.fig = 'idm';
    case 'V2V_MPC'
        c.coord = 'v2v'; c.ctrl = 'mpc';
        c.label = 'V2V_MPC';         c.fig = 'mpc';
    case 'V2V_YIELD'                           % no RSU: oncoming CAVs yield on their own (v2v_yield)
        c.coord = 'v2v'; c.ctrl = 'mpc'; c.msg = 'time'; c.yield = 1;
        c.label = 'V2V_yield';       c.fig = 'mpc_yield';
    case 'C2'                                  % [5]
        c = setf(c, ref); c.est = 'idm';
        c.label = 'C2_idm_rsu';      c.fig = 'idm_rsu';
    case 'C2G'
        c = setf(c, ref); c.est = 'gpr';
        c.label = 'C2G_idm_rsu_gpr'; c.fig = 'idm_rsu_gpr';
    case 'C3I'
        c = setf(c, ref); c.ctrl = 'mpc'; c.est = 'idm';
        c.label = 'C3I_mpc_rsu';     c.fig = 'mpc_rsu';
    case 'C3'                                  % SICE
        c = setf(c, ref); c.ctrl = 'mpc'; c.est = 'gpr';
        c.label = 'C3_mpc_rsu_gpr';  c.fig = 'mpc_rsu_gpr';
    case 'C4'                                  % proposed (final, 4 Dec 2026)
        % advisory RSU: arrival-time messages, joint slot plan every 0.5 s,
        % gap shaping, uncertainty margins (PI-GPR, trained offline); the
        % turner's own gap check decides. The extras of C4_FULL had no
        % measurable effect in the main study (eco arrival cost delay).
        c.coord = 'rsu'; c.ctrl = 'mpc'; c.est = 'pigpr'; c.spat = 1;
        c.msg = 'time'; c.unc_z = 1.645; c.online = 0; c.adv = 0; c.eco = 0;
        c.green = 0; c.yield = 0; c.gomode = 'advice'; c.turnlo = 'kin'; c.cavwin = 1;
        c.fcfs = 0;
        c.label = 'C4_proposed';     c.fig = 'proposed';
    case 'C4_FULL'                             % C4 + every extra (the C4 of the first main study)
        c = sim_config('C4');
        c.online = 1; c.adv = 1; c.eco = 1; c.green = 1; c.yield = 1; c.fcfs = 1;
        c.label = 'C4_full';         c.fig = 'proposed_full';
    case 'C4_NOSHAPE'                          % C4 without slowing anyone beyond its natural time
        % keeps the arrival-time commitments (holds); only the extra delay
        % (cap, up to 2 s) is set to 0. Separates "slowing to make gaps" from
        % "committing CAVs to their arrival times" (C4_STRICT removes both).
        c = sim_config('C4'); c.dmax = 0;
        c.label = 'C4_noshape';      c.fig = 'proposed_noshape';
    case 'C4_ECO'                              % C4 + eco mode, on only while traffic is light
        c = sim_config('C4'); c.eco = 2;            % threshold c.eco_n vehicles planned
        c.label = 'C4_eco';          c.fig = 'proposed_eco';
    case 'C4_HOLD'                             % ablation: turner always waits for its go time
        c = sim_config('C4'); c.gomode = 'hold';
        c.label = 'C4_hold';         c.fig = 'proposed_hold';
    case 'C4_KF'                               % ablation: + continuous measurement update (step 12)
        c = sim_config('C4'); c.kfall = 1;
        c.label = 'C4_kf';           c.fig = 'proposed_kf';
    case 'C4_CONFIRM'                          % ablation: request-confirm, the RSU's answer is a command
        c = sim_config('C4'); c.gomode = 'confirm'; c.askahead = 1;
        c.label = 'C4_confirm';      c.fig = 'proposed_confirm';
    case 'C4_NOFCFS'                           % C4_FULL without FCFS within a lane
        c = sim_config('C4_FULL'); c.fcfs = 0;
        c.label = 'C4_nofcfs';       c.fig = 'proposed_nofcfs';
    case 'C4_NOASK'                            % ablation: turner brakes at once while it waits for the answer
        c = sim_config('C4_CONFIRM'); c.askahead = 0;
        c.label = 'C4_noask';        c.fig = 'proposed_noask';
    case 'C4_TURNEST'                          % ablation: CAVs predicted by the estimator (step 7 C4)
        c = sim_config('C4'); c.turnlo = 'est'; c.cavwin = 0;
        c.label = 'C4_turnest';      c.fig = 'proposed_turnest';
    case 'C4_NOYIELD'                          % C4_FULL without courtesy yield
        c = sim_config('C4_FULL'); c.yield = 0;
        c.label = 'C4_noyield';      c.fig = 'proposed_noyield';
    case 'C4_NOECO'                            % C4_FULL without eco arrival times
        c = sim_config('C4_FULL'); c.eco = 0;
        c.label = 'C4_noeco';        c.fig = 'proposed_noeco';
    case 'C4_YIELD'                            % kept for older scripts
        c = sim_config('C4'); c.yield = 1;
        c.label = 'C4_yield';        c.fig = 'proposed_yield';
    case 'C4_NOGREEN'                          % C4_FULL without the green rule
        c = sim_config('C4_FULL'); c.green = 0;
        c.label = 'C4_nogreen';      c.fig = 'proposed_nogreen';
    case 'C4_NOUNC'
        c = sim_config('C4'); c.unc_z = 0;
        c.label = 'C4_no_unc';       c.fig = 'proposed_no_unc';
    case 'C4_NOONLINE'                         % C4_FULL without online learning
        c = sim_config('C4_FULL'); c.online = 0;
        c.label = 'C4_no_online';    c.fig = 'proposed_no_online';
    case 'C4_SPEED'
        c = sim_config('C4'); c.msg = 'speed';
        c.label = 'C4_speed_adv';    c.fig = 'proposed_speed_adv';
    case 'C4_STRICT'
        c = sim_config('C4'); c.slot = 'strict';
        c.label = 'C4_strict';       c.fig = 'proposed_strict';
    case 'C4_SEQ'
        c = sim_config('C4'); c.slot = 'seq';
        c.label = 'C4_seq';          c.fig = 'proposed_seq';
    case 'C4_NOADV'                            % C4_FULL without pulling forward
        c = sim_config('C4_FULL'); c.adv = 0;
        c.label = 'C4_no_adv';       c.fig = 'proposed_no_adv';
    case 'C4_ONCE'
        c = sim_config('C4'); c.plan = 'once';
        c.label = 'C4_once';         c.fig = 'proposed_once';
    case 'C4_ORACLE'                           % diagnosis only (upper bound)
        c = sim_config('C4'); c.oracle = 1; c.unc_z = 0;
        c.label = 'C4_oracle';       c.fig = 'proposed_oracle';
    otherwise
        error('sim_config: unknown configuration %s', name);
end
c.name = upper(name);
cfg = c;
end

function c = setf(c, kv)
for k = 1:size(kv, 1), c.(kv{k, 1}) = kv{k, 2}; end
end
