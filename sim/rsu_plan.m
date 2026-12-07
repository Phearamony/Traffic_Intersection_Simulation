function [rsu, msgs] = rsu_plan(rsu, W, t, sig, sigT, G, cfg)
%RSU_PLAN  Joint right-turn slot planning for both approaches.
%
%   The RSU plans the waiting right-turners of both east-west approaches
%   together (up to K = 2 per approach, the first ones in each lane).
%
%   Vehicles and times
%     Every vehicle the RSU knows has one planned time tau: the stop-line
%     time for straight and left-turning vehicles, the time it leaves the
%     waiting point for a planned right-turner. lo is its earliest time (the
%     prediction of rsu_estimate, or a target it has already been given),
%     nat its natural time (the prediction when it was first shaped).
%     Vehicles in one lane keep their order: tau_i >= tau_{i-1} + h_min, so a
%     vehicle behind a waiting turner cannot pass it (one lane per direction).
%
%   Slots
%     Each planned turner k of approach a gets a slot p_k in the stream of
%     the opposite approach o: it goes after the first p_k - 1 conflicting
%     vehicles (straight or left-turning; the opposing right-turner does not
%     conflict, left-hand traffic) and before the others:
%       tau_k >= tau_m + Db_km               m before the slot
%       tau_m >= tau_k + Da_km  (or DaC_km)  m after the slot
%     Db_km = dexit_m - dent_km + PET + z sqrt(sigma_k^2 + sigma_m^2)
%     Da_km = tclr_km - dent_m  + PET + z sqrt(sigma_k^2 + sigma_m^2)
%     dent / dexit: time from the stop line (oncoming) or from the waiting
%     point (turner) until the front enters / the rear leaves THIS conflict
%     zone, from the path geometry. For an oncoming vehicle both are bounded
%     on the safe side: dent at full speed (speed limit, or the arc speed of
%     a left-turner), dexit at its present speed or from rest if it is slow
%     now, accelerating at 1.5 m/s^2. A turner commanded with an arrival time
%     (arrival-time MPC) leaves at its go time, and an oncoming CAV held by
%     a target cannot be early: in their margins sigma is replaced by the
%     tracking accuracy s_ctl = 0.5 s (DaC). A held vehicle also makes the
%     vehicle behind it unable to be early.
%     Two turners of the same lane take their slots in lane order.
%     A straight or left-turning vehicle past its stop line that stands
%     behind a waiting turner of its own lane is not "crossing now": it can
%     only move after that turner has left, and it yields to a turner in the
%     junction (sim_run, step 6; turn_gap_ok). It is planned in lane order
%     behind its turner and may be later than lo (as a turner may). Without
%     this, two opposing turners each wait for the vehicle stuck behind the
%     other and neither gets a go time (mutual right-turn deadlock).
%     All constraints only push times later, so the times of a slot
%     assignment are the smallest fixed point (iterated until no change).
%
%   Gap shaping (Road Traffic Act art. 37: the turner yields; its on-board
%   check only lets it turn into a gap that exists)
%     An oncoming CAV may be asked to arrive later within
%       hi_m = nat_m + min(dmax, gentle_m)
%     gentle_m: the delay of slowing to no less than v_frac of its speed,
%     decelerating at most a_shape, over half of its distance d_m; no new
%     command once d_m < d_cmd or the vehicle is queued (v < 5 m/s). It may
%     also be held at its natural time (no delay; allowed at any distance). With cfg.adv a CAV
%     before a slot may also be asked to arrive earlier, down to
%       lo_adv_m = lo_m - min(adv_max, d_m / v_m - t_fast_m)
%     t_fast_m: its time to the stop line accelerating at 1 m/s^2 up to the
%     speed limit (never faster than the limit). Human drivers and vehicles
%     past the stop line cannot be asked; a vehicle behind a slowed one just
%     follows it. A given later target (a real delay) is never taken back; a
%     hold at the natural time lasts one step and is released (rsu_step) as
%     soon as the plan no longer needs it.
%     An assignment is feasible when every vehicle that is later than lo is
%     a turner, is pushed by the vehicle ahead, or is a CAV within hi, and
%     every vehicle earlier than lo is a pulled CAV within lo_adv.
%
%   Earliest arrival reported by the CAV (cfg.cavwin, C4)
%     Every CAV sends with its state the earliest arrival it could make if
%     told to go now (cav_earliest: 1.5 m/s2 up to the speed limit, a turner
%     then the curve speed to its waiting point). For every turner and every
%     CAV commanded at the last step the RSU uses that as its earliest time
%     (sd 0.3 s), not a prediction from a motion that follows the RSU's own
%     commands. A straight or left CAV is kept to its next green; lane order
%     still applies. Its natural time nat (the reference in J and for its
%     cap) stays its predicted arrival under its current plan: the earliest
%     is only the lower bound. A turner's natural time is its earliest.
%     Human drivers and uncommanded CAVs keep the estimator.
%
%   Earliest time of a CAV turner (cfg.turnlo = 'kin', step 8, fallback)
%     A CAV turner follows the RSU's target time, so a prediction from its
%     current motion only repeats the slow approach the RSU asked for: the
%     plan would keep it late by itself. Its earliest time is kinematic
%     instead (up to the speed limit at 1.5 m/s2, then the curve speed to its
%     waiting point). 'est' (default, [5], SICE, C4_TURNEST) uses the
%     estimator.
%
%   Request-confirm protocol (cfg.gomode = 'confirm', C4)
%     The RSU predicts (PI-GPR), the turner measures. A turner whose own gap
%     check says go before its go time waits and sends its measured
%     stop-line times z of the oncoming vehicles (measure_oncoming). The RSU
%     corrects its prediction with them (scalar Kalman update, step 1),
%     replans for the whole intersection with the smaller uncertainty, and
%     the new go time is the command: go now if it is due, otherwise wait.
%     Logged in rsu.kf (each correction) and rsu.reqlog (each answer).
%
%   Courtesy yield (cfg.yield, on in C4)
%     An oncoming CAV may slow more than the shaping limit so that a turner
%     can go before it, only if all of these hold:
%       it is moving (v >= v_cmd) and at least d_cmd from its stop line;
%       nobody is close behind it: the next vehicle of its lane is at least
%       y_hfree later (so no other vehicle is slowed);
%       it slows to no less than y_vfrac of its speed, decelerating at most
%       a_shape, and is delayed by at most y_dmax;
%       it still makes its green (green rule).
%     The slot optimizer decides whether it is worth it (J), with the same
%     margins as any slot. Human drivers never yield.
%
%   Green rule (cfg.green, proposed)
%     An oncoming (or any planned) vehicle that can still reach its stop line
%     before its green ends, lo_m <= G_end and nat_m <= G_end, must not be
%     planned after it:  tau_m <= G_end. A delay of a few seconds that pushes
%     a vehicle into the red would cost it a whole red phase, which J (stop-line
%     delay only) does not see. Turners and vehicles whose time follows a
%     turner of their own lane are not bound by it.
%
%   Cost and rules (cfg.slot)
%     J = sum over all known vehicles of both approaches of
%         max(tau - nat, 0)^2 + w_adv min(tau - nat, 0)^2
%     (delay, plus a small price for asking a vehicle to speed up)
%     'opt'     the feasible joint assignment with the smallest J
%               (exhaustive over the slots each turner could use alone,
%               with and without pulling)
%     'strict'  as 'opt' without shaping, pulling or holding (existing gaps only)
%     'seq'     successive, as in [5]: turners in order of arrival, each takes
%               its own lowest-cost slot given those already planned
%
%   Planning (cfg.plan)
%     'rolling' every step, with the current predictions (proposed)
%     'once'    at the start of each green, and again when a new turner comes
%               into range (the RSU only sees about 150 m); in between the same
%               commands are repeated, nothing is replanned ([5], SICE)
%   Margins (cfg.margin)
%     'geom'    from the conflict-zone geometry, PET and uncertainty (above)
%     'fixed'   Db = Da = tau_safe = 4 s and h_min = 2 s ([5], SICE)
%
%   Messages (to CAVs only, every step while the plan stands)
%     turner      go = t + tau_k (leave the waiting point), unless it cannot
%                 clear its zone before the yellow ends (no slot this green)
%     shaped      tgt = t + tau_m at its stop line (arrival-time control) and
%                 vadv = d_m / tau_m (speed advice), within hi_m
%     pulled      tgt = t + tau_m with pull = true (drive up to the limit)
%     (hard = true: an arrival-time MPC keeps it behind its point until tgt,
%     so other vehicles may rely on it; an IDM vehicle only aims at tgt)
%     eco         a CAV that has to wait anyway (behind a waiting turner, or
%                 pushed by a slowed vehicle ahead) gets its planned time, so
%                 it slows early instead of stopping late (cfg.eco: 0 off,
%                 1 always, 2 only while fewer than cfg.eco_n vehicles are planned)

msgs = struct('id', {}, 'vadv', {}, 'tgt', {}, 'spt', {}, 'go', {}, 'pull', {}, 'hard', {});
C = G.C; L = C.VEH_L; sStop = C.L_APP - C.STOP; h = rsu.h_min;
apps = 'EW'; z = cfg.unc_z;
yieldOn = isfield(cfg, 'yield') && cfg.yield;          % courtesy yield (C4_YIELD)
kinT = isfield(cfg, 'turnlo') && strcmp(cfg.turnlo, 'kin');   % CAV turner: kinematic earliest time
cavW = isfield(cfg, 'cavwin') && cfg.cavwin;                    % CAVs report their earliest arrival
ctl = strcmp(cfg.msg, 'time') && strcmp(cfg.ctrl, 'mpc');
strict = strcmp(cfg.slot, 'strict');
once = strcmp(cfg.plan, 'once');
fixedM = strcmp(cfg.margin, 'fixed');
adv = cfg.adv && ~strict;
s_ctl = 0.5; K = 2;                % s_ctl: one control step (the MPC holds on a 0.5 s grid)
if once
    % plan at the start of each east-west green and when a new turner comes
    % into range; in between, repeat the same commands (no replanning)
    [~, tg0] = signal_info(t, 'E', C);
    if ~strcmp(sig.E, 'green') && ~strcmp(sig.W, 'green')
        rsu.once_msgs = msgs; rsu.once_ids = zeros(1, 0); return;
    end
    if isempty(W.ids), return; end
    turners = W.ids(W.mov == 'R' & ~W.committed & W.s >= sStop - 120 & W.s <= sStop + 8);
    turners = turners(:)';
    if rsu.once_tg0 == tg0 && all(ismember(turners, rsu.once_ids))
        msgs = rsu.once_msgs; return;
    end
    rsu.once_tg0 = tg0; rsu.once_msgs = msgs;
    K = 50;                                        % every turner known now
end
if isempty(W.ids), return; end

% ---------------- 1. lanes ----------------
Ln = cell(1, 2);
for ai = 1:2
    a = apps(ai); o = apps(3 - ai);
    kp = G.idx.([a 'R']); P = G.P(kp); vt = min(P.vcurve(P.kappa > 0));
    rowsO = G.oppZ{G.idx.([o 'R'])};          % zones of the OPPOSITE turner with this lane
    [F, tp, sd] = rsu_estimate(rsu, W, a, t, G, cfg.est);
    % vehicles past the stop line: not yet clear (non-R) or waiting turners
    past = find(W.app == a & W.s >= sStop);
    % waiting turners of this lane: the vehicles behind them are blocked
    sWt = W.s(past(W.mov(past) == 'R' & ~W.committed(past) & W.s(past) <= P.s_wait + 0.05));
    blk = zeros(1, 0);
    e = struct('id', [], 'mov', '', 'cav', false(1, 0), 'fixed', false(1, 0), 'd', [], ...
               'v', [], 's', [], 'lo', [], 'sd', [], 'turn', false(1, 0));
    for r = past
        if W.mov(r) == 'R'
            if W.committed(r) || W.s(r) > P.s_wait + 0.05, continue; end
            lo = travel_time(P.s_wait - W.s(r), W.v(r), 1.5, vt);
            % at its waiting point (the engine's 0.3 m): it can leave now; a
            % positive time here would be re-planned every step and never come
            if P.s_wait - W.s(r) < 0.3, lo = 0; end
            e = addE(e, W.ids(r), 'R', W.cav(r), false, 0, W.v(r), W.s(r), lo, 0.3, true);
        else
            qz = rowFor(rowsO, G, a, W.mov(r));
            if isempty(qz) || W.s(r) - L > qz(5), continue; end
            if any(sWt > W.s(r))
                % blocked behind a waiting turner: moves only after it (lane order)
                e = addE(e, W.ids(r), W.mov(r), W.cav(r), false, 0, W.v(r), W.s(r), 0, 0.3, false);
                blk(end+1) = W.ids(r); %#ok<AGROW>
                continue;
            end
            lo = -(W.s(r) - sStop) / max(W.v(r), 1);
            e = addE(e, W.ids(r), W.mov(r), W.cav(r), true, 0, W.v(r), W.s(r), lo, 0, false);
        end
    end
    [~, o1] = sort(e.s, 'descend'); e = pick(e, o1);
    [~, ix] = ismember(F.ids, W.ids);
    prd = e.lo; cw = false(size(e.lo));   % predicted arrival, and "commanded CAV with a reported earliest"
    for q = 1:numel(F.ids)
        if ~isfinite(tp(q)), continue; end
        isT = F.mov(q) == 'R' && ~W.committed(ix(q));
        lo = tp(q); sq = sd(q); pq = tp(q); cq = false;
        ea = W.early(ix(q));
        if cavW && W.cav(ix(q)) && isfinite(ea) && (isT || ismember(F.ids(q), rsu.lastCmd))
            % a CAV that follows the RSU (every turner, and any CAV commanded
            % last step) is not predicted from its motion: it reports its own
            % earliest arrival (cav_earliest). A straight or left CAV cannot
            % pass before its next green.
            lo = max(ea, 0);
            if ~isT && ~strcmp(sig.(a), 'green'), lo = max(lo, sigT.(a)(1) - t); end
            sq = 0.3;
            % a straight or left CAV keeps its predicted arrival (what it will do
            % under its current plan) as its natural time; the earliest arrival
            % is only its lower bound. A turner's natural time is its earliest.
            if ~isT, cq = true; pq = max(tp(q), lo); else, pq = lo; end
        elseif isT
            if kinT && W.cav(ix(q))
                % a CAV turner moves as the RSU tells it: its prediction would
                % follow the slow approach the RSU itself asked for (and the plan
                % would keep it late). Its earliest time is what it could do if
                % told to go now: up to the speed limit at 1.5 m/s2 to the stop
                % line, then at the curve speed to its waiting point.
                lo = travel_time(sStop - W.s(ix(q)), F.v(q), 1.5, C.V_LIM) + (P.s_wait - sStop) / vt;
                sq = 0.3;
            else
                lo = tp(q) + (P.s_wait - sStop) / vt;
            end
        end
        e = addE(e, F.ids(q), F.mov(q), W.cav(ix(q)), false, F.d(q), F.v(q), W.s(ix(q)), lo, sq, isT);
        prd(end+1) = pq; cw(end+1) = cq; %#ok<AGROW>
    end
    e.prd = prd; e.cw = cw;
    % measurement update (request-confirm protocol): a turner that had a gap
    % before its go time sent its own measurement z of the oncoming vehicles'
    % stop-line times; each predicted time is corrected like a scalar Kalman
    % update, K = sd^2 / (sd^2 + s_meas^2), lo <- lo + K (z - lo),
    % sd <- sqrt(1 - K) sd. A shaped vehicle keeps its target (below).
    for r = 1:numel(rsu.req_in)
        Mq = rsu.req_in(r).meas; age = t - rsu.req_in(r).t;
        for q = 1:size(Mq, 1)
            j = find(e.id == Mq(q, 1), 1);
            if isempty(j) || e.fixed(j) || e.turn(j) || ~isfinite(e.lo(j)), continue; end
            zt = Mq(q, 2) - age;                  % the measurement, moved to now
            sd0 = e.sd(j);
            if ~isfinite(sd0) || sd0 <= 0, continue; end
            Kg = sd0^2 / (sd0^2 + rsu.s_meas^2);
            if e.cw(j)
                % commanded CAV: its earliest is reported, the measurement
                % corrects its predicted (natural) arrival
                lo0 = e.prd(j); e.prd(j) = max(e.lo(j), lo0 + Kg * (zt - lo0)); new = e.prd(j);
            else
                lo0 = e.lo(j); e.lo(j) = lo0 + Kg * (zt - lo0); e.prd(j) = e.lo(j); new = e.lo(j);
            end
            e.sd(j) = sqrt(1 - Kg) * sd0;
            rsu.kf(end+1, :) = [t, rsu.req_in(r).id, e.id(j), lo0, zt, new, sd0, e.sd(j)];
        end
    end
    n = numel(e.id);
    e.yld = ismember(e.id, blk);                  % blocked behind its turner, yields
    e.nat = e.lo; e.hi = e.lo; e.ps = zeros(1, n);
    for i = 1:n
        if e.fixed(i) || e.turn(i) || e.yld(i), continue; end
        k = find(rsu.shp.id == e.id(i), 1);
        if ~isempty(k)
            e.lo(i) = max(e.lo(i), rsu.shp.tgt(k) - t);
            e.nat(i) = rsu.shp.nat(k) - t;
            e.ps(i) = k;
        end
    end
    for i = 2:n                                    % lane order
        if ~e.fixed(i), e.lo(i) = max(e.lo(i), e.lo(i-1) + h); end
    end
    % natural time: behind the vehicles ahead (lane order), or the time
    % stored when it was first shaped
    e.nat(e.ps == 0) = e.lo(e.ps == 0);
    e.nat = min(e.nat, e.lo);
    % a commanded CAV with a reported earliest: natural time = its predicted
    % arrival under its current plan (not earlier than its earliest)
    cwm = e.cw & e.ps == 0;
    e.nat(cwm) = max(e.lo(cwm), e.prd(cwm));
    e.hi = e.lo; e.cy = false(1, n);
    for i = 1:n
        if e.fixed(i) || e.turn(i) || e.mov(i) == 'R' || ~e.cav(i) || strict, continue; end
        if e.d(i) < rsu.d_cmd || e.v(i) < rsu.v_cmd, continue; end      % too close or queued
        r = 1 - sqrt(max(0, 1 - rsu.a_shape * e.d(i) / e.v(i)^2));
        r = min(r, 1 - rsu.v_frac);
        cap = min(rsu.dmax, 0.5 * e.d(i) / e.v(i) * (1 / (1 - r) - 1));
        if yieldOn && (i == n || e.lo(i + 1) >= e.lo(i) + rsu.y_hfree)
            % courtesy yield: nobody close behind it, so only this CAV pays;
            % it may slow to y_vfrac of its speed, by at most y_dmax
            ry = min(1 - sqrt(max(0, 1 - rsu.a_shape * e.d(i) / e.v(i)^2)), 1 - rsu.y_vfrac);
            capY = min(rsu.y_dmax, 0.5 * e.d(i) / e.v(i) * (1 / (1 - ry) - 1));
            if capY > cap, cap = capY; e.cy(i) = true; end
        end
        e.hi(i) = max(e.lo(i), e.nat(i) + cap);
    end
    % earliest arrival if asked to drive up to the speed limit
    e.lo_adv = e.lo;
    if adv
        for i = 1:n
            if e.fixed(i) || e.turn(i) || e.mov(i) == 'R' || ~e.cav(i), continue; end
            if e.d(i) < rsu.d_cmd || e.v(i) < rsu.v_cmd, continue; end
            t_fast = travel_time(e.d(i), e.v(i), 1.0, C.V_LIM);
            e.lo_adv(i) = e.lo(i) - max(0, min(rsu.adv_max, e.d(i) / e.v(i) - t_fast));
        end
    end
    e.hold = ctl & e.cav & ~e.fixed & ~e.yld & e.mov ~= 'R' & ~strict;   % may be held (arrival-time MPC)
    e.cmd = e.hold | e.hi > e.lo + 1e-6;                         % may be commanded at all
    e.onc = e.mov ~= 'R';                          % can conflict with the other turner
    e.dcmd = rsu.d_cmd; e.vcmd = rsu.v_cmd; e.strict = strict;   % for the diagnosis log
    % green rule (cfg.green): end of this approach's green, from now; -inf
    % when it is not green (nothing can still make it, no rule)
    e.gend = -inf;
    if isfield(cfg, 'green') && cfg.green && strcmp(sig.(apps(ai)), 'green')
        e.gend = sigT.(apps(ai))(2) - (C.Y_EW(2) - C.Y_EW(1)) - t;
    end
    Ln{ai} = e;
end

% ---------------- 2. planned turners and their margins ----------------
T = struct('ai', {}, 'i', {}, 'id', {}, 'cidx', {}, 'Db', {}, 'Da', {}, 'DaC', {}, ...
           'tclr', {}, 'tend', {}, 'v_t0', {}, 'sp', {}, 'part', {});
for ai = 1:2
    a = apps(ai); o = apps(3 - ai); bi = 3 - ai;
    if ~strcmp(sig.(a), 'green'), continue; end
    kp = G.idx.([a 'R']); P = G.P(kp); vt = min(P.vcurve(P.kappa > 0));
    rows = G.oppZ{kp};
    if isempty(rows), continue; end
    e = Ln{ai}; f = Ln{bi};
    cand = find(e.turn & (e.s >= sStop - 120));
    cand = cand(1:min(K, numel(cand)));
    for i = cand
        sig_k = e.sd(i); if ctl, sig_k = s_ctl; end
        v_t0 = 0;
        if ctl && e.v(i) > 1 && e.s(i) < P.s_wait - 1, v_t0 = vt; end
        nb = numel(f.id);
        Db = nan(1, nb); Da = nan(1, nb); DaC = nan(1, nb);
        part = nan(5, nb);          % diagnosis: [dexit; dent_k; tclr_k; dent; u] per oncoming vehicle
        for m = 1:nb
            qz = rowFor(rows, G, o, f.mov(m));
            if isempty(qz), continue; end
            % times from its stop line, bounded on the safe side (its speed at
            % the stop line is not known): it ENTERS the zone at the earliest at
            % full speed vcap (speed limit; a left-turner: its arc speed), and
            % it LEAVES at the latest keeping its present speed, or starting
            % from rest when it is slow now (queue), accelerating at 1.5 m/s^2
            vcap = C.V_LIM;
            if f.mov(m) == 'L'
                PL = G.P(G.idx.([o 'L'])); vcap = min(PL.vcurve(PL.kappa > 0));
            end
            % from rest if it is slow now, or if it is predicted to arrive clearly
            % later than its free travel (it will stop in a queue first)
            v0m = min(f.v(m), vcap);
            if v0m < min(5, 0.8 * vcap) || f.lo(m) > f.d(m) / max(f.v(m), 0.1) + 1.5, v0m = 0; end
            dent = (qz(4) - sStop) / vcap;
            dexit = travel_time(qz(5) + L - sStop, v0m, 1.5, vcap);
            dent_k = travel_time(qz(2) - P.s_wait, v_t0, 1.5, vt);
            tclr_k = travel_time(qz(3) + L - P.s_wait, v_t0, 1.5, vt);
            u = z * sqrt(sig_k^2 + f.sd(m)^2);
            Db(m) = dexit - dent_k + rsu.pet + u;
            Da(m) = tclr_k - dent + rsu.pet + u;
            DaC(m) = tclr_k - dent + rsu.pet + z * sqrt(sig_k^2 + s_ctl^2);
            part(:, m) = [dexit; dent_k; tclr_k; dent; u];
            if fixedM, Db(m) = rsu.tau_safe; Da(m) = rsu.tau_safe; DaC(m) = rsu.tau_safe; end
        end
        T(end+1) = struct('ai', ai, 'i', i, 'id', e.id(i), 'cidx', find(isfinite(Db)), ...
            'Db', Db, 'Da', Da, 'DaC', DaC, ...
            'tclr', travel_time(max(rows(:, 3)) + L - P.s_wait, v_t0, 1.5, vt), ...
            'tend', sigT.(a)(2) - t, 'v_t0', v_t0, 'sp', P.s_wait, 'part', part); %#ok<AGROW>
    end
end
nT = numel(T);
if once, rsu.once_ids = unique([rsu.once_ids, [T.id], turners]); end   % handled in this green
if nT == 0, return; end

% ---------------- 3. slot search ----------------
% slots each turner could use on its own (a joint assignment only adds delays)
S = cell(1, nT);
for k = 1:nT
    sl = zeros(1, nT);
    for p = 1:numel(T(k).cidx) + 1
        sl(k) = p;
        if evalBest(Ln, T, sl, h, adv, rsu.w_adv), S{k} = [S{k}, p]; end
    end
    if isempty(S{k}), S{k} = numel(T(k).cidx) + 1; end
end
nat_k = arrayfun(@(x) Ln{x.ai}.nat(x.i), T);
% first come, first served within a lane (cfg.fcfs): a turner with another
% turner behind it in its own lane takes its earliest usable slot; the
% turner behind may not push it into a later slot. Without a consistent
% plan under this rule, the plain search below is used.
Sfull = S; fcfsOn = isfield(cfg, 'fcfs') && cfg.fcfs;
if fcfsOn
    for k = 1:nT
        if any([T.ai] == T(k).ai & [T.i] > T(k).i), S{k} = S{k}(1); end
    end
end
for pass = 1:2
best = [];
switch cfg.slot
    case {'opt', 'strict'}
        bestJ = inf;
        sizes = cellfun(@numel, S);
        if prod(sizes) > 5000                       % too many combinations: successive
            sl = seqSlots(Ln, T, S, nat_k, h, adv, rsu.w_adv);
            sizes = ones(1, nT); S0 = S; S = num2cell(sl);
        end
        idx = ones(1, nT);
        while true
            sl = arrayfun(@(k) S{k}(idx(k)), 1:nT);
            if laneOrderOk(T, sl)
                [ok, R] = evalBest(Ln, T, sl, h, adv, rsu.w_adv);
                if ok && R.J < bestJ, bestJ = R.J; best = R; best.sl = sl; end
            end
            k = 1;
            while k <= nT && idx(k) == sizes(k), idx(k) = 1; k = k + 1; end
            if k > nT, break; end
            idx(k) = idx(k) + 1;
        end
    case 'seq'
        sl = seqSlots(Ln, T, S, nat_k, h, adv, rsu.w_adv);
        [ok, R] = evalBest(Ln, T, sl, h, adv, rsu.w_adv);
        if ok, best = R; best.sl = sl; end
end
if ~isempty(best) || ~fcfsOn || isequal(S, Sfull), break; end
S = Sfull; clear S0;                              % no plan under the rule: plain search
end
Slog = S; if exist('S0', 'var'), Slog = S0; end
rsu = planLog(rsu, t, Ln, T, Slog, best);         % diagnosis log (no effect on the plan)
if isempty(best), return; end
rsu.plans = rsu.plans + 1;
% diagnostics: how often the joint optimizer chooses differently from the
% successive slot search of [5] (same limits)
if strcmp(cfg.slot, 'opt')
    if exist('S0', 'var'), S = S0; end
    rsu.diag(1) = rsu.diag(1) + 1;                       % plans
    rsu.diag(2) = rsu.diag(2) + (nT >= 2);               % plans with two or more turners
    rsu.diag(3) = rsu.diag(3) + any(cellfun(@numel, S) > 1);   % a real choice
    sls = seqSlots(Ln, T, S, nat_k, h, adv, rsu.w_adv);
    rsu.diag(4) = rsu.diag(4) + any(sls ~= best.sl);     % different choice
end
% a turner that cannot clear before the yellow ends gets no slot this green;
% nothing is shaped, pulled or held for it
noslot = false(1, nT);
for k = 1:nT
    noslot(k) = best.tau{T(k).ai}(T(k).i) + T(k).tclr > T(k).tend;
end
shapeOK = true;
if any(noslot)
    sl2 = best.sl; sl2(noslot) = 0;
    [ok2, R2] = evalBest(Ln, T, sl2, h, adv, rsu.w_adv);
    if ok2, R2.sl = sl2; best = R2; else, shapeOK = false; end
end
if ~shapeOK                                       % no consistent plan this step: send nothing
    if once, rsu.once_tg0 = -inf; end            % and try again next step
    return;
end

% ---------------- 4. messages ----------------
for k = 1:nT
    e = Ln{T(k).ai}; i = T(k).i;
    tk = best.tau{T(k).ai}(i);
    if noslot(k)
        rsu.noslot = rsu.noslot + 1;              % no slot in this green
        continue;
    end
    vadv = NaN; if tk > 0.5, vadv = (T(k).sp - e.s(i)) / tk; end
    msgs(end+1) = struct('id', T(k).id, 'vadv', vadv, 'tgt', t + tk, 'spt', T(k).sp, ...
                         'go', t + tk, 'pull', false, 'hard', false); %#ok<AGROW>
end
% answers to the requests of this step: the corrected plan's go time is the
% command (go now when it is due, otherwise wait for it)
for r = 1:numel(rsu.req_in)
    if rsu.req_in(r).id == 0, continue; end      % sensor data only, no request
    k = find([T.id] == rsu.req_in(r).id, 1); tk = NaN;
    if ~isempty(k) && ~noslot(k)
        % how long after its earliest arrival at the waiting point it may go
        % (<= 0.25 s: "go as you arrive")
        tk = best.tau{T(k).ai}(T(k).i) - Ln{T(k).ai}.lo(T(k).i);
    end
    rsu.reqlog(end+1, :) = [rsu.req_in(r).t, t, rsu.req_in(r).id, tk];
end
timeMsg = strcmp(cfg.msg, 'time');
% eco mode (cfg.eco): 0 off, 1 always, 2 only in light traffic, when the
% RSU plans for fewer than cfg.eco_n vehicles on the two east-west
% approaches (not yet past their stop line). Eco smooths approaches in light
% traffic and costs delay in heavy traffic (main study, 4 Dec 2026).
nPlan = 0;
for ai = 1:2, nPlan = nPlan + sum(~Ln{ai}.fixed); end
ecoOn = cfg.eco == 1 || (cfg.eco == 2 && nPlan < cfg.eco_n);
rsu.nplan(end+1, :) = [t, nPlan, ecoOn];
for ai = 1:2
    e = Ln{ai}; tau = best.tau{ai}; held = best.held{ai}; pulled = best.pulled{ai};
    for i = 1:numel(e.id)
        if e.fixed(i) || e.turn(i) || e.yld(i) || ~e.cav(i) || e.mov(i) == 'R', continue; end
        k = e.ps(i);
        keep = k > 0 && t < rsu.shp.tgt(k);       % keep repeating a given target
        if pulled(i) && tau(i) <= e.lo(i) - 0.29
            % asked to arrive earlier (drive up to the speed limit)
            kq = find(rsu.pul.id == e.id(i), 1);
            if isempty(kq)
                rsu.pul.id(end+1) = e.id(i); rsu.pul.gain(end+1) = e.lo(i) - tau(i);
            else
                rsu.pul.gain(kq) = max(rsu.pul.gain(kq), e.lo(i) - tau(i));
            end
            msgs(end+1) = struct('id', e.id(i), 'vadv', e.d(i) / max(tau(i), 0.5), ...
                'tgt', t + tau(i), 'spt', sStop, 'go', NaN, 'pull', true, 'hard', false); %#ok<AGROW>
            continue;
        end
        if e.cmd(i) && (held(i) || keep)
            % shaped: asked to arrive a little later (or held at its time)
            tm = min(tau(i), e.hi(i));
            if k == 0
                % only a real delay is stored (and then never taken back); a
                % hold at its natural time is a command for this step only,
                % so it ends when the plan no longer needs it
                if tm > e.nat(i) + 0.3
                    rsu.shp.id(end+1) = e.id(i); rsu.shp.nat(end+1) = t + e.nat(i);
                    rsu.shp.tgt(end+1) = t + tm; rsu.shp.t0(end+1) = t;
                    if e.cy(i) && tm > e.nat(i) + rsu.dmax, rsu.n_yield = rsu.n_yield + 1; end
                end
            else
                dcap = rsu.dmax; if e.cy(i), dcap = max(rsu.dmax, rsu.y_dmax); end
                rsu.shp.tgt(k) = max(rsu.shp.tgt(k), min(t + tm, rsu.shp.nat(k) + dcap));
                tm = max(tm, rsu.shp.tgt(k) - t);
            end
        elseif ecoOn && timeMsg && tau(i) > e.lo(i) + 0.5
            % eco: it has to wait anyway; arrive at the planned time
            tm = tau(i);
            if ~any(rsu.eco == e.id(i)), rsu.eco(end+1) = e.id(i); end
        else
            continue;
        end
        tg = t + tm;
        if ~timeMsg, tg = NaN; end                  % speed advice only: no binding time
        msgs(end+1) = struct('id', e.id(i), 'vadv', e.d(i) / max(tm, 0.5), ...
                             'tgt', tg, 'spt', sStop, 'go', NaN, 'pull', false, 'hard', ctl); %#ok<AGROW>
    end
end
if once, rsu.once_msgs = msgs; end
end

% ======================================================================
function rsu = planLog(rsu, t, Ln, T, S, best)
% Diagnosis log, one row per planned turner and candidate slot p (up to 4).
% The slot puts turner k after oncoming vehicle mb = c(p-1) and before
% ma = c(p) (c: the conflicting oncoming vehicles in lane order). Columns
% (PLOG_COLS of the former main_diagnose.m, see git history):
%  1 t           2 app (1 E, 2 W)  3 turner id   4 turner CAV   5 turner dist
%    to waiting point [m]   6 turner speed   7 n planned turners   8 slot p
%  9 n slots    10 lo_k (earliest go time from now)  11 slot usable alone
% 12 slot chosen (1) / other slot chosen (0) / no plan (-1)
% 13 mb id  14 mb CAV  15 lo_mb  16 Db (needed after mb)
% 17 ma id  18 ma CAV  19 lo_ma  20 Da (needed before ma)
% 21 have = lo_ma - max(lo_k, lo_mb + Db)   (room for Da; NaN if no ma)
% 22 short = Da - have  (> 0: the gap is too short without changes)
% 23 shape_ma = hi_ma - lo_ma (allowed delay of ma)
% 24 pull_mb = lo_mb - lo_adv_mb (allowed advance of mb)
% 25 why ma cannot be shaped: 0 can, 1 human, 2 too close (< d_cmd),
%    3 slow/queued (< v_cmd), 4 past stop line / fixed, 5 right-turner,
%    6 strict rule
% 26 why mb cannot be pulled (same codes)
% parts of the margins:  Db = dexit_mb - dent_k + PET + u_mb
%                        Da = tclr_k  - dent_ma + PET + u_ma
% 27 dexit_mb  28 dent_k (zone of mb)  29 u_mb
% 30 tclr_k (zone of ma)  31 dent_ma  32 u_ma  33 PET
% 34 turner moving at the waiting point (v_t0 > 0)
% 35 sigma_ma (prediction sd)   36 sigma_mb
% 37 ma speed  38 ma dist to stop line  39 mb speed  40 mb dist
if numel(rsu.plog) > 4e6, return; end            % memory guard
nT = numel(T);
for k = 1:nT
    ai = T(k).ai; e = Ln{ai}; f = Ln{3 - ai}; i = T(k).i;
    c = T(k).cidx; nsl = numel(c) + 1;
    for p = 1:min(nsl, 4)
        r = nan(1, 40);
        r(1:10) = [t, ai, T(k).id, e.cav(i), T(k).sp - e.s(i), e.v(i), nT, p, nsl, e.lo(i)];
        r(11) = any(S{k} == p);
        if isempty(best), r(12) = -1; else, r(12) = best.sl(k) == p; end
        lob = -inf; Db = 0;
        if p > 1
            mb = c(p - 1);
            Db = T(k).Db(mb); lob = f.lo(mb);
            r(13:16) = [f.id(mb), f.cav(mb), f.lo(mb), Db];
            r(24) = f.lo(mb) - f.lo_adv(mb);
            r(26) = whyNot(f, mb);
            r([27 28 29]) = T(k).part([1 2 5], mb)';
            r(36) = f.sd(mb); r(39:40) = [f.v(mb), f.d(mb)];
        end
        if p <= numel(c)
            ma = c(p);
            r(17:20) = [f.id(ma), f.cav(ma), f.lo(ma), T(k).Da(ma)];
            r(21) = f.lo(ma) - max(e.lo(i), lob + Db);
            r(22) = T(k).Da(ma) - r(21);
            r(23) = f.hi(ma) - f.lo(ma);
            r(25) = whyNot(f, ma);
            r([30 31 32]) = T(k).part([3 4 5], ma)';
            r(35) = f.sd(ma); r(37:38) = [f.v(ma), f.d(ma)];
        end
        r(33) = rsu.pet; r(34) = T(k).v_t0 > 0;
        rsu.plog(end + 1, :) = r;
    end
end
end

function w = whyNot(f, m)
% why an oncoming vehicle cannot be given a new shaping command (0 = it can)
if f.fixed(m),          w = 4;     % past its stop line
elseif f.mov(m) == 'R', w = 5;     % a right-turner (no conflict)
elseif ~f.cav(m),       w = 1;     % human driver
elseif f.strict,        w = 6;     % C4_STRICT: no shaping at all
elseif f.d(m) < f.dcmd, w = 2;     % too close to its stop line
elseif f.v(m) < f.vcmd, w = 3;     % slow (queued)
else,                   w = 0;
end
end

% ======================================================================
function sl = seqSlots(Ln, T, S, nat_k, h, adv, w_adv)
% successive slot search of [5]: turners in order of natural arrival, each
% takes its own lowest-cost slot given those already planned
nT = numel(T);
[~, ord] = sort(nat_k);
sl = zeros(1, nT);
for k = ord
    bJ = inf; bp = S{k}(end);
    for p = S{k}
        sl(k) = p;
        if ~laneOrderOk(T, sl), continue; end
        [ok, R] = evalBest(Ln, T, sl, h, adv, w_adv);
        if ok && R.J < bJ - 1e-9, bJ = R.J; bp = p; end
    end
    sl(k) = bp;
end
end

function [ok, R] = evalBest(Ln, T, sl, h, adv, w_adv)
% the better of: no vehicle pulled forward / CAVs before each slot pulled
[ok, tau, held, J, pulled] = evalSlots(Ln, T, sl, h, false, w_adv);
R = struct('tau', {tau}, 'held', {held}, 'pulled', {pulled}, 'J', J);
if adv
    [ok2, tau2, held2, J2, pulled2] = evalSlots(Ln, T, sl, h, true, w_adv);
    if ok2 && (~ok || J2 < J - 1e-9)
        ok = true; R = struct('tau', {tau2}, 'held', {held2}, 'pulled', {pulled2}, 'J', J2);
    end
end
end

function [ok, tau, held, J, pulled] = evalSlots(Ln, T, sl, h, pull, w_adv)
% times of a slot assignment (sl(k) = 0: turner k not planned); with pull,
% the CAVs before each turner's slot start from their earliest time lo_adv
tau = {Ln{1}.lo, Ln{2}.lo};
held = {false(size(Ln{1}.lo)), false(size(Ln{2}.lo))};
pulled = held;
if pull
    for k = 1:numel(T)
        if sl(k) == 0, continue; end
        bi = 3 - T(k).ai; c = T(k).cidx;
        for j = 1:min(sl(k) - 1, numel(c))
            m = c(j);
            if Ln{bi}.lo_adv(m) < tau{bi}(m) - 0.3      % only worth a message from 0.3 s
                tau{bi}(m) = Ln{bi}.lo_adv(m); pulled{bi}(m) = true;
            end
        end
    end
end
for it = 1:30
    changed = false;
    for ai = 1:2
        e = Ln{ai};
        for i = 2:numel(e.id)
            if e.fixed(i), continue; end
            nt = tau{ai}(i - 1) + h;
            if tau{ai}(i) < nt - 1e-9, tau{ai}(i) = nt; changed = true; end
        end
    end
    for k = 1:numel(T)
        p = sl(k);
        if p == 0, continue; end
        ai = T(k).ai; bi = 3 - ai; f = Ln{bi};
        tk = tau{ai}(T(k).i);
        c = T(k).cidx;
        for j = 1:min(p - 1, numel(c))
            tk = max(tk, tau{bi}(c(j)) + T(k).Db(c(j)));
        end
        if tk > tau{ai}(T(k).i) + 1e-9, tau{ai}(T(k).i) = tk; changed = true; end
        for j = p:numel(c)
            m = c(j);
            behindHeld = m > 1 && held{bi}(m - 1) && f.hold(m - 1) && tau{bi}(m) <= tau{bi}(m - 1) + h + 1e-6;
            if f.hold(m) || behindHeld, mg = T(k).DaC(m); else, mg = T(k).Da(m); end
            req = tk + mg;
            if tau{bi}(m) < req - 1e-9
                tau{bi}(m) = req; changed = true;
                if f.cmd(m), held{bi}(m) = true; end
            elseif f.hold(m) && f.lo(m) < tk + T(k).Da(m) - 1e-9
                held{bi}(m) = true;           % only safe because it is held
            end
        end
    end
    if ~changed, break; end
end
ok = ~changed;
J = 0;
for ai = 1:2
    e = Ln{ai}; x = tau{ai};
    for i = 1:numel(e.id)
        if x(i) < e.lo(i) - 0.01
            % earlier than lo only as a pulled CAV, by at least 0.3 s (the
            % smallest change that is sent as a message)
            if ~pulled{ai}(i) || x(i) < e.lo_adv(i) - 0.01 || x(i) > e.lo(i) - 0.3 + 0.01
                ok = false; return;
            end
            continue;
        end
        pulled{ai}(i) = false;                     % not earlier after all
        if x(i) <= e.lo(i) + 0.01, continue; end
        if e.fixed(i), ok = false; return; end
        if e.turn(i) || e.yld(i), continue; end
        if i > 1 && x(i) <= x(i - 1) + h + 0.01, continue; end     % pushed by the one ahead
        if e.cmd(i) && x(i) <= e.hi(i) + 0.01, continue; end     % commanded within its limit
        ok = false; return;
    end
    % green rule: a vehicle that can still make this green (lo and nat before
    % its end) must not be planned after it. Not for a turner, a vehicle
    % stuck behind a waiting turner, or one behind a planned turner of its
    % own lane (its time follows that turner, not a shaping command).
    if isfinite(e.gend)
        tk = [T.ai] == ai & reshape(sl, 1, []) > 0;
        firstT = min([T(tk).i, inf]);
        for i = 1:numel(e.id)
            if e.fixed(i) || e.turn(i) || e.yld(i) || e.mov(i) == 'R' || i > firstT, continue; end
            if e.lo(i) <= e.gend && e.nat(i) <= e.gend && x(i) > e.gend + 0.01
                ok = false; return;
            end
        end
    end
    m = ~e.fixed;
    dd = x(m) - e.nat(m);
    J = J + sum(max(dd, 0).^2) + w_adv * sum(min(dd, 0).^2);
end
end

function ok = laneOrderOk(T, sl)
% two turners of the same lane take their slots in lane order
ok = true;
for k = 1:numel(T)
    for q = 1:numel(T)
        if T(k).ai == T(q).ai && T(k).i < T(q).i && sl(k) > 0 && sl(q) > 0 && sl(q) < sl(k)
            ok = false; return;
        end
    end
end
end

function e = addE(e, id, mov, cav, fixed, d, v, s, lo, sd, turn)
e.id(end+1) = id; e.mov(end+1) = mov; e.cav(end+1) = cav; e.fixed(end+1) = fixed;
e.d(end+1) = d; e.v(end+1) = v; e.s(end+1) = s; e.lo(end+1) = lo; e.sd(end+1) = sd;
e.turn(end+1) = turn;
end

function e = pick(e, k)
f = fieldnames(e);
for j = 1:numel(f), e.(f{j}) = e.(f{j})(k); end
end

function r = rowFor(rows, G, o, mov)
% conflict row of a turner with a vehicle of approach o and movement mov
r = [];
if mov == 'R' || isempty(rows), return; end
q = G.idx.([o mov]);
k = find(rows(:, 1) == q, 1);
if ~isempty(k), r = rows(k, :); end
end
