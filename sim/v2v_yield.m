function [V, ny] = v2v_yield(V, G, sig, sigT, t)
%V2V_YIELD  Courtesy yield decided by the oncoming CAV itself, without an RSU.
%
%   [V, ny] = v2v_yield(V, G, sig, sigT, t)
%   Baseline V2V_YIELD: the same courtesy yield as C4 (rsu_plan, cfg.yield),
%   but every oncoming CAV decides on its own from what it receives over V2V.
%   No plan, no RSU. ny = number of new yields this step.
%
%   For each right-turning CAV within 40 m of its stop line or past it (the
%   window of its own gap check) whose
%   own gap check (turn_gap_ok, mode 'cav') says no, the oncoming vehicle
%   that blocks it yields if all of these hold (the C4 yield limits):
%     it is a CAV, straight or left, moving (v >= 5 m/s) and at least 40 m
%     from its stop line, and not yielding already;
%     nobody is close behind it: the next vehicle of its approach is at
%     least 4 s behind (so no other vehicle is slowed);
%     the extra delay it needs is within its yield cap:
%       r = min(1 - sqrt(1 - a d / v^2), 1 - 0.6),  a = 1 m/s2
%       cap = min(3 s, 0.5 (d / v) (1 / (1 - r) - 1));
%     it still reaches its stop line before its green ends;
%     with the yield, the turner's own gap check says go.
%   It then announces over V2V a firm arrival time at its stop line
%   (msg.tgt, hard): its MPC stays behind the line until then, and the
%   turner's gap check counts on it.

R_MIN = 40; D_CMD = 40; V_CMD = 5; H_FREE = 4; Y_DMAX = 3; Y_VFRAC = 0.6; A_Y = 1.0;
C = G.C; ny = 0;
for k = find([V.mov] == 'R' & [V.isCAV] & ~[V.committed])
    Pk = G.P(V(k).p);
    if V(k).s < Pk.s_stop - R_MIN, continue; end
    [ok, why] = turn_gap_ok(k, V, G, sig, 'cav', 1.5 + G.C.GAP_BUF);
    if ok || isempty(why) || why(2) < 0, continue; end
    j = find([V.id] == why(1), 1);
    if isempty(j) || ~V(j).isCAV || V(j).mov == 'R', continue; end
    Pj = G.P(V(j).p); d = Pj.s_stop - V(j).s; v = V(j).v;
    if d < D_CMD || v < V_CMD, continue; end
    m = V(j).msg;
    if ~isempty(fieldnames(m)) && isfield(m, 'hard') && m.hard && isfinite(m.tgt) && t < m.tgt, continue; end
    % nobody close behind it on its approach
    b = find([V.app] == V(j).app & [V.s] < V(j).s);
    if ~isempty(b) && (V(j).s - max([V(b).s])) / v < H_FREE, continue; end
    % extra delay it needs, and its cap
    need = why(3) - why(2) + 0.2;
    r = min(1 - sqrt(max(0, 1 - A_Y * d / v^2)), 1 - Y_VFRAC);
    cap = min(Y_DMAX, 0.5 * d / v * (1 / (1 - r) - 1));
    if need > cap, continue; end
    % still makes its green
    tArr = d / v + need;
    if ~strcmp(sig.(V(j).app), 'green'), continue; end
    gEnd = sigT.(V(j).app)(2) - (C.Y_EW(2) - C.Y_EW(1)) - t;
    if tArr > gEnd, continue; end
    % announce, and keep it only if the turner can now go
    V2 = V;
    V2(j).msg = struct('vadv', NaN, 'tgt', t + tArr, 'spt', Pj.s_stop, 'go', NaN, 'pull', false, 'hard', true);
    V2(j).msg_rx = t;
    if turn_gap_ok(k, V2, G, sig, 'cav', 1.5 + G.C.GAP_BUF)
        V = V2; ny = ny + 1;
    end
end
end
