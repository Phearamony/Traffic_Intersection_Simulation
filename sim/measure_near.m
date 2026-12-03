function M = measure_near(V, G)
%MEASURE_NEAR  What the CAVs tell the RSU about when vehicles will arrive.
%
%   M = measure_near(V, G)
%   Continuous measurement update (cfg.kfall, C4): every step, with the
%   normal uplink, the RSU gets an observed stop-line arrival time for the
%   straight and left-turning vehicles of the east-west approaches that are
%   moving and before their stop line, and corrects its predictions with it
%   before it plans (rsu_plan, measurement update). This is the correction
%   step of a Kalman filter: the PI-GPR prediction is the prior, this is
%   the observation.
%     CAV            its own MPC plan (planS, 10 s ahead): the time its
%                    planned position reaches the stop line (only if that
%                    is within the plan; a plan that stops before the line,
%                    at a red light or in a queue, reports nothing)
%     human driver   seen by a CAV within SENSE of it (same approach: along
%                    the road; opposite approach: through the junction):
%                    current acceleration up to its desired speed, a braking
%                    vehicle at constant speed (as in turn_gap_ok, mode 'cav')
%   M = [id, tau] rows, tau in seconds from now.

SENSE = 100;                               % [m] on-board sensing range
M = zeros(0, 2);
cav = find([V.isCAV]);
if isempty(cav), return; end
dc = arrayfun(@(u) G.P(u.p).s_stop - u.s, V(cav));      % CAVs: distance to their stop line
ac = [V(cav).app];
dtp = G.C.DT;
for j = 1:numel(V)
    if V(j).mov == 'R' || ~any(V(j).app == 'EW'), continue; end
    d = G.P(V(j).p).s_stop - V(j).s;
    if d <= 0 || V(j).v < 0.5, continue; end            % past its line, or stopped (red, queue)
    if V(j).isCAV
        ps = V(j).planS(:); sS = G.P(V(j).p).s_stop;
        if numel(ps) < 2, continue; end
        k = find(ps >= sS, 1);
        if ~isempty(k)
            p0 = V(j).s; if k > 1, p0 = ps(k - 1); end
            tau = (k - 1) * dtp + dtp * (sS - p0) / max(ps(k) - p0, 1e-6);
        else
            continue;                                   % not at its line within its plan: nothing to report
        end
        M(end+1, :) = [V(j).id, tau]; %#ok<AGROW>
        continue;
    end
    same = ac == V(j).app;
    opp = any(ac == 'EW') & ~same & any(ac' == 'EW', 2)';
    dist = inf(size(cav));
    dist(same) = abs(dc(same) - d);
    dist(opp) = max(dc(opp), 0) + d;                    % through the junction
    if min(dist) > SENSE, continue; end
    if V(j).a > 0
        tau = travel_time(d, V(j).v, V(j).a, max(V(j).Vd, V(j).v));
    else
        tau = d / V(j).v;
    end
    M(end+1, :) = [V(j).id, tau]; %#ok<AGROW>
end
end
