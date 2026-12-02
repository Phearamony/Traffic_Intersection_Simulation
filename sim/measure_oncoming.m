function M = measure_oncoming(i, V, G)
%MEASURE_ONCOMING  What a waiting right-turner measures about the oncoming vehicles.
%
%   M = measure_oncoming(i, V, G)
%   Used in the request-confirm protocol (cfg.gomode = 'confirm'): when the
%   turner's own gap check says go but its RSU go time is still ahead, it
%   sends these measurements to the RSU, which corrects its predictions with
%   them and replans (rsu_plan, measurement update).
%
%   For every oncoming straight or left-turning vehicle still before its stop
%   line and moving, the turner predicts its stop-line arrival time from now
%   the same way as its own gap check (turn_gap_ok, mode 'cav'): it keeps its
%   current acceleration up to its desired speed; a braking vehicle is taken
%   at constant speed. CAVs are known over V2V, human drivers only within
%   the on-board sensing range SENSE.
%   M = [id, tau] rows, tau in seconds from now.

SENSE = 100;                               % [m] on-board sensing range for human drivers
apps = 'EW';
o = apps(apps ~= V(i).app);               % only east-west turners are planned by the RSU
M = zeros(0, 2);
if numel(o) ~= 1, return; end
for j = 1:numel(V)
    if V(j).app ~= o || V(j).mov == 'R', continue; end
    d = G.P(V(j).p).s_stop - V(j).s;
    if d <= 0 || V(j).v < 0.5, continue; end            % past its line, or stopped (red, queue)
    if ~V(j).isCAV && d > SENSE, continue; end
    if V(j).a > 0
        tau = travel_time(d, V(j).v, V(j).a, max(V(j).Vd, V(j).v));
    else
        tau = d / V(j).v;
    end
    M(end+1, :) = [V(j).id, tau]; %#ok<AGROW>
end
end
