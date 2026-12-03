function e = cav_earliest(veh, G)
%CAV_EARLIEST  The earliest arrival a CAV reports to the RSU with its state.
%
%   e = cav_earliest(veh, G)
%   What the vehicle could do if the RSU told it to go now: accelerate at
%   1.5 m/s2 up to the speed limit to its stop line; a right-turner then
%   drives at its curve speed to its waiting point. It is sent with every
%   uplink message (cfg.cavwin, C4), so the RSU does not have to predict a
%   CAV from a motion that follows the RSU's own commands (that prediction
%   repeats a slow approach the RSU asked for and keeps the plan late).
%   Reference point: the stop line, for a right-turner its waiting point.
%   e in seconds from the time of the message; NaN once it is past it.
%   Lane order, the signal and the vehicles ahead are applied by the RSU.

C = G.C; P = G.P(veh.p); A = 1.5;
e = NaN;
if veh.mov == 'R'
    if veh.committed, return; end
    vt = min(P.vcurve(P.kappa > 0));
    if veh.s < P.s_stop
        e = travel_time(P.s_stop - veh.s, veh.v, A, C.V_LIM) + (P.s_wait - P.s_stop) / vt;
    elseif veh.s <= P.s_wait + 0.05
        e = travel_time(P.s_wait - veh.s, veh.v, A, vt);
        if P.s_wait - veh.s < 0.3, e = 0; end
    end
elseif veh.s < P.s_stop
    e = travel_time(P.s_stop - veh.s, veh.v, A, C.V_LIM);
end
end
