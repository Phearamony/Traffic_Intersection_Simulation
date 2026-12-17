function C = geom_constants()
%GEOM_CONSTANTS  Fixed numbers of the intersection and the vehicles.
C.DS       = 0.25;   % [m]   path sampling
C.L_APP    = 150;    % [m]   entry distance before the center
C.L_EXIT   = 170;    % [m]   exit distance after the center
C.STOP     = 10;     % [m]   stop line distance before the center
C.LANE     = 1.5;    % [m]   lane center offset (lane width 3 m)
C.R_RIGHT  = 8.75;   % [m]   right-turn radius: passes 1.5 m inside the junction center, so
                     %       opposing right-turners stay 3.0 m apart (Japanese rule). Until
                     %       7 Dec 2026 it was 6.0 (0.36 m inside, paths 0.7 m apart: bodies
                     %       could overlap). ABL_RRIGHT=6 reproduces the old results exactly.
r = str2double(getenv('ABL_RRIGHT'));
if isfinite(r) && r > 0, C.R_RIGHT = r; end
C.R_LEFT   = 4.5;    % [m]   left-turn radius
% Safety rules: the first three on by default since 14 Dec 2026 (steps 25 to
% 30), the commit point since 17 Dec 2026 (steps 32 to 34). Set an ABL_
% variable to 0 to reproduce results from before those dates.
%   Lane-clear rule (ABL_LANECLEAR): a vehicle ahead keeps blocking the
%     approach lane until its whole body has left it (s_lane), not as soon as
%     its rear passes the arc start (s_div). 0 = old rule.
C.LANE_CLEAR = 1;
v = str2double(getenv('ABL_LANECLEAR')); if isfinite(v), C.LANE_CLEAR = v; end
%   Gap buffer (ABL_GAPBUF): extra seconds a CAV turner's own gap check adds
%     to PET_MIN (1.5 s), so an accepted gap cannot measure below the conflict
%     limit. 0 = old rule.
C.GAP_BUF = 0.1;
v = str2double(getenv('ABL_GAPBUF')); if isfinite(v), C.GAP_BUF = v; end
%   Yellow decision (ABL_YLATCH): at the start of the yellow each vehicle
%     decides once (stop if it can at 3 m/s2, else go) and keeps it; the
%     turners' gap check uses the same decision. 0 = old rule (re-decided
%     every step).
C.YLATCH = 1;
v = str2double(getenv('ABL_YLATCH')); if isfinite(v), C.YLATCH = v; end
%   Commit point (ABL_COMMITPT, steps 32 to 34, default since 17 Dec 2026): a
%     turner rolling toward its waiting point on a "go" commits once it can no
%     longer stop there at 3 m/s2, so a later "blocked" cannot stop it at the
%     line. 0 = old rule (re-decided every step until the waiting point).
C.COMMITPT = 1;
v = str2double(getenv('ABL_COMMITPT')); if isfinite(v), C.COMMITPT = v; end
C.A_LAT    = 3.0;    % [m/s2] lateral acceleration limit on arcs
C.V_MAX    = 30;     % [m/s]   physical upper bound of the models
C.V_LIM    = 50/3.6; % [m/s]   speed limit (50 km/h, urban road, as in [5])
C.V_DES0   = 12.8;   % [m/s]   typical desired speed (IDM forward simulation of the RSU)
C.D_CONF   = 2.6;    % [m]   center distance below which two paths conflict
C.MERGE_LEN = 6;     % [m]   length of a merge zone
C.WAIT_GAP = 0.5;    % [m]   right-turn waiting point before its conflict zone
C.VEH_L    = 4.0;    % [m]   vehicle length
C.VEH_W    = 1.8;    % [m]   vehicle width
C.SPAWN_GAP = 8;     % [m]   minimum free length at the entry to spawn
C.DT       = 0.5;    % [s]   simulation step
% signal plan (same as every earlier script): cycle 120 s
C.CYCLE = 120;
C.G_NS = [0, 54.5];  C.Y_NS = [54.5, 58];     % NS green, NS yellow
C.G_EW = [60, 114.5]; C.Y_EW = [114.5, 118];  % EW green, EW yellow
end
