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
% Follower rule (13 Dec 2026, step 25). 0 = a vehicle ahead stops blocking the
% approach lane when its rear passes s_div (arc start); 1 = only when its whole
% body has left the lane (s_lane). ABL_LANECLEAR overrides.
C.LANE_CLEAR = 0;
v = str2double(getenv('ABL_LANECLEAR')); if isfinite(v), C.LANE_CLEAR = v; end
% Extra seconds a CAV turner's own gap check adds to PET_MIN (1.5 s), so a gap
% accepted at the limit cannot measure below the conflict limit. ABL_GAPBUF overrides.
C.GAP_BUF = 0;
v = str2double(getenv('ABL_GAPBUF')); if isfinite(v), C.GAP_BUF = v; end
% Yellow decision (14 Dec 2026, step 28). 0 = each step a vehicle stops at a
% yellow if it can at 3 m/s2; 1 = it decides once at the start of the yellow
% (stop if it can at 3 m/s2, else go) and keeps that decision, and the turners'
% gap check uses the same decision. ABL_YLATCH overrides.
C.YLATCH = 0;
v = str2double(getenv('ABL_YLATCH')); if isfinite(v), C.YLATCH = v; end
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
