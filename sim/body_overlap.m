function O = body_overlap(R, G)
%BODY_OVERLAP  Pairs of vehicles whose bodies (VEH_L x VEH_W rectangles)
%   overlap at any logged step inside the junction area, for every pair of
%   paths (opposing right turns included). Measurement only.
%   O.n_pairs   number of vehicle pairs that overlapped
%   O.n_rr      of these, pairs of opposing right-turners
%   O.list      [t id1 id2 path1 path2] first overlap of each pair
%   O.min_gap   smallest distance between two bodies inside the area [m]
%               (0 = touching or overlapping)
if nargin < 2, G = geom_build(); end
C = G.C; P = G.P; L = R.log;
Lh = C.VEH_L / 2; Wh = C.VEH_W / 2;
% body center = front position minus half a length
sc = L(:, 3) - Lh;
xc = nan(size(sc)); yc = xc; ps = xc;
for p = 1:numel(P)
    m = L(:, 6) == p & sc >= P(p).s(1) & sc <= P(p).s(end);
    xc(m) = interp1(P(p).s, P(p).x, sc(m));
    yc(m) = interp1(P(p).s, P(p).y, sc(m));
    ps(m) = interp1(P(p).s, P(p).psi, sc(m));
end
rot = zeros(numel(P), 1);      % path heading offset per approach
for p = 1:numel(P), rot(p) = atan2(P(p).y(2) - P(p).y(1), P(p).x(2) - P(p).x(1)) - P(p).psi(1); end
ps = ps + rot(max(L(:, 6), 1));
inA = abs(xc) < 15 & abs(yc) < 15;
O.list = zeros(0, 5); O.min_gap = Inf;
T = unique(L(inA, 1));
seen = containers.Map('KeyType', 'char', 'ValueType', 'logical');
for k = 1:numel(T)
    m = find(inA & L(:, 1) == T(k));
    if numel(m) < 2, continue; end
    for a = 1:numel(m) - 1
        for b = a + 1:numel(m)
            i = m(a); j = m(b);
            d = hypot(xc(i) - xc(j), yc(i) - yc(j));
            if d > 2 * hypot(Lh, Wh), continue; end
            A = rect(xc(i), yc(i), ps(i), Lh, Wh); B = rect(xc(j), yc(j), ps(j), Lh, Wh);
            [ov, gap] = sat(A, B);
            O.min_gap = min(O.min_gap, gap);
            if ov
                key = sprintf('%d_%d', min(L(i, 2), L(j, 2)), max(L(i, 2), L(j, 2)));
                if ~isKey(seen, key)
                    seen(key) = true;
                    O.list(end + 1, :) = [T(k), L(i, 2), L(j, 2), L(i, 6), L(j, 6)]; %#ok<AGROW>
                end
            end
        end
    end
end
O.n_pairs = size(O.list, 1);
isR = [P.mov] == 'R';
O.n_rr = 0;
for r = 1:O.n_pairs
    p1 = O.list(r, 4); p2 = O.list(r, 5);
    if isR(p1) && isR(p2) && P(p1).app ~= P(p2).app, O.n_rr = O.n_rr + 1; end
end
end

function c = rect(x, y, p, Lh, Wh)
u = [cos(p), sin(p)]; n = [-sin(p), cos(p)];
c = [x, y] + [Lh*u + Wh*n; Lh*u - Wh*n; -Lh*u - Wh*n; -Lh*u + Wh*n];
end

function [ov, gap] = sat(A, B)
% separating axis test; gap = largest separation along the four axes
gap = -Inf;
for Q = {A, B}
    q = Q{1};
    for k = 1:2
        e = q(k + 1, :) - q(k, :); ax = [-e(2), e(1)] / norm(e);
        pa = A * ax'; pb = B * ax';
        gap = max(gap, max(min(pb) - max(pa), min(pa) - max(pb)));
    end
end
ov = gap < 0; gap = max(gap, 0);
end
