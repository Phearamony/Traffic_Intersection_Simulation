function E = rsu_results(rsu)
%RSU_RESULTS  What the RSU hands back at the end of a run.
E.samples = rsu.samples;
E.evalrows = rsu.evalrows;
E.shp = rsu.shp; E.pul = rsu.pul; E.eco = rsu.eco;
if isfield(rsu, 'nplan'), E.nplan = rsu.nplan; end
E.diag = rsu.diag; E.plog = rsu.plog; E.n_yield = rsu.n_yield;
E.kf = rsu.kf; E.reqlog = rsu.reqlog;
E.plans = rsu.plans; E.noslot = rsu.noslot; E.online_n = rsu.online_n;
end
