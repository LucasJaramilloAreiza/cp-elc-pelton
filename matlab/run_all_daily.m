% RUN_ALL_DAILY  3 schemes x 2 seasons + DSM with PF correction (v0.3).
S = {'classic', 'ufls', 'dsm'}; Q = [1.0 0.6];
pr = @(R) fprintf('%-8s q=%.1f trips=%3d crit_t=%5.1f%% res_t=%5.1f%% ENS_res=%5.1f%% E=%5.1f kWh mill=%5.1f%% pump=%.1f h Imax=%.3f t>1.05=%4.0f min vmin=%.3f\n', ...
  R.scheme, R.q, R.trips, R.crit_time_avail, R.res_time_avail, R.ENS_pct_res, R.E_cons_kWh, R.mill_done_pct, R.pump_h, R.I_max_1min, R.t_over_105_min, R.vmin);
for q = Q
  for i = 1:3
    R = run_daily(S{i}, q); pr(R);
  end
end
R = run_daily('dsm', 1.0, [], [], 0.95); fprintf('PFC 0.95: '); pr(R);
