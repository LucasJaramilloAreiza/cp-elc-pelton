% RUN_TRANSIENTS  Scenarios S1 (load rejection), S2 (mill start), S5 (controller failure).
% v0.3. The consumer relay (OV/UV trips) and the black start S6 are only in the Python SIL.
% PRELIMINARY - assumed parameters. Runs in MATLAB R2019b+ or GNU Octave 6+.
rej = @(t) 4500*(t < 2) + 500*(t >= 2);
% v0.3: DOL started unloaded (t_acc 0.5 s) vs DOL loaded (1.5 s) vs soft starter
MILL_SOFT = [1500 0.80 3 0.60 1.5];  MILL_DOL = [1500 0.80 5 0.50 1.5];  MILL_DOL_UNL = [1500 0.80 5 0.50 0.5];
s1e = sim_transient(8, rej);
s1b = sim_transient(8, rej, [], inf, 'ballast');
fprintf('S1  ELC: fmax = %.2f Hz, Vmax = %.3f pu\n', max(s1e(:,2)), max(s1e(:,3)));
fprintf('S1  ballast: fmax(8 s) = %.1f Hz, reaches 66 Hz %.3f s after step\n', ...
        max(s1b(:,2)), s1b(find(s1b(:,2) > 66, 1), 1) - 2);
s2d = sim_transient(8, @(t) 2000, MILL_DOL, 1.0);
s2s = sim_transient(8, @(t) 2000, MILL_SOFT, 1.0);
s2u = sim_transient(8, @(t) 2000, MILL_DOL_UNL, 1.0);
tb = @(x) sum(x(:,3) < 0.75)*1e-3;   % time below the UV setting (relay trips at 2 s)
fprintf('S2  DOL loaded  : fmin = %.2f Hz, Vmin = %.3f pu, %.2f s < 0.75\n', min(s2d(:,2)), min(s2d(:,3)), tb(s2d));
fprintf('S2  DOL unloaded: fmin = %.2f Hz, Vmin = %.3f pu, %.2f s < 0.75\n', min(s2u(:,2)), min(s2u(:,3)), tb(s2u));
fprintf('S2  soft loaded : fmin = %.2f Hz, Vmin = %.3f pu, %.2f s < 0.75\n', min(s2s(:,2)), min(s2s(:,3)), tb(s2s));
s5n = sim_transient(10, rej, [], inf, 'elc', 1.0, []);
s5w = sim_transient(10, rej, [], inf, 'elc', 1.0, 0.3);
[s5o, ost] = sim_transient(10, rej, [], inf, 'elc', 1.0, [], [64 0.2 1.5]);
fprintf('S5  no fail-safe: fmax = %.1f Hz | watchdog: fmax = %.2f Hz, f(10 s) = %.1f Hz | OS relay: fmax = %.1f Hz (trip %.2f s)\n', ...
        max(s5n(:,2)), max(s5w(:,2)), s5w(end,2), max(s5o(:,2)), ost);
try
figure('Position', [100 100 900 300]);
subplot(1,3,1); plot(s1b(:,1), s1b(:,2), s1e(:,1), s1e(:,2)); xlabel('t [s]'); ylabel('f [Hz]'); legend('ballast','PI-ELC'); title('S1');
subplot(1,3,2); plot(s2d(:,1), s2d(:,3), s2u(:,1), s2u(:,3), s2s(:,1), s2s(:,3)); xlabel('t [s]'); ylabel('V [pu]'); legend('DOL loaded','DOL unloaded','soft start'); title('S2');
subplot(1,3,3); plot(s5n(:,1), s5n(:,2), s5w(:,1), s5w(:,2), s5o(:,1), s5o(:,2)); xlabel('t [s]'); ylabel('f [Hz]');
legend('no fail-safe','watchdog','OS relay'); title('S5');
print('-dpng', 'transients_matlab.png');
catch err
  fprintf('Plot skipped: %s\n', err.message);
end
