function L = load_profiles()
% Synthetic 24-h, 1-min demand of the vereda [A]. NOTE: the random noise
% differs from the Python version (different RNG), shapes are identical.
h = (0:1439)'/60;
p = 500*ones(1440,1);
p(h>=5 & h<7) = 1400; p(h>=7 & h<17) = 800; p(h>=17 & h<18) = 1800;
p(h>=18 & h<21) = 3000; p(h>=21 & h<23) = 1600; p(h>=23) = 800;
k = ones(15,1)/15; pp = conv([p(end-6:end); p; p(1:7)], k, 'same'); p = pp(8:end-7);
randn('seed', 7); p = max(p.*(1 + 0.05*randn(1440,1)), 100);
L.res = p*[0.36 0.33 0.31];                 % feeders A, B, C
L.crit = 150 + 400*(h>=7 & h<13);
L.MILL = [1500 0.80 5 0.50 0.5];            % v0.3: DOL, started unloaded
L.MILL_SOFT = [1500 0.80 3 0.60 1.5];       % soft starter (comparison)
L.PUMP = [750 0.75 5 0.50 0.6]; L.PUMP_H = 4;
L.MILL_JOBS = [7.5 40; 12.0 30; 18.5 45];   % request hour, minutes
L.PUMP_TIMER = [16 20];
end
