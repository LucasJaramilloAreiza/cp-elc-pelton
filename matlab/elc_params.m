function p = elc_params(q_scale)
% ELC_PARAMS  Plant parameters (v0.3). [A] = ASSUMED, replace with design data.
if nargin < 1, q_scale = 1.0; end
p.rho = 1000; p.g = 9.81;
p.H = 45;            % net head [m]                         [A]
p.Q = 0.0165;        % design flow, fixed nozzle [m3/s]     [A]
p.q_scale = q_scale; % 0.6 = dry-season nozzle insert       [A]
p.Cv = 0.97;         % nozzle velocity coefficient          [A]
p.k = 0.80;          % bucket factor                        [A]
p.D = 0.362;         % runner pitch diameter [m]            [A]
p.b = 0.010;         % bearing friction [N m s]             [A]
p.N = 72/28;         % belt ratio (design)
p.eta_b = 0.96;      % belt efficiency                      [A]
p.Sb = 5000; p.Vn = 230; p.In = 21.8; p.poles = 4; p.fn = 60;  % ST-5 manual
p.Ra = 0.10;         % armature resistance [pu]             [A]
p.Xs = 0.35;         % effective reactance at 60 Hz [pu]    [A]
p.beta = 1.5;        % EMF ~ f^beta (harmonic excitation)   [A]
p.Emax = 1.35;       % saturation limit [pu]                [A]
p.Pfe = 150; p.Pfw = 150; p.P0 = p.Pfe + p.Pfw;            % [A]
p.J = 0.25;          % inertia at generator shaft [kg m2]   [A]
p.Pdmax = 6000; p.nst = 5; p.nmax = 2^p.nst - 1; p.lsb = p.Pdmax/p.nmax;
p.kappa = abs(1 + p.Ra + 1i*p.Xs) - 1;   % harmonic-excitation compounding
p.vj = p.Cv*sqrt(2*p.g*p.H);
p.wn = 2*pi*p.fn/(p.poles/2);
end
