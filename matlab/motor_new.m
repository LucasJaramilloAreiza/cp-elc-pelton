function m = motor_new(p, spec)
% spec = [P pf kst pfst tacc]
m.Yrun = motor_Y(p, spec(1), spec(2), false);
m.Yst = motor_Y(p, spec(1), spec(2), true, spec(3), spec(4));
m.tacc = spec(5); m.state = 0; m.prog = 0; m.tin = 0; m.lock_until = -1;
m.starts = 0; m.failed = 0;
end
