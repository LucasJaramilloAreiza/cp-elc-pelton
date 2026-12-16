function [Y, m] = motor_update(m, t, cmd, V, dt)
% Motor state machine: off -> start (locked rotor, accel ~ V^2, stall < 0.6 pu) -> run
Y = 0;
if ~cmd || t < m.lock_until, m.state = 0; return; end
if m.state == 0, m.state = 1; m.prog = 0; m.tin = 0; m.starts = m.starts + 1; end
if m.state == 1
  m.tin = m.tin + dt;
  if V >= 0.6, m.prog = m.prog + dt*V^2/m.tacc; end
  if m.prog >= 1
    m.state = 2;
  elseif m.tin > 4*m.tacc
    m.state = 0; m.lock_until = t + 120; m.failed = m.failed + 1; return;
  end
  Y = m.Yst; return;
end
Y = m.Yrun;
end
