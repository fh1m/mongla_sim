function [nu_dot, terms] = body_accel (cfg, R, nu, tau)
  % Independent stationary-water 6DOF reference, SI and body FLU / world ENU.
  % Order: (vx,vy,vz,wx,wy,wz). R maps FLU vectors to ENU. Oriented moment
  % arms are expressed from the same body origin as M and the input wrench.
  % No current and no simulator integration: one solver owns vehicle state.
  % See Fossen (2021), Handbook of Marine Craft Hydrodynamics and Motion Control.
  if nargin != 4 || !isequal (size (R), [3, 3]) || ...
     norm (R' * R - eye (3), 'fro') > 1e-9 || abs (det (R) - 1) > 1e-9
    error ('Expected a proper FLU-to-ENU rotation');
  endif
  nu = nu(:); tau = tau(:);
  if numel (nu) != 6 || numel (tau) != 6 || any (!isfinite ([nu; tau; R(:)]))
    error ('Expected finite six-element velocity and wrench');
  endif
  M = cfg.M_rb + cfg.M_added;
  if !isequal (size (M), [6, 6]) || any (!isfinite (M(:))) || ...
     norm (M-M', 'fro') > 1e-9
    error ('Expected symmetric six-by-six mass matrix');
  endif
  [~, chol_result] = chol (M);
  if chol_result != 0
    error ('Mass matrix must be positive definite');
  endif
  dl = cfg.drag_lin(:); dq = cfg.drag_quad(:);
  if numel (dl) != 6 || numel (dq) != 6 || any ([dl; dq] < 0) || ...
     any (!isfinite ([dl; dq; cfg.weight_N; cfg.buoyancy_N])) || ...
     cfg.weight_N < 0 || cfg.buoyancy_N < 0
    error ('Invalid drag coefficients, weight, or buoyancy');
  endif
  if numel (cfg.cg_m) != 3 || numel (cfg.cb_m) != 3 || ...
     any (!isfinite ([cfg.cg_m(:); cfg.cb_m(:)]))
    error ('Expected finite CG and CB vectors');
  endif
  v = nu(1:3); w = nu(4:6);
  momentum = M * nu;
  p = momentum(1:3); h = momentum(4:6);
  terms.coriolis = [cross(w, p); cross(v, p) + cross(w, h)];
  terms.drag = dl .* nu + dq .* abs(nu) .* nu;
  weight = R' * [0; 0; -cfg.weight_N];
  buoy = R' * [0; 0; cfg.buoyancy_N];
  terms.hydrostatic = [weight + buoy; cross(cfg.cg_m(:), weight) + cross(cfg.cb_m(:), buoy)];
  nu_dot = M \ (tau - terms.coriolis - terms.drag + terms.hydrostatic);
endfunction

%!test
%! cfg.M_rb = diag([10,10,10,.1,.3,.3]);
%! cfg.M_added = diag([2,4,4,.01,.05,.05]);
%! cfg.drag_lin = zeros(6,1); cfg.drag_quad = zeros(6,1);
%! cfg.weight_N = 100; cfg.buoyancy_N = 100;
%! cfg.cg_m = [0;0;-.01]; cfg.cb_m = [0;0;.01];
%! assert (body_accel(cfg,eye(3),zeros(6,1),zeros(6,1)), zeros(6,1), 1e-12);
%! assert (body_accel(cfg,eye(3),zeros(6,1),[12;0;0;0;0;0]), [1;0;0;0;0;0], 1e-12);
%! nu = [1;-.3;.25;.4;-.05;.9];
%! [~, terms] = body_accel(cfg,eye(3),nu,zeros(6,1));
%! assert (nu' * terms.coriolis, 0, 1e-12);
%! theta = .1; R = [1,0,0;0,cos(theta),-sin(theta);0,sin(theta),cos(theta)];
%! [a, terms] = body_accel(cfg,R,zeros(6,1),zeros(6,1));
%! assert (terms.hydrostatic(4), -2*sin(theta), 1e-12);
%! assert (a(4) < 0);
%! cfg.drag_lin = [4;3;0;0;0;1]; cfg.drag_quad = ones(6,1);
%! [~, terms] = body_accel(cfg,eye(3),nu,zeros(6,1));
%! assert (nu' * terms.drag > 0);
%! cfg.M_added(1,1) = -20;
%! fail ('body_accel(cfg,eye(3),nu,zeros(6,1))', 'positive definite');
