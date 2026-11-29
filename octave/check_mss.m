function check_mss (mss_root)
  % This test loads only the public, independently installed MSS modeling
  % functions. It does not import an MSS vehicle's parameters into Mongla.
  old_path = path ();
  restore_path = onCleanup (@() path (old_path));
  addpath (fullfile (mss_root, 'LIBRARY', 'modeling'));
  addpath (fullfile (mss_root, 'LIBRARY', 'kinematics'));
  if exist ('m2c', 'file') != 2 || exist ('gRvect', 'file') != 2
    error ('Expected a Marine Systems Simulator checkout');
  endif
  previous_rng = randn ('state');
  cleanup = onCleanup (@() randn ('state', previous_rng));
  randn ('state', 72);
  % NED vs ENU and FRD vs FLU. Columns describe old axes in new coordinates.
  T_world = [0,1,0;1,0,0;0,0,-1];
  T_body = diag ([1,-1,-1]);
  T6 = blkdiag (T_body,T_body);
  errC = 0;
  errG = 0;
  for i = 1:128
    A = randn (6,6);
    cfg.M_rb = diag ([10,10,10,.1,.3,.3]);
    cfg.M_added = A' * A;
    cfg.drag_lin = (1:6)'; cfg.drag_quad = zeros (6,1);
    cfg.weight_N = 99; cfg.buoyancy_N = 102;
    cfg.cg_m = randn (3,1) * .01;
    cfg.cb_m = randn (3,1) * .01;
    theta = randn () * pi; c = cos (theta); s = sin (theta);
    R = [1,0,0;0,c,-s;0,s,c] * [c,0,s;0,1,0;-s,0,c];
    nu = randn (6,1);
    [~, terms] = body_accel (cfg,R,nu,zeros (6,1));
    v_mss = T6 * nu;
    M_mss = T6 * (cfg.M_rb + cfg.M_added) * T6';
    g_mss = gRvect (cfg.weight_N, cfg.buoyancy_N, T_world * R * T_body', ...
                    T_body * cfg.cg_m, T_body * cfg.cb_m);
    errC = max (errC, norm (terms.coriolis - T6' * m2c (M_mss,v_mss) * v_mss, inf));
    errG = max (errG, norm (terms.hydrostatic + T6' * g_mss, inf));
  endfor
  fprintf ('128 coupled matrices and tilted attitudes: max Coriolis error %.3g, restoring error %.3g\n',errC,errG);
  assert (errC < 1e-10 && errG < 1e-10);
endfunction
