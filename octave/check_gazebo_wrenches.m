function check_gazebo_wrenches (filename)
  % Independent body_accel check against the fixed-step DART velocity trace.
  % Identity initial orientation, neutral displacement, zero drag and centered CG/CB.
  data = dlmread (filename, ',', 1, 0);
  assert (isequal (size (data), [16, 17]) && all (isfinite (data(:))));
  assert (sum (data(:,5) > 0) == 1 && sum (any (data(:,6:11) != 0, 2)) == 15);
  cfg.drag_lin = zeros (6, 1); cfg.drag_quad = zeros (6, 1);
  cfg.cg_m = zeros (3, 1); cfg.cb_m = zeros (3, 1);
  delta = zeros (16, 6);
  for i = 1:rows (data)
    row = data(i,:);
    cfg.M_rb = diag ([repmat(row(1), 1, 3), row(2:4)]);
    cfg.M_added = diag ([row(5), 0, 0, 0, 0, 0]);
    cfg.weight_N = 9.81 * row(1); cfg.buoyancy_N = cfg.weight_N;
    expected = body_accel (cfg, eye(3), zeros(6,1), row(6:11)');
    delta(i,:) = row(12:17) - expected';
  endfor
  linear_error = max (sqrt (sum (delta(:,1:3).^2, 2)));
  angular_error = max (sqrt (sum (delta(:,4:6).^2, 2)));
  printf ('DART vs. Octave: max %.3g m/s² linear, %.3g rad/s² angular\n', linear_error, angular_error);
  assert (linear_error < 1e-3 && angular_error < 1e-3);
endfunction
