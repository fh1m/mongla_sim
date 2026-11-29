function check_allocator (run_dir)
  % Independent GLPK ray check on the emitted FLU matrix; does not validate CAD.
  A = dlmread (fullfile(run_dir, 'ray.csv'), ','); % [B | -desired wrench]
  bounds = dlmread (fullfile(run_dir, 'bounds.csv'), ',');
  assert (isequal (size (A), [6,8]) && rank (A(:,1:7)) == 6);
  modes = {'nominal', 'derated', 'first_step_slew', 'port_out'};
  assert (isequal (size (bounds), [4,15]));
  for k = 1:numel (modes)
    lo = bounds(k,1:7)'; hi = bounds(k,8:14)';
    [x, scale, err, status] = glpk ([zeros(7,1); 1], A, zeros(6,1), ...
      [lo;0], [hi;1], 'SSSSSS', 'CCCCCCCC', -1);
    assert (err == 0 && status.status == 5 && norm (A*x, inf) < 1e-8);
    assert (abs (scale - bounds(k,15)) < 2e-6);
    printf ('%s: GLPK scale %.9f\n', modes{k}, scale);
  endfor
endfunction
