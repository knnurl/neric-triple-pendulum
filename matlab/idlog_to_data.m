function data = idlog_to_data(blob, meta)
%IDLOG_TO_DATA  Concatenated ID-log sample bytes -> the struct id_fit reads.
%
%  Sample (24 B): u32 tick (5 kHz M7 ticks), f32 theta, theta_dot, x, x_dot, u.
%  Fields: t [s from the first sample], theta [rad], theta_dot [rad/s],
%  x [rev], x_dot [rev/s], u [Nm], meta (passed through).

LOOP_HZ = 5000; SAMPLE_B = 24;
ns   = floor(numel(blob) / SAMPLE_B);
blob = reshape(uint8(blob(1 : ns*SAMPLE_B)), SAMPLE_B, ns);
f = @(r) double(typecast(reshape(blob(r, :), 1, []), 'single'))';
tick = typecast(reshape(blob(1:4, :), 1, []), 'uint32')';
data = struct('t', (double(tick) - double(tick(1))) / LOOP_HZ, ...
              'theta', f(5:8), 'theta_dot', f(9:12), ...
              'x', f(13:16), 'x_dot', f(17:20), 'u', f(21:24), 'meta', meta);
end
