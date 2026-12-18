function R = rec_load(file)
%REC_LOAD  Read a pendulum_panel recording (recordings/rec_*.bin).
%
%  R = rec_load('recordings/rec_20261217_193000.bin')   % or no argument: newest
%  rec_load(...)                                         % no output: plot an overview
%
%  R.start   datetime the recording started
%  R.tele    telemetry, one row per packet (100 Hz): t (s), seq, theta1/2/3 (raw rad),
%            cart_pos (rev), cart_vel (rev/s), motor_cmd, odrv_pos, m7_fault, m4_fault,
%            ctrl_mode, cmd_mode, ctrl_src, rail_state, command_seq, enc_raw1, enc_agc1,
%            enc_err_parity1 / enc_err_ef1 / enc_err_dead1 (counts since boot), and the
%            joint-radio health when present
%  R.cmd     commands the panel sent: t, id, payload (uint8 cell)
%  R.text    every log line and SDO answer: t, msg
%
%  t is the panel clock in seconds (same for all three), so they line up.
%  The packet layout mirrors parse_packet() in pendulum_panel.m: keep them in step.

here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(file)
    d = dir(fullfile(here, 'recordings', 'rec_*.bin'));
    if isempty(d), error('rec_load:none', 'No recordings in %s', fullfile(here, 'recordings')); end
    [~, i] = max([d.datenum]); file = fullfile(d(i).folder, d(i).name);
end
fid = fopen(file, 'r'); if fid < 0, error('rec_load:open', 'Cannot open %s', file); end
b = fread(fid, Inf, 'uint8=>uint8')'; fclose(fid);
if numel(b) < 22 || ~isequal(char(b(1:4)), 'PREC'), error('rec_load:magic', 'Not a panel recording: %s', file); end
t_posix = typecast(b(7:14), 'double'); t_open = typecast(b(15:22), 'double');
R.file = file; R.start = datetime(t_posix, 'ConvertFrom', 'posixtime', 'TimeZone', 'local');

% ---- walk the records ----
k = 23; n = numel(b);
tele_t = []; tele_b = {}; cmd_t = []; cmd_id = []; cmd_p = {}; txt_t = []; txt_m = {};
while k + 10 <= n
    typ = b(k); t = typecast(b(k + 1:k + 8), 'double'); len = double(typecast(b(k + 9:k + 10), 'uint16'));
    if k + 10 + len > n, break; end                 % truncated last record (panel killed)
    pay = b(k + 11:k + 10 + len); k = k + 11 + len;
    switch typ
        case 1, tele_t(end + 1, 1) = t; tele_b{end + 1, 1} = pay; %#ok<AGROW>
        case 2, cmd_t(end + 1, 1) = t; cmd_id(end + 1, 1) = pay(5); cmd_p{end + 1, 1} = pay(9:end); %#ok<AGROW>
        case 4, txt_t(end + 1, 1) = t; txt_m{end + 1, 1} = native2unicode(pay, 'UTF-8'); %#ok<AGROW>
    end
end
R.t_open = t_open;

% ---- telemetry into columns ----
m = numel(tele_b);
f = @(o, typ, c) cell2mat(cellfun(@(x) double(typecast(x(o:o + c * sizeof_(typ) - 1), typ)), tele_b, 'UniformOutput', false));
T = table();
if m
    T.t = tele_t;
    T.seq = f(5, 'uint32', 1);
    ang = f(13, 'single', 3); T.theta1 = ang(:, 1); T.theta2 = ang(:, 2); T.theta3 = ang(:, 3);
    T.cart_pos = f(25, 'single', 1); T.cart_vel = f(29, 'single', 1);
    T.motor_cmd = f(33, 'single', 1); T.odrv_pos = f(37, 'single', 1);
    T.m7_hb = f(41, 'uint32', 1); T.overrun = f(49, 'uint32', 1);
    T.m7_fault = f(53, 'uint32', 1); T.m4_fault = f(57, 'uint32', 1);
    by = cell2mat(cellfun(@(x) double(x(61:64)), tele_b, 'UniformOutput', false));
    T.ctrl_mode = by(:, 1); T.cmd_mode = by(:, 2); T.ctrl_src = by(:, 3); T.rail_state = by(:, 4);
    T.command_seq = f(73, 'uint32', 1);
    raw = f(77, 'uint16', 3); agc = f(83, 'uint16', 3);
    T.enc_raw1 = raw(:, 1); T.enc_agc1 = bitand(agc(:, 1), 255);
    par = f(89, 'uint16', 3); ef = f(95, 'uint16', 3); dead = f(101, 'uint16', 3);
    T.enc_err_parity1 = par(:, 1); T.enc_err_ef1 = ef(:, 1); T.enc_err_dead1 = dead(:, 1);
    if all(cellfun(@numel, tele_b) >= 118)
        T.jr_frames = f(107, 'uint32', 1); T.jr_lost = f(111, 'uint32', 1);
        T.jr_age_us = f(115, 'uint16', 1); T.jr_valid = cellfun(@(x) double(x(117)), tele_b);
        T.jr_rssi = cellfun(@(x) double(typecast(x(118), 'int8')), tele_b);
    end
end
R.tele = T;
R.cmd = table(cmd_t, cmd_id, cmd_p, 'VariableNames', {'t', 'id', 'payload'});
R.text = table(txt_t, txt_m, 'VariableNames', {'t', 'msg'});

if nargout == 0
    plot_overview(R);
    clear R
end
end

function n = sizeof_(typ)
switch typ
    case {'uint8', 'int8'}, n = 1;
    case {'uint16', 'int16'}, n = 2;
    otherwise, n = 4;
end
end

function plot_overview(R)
T = R.tele;
if isempty(T), disp('No telemetry in this recording.'); return; end
figure('Name', ['Recording ' char(R.start)]);
ax(1) = subplot(5, 1, 1); plot(T.t, rad2deg(unwrap(T.theta1))); ylabel('\theta_1 raw [deg]'); grid on;
title(sprintf('%s  (%d packets, %d commands, %d text lines)', char(R.start), height(T), height(R.cmd), height(R.text)), 'Interpreter', 'none');
ax(2) = subplot(5, 1, 2); plot(T.t, T.cart_pos); ylabel('cart [rev]'); grid on;
ax(3) = subplot(5, 1, 3); plot(T.t, T.motor_cmd); ylabel('motor cmd'); grid on;
ax(4) = subplot(5, 1, 4); stairs(T.t, [T.ctrl_mode, T.rail_state]); ylabel('mode / rail'); legend('ctrl mode', 'rail state'); grid on;
rej = mod(diff(T.enc_err_parity1), 65536) + mod(diff(T.enc_err_ef1), 65536) + mod(diff(T.enc_err_dead1), 65536);   % u16 counters wrap
ax(5) = subplot(5, 1, 5); plot(T.t(2:end), rej); ylabel('enc rejects / pkt'); xlabel('panel time [s]'); grid on;
hold(ax(4), 'on');
ci = find([true; diff(R.cmd.t) > 0.5]);                % one marker per burst of commands (drags stream at 20 Hz)
for i = ci', xline(ax(4), R.cmd.t(i), ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off'); end
linkaxes(ax, 'x');
end
