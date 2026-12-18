function fig = pendulum_panel(varargin)
%PENDULUM_PANEL  Operator panel for the NERIC pendulum (STM32H755 + ODrive S1).
%
%  Run:  pendulum_panel()
%
%  Built around the bench workflow, in order: link up, ODrive up, encoder
%  healthy, rail homed, upright zeroed and its sign checked, system ID runs,
%  fit, gains, balance. The banner always names the next unmet step; the
%  right-hand tabs follow the same order (SETUP, JOG, IDENTIFY, BALANCE,
%  ODRIVE). Colour rules (IEC 60073, as on the FR3 panels): red only for
%  danger and real faults, amber abnormal, green running healthy, blue the
%  next step; every status pairs its colour with a shape and a word.
%
%  Network: STM32 192.168.1.10. Telemetry in on 5006, commands out to 5005,
%  ID log in on 5007 (only while capturing), ODrive SDO replies in on 5008.
%  ID captures are saved next to this file in id_logger's format, so id_fit
%  reads them unchanged.
%
%  The panel only reads telemetry until you press something. STOP NOW (Esc)
%  sends SAFE_STOP, which the firmware always honours.

%% ---- Settings kept across launches -------------------------------------
P = load_prefs();
FDIR = fileparts(mfilename('fullpath'));

%% ---- Constants (mirror the firmware) -----------------------------------
TELE_MAGIC = uint32(hex2dec('54454C45'));   % 'TELE'
CMD_MAGIC  = uint32(hex2dec('44434D50'));   % 'PCMD'
PKT_SIZE   = 106;                            % firmware before 2026-12-12
PKT_SIZE_JR = 118;                           % + joints 2 + 3 radio health
TICK_S     = 0.05;                          % panel refresh
WIN_S      = 30;                            % plot window
HIST_N     = 600;                           % 30 s at 20 Hz: every 5th telemetry packet (keeps the window responsive)
MODE = struct('IDLE', 0, 'SWINGUP', 1, 'BALANCE', 2, 'SAFE_STOP', 3, ...
              'POT_POS', 4, 'POT_VEL', 5, 'SYSID', 6);
MODE_NAME = {'Idle', 'Swing-up', 'Balancing', 'Stopped', 'Jog · position', 'Jog · velocity', 'Identifying'};
RAIL_NAME = {'not homed', 'homed', 'soft clamp', 'end switch', 'latched'};
% Firmware gates and clamps (balance_ctrl.h, sysid.h, rail_limits.h)
ARM_THETA_DEG = 8; ARM_THDOT = 0.6; ARM_XDOT = 0.5; ARM_XMARGIN = 1.0;
ABORT_THETA_DEG = 15; SOFT_MARGIN = 0.5; U_CLAMP = 0.8;
SYSID_AMP_MAX = 0.6; SYSID_DUR_MAX = 60;
ID_TYPES = {'free', 'chirp', 'prbs', 'step'};

%% ---- Look -------------------------------------------------------------
T = struct('page', hx('1d1f21'), 'surface', hx('25282b'), 'raised', hx('30343a'), ...
           'sunken', hx('191a1c'), 'line', hx('3b3f45'), 'ink', hx('ecebe7'), ...
           'ink2', hx('b9b8b2'), 'muted', hx('a6a7a1'), 'off', hx('62645f'), ...
           'red', hx('cf3a31'), 'amber', hx('e2a41f'), 'green', hx('44a262'), 'blue', hx('2f6bd1'), ...
           'red_t', hx('f0625a'), 'blue_t', hx('6a9cf0'), 'row', hx('2c3035'));   % *_t: text/glyph versions, >= 4.5:1 on the surface
F = 'Segoe UI'; MONO = 'Consolas'; FL = 22; FM = 15; FS = 13;   % WCAG-checked colours; nothing below 13 px
LEVEL = struct('normal', {{char(9679), T.muted}}, 'active', {{char(9679), T.green}}, ...
               'warn', {{char(9650), T.amber}}, 'fault', {{char(9632), T.red_t}}, ...
               'next', {{char(9679), T.blue_t}});

%% ---- Sockets ------------------------------------------------------------
u_rx = udpport("datagram", "LocalPort", 5006, "EnablePortSharing", true);
try
    u_tx = udpport("byte", "LocalHost", P.local_ip);
catch
    warning('pendulum_panel:txbind', 'Could not bind to %s; using OS routing.', P.local_ip);
    u_tx = udpport("byte");
end
odr = OdriveSdo(P.stm32_ip, P.local_ip);
u_log = [];
% Global stop key: a helper registers P.stop_key with Windows and sends SAFE_STOP
% itself, so it works whichever window has focus and even if MATLAB is busy.
u_hk = udpport("datagram", "LocalHost", "127.0.0.1", "LocalPort", 5010, "EnablePortSharing", true);
system(sprintf('start "" /B %s "%s" %s %s %s %d', P.python, fullfile(FDIR, 'stop_hotkey.py'), ...
               P.stm32_ip, P.local_ip, P.stop_key, matlabProcessID));

%% ---- State ------------------------------------------------------------
s = struct('rx_ok', 0, 'rx_bad', 0, 'drop', 0, 'last_seq', 0, 't_last', -inf, ...
           'p', [], 'rate', 0, 'rate_n', 0, 'rate_t', tic, 'loop_hz', NaN, ...
           'loop_ref', [], 'enc_prev', 0, 'enc_rising', false, ...
           'theta0', NaN, 'joint0', [0 0], 'th_prev', NaN, 'thdot', 0, 'kdelta', zeros(1, 6), ...
           'jr_ref', [], 'jr_rate', NaN, 'jr_lost_ref', 0, 'jr_lost_new', 0, ...
           'hist_t', nan(1, HIST_N), 'hist_th', nan(1, HIST_N), 'hist_x', nan(1, HIST_N), ...
           'hist_u', nan(1, HIST_N), 'hi', 0, 't0', tic, 'tick', 0, ...
           'run', struct('active', false), 'sdo_q', {{}}, 'sdo_inflight', [], ...
           'live', struct('vbus', NaN, 'ibus', NaN, 'fet', NaN, 'mot', NaN, 'state', NaN, ...
                          'err', NaN, 'disarm', NaN, 'ver', ''), ...
           'last_banner', '', 'prev_mode', -1, 'prev_fault', uint32(0), 'vel_rearm', true, 'src_t', tic, 'tick_ms', 0, 'hk_t', [], 'hk_warned', false, ...
           'prev_src', -1, 'vel_sp', 0, 'pos_sp', NaN, 'vel_tx_t', tic, 'vel_drag_t', tic, ...
           'pos_rearm', true, 'pos_tx_t', tic, 'pos_drag_t', tic, 'live_next', zeros(1, 7), 'enc_events', 0, 'enc_log_t', tic, 'rec', -1, 'rec_txt', -1, 'rec_name', '');
% ODrive live values over SDO: read all the time, each at the slowest useful period [s] (about 1.7 reads/s in total).
% Settings are read on request (Read all). A new M7 fault also triggers one read of errors + disarm reason.
LIVE_SDO = {'axis0.current_state', 2; 'vbus_voltage', 3; 'ibus', 3; 'axis0.active_errors', 5; ...
            'axis0.disarm_reason', 5; 'axis0.motor.fet_thermistor.temperature', 10; ...
            'axis0.motor.motor_thermistor.temperature', 10};

%% ---- Figure -------------------------------------------------------------
% Opens maximised so it always fits the screen's work area, whatever the
% Windows text scaling. Laid out for 1280 x 720 logical pixels and up.
fig = uifigure('Name', 'Pendulum panel', 'Color', T.page, 'WindowState', 'maximized', ...
               'WindowKeyPressFcn', @on_key, 'KeyPressFcn', @on_key, 'CloseRequestFcn', @on_close);
% Windows "Make text bigger" zooms uifigure content but not the window, so
% the right and bottom would fall off screen. An empty margin of weight k-1
% leaves exactly the room the zoom takes, at any window size.
k_txt = text_scale(); kw = ternary(k_txt > 1, sprintf('%.4fx', k_txt - 1), 0);
outer = uigridlayout(fig, [2 2], 'RowHeight', {'1x', kw}, 'ColumnWidth', {'1x', kw}, 'Padding', 0, ...
                     'RowSpacing', 0, 'ColumnSpacing', 0, 'BackgroundColor', T.page);
root = uigridlayout(outer, [4 1], 'RowHeight', {'fit', 52, '1x', 66}, 'Padding', [12 10 12 10], ...
                    'RowSpacing', 8, 'BackgroundColor', T.page);
root.Layout.Row = 1; root.Layout.Column = 1;

% -- status strip: only things that can be wrong
chiprow = uigridlayout(root, [1 8], 'RowHeight', {'fit'}, 'ColumnWidth', {'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', '1x'}, ...
                       'Padding', 0, 'ColumnSpacing', 6, 'BackgroundColor', T.page);
ch.link = chip(chiprow, 'Link'); ch.odrv = chip(chiprow, 'ODrive'); ch.loop = chip(chiprow, 'M7 loop');
ch.enc = chip(chiprow, 'Encoder'); ch.rail = chip(chiprow, 'Rail'); ch.sup = chip(chiprow, 'Supply');
ch.radio = chip(chiprow, 'Radio');   % joints 2 + 3

% -- banner: one line, state word then why and the next step
bpan = uigridlayout(root, [1 3], 'RowHeight', {'1x'}, 'ColumnWidth', {5, 'fit', '1x'}, ...
                    'Padding', [0 6 14 6], 'ColumnSpacing', 14, 'BackgroundColor', T.surface);
b_stripe = uipanel(bpan, 'BackgroundColor', T.muted, 'BorderType', 'none');
b_state = lab(bpan, 'Waiting', FL + 2, T.ink, 'bold');
b_why = lab(bpan, 'No telemetry yet', FM, T.ink2, '', true);

body = uigridlayout(root, [1 2], 'ColumnWidth', {'1x', '1x'}, 'Padding', 0, 'ColumnSpacing', 10, ...
                    'BackgroundColor', T.page);

% -- left: the rig, drawn live, and 30 s of history
left = uigridlayout(body, [2 1], 'RowHeight', {'1x', '1.2x'}, 'Padding', 0, 'RowSpacing', 10, ...
                    'BackgroundColor', T.page);
[rg, rig_note] = card(left, 'Rig', [1 2]);
rg.ColumnWidth = {'1x', 190}; rg.ColumnSpacing = 12;
ax = mkcanvas(rg); ax.DataAspectRatio = [1 1 1];      % side view, to scale
vg = uigridlayout(rg, [10 1], 'RowHeight', {'1x', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', '1x'}, ...
                  'Padding', [12 0 0 0], 'RowSpacing', 0, 'BackgroundColor', T.surface);
caps = {'θ1  deg from upright', 'θ1 rate  rad/s', 'cart  rev from home', 'cart speed  rev/s'};
rc = gobjects(1, 4); rv = gobjects(1, 4);
for kk = 1:4
    rc(kk) = lab(vg, caps{kk}, FS, T.muted); rc(kk).Layout.Row = 2 * kk;
    rv(kk) = lab(vg, '—', FL + 4, T.ink, 'bold'); rv(kk).FontName = MONO; rv(kk).Layout.Row = 2 * kk + 1;
end
draw = struct(); su = struct(); jg = struct(); idg = struct(); bl = struct(); od = struct();
build_rig();

[pg, ~] = card(left, sprintf('Last %d s', WIN_S), [3 1]);
pg.RowSpacing = 0;
[ax_th, ln_th] = mkplot(pg, sprintf('θ1  deg   ·  band: arm ±%d   ·  dashes: abort ±%d', ARM_THETA_DEG, ABORT_THETA_DEG), ...
                        ARM_THETA_DEG, ABORT_THETA_DEG * [-1 1], [-20 20], false);
[ax_x, ln_x] = mkplot(pg, 'cart  rev   ·  dashes: soft limits', [], [SOFT_MARGIN P.rail_travel - SOFT_MARGIN], ...
                      [-1 P.rail_travel + 1], false);
[ax_u, ln_u] = mkplot(pg, sprintf('motor torque  Nm   ·  dashes: clamp ±%.1f', U_CLAMP), [], U_CLAMP * [-1 1], [-1 1], true);

% -- right: workflow tabs
tg = uitabgroup(body);
tab_setup = mktab('Setup'); tab_jog = mktab('Jog'); tab_id = mktab('Identify');
tab_bal = mktab('Balance'); tab_od = mktab('ODrive');
build_setup(); build_jog(); build_identify(); build_balance(); build_odrive();

% -- bottom: stop, idle, clear, log
bot = uigridlayout(root, [1 4], 'ColumnWidth', {270, 120, 140, '1x'}, 'Padding', 0, ...
                   'ColumnSpacing', 10, 'BackgroundColor', T.page);
stop_btn = uibutton(bot, 'Text', 'STOP   Esc', 'FontSize', FL + 2, 'FontWeight', 'bold', 'FontName', F, ...
         'BackgroundColor', T.red, 'FontColor', [1 1 1], 'ButtonPushedFcn', @(b, e) then_refocus(@(~, ~) stop_now(), b, e));
btn(bot, 'Idle', @(~, ~) send_mode(MODE.IDLE));
btn(bot, 'Clear errors', @(~, ~) send_cmd(4, [], 'CLEAR ERRORS'));
logbox = uitextarea(bot, 'Editable', 'off', 'FontName', MONO, 'FontSize', FS, ...
                    'BackgroundColor', T.sunken, 'FontColor', T.ink2, 'Value', {''});

rec_open();
add_log('Panel started. Reading telemetry only; nothing is sent until you press a button.');
if s.rec >= 0, add_log(sprintf('recording everything to %s.bin (+ .log); load with rec_load', s.rec_name)); end
sdo_enqueue(odr.OP_VERSION, '', 0, 'version');
tmr = timer('ExecutionMode', 'fixedSpacing', 'Period', TICK_S, 'BusyMode', 'drop', ...
            'TimerFcn', @tick, 'ErrorFcn', @(~, e) add_log(['timer error: ' e.Data.message]));
start(tmr);

%% ======================================================================
%  Builders
%% ======================================================================
    function c = chip(parent, name)
        % A grid (not a panel) so 'fit' sizes the chip to its words: values never truncate.
        g = uigridlayout(parent, [1 3], 'RowHeight', {'fit'}, 'ColumnWidth', {16, 'fit', 'fit'}, 'Padding', [8 3 10 3], ...
                         'ColumnSpacing', 6, 'BackgroundColor', T.surface);
        c.glyph = lab(g, char(9679), FM, T.muted);
        lab(g, name, FS, T.muted);
        c.val = lab(g, '—', FM, T.ink, 'bold');
    end

    function set_chip(c, level, txt)
        L = LEVEL.(level);
        setif(c.glyph, 'Text', L{1}); setif(c.glyph, 'FontColor', L{2}); setif(c.val, 'Text', txt);
    end

    function [g, note] = card(parent, title, sz)
        % A surface with a title, a right-aligned note and a content grid.
        outer = uigridlayout(parent, [2 1], 'RowHeight', {'fit', '1x'}, 'Padding', [12 8 12 10], 'RowSpacing', 4, ...
                             'BackgroundColor', T.surface);
        hd = uigridlayout(outer, [1 2], 'RowHeight', {'fit'}, 'ColumnWidth', {'fit', '1x'}, 'Padding', 0, ...
                          'ColumnSpacing', 12, 'BackgroundColor', T.surface);
        lab(hd, title, FM, T.ink, 'bold');
        note = lab(hd, '', FS, T.muted); note.HorizontalAlignment = 'right';
        g = uigridlayout(outer, sz, 'Padding', 0, 'RowSpacing', 6, 'BackgroundColor', T.surface);
    end

    function h = head(g, title, detail)
        % Section heading inside a tab: title, then a quiet explanation.
        h = uigridlayout(g, [1 2], 'RowHeight', {'fit'}, 'ColumnWidth', {'fit', '1x'}, 'Padding', [0 2 0 2], ...
                         'ColumnSpacing', 10, 'BackgroundColor', T.surface);
        lab(h, title, FM, T.ink, 'bold');
        lab(h, detail, FS, T.muted);
    end

    function t = mktab(name)
        t = uitab(tg, 'Title', name, 'BackgroundColor', T.surface, 'ForegroundColor', T.ink);
    end

    function [a, ln] = mkplot(parent, ttl, band, lines, yl, show_x)
        % Strip chart: the trace in ink, limits as quiet dashes (named in the
        % title, never on top of the data), the arm band as a faint fill.
        a = uiaxes(parent, 'Color', T.sunken, 'XColor', T.muted, 'YColor', T.muted, 'FontSize', FS, ...
                   'Box', 'off', 'XLim', [-WIN_S 0], 'YLim', yl, 'TickDir', 'out', 'XTick', -WIN_S:5:0);
        a.Toolbar.Visible = 'off'; disableDefaultInteractivity(a); hold(a, 'on');
        a.Title.String = ttl; a.Title.Color = T.ink2; a.Title.FontSize = FS; a.Title.FontWeight = 'normal';
        a.TitleHorizontalAlignment = 'left';
        if ~show_x, a.XTickLabel = {}; else, a.XLabel.String = 'seconds ago'; a.XLabel.Color = T.muted; end
        if ~isempty(band)
            patch(a, [-WIN_S 0 0 -WIN_S], [-band -band band band], T.green, 'FaceAlpha', 0.16, 'EdgeColor', 'none');
        end
        if yl(1) < 0 && yl(2) > 0, yline(a, 0, '-', 'Color', T.line, 'LineWidth', 1); end
        add_refs(a, lines);
        ln = plot(a, nan, nan, 'Color', T.ink, 'LineWidth', 2);
    end

    function add_refs(a, refs)
        delete(findobj(a, 'Tag', 'ref'));
        for k = 1:numel(refs)
            yline(a, refs(k), '--', 'Color', T.muted, 'LineWidth', 1, 'Alpha', 0.9, 'Tag', 'ref');
        end
        a.YTick = refs;   % label the limits only: three labels collide on a short plot
    end

    function a = mkcanvas(parent)
        a = uiaxes(parent, 'Color', T.surface, 'XColor', 'none', 'YColor', 'none', 'Box', 'off');
        a.Toolbar.Visible = 'off'; disableDefaultInteractivity(a); hold(a, 'on');
    end

    function build_rig()
        % Side view along the rail, in metres: end switches (red), soft
        % limits (amber), the balance arm zone (green band), the cart, and
        % link 1 on its pivot with the upright reference, arm wedge and
        % abort lines riding on the cart. True scale, except that a chain
        % longer than 0.35 of the rail (three links) is shortened to fit.
        cla(ax); hold(ax, 'on');
        m = P.pulley_circ; Lm = P.rail_travel * m; u = Lm / 100;
        R = min(P.links_wired * P.link_len, 0.35 * Lm);
        draw.Lm = Lm; draw.u = u; draw.R = R; draw.m = m;
        ax.XLim = [-16 * u, Lm + 16 * u]; ax.YLim = [-R - 3 * u, R + 3 * u];
        lo = (SOFT_MARGIN + ARM_XMARGIN) * m; hi = (P.rail_travel - SOFT_MARGIN - ARM_XMARGIN) * m;
        patch(ax, [lo hi hi lo], [-1.4 -1.4 1.4 1.4] * u, T.green, 'FaceAlpha', 0.30, 'EdgeColor', 'none');
        plot(ax, [0 Lm], [0 0], '-', 'Color', T.line, 'LineWidth', 4);
        plot(ax, [0 0 nan Lm Lm], [-4 4 nan -4 4] * u, '-', 'Color', T.red, 'LineWidth', 3);
        sm = SOFT_MARGIN * m;
        plot(ax, [sm sm nan Lm - sm Lm - sm], [-3 3 nan -3 3] * u, '-', 'Color', T.amber, 'LineWidth', 2);
        text(ax, -2 * u, 0, 'home', 'Color', T.ink2, 'FontSize', FS, 'HorizontalAlignment', 'right');
        text(ax, Lm + 2 * u, 0, 'far', 'Color', T.ink2, 'FontSize', FS, 'HorizontalAlignment', 'left');
        % Riding on the cart (x shifted each refresh)
        q = linspace(-ARM_THETA_DEG, ARM_THETA_DEG, 24);
        draw.wedge_x = [0, R * sind(q)]; draw.wedge_y = [0, R * cosd(q)];
        draw.wedge = patch(ax, draw.wedge_x, draw.wedge_y, T.green, 'FaceAlpha', 0.16, 'EdgeColor', 'none');
        A = ABORT_THETA_DEG;
        draw.abort_x = [R * sind(-A), 0, R * sind(A)]; draw.abort_y = [R * cosd(-A), 0, R * cosd(A)];
        draw.abort = plot(ax, draw.abort_x, draw.abort_y, '--', 'Color', T.red_t, 'LineWidth', 1);
        draw.up = plot(ax, [0 0], [0 1.05 * R], ':', 'Color', T.muted, 'LineWidth', 1);
        draw.cart = rectangle(ax, 'Position', [-5 -2.5 10 5] * u, 'Curvature', 0.3, 'FaceColor', T.raised, ...
                              'EdgeColor', T.ink2, 'LineWidth', 1.2);
        w = [5 4 3];
        for k = 1:3
            draw.link(k) = plot(ax, [0 0], [0 0], '-', 'Color', T.ink, 'LineWidth', w(k));
        end
        draw.tip = plot(ax, 0, 0, 'o', 'MarkerSize', 8, 'MarkerFaceColor', T.ink, 'MarkerEdgeColor', 'none');
        draw.pivot = plot(ax, 0, 0, 'o', 'MarkerSize', 7, 'MarkerFaceColor', T.surface, 'MarkerEdgeColor', T.ink2, 'LineWidth', 1.5);
    end

    function build_setup()
        g = uigridlayout(tab_setup, [5 1], 'RowHeight', {'fit', 'fit', 'fit', 'fit', '1x'}, 'Padding', [16 12 16 16], ...
                         'RowSpacing', 10, 'BackgroundColor', T.surface, 'Scrollable', 'on');
        head(g, 'Bring-up', 'in order; the next step is blue');
        sg = uigridlayout(g, [6 1], 'RowHeight', repmat({58}, 1, 6), 'Padding', 0, 'RowSpacing', 4, ...
                          'BackgroundColor', T.surface);
        names = {'Telemetry link', 'ODrive on CAN', 'Link 1 encoder', 'Rail homed', 'Upright zero', 'θ sign'};
        acts = {{}, {}, {}, {'Home rail', @(~, ~) do_home()}, {'Zero θ (hanging)', @(~, ~) do_zero()}, ...
                {'Flip sign', @(~, ~) do_flip()}};
        b = gobjects(1, 6);
        for k = 1:6
            % One box per step: status, what and why, and its button, read as a unit.
            r = uigridlayout(sg, [1 3], 'RowHeight', {'1x'}, 'ColumnWidth', {18, '1x', 150}, 'Padding', [12 6 10 6], ...
                             'ColumnSpacing', 10, 'BackgroundColor', T.row);
            su.glyph(k) = lab(r, char(9679), FM, T.muted);
            t = uigridlayout(r, [4 1], 'RowHeight', {'1x', 'fit', 'fit', '1x'}, 'Padding', 0, 'RowSpacing', 0, ...
                             'BackgroundColor', T.row);
            n = lab(t, names{k}, FM, T.ink, 'bold'); n.Layout.Row = 2;
            su.hint(k) = lab(t, '', FS, T.ink2); su.hint(k).Layout.Row = 3;
            if ~isempty(acts{k}), b(k) = btn(r, acts{k}{1}, acts{k}{2}); end
        end
        su.home = b(4); su.zero = b(5); su.flip = b(6);
        head(g, 'Rig constants', 'kept across launches; rail travel must match rail_limits.h');
        cg = uigridlayout(g, [4 3], 'ColumnWidth', {150, 100, '1x'}, 'RowHeight', repmat({32}, 1, 4), ...
                          'Padding', 0, 'RowSpacing', 6, 'ColumnSpacing', 10, 'BackgroundColor', T.surface);
        su.k_travel = numrow(cg, 1, 'Rail travel', P.rail_travel, 'motor rev, home switch to far end', [2 40]);
        su.k_circ = numrow(cg, 2, 'Pulley circumference', P.pulley_circ, 'm per motor rev (36T: 0.072)', [0.01 0.2]);
        su.k_links = numrow(cg, 3, 'Links wired', P.links_wired, 'encoders fitted, 1 or 3', [1 3]);
        su.k_len = numrow(cg, 4, 'Link length', P.link_len, 'm, pivot to pivot', [0.05 1]);
        for f = {'k_travel', 'k_circ', 'k_links', 'k_len'}
            su.(f{1}).ValueChangedFcn = @(~, ~) constants_changed();
        end
    end

    function build_jog()
        g = uigridlayout(tab_jog, [15 4], 'RowHeight', {'fit', 24, 40, 14, 'fit', 56, 44, 24, 14, 'fit', 56, 24, 14, 'fit', '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [16 12 16 16], ...
                         'RowSpacing', 6, 'ColumnSpacing', 10, 'BackgroundColor', T.surface, 'Scrollable', 'on');
        h = head(g, 'Who drives the setpoint', 'the panel only moves the cart in REMOTE'); h.Layout.Column = [1 4];
        jg.src = uiswitch(g, 'Items', {'POT', 'REMOTE'}, 'FontColor', T.ink, 'FontSize', FM, ...
                          'ValueChangedFcn', @(sw, ~) set_src(sw.Value));
        jg.src.Layout.Row = 2; jg.src.Layout.Column = [1 2];
        jg.state = btn(g, 'OFF', @(~, ~) arm_toggle());   % the state lamp is the arm/disarm button
        jg.state.FontWeight = 'bold'; jg.state.FontColor = T.muted;
        jg.state.Layout.Row = 2; jg.state.Layout.Column = [3 4];
        % In POT the pot drives the value, but the mode can still be picked here (same as the Nucleo button).
        jg.pot_pos = btn(g, 'Pot position', @(~, ~) pot_mode(MODE.POT_POS)); jg.pot_pos.Layout.Row = 3; jg.pot_pos.Layout.Column = 1;
        jg.pot_vel = btn(g, 'Pot velocity', @(~, ~) pot_mode(MODE.POT_VEL)); jg.pot_vel.Layout.Row = 3; jg.pot_vel.Layout.Column = 2;
        h = head(g, 'Position', 'motor rev from home; the cart follows while you drag; needs a homed rail'); h.Layout.Row = 5; h.Layout.Column = [1 4];
        jg.pos = uislider(g, 'Limits', [0 P.rail_travel], 'MajorTicks', 0:2:P.rail_travel, 'MinorTicks', [], ...
                          'FontColor', T.ink2, 'FontSize', FS, ...
                          'ValueChangingFcn', @(~, e) jog_pos(e.Value, true), ...
                          'ValueChangedFcn', @(sl, ~) jog_pos(sl.Value));
        jg.pos.Layout.Row = 6; jg.pos.Layout.Column = [1 4];
        jg.go_home = btn(g, 'Home end', @(~, ~) jog_pos(SOFT_MARGIN)); jg.go_home.Layout.Row = 7; jg.go_home.Layout.Column = 1;
        jg.go_mid = btn(g, 'Centre', @(~, ~) jog_pos(P.rail_travel / 2)); jg.go_mid.Layout.Row = 7; jg.go_mid.Layout.Column = 2;
        jg.go_far = btn(g, 'Far end', @(~, ~) jog_pos(P.rail_travel - SOFT_MARGIN)); jg.go_far.Layout.Row = 7; jg.go_far.Layout.Column = 3;
        jogrow(g, 8, {'Trapezoid', 'pos_trap_on'}, {'top speed rev/s', 'pos_vmax', [0.1 20]; ...
               'accel rev/s²', 'pos_accel', [0.1 100]; 'decel rev/s²', 'pos_decel', [0.1 100]});
        h = head(g, 'Velocity', 'motor rev/s; the cart follows while you drag; key 0 sets zero'); h.Layout.Row = 10; h.Layout.Column = [1 4];
        jg.vel = uislider(g, 'Limits', [-3 3], 'MajorTicks', -3:3, 'MinorTicks', -3:0.5:3, 'FontColor', T.ink2, 'FontSize', FS, ...
                          'ValueChangingFcn', @(~, e) jog_vel(e.Value, true), ...
                          'ValueChangedFcn', @(sl, ~) jog_vel(sl.Value));
        jg.vel.Layout.Row = 11; jg.vel.Layout.Column = [1 3];
        jg.vel0 = btn(g, 'Zero  (0)', @(~, ~) jog_vel(0)); jg.vel0.Layout.Row = 11; jg.vel0.Layout.Column = 4;
        jogrow(g, 12, {'Ramp', 'vel_ramp_on'}, {'ramp rev/s²', 'vel_ramp', [0.1 200]; ...
               'slider min rev/s', 'vel_min', [-15 -0.1]; 'slider max rev/s', 'vel_max', [0.1 15]});
        jg.note = lab(g, '', FM, T.ink2, '', true); jg.note.Layout.Row = 14; jg.note.Layout.Column = [1 4];
        vel_limits();
    end

    function jogrow(g, row, sw, fields)
        % One line of jog settings (P.jog, sent to the firmware as JOG_PROFILE):
        % an on/off switch, then numeric fields. Handles go in jg.jog by name.
        n = size(fields, 1);
        r = uigridlayout(g, [1 2 + 2 * n], 'RowHeight', {24}, 'ColumnWidth', [{'fit', 'fit'}, repmat({'fit', 64}, 1, n)], ...
                         'Padding', 0, 'ColumnSpacing', 8, 'BackgroundColor', T.surface);
        r.Layout.Row = row; r.Layout.Column = [1 4];
        lab(r, sw{1}, FS, T.ink2);
        jg.jog.(sw{2}) = uiswitch(r, 'Items', {'Off', 'On'}, 'Value', ternary(P.jog.(sw{2}), 'On', 'Off'), ...
                                  'FontColor', T.ink2, 'FontSize', FS, 'ValueChangedFcn', @(~, ~) jog_settings());
        for k = 1:n
            lab(r, fields{k, 1}, FS, T.muted);
            jg.jog.(fields{k, 2}) = uieditfield(r, 'numeric', 'Value', P.jog.(fields{k, 2}), 'Limits', fields{k, 3}, ...
                                               'FontSize', FM, 'BackgroundColor', T.sunken, 'FontColor', T.ink, ...
                                               'ValueChangedFcn', @(~, ~) jog_settings());
        end
    end

    function build_identify()
        g = uigridlayout(tab_id, [8 4], 'RowHeight', {'fit', 'fit', 34, 34, 'fit', 44, 'fit', '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [16 12 16 16], ...
                         'RowSpacing', 8, 'ColumnSpacing', 10, 'BackgroundColor', T.surface, 'Scrollable', 'on');
        h = head(g, 'Run', sprintf('firmware clamps amp ≤ %.1f Nm and duration ≤ %d s', SYSID_AMP_MAX, SYSID_DUR_MAX));
        h.Layout.Column = [1 4];
        idg.type = uidropdown(g, 'Items', ID_TYPES, 'Value', P.id.type, 'FontSize', FM, ...
                              'BackgroundColor', T.raised, 'FontColor', T.ink, 'ValueChangedFcn', @(~, ~) id_type_changed());
        idg.type.Layout.Row = 2; idg.type.Layout.Column = 1;
        idg.what = lab(g, '', FS, T.ink2, '', true); idg.what.Layout.Row = 2; idg.what.Layout.Column = [2 4];
        pr = {'amp', 'Nm'; 'dur', 's'; 'f0', 'Hz'; 'f1', 'Hz'};
        nm = struct('amp', 'Amplitude', 'dur', 'Duration', 'f0', 'Start freq', 'f1', 'End freq');
        for k = 1:4
            r = uigridlayout(g, [1 2], 'ColumnWidth', {130, 90}, 'Padding', 0, 'ColumnSpacing', 8, 'BackgroundColor', T.surface);
            r.Layout.Row = 3 + (k > 2); r.Layout.Column = 1 + 2 * mod(k - 1, 2) + [0 1];
            lab(r, sprintf('%s, %s', nm.(pr{k, 1}), pr{k, 2}), FM, T.ink2);
            idg.(pr{k, 1}) = uieditfield(r, 'numeric', 'Value', P.id.(pr{k, 1}), 'FontSize', FM, ...
                                         'BackgroundColor', T.sunken, 'FontColor', T.ink);
        end
        idg.amp.Limits = [0 SYSID_AMP_MAX]; idg.dur.Limits = [0.5 SYSID_DUR_MAX];
        idg.f0.Limits = [0.05 50]; idg.f1.Limits = [0.05 50];
        idg.gate = lab(g, '', FM, T.amber, '', true); idg.gate.Layout.Row = 5; idg.gate.Layout.Column = [1 4];
        idg.run = btn(g, 'Run and capture', @(~, ~) id_run()); idg.run.Layout.Row = 6; idg.run.Layout.Column = [1 2];
        idg.run.FontWeight = 'bold';
        idg.abort = btn(g, 'Abort', @(~, ~) id_abort()); idg.abort.Layout.Row = 6; idg.abort.Layout.Column = 3;
        idg.prog = lab(g, '', FM, T.ink2); idg.prog.Layout.Row = 6; idg.prog.Layout.Column = 4;
        idg.prog.FontName = MONO;
        h = head(g, 'Captures', 'plan: free swing x3, step, chirp; keep one PRBS for validation');
        h.Layout.Row = 7; h.Layout.Column = [1 4];
        idg.files = uitable(g, 'ColumnName', {'file', 'type', 'samples', 'drops'}, 'RowName', {}, ...
                            'ColumnWidth', {'1x', 70, 80, 60}, 'FontSize', FS, 'BackgroundColor', T.sunken, ...
                            'ForegroundColor', T.ink2);
        idg.files.Layout.Row = 8; idg.files.Layout.Column = [1 4];
        id_type_changed(); refresh_files();
    end

    function build_balance()
        g = uigridlayout(tab_bal, [7 4], 'RowHeight', {'fit', 'fit', 44, 'fit', 'fit', 'fit', '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [16 12 16 16], ...
                         'RowSpacing', 8, 'ColumnSpacing', 10, 'BackgroundColor', T.surface, 'Scrollable', 'on');
        h = head(g, 'Arm gates', 'the firmware refuses Balance until every line is green');
        h.Layout.Column = [1 4];
        gl = {'Rail homed', 'Upright zeroed', 'ODrive on CAN, no faults', ...
              sprintf('θ1 within ±%d deg of upright', ARM_THETA_DEG), sprintf('θ1 rate within ±%.1f rad/s', ARM_THDOT), ...
              sprintf('cart speed within ±%.1f rev/s', ARM_XDOT), sprintf('≥ %.1f rev inside the soft limits', ARM_XMARGIN), ...
              'Axis idle: press Idle after jogging'};
        gg = uigridlayout(g, [8 3], 'RowHeight', repmat({30}, 1, 8), 'ColumnWidth', {20, '1x', 180}, ...
                          'Padding', 0, 'RowSpacing', 2, 'ColumnSpacing', 10, 'BackgroundColor', T.surface);
        gg.Layout.Row = 2; gg.Layout.Column = [1 4];
        for k = 1:8
            bl.glyph(k) = lab(gg, char(9679), FM, T.muted);
            lab(gg, gl{k}, FM, T.ink2);
            bl.val(k) = lab(gg, '', FM, T.ink, 'bold'); bl.val(k).FontName = MONO; bl.val(k).HorizontalAlignment = 'right';
        end
        bl.bal = btn(g, 'Balance', @(~, ~) send_mode(MODE.BALANCE)); bl.bal.Layout.Row = 3; bl.bal.Layout.Column = [1 2];
        bl.bal.FontWeight = 'bold';
        bl.swing = btn(g, 'Swing-up', @(~, ~) send_mode(MODE.SWINGUP)); bl.swing.Layout.Row = 3; bl.swing.Layout.Column = 3;
        bl.rec = uibutton(g, 'state', 'Text', 'Record run', 'FontSize', FM, 'FontName', F, 'BackgroundColor', T.raised, ...
                          'FontColor', T.ink, 'ValueChangedFcn', @(b, e) then_refocus(@(~, ~) rec_toggle(b.Value), b, e));
        bl.rec.Layout.Row = 3; bl.rec.Layout.Column = 4;
        h = head(g, 'Gain nudges', 'added to the compiled K by the firmware; reset on reboot');
        h.Layout.Row = 4; h.Layout.Column = [1 4];
        kg = uigridlayout(g, [1 4], 'RowHeight', {36}, 'ColumnWidth', {150, 90, 50, 50}, ...
                          'Padding', 0, 'ColumnSpacing', 8, 'BackgroundColor', T.surface);
        kg.Layout.Row = 5; kg.Layout.Column = [1 4];
        bl.kidx = uidropdown(kg, 'Items', {'K0 cart', 'K1 cart speed', 'K2 θ1', 'K3 θ1 rate', 'K4', 'K5'}, 'ItemsData', 0:5, ...
                             'FontSize', FM, 'BackgroundColor', T.raised, 'FontColor', T.ink);
        bl.kstep = uieditfield(kg, 'numeric', 'Value', 0.05, 'Limits', [0 1], 'FontSize', FM, ...
                               'BackgroundColor', T.sunken, 'FontColor', T.ink);
        bl.kminus = btn(kg, '−', @(~, ~) nudge(-1)); bl.kplus = btn(kg, '+', @(~, ~) nudge(+1));
        bl.ksum = lab(g, '', FS, T.ink2); bl.ksum.FontName = MONO; bl.ksum.Layout.Row = 6; bl.ksum.Layout.Column = [1 4];
    end

    function build_odrive()
        g = uigridlayout(tab_od, [5 3], 'RowHeight', {'fit', 'fit', 'fit', '1x', 44}, 'ColumnWidth', {'1x', '1x', '1x'}, ...
                         'Padding', [16 12 16 16], 'RowSpacing', 8, 'ColumnSpacing', 10, 'BackgroundColor', T.surface, 'Scrollable', 'on');
        h = head(g, 'ODrive S1', 'over the STM32 SDO bridge; USB not needed'); h.Layout.Column = [1 3];
        od.live = lab(g, '', FM, T.ink2, '', true); od.live.Layout.Row = 2; od.live.Layout.Column = [1 3];
        od.live.FontName = MONO; od.live.VerticalAlignment = 'top';
        h = head(g, 'Settings', 'type a new value, Write (idle only), then Save');
        h.Layout.Row = 3; h.Layout.Column = [1 3];
        od.rows = {
            'config.dc_bus_overvoltage_trip_level', 'overvoltage trip', 'V'
            'config.dc_bus_undervoltage_trip_level', 'undervoltage trip', 'V'
            'config.dc_max_positive_current', 'DC current max', 'A'
            'config.dc_max_negative_current', 'DC regen max', 'A'
            'config.max_regen_current', 'regen to supply', 'A'
            'config.brake_resistor0.enable', 'brake resistor on', '0/1'
            'config.brake_resistor0.resistance', 'brake resistance', 'Ω'
            'axis0.config.motor.current_soft_max', 'current soft max', 'A'
            'axis0.config.motor.current_hard_max', 'current hard max', 'A'
            'axis0.config.motor.torque_constant', 'torque constant', 'Nm/A'
            'axis0.controller.config.vel_limit', 'velocity limit', 'rev/s'
            'axis0.config.enable_watchdog', 'watchdog on', '0/1'
            'axis0.config.watchdog_timeout', 'watchdog timeout', 's'
            'axis0.config.can.encoder_msg_rate_ms', 'encoder msg period', 'ms'
            'axis0.config.can.heartbeat_msg_rate_ms', 'heartbeat period', 'ms'};
        od.tbl = uitable(g, 'ColumnName', {'setting', 'value', 'unit', 'new'}, 'RowName', {}, ...
                         'Data', [od.rows(:, 2), repmat({''}, size(od.rows, 1), 1), od.rows(:, 3), repmat({''}, size(od.rows, 1), 1)], ...
                         'ColumnEditable', [false false false true], 'ColumnWidth', {'1x', 90, 60, 90}, ...
                         'FontSize', FS, 'BackgroundColor', T.sunken, 'ForegroundColor', T.ink2);
        od.tbl.Layout.Row = 4; od.tbl.Layout.Column = [1 3];
        od.read = btn(g, 'Read all', @(~, ~) od_read_all()); od.read.Layout.Row = 5; od.read.Layout.Column = 1;
        od.write = btn(g, 'Write changed', @(~, ~) od_write()); od.write.Layout.Row = 5; od.write.Layout.Column = 2;
        od.save = btn(g, 'Save to flash', @(~, ~) od_save()); od.save.Layout.Row = 5; od.save.Layout.Column = 3;
    end

%% ======================================================================
%  Tick
%% ======================================================================
    function tick(~, ~)
        if ~isvalid(fig), return; end
        s.tick = s.tick + 1;
        t_tick = tic;
        try
            send_keepalive();
            if mod(s.tick, 20) == 1, send_jog_profile(false); end   % every second, unlogged
            read_telemetry();
            if s.run.active, capture_step(); end
            sdo_step();
            hotkey_step();
            refresh_view();
            s.tick_ms = 0.9 * s.tick_ms + 0.1 * toc(t_tick) * 1000;
            setappdata(fig, 'tick_ms', s.tick_ms);        % refresh cost, for tests
        catch e
            if mod(s.tick, 40) == 1, add_log(sprintf('refresh error: %s (%s line %d)', e.message, e.stack(1).name, e.stack(1).line)); end
        end
    end

    function read_telemetry()
        n = u_rx.NumDatagramsAvailable;
        if n == 0, return; end
        dg = read(u_rx, n, "uint8");
        for k = 1:numel(dg)
            b = uint8(dg(k).Data);
            if ~any(numel(b) == [PKT_SIZE PKT_SIZE_JR]) || typecast(b(1:4), 'uint32') ~= TELE_MAGIC
                s.rx_bad = s.rx_bad + 1; continue
            end
            rec_write(1, b);
            p = parse_packet(b);
            if s.rx_ok > 0
                gap = double(p.seq) - double(s.last_seq);
                if gap > 1 && gap < 1000, s.drop = s.drop + gap - 1; end
            end
            s.last_seq = p.seq; s.rx_ok = s.rx_ok + 1; s.rate_n = s.rate_n + 1;
            s.p = p; s.t_last = toc(s.t0);
            th = theta_rel(p);
            if ~isnan(th) && ~isnan(s.th_prev)
                % wrap the step: hanging, θ flips between +180 and -180 deg
                s.thdot = 0.8 * s.thdot + 0.2 * wrap_pi(th - s.th_prev) / 0.01;     % 100 Hz telemetry
            end
            s.th_prev = th;
            if mod(p.seq, 5) ~= 0, continue; end      % plot history at 20 Hz; state above stays at 100 Hz
            s.hi = mod(s.hi, HIST_N) + 1;
            s.hist_t(s.hi) = s.t_last; s.hist_th(s.hi) = rad2deg(th);
            s.hist_x(s.hi) = p.cart_pos; s.hist_u(s.hi) = p.motor_cmd;
            if isempty(s.loop_ref), s.loop_ref = [double(p.loop_cnt), double(p.ts)]; end
            dts = double(p.ts) - s.loop_ref(2);
            if dts >= 1000
                s.loop_hz = (double(p.loop_cnt) - s.loop_ref(1)) / (dts / 1000);
                s.loop_ref = [double(p.loop_cnt), double(p.ts)];
            end
        end
        if toc(s.rate_t) >= 1
            s.rate = s.rate_n / toc(s.rate_t); s.rate_n = 0; s.rate_t = tic;
        end
        % joints 2 + 3: frame rate and new losses over about a second, on the STM32 clock
        if ~isempty(s.p) && isfield(s.p, 'jr_frames')
            p = s.p;
            if isempty(s.jr_ref)
                s.jr_ref = [double(p.jr_frames), double(p.ts)]; s.jr_lost_ref = double(p.jr_lost);
            elseif double(p.ts) - s.jr_ref(2) >= 1000
                dts = double(p.ts) - s.jr_ref(2);
                s.jr_rate = (double(p.jr_frames) - s.jr_ref(1)) / (dts / 1000);
                s.jr_lost_new = double(p.jr_lost) - s.jr_lost_ref;
                s.jr_ref = [double(p.jr_frames), double(p.ts)]; s.jr_lost_ref = double(p.jr_lost);
            end
        end
    end

    function refresh_radio_chip(p, live)
        % Joints 2 + 3 over the radio: valid bits and age from the M7, frames,
        % losses and RSSI from the M4 (firmware 2026-12-12 on).
        if ~live || ~isfield(p, 'jr_frames'), set_chip(ch.radio, 'normal', '—'); return; end
        if p.jr_frames == 0, set_chip(ch.radio, 'normal', 'off'); return; end
        v2 = bitand(p.jr_valid, 1) > 0; v3 = bitand(p.jr_valid, 2) > 0;
        rate = ternary(isnan(s.jr_rate), '', sprintf('%.0f/s · ', s.jr_rate));
        if v2 && v3
            if s.jr_lost_new > 0
                set_chip(ch.radio, 'warn', sprintf('%s%d lost · %d dBm', rate, s.jr_lost_new, p.jr_rssi));
            else
                set_chip(ch.radio, 'active', sprintf('%s%d dBm', rate, p.jr_rssi));
            end
        elseif p.jr_age_us == 65535 || p.jr_age_us >= 10000
            set_chip(ch.radio, 'fault', ternary(p.jr_age_us == 65535, 'stale', sprintf('stale %.0f ms', p.jr_age_us / 1000)));
        else
            set_chip(ch.radio, 'fault', sprintf('joint %s sensor bad', ternary(v2, '3', ternary(v3, '2', '2 + 3'))));
        end
    end

    function th = theta_rel(p)
        % Link 1 angle from upright, in the firmware's sign; NaN until zeroed here.
        if isnan(s.theta0), th = NaN; return; end
        th = P.theta_sign * wrap_pi(p.angle(1) - s.theta0);
    end

%% ======================================================================
%  View
%% ======================================================================
    function refresh_view()
        live = (toc(s.t0) - s.t_last) < 0.5;
        p = s.p;
        % ---- chips
        if ~live
            set_chip(ch.link, 'fault', 'no data');
        elseif s.drop > 0 && s.rate < 90
            set_chip(ch.link, 'warn', sprintf('%.0f pk/s · %d lost', s.rate, s.drop));
        else
            set_chip(ch.link, 'active', sprintf('%.0f pk/s', s.rate));
        end
        if isempty(p), block_controls(); refresh_banner(false); return; end
        m7 = uint32(p.m7_fault); m4 = uint32(p.m4_fault);
        odrv_ok = live && ~bitand(m7, 8) && ~bitand(m7, 4);
        if ~live, set_chip(ch.odrv, 'normal', '—');
        elseif bitand(m7, 8), set_chip(ch.odrv, 'fault', 'no heartbeat');
        elseif bitand(m7, 4), set_chip(ch.odrv, 'fault', 'CAN TX failing');
        elseif bitand(m7, 64), set_chip(ch.odrv, 'fault', 'axis fault');
        else
            st = s.live.state;
            if isnan(st), set_chip(ch.odrv, 'active', 'on CAN');
            else, set_chip(ch.odrv, ternary(st == 8, 'active', 'normal'), lower(OdriveSdo.axis_state_name(st))); end
        end
        if ~isnan(s.loop_hz)
            set_chip(ch.loop, ternary(abs(s.loop_hz - 5000) < 50 && p.overrun == 0, 'active', 'warn'), ...
                     ternary(p.overrun == 0, sprintf('%.0f Hz', s.loop_hz), sprintf('%.0f Hz · %d overruns', s.loop_hz, p.overrun)));
        end
        [enc_lvl, enc_txt] = enc_health(p);
        set_chip(ch.enc, enc_lvl, enc_txt);
        rs = min(double(p.rail_state), 4);
        set_chip(ch.rail, pick({'warn', 'active', 'warn', 'fault', 'fault'}, rs + 1), RAIL_NAME{rs + 1});
        refresh_radio_chip(p, live);
        v = s.live.vbus;
        if isnan(v), set_chip(ch.sup, 'normal', '—');
        else
            lvl = ternary(v < 41 || v > 49, 'warn', 'active');
            set_chip(ch.sup, lvl, sprintf('%.1f V · %.2f A', v, s.live.ibus));
        end

        % ---- rig drawing and history (10 Hz is plenty)
        if mod(s.tick, 2) == 0, refresh_rig(p); refresh_plots(); end
        % ---- tabs
        refresh_setup(p, live, odrv_ok, enc_lvl);
        refresh_jog(p, live);
        refresh_identify(p, live);
        refresh_balance(p, live, odrv_ok);
        refresh_odrive_live();
        % ---- log edges
        if p.ctrl_mode ~= s.prev_mode
            if s.prev_mode >= 0, add_log(sprintf('mode -> %s', MODE_NAME{min(p.ctrl_mode, 6) + 1})); end
            s.prev_mode = p.ctrl_mode;
        end
        if m7 ~= s.prev_fault
            % The encoder flag (bit 5) follows every rejected frame, so it is counted and summarised below,
            % not logged on each change.
            other = bitand(m7, bitcmp(uint32(32)));
            if other && other ~= bitand(s.prev_fault, bitcmp(uint32(32)))
                add_log(['M7 faults: ' strjoin(decode_faults(other, uint32(0)), '; ')]);
            end
            if bitand(m7, 32) && ~bitand(s.prev_fault, 32), s.enc_events = s.enc_events + 1; end
            if bitand(bitand(m7, bitcmp(s.prev_fault)), 64)   % new ODrive axis fault: ask the ODrive why, once
                sdo_enqueue(odr.OP_READ, 'axis0.active_errors', 0, 'fault');
                sdo_enqueue(odr.OP_READ, 'axis0.disarm_reason', 0, 'fault');
            end
            s.prev_fault = m7;
        end
        if s.enc_events && toc(s.enc_log_t) > 10
            add_log(sprintf('encoder: frames rejected in %d bursts over the last %.0f s', s.enc_events, toc(s.enc_log_t)));
            s.enc_events = 0; s.enc_log_t = tic;
        end
        if ~live, block_controls(); end
        refresh_banner(live, odrv_ok, enc_lvl, m7, m4);
    end

    function block_controls()
        % No telemetry: nothing can be confirmed, so every command control is
        % blocked (STOP NOW, IDLE and CLEAR ERRORS stay available).
        for h = {su.home, su.zero, su.flip, jg.src, jg.pos, jg.go_home, jg.go_mid, jg.go_far, jg.vel, jg.vel0, ...
                 jg.pot_pos, jg.pot_vel, jg.state, ...
                 idg.run, idg.abort, bl.bal, bl.swing, bl.kminus, bl.kplus, od.read, od.write, od.save}
            setif(h{1}, 'Enable', 'off');
            if isprop(h{1}, 'BackgroundColor') && ~isa(h{1}, 'matlab.ui.control.Slider'), setif(h{1}, 'BackgroundColor', T.raised); end
        end
        if ~s.run.active, setif(bl.rec, 'Enable', 'off'); end
    end

    function ok = have_link()
        read_telemetry();   % a click can land before a late timer tick: drain the socket first
        ok = ~isempty(s.p) && (toc(s.t0) - s.t_last) < 0.5;
        if ~ok, add_log(sprintf('no telemetry (last packet %.2f s ago): command not sent', toc(s.t0) - s.t_last)); end
    end

    function refresh_banner(live, odrv_ok, enc_lvl, m7, m4)
        % State word + why + the next step. Priority: link, faults, end
        % switches, active mode, then the first unmet bring-up step.
        if nargin < 2 || ~live
            set_banner('No link', 'fault', sprintf('No telemetry from %s. This PC must be %s on the STM32 link.', ...
                       P.stm32_ip, P.local_ip));
            return
        end
        p = s.p; mode = min(double(p.ctrl_mode), 6);
        if bitand(m7, 128)
            set_banner('Fault', 'fault', 'M7 hit Error_Handler: reset the board.'); return
        end
        if p.rail_state >= 3
            set_banner('End switch', 'fault', 'Power was cut at a rail end. Move the cart off the switch, then Clear errors.'); return
        end
        f = decode_faults(m7, m4);
        if ~isempty(f) && ~(numel(f) == 1 && bitand(m7, 8) && mode == 0)
            set_banner('Fault', 'fault', [f{1} '. Clear errors once fixed.']); return
        end
        if mode ~= 0 && mode ~= 3
            set_banner(MODE_NAME{mode + 1}, 'active', mode_detail(mode)); return
        end
        [k, hint] = next_step(live, odrv_ok, enc_lvl);
        if k == 0
            set_banner('Ready', 'active', 'Bring-up complete. Jog, identify or balance from the tabs.');
        else
            set_banner('Next step', 'next', hint);
        end
    end

    function set_banner(word, level, why)
        L = LEVEL.(level);
        setif(b_state, 'Text', word); setif(b_why, 'Text', why);
        setif(b_stripe, 'BackgroundColor', L{2});
        setif(b_state, 'FontColor', ternary(strcmp(level, 'fault'), T.red_t, T.ink));
    end

    function txt = mode_detail(mode)
        p = s.p;
        switch mode
            case MODE.POT_POS, txt = sprintf('Cart %.3f rev, target from %s. Stop or Idle ends it.', p.cart_pos, src_name());
            case MODE.POT_VEL, txt = sprintf('Cart %+.3f rev/s, setpoint from %s. Stop or Idle ends it.', p.cart_vel, src_name());
            case MODE.BALANCE, txt = sprintf('Holding upright: θ %+.1f deg, cart %.2f rev. Aborts past %d deg.', rad2deg(theta_rel(p)), p.cart_pos, ABORT_THETA_DEG);
            case MODE.SWINGUP, txt = 'Pumping energy into link 1; hands clear of the rail.';
            case MODE.SYSID,   txt = 'Excitation running; capture on the Identify tab.';
            otherwise, txt = '';
        end
    end

    function [k, hint] = next_step(live, odrv_ok, enc_lvl)
        p = s.p;
        steps = {live, 'Telemetry link'; odrv_ok, 'Power the ODrive and check the CAN wiring (node 0, 1 Mbit/s).';
                 strcmp(enc_lvl, 'active'), ['Link 1 encoder: ' enc_hint(p)];
                 p.rail_state ~= 0, 'Home the rail (Setup tab). Check the PE13 switch first; unwired, Home rail zeroes where the cart is.';
                 ~isnan(s.theta0), 'Let the chain hang still, then press Zero θ here (Setup tab). Upright stays θ = 0.';
                 P.sign_checked, 'Swing the free end of link 1 towards the far end: θ must read positive. Then Confirm sign on the Setup tab.'};
        k = find(~[steps{:, 1}], 1);
        if isempty(k), k = 0; hint = ''; else, hint = steps{k, 2}; end
    end

    function refresh_rig(p)
        homed = p.rail_state ~= 0; zeroed = ~isnan(s.theta0);
        m = draw.m; u = draw.u;
        if homed, xc = min(max(p.cart_pos, -0.3), P.rail_travel + 0.3) * m; else, xc = draw.Lm / 2; end
        set(draw.cart, 'Position', [xc - 5 * u, -2.5 * u, 10 * u, 5 * u], 'LineStyle', ternary(homed, '-', '--'), ...
            'FaceColor', ternary(homed, T.raised, T.sunken));
        set(draw.wedge, 'XData', draw.wedge_x + xc); set(draw.abort, 'XData', draw.abort_x + xc);
        set(draw.up, 'XData', [xc xc]); set(draw.pivot, 'XData', xc);
        if zeroed, phi = theta_rel(p); else, phi = P.theta_sign * wrap_pi(p.angle(1)); end
        ks = draw.R / (P.links_wired * P.link_len);
        x0 = xc; y0 = 0; ang = phi;
        for k = 1:3
            if k <= P.links_wired
                % joints 2 + 3 arrive over the radio as raw angles; zeroed at Zero θ
                % with link 1. Signs follow the firmware's JOINT_EST_SIGN_2/3 (+1).
                if k > 1, ang = ang + wrap_pi(p.angle(k) - s.joint0(k - 1)); end
                x1 = x0 + ks * P.link_len * sin(ang); y1 = y0 + ks * P.link_len * cos(ang);
                set(draw.link(k), 'XData', [x0 x1], 'YData', [y0 y1], 'Visible', 'on');
                x0 = x1; y0 = y1;
            else
                set(draw.link(k), 'Visible', 'off');
            end
        end
        set(draw.tip, 'XData', x0, 'YData', y0);
        lc = ternary(zeroed, T.ink, T.amber);
        setif(draw.link(1), 'Color', lc); setif(draw.tip, 'MarkerFaceColor', lc);
        notes = {};
        if ~homed, notes{end+1} = 'not homed: cart drawn at centre'; end
        if ~zeroed, notes{end+1} = 'θ not zeroed: raw angle'; end
        if isempty(notes)
            setif(rig_note, 'Text', 'green: arm zone   ·   amber: soft limits   ·   red: end switches');
            setif(rig_note, 'FontColor', T.muted);
        else
            setif(rig_note, 'Text', strjoin(notes, '   ·   ')); setif(rig_note, 'FontColor', T.amber);
        end
        th = rad2deg(theta_rel(p));
        setif(rv(1), 'Text', ternary(zeroed, sprintf('%+.1f', th), '—'));
        setif(rv(1), 'FontColor', ternary(zeroed && abs(th) < ARM_THETA_DEG, T.green, T.ink));
        setif(rv(2), 'Text', ternary(zeroed, sprintf('%+.2f', s.thdot), '—'));
        setif(rc(3), 'Text', ternary(homed, sprintf('cart  rev from home  ·  %.0f mm', p.cart_pos * m * 1000), ...
                                     'motor  rev  ·  not homed'));
        setif(rv(3), 'Text', sprintf('%+.2f', p.cart_pos));
        setif(rv(4), 'Text', sprintf('%+.2f', p.cart_vel));
        if abs(draw.Lm - P.rail_travel * P.pulley_circ) > 1e-9, build_rig(); end
    end

    function refresh_plots()
        if s.hi == 0, return; end
        idx = [s.hi + 1:HIST_N, 1:s.hi];
        t = s.hist_t(idx) - s.t_last;
        yth = s.hist_th(idx); yth(abs(yth) > ABORT_THETA_DEG) = NaN;   % beyond ±15 deg (e.g. hanging at ±180) is not drawn
        set(ln_th, 'XData', t, 'YData', yth);
        set(ln_x, 'XData', t, 'YData', s.hist_x(idx));
        homed = ~isempty(s.p) && s.p.rail_state ~= 0;
        setif(ax_x, 'YLimMode', ternary(homed, 'manual', 'auto')); setif(ax_x, 'YTickMode', ternary(homed, 'manual', 'auto'));
        if homed, setif(ax_x, 'YLim', [-1 P.rail_travel + 1]); setif(ax_x, 'YTick', [SOFT_MARGIN P.rail_travel - SOFT_MARGIN]); end
        setif(ax_x.Title, 'String', ternary(homed, 'cart  rev   ·  dashes: soft limits', 'motor  rev   ·  not homed'));
        set(ln_u, 'XData', t, 'YData', s.hist_u(idx));
    end

    function refresh_setup(p, live, odrv_ok, enc_lvl)
        ok = [live, odrv_ok, strcmp(enc_lvl, 'active'), p.rail_state ~= 0, ~isnan(s.theta0), P.sign_checked];
        hints = {sprintf('%.0f pk/s from %s, %d lost', s.rate, P.stm32_ip, s.drop), ...
                 ternary(odrv_ok, sprintf('heartbeat OK · %s', s.live.ver), 'no heartbeat: ODrive off, CAN wiring, node id'), ...
                 enc_hint(p), ...
                 ternary(p.rail_state ~= 0, sprintf('zero set; cart at %.3f rev', p.cart_pos), 'Home rail creeps onto the PE13 switch'), ...
                 ternary(isnan(s.theta0), 'let the chain hang still, then Zero θ here (upright stays 0)', sprintf('captured; θ1 now %+.1f deg', rad2deg(theta_rel(p)))), ...
                 ternary(P.sign_checked, sprintf('sign %+d confirmed', P.theta_sign), 'swing link 1''s free end towards the far end: θ must read +')};
        first = find(~ok, 1);
        for k = 1:6
            if ok(k), lv = 'active'; elseif k == first, lv = 'next'; else, lv = 'normal'; end
            L = LEVEL.(lv);
            setif(su.glyph(k), 'Text', L{1}); setif(su.glyph(k), 'FontColor', L{2});
            setif(su.hint(k), 'Text', hints{k});
        end
        idle = live && (p.ctrl_mode == 0 || p.ctrl_mode == 3);
        enable(su.home, idle && odrv_ok, first == 4);
        enable(su.zero, idle, first == 5);
        enable(su.flip, idle && ~isnan(s.theta0), first == 6);
        su.flip.Text = ternary(first == 6, 'Confirm sign', 'Flip sign');
    end

    function refresh_jog(p, live)
        remote = p.ctrl_src == 1;
        if p.ctrl_src ~= s.prev_src, s.vel_rearm = true; s.pos_rearm = true; s.prev_src = p.ctrl_src; end   % handover re-arms both gates
        if p.rail_state >= 3, s.vel_rearm = true; s.pos_rearm = true; end   % hard trip: the firmware re-arms both on recovery
        if toc(s.src_t) > 1 && ~strcmp(jg.src.Value, ternary(remote, 'REMOTE', 'POT'))
            jg.src.Value = ternary(remote, 'REMOTE', 'POT');
        end
        setif(jg.src, 'Enable', onoff(live));
        ok = live && remote && ~bitand(uint32(p.m7_fault), 8) && p.rail_state < 3;
        homed = p.rail_state ~= 0;
        for h = {jg.pos, jg.go_home, jg.go_mid, jg.go_far}, setif(h{1}, 'Enable', onoff(ok && homed)); end
        for h = {jg.vel, jg.vel0}, setif(h{1}, 'Enable', onoff(ok)); end
        pot_ok = live && ~remote && ~bitand(uint32(p.m7_fault), 8) && p.rail_state < 3;
        setif(jg.pot_pos, 'Enable', onoff(pot_ok && homed && any(p.ctrl_mode == [MODE.IDLE MODE.POT_VEL])));
        setif(jg.pot_vel, 'Enable', onoff(pot_ok && any(p.ctrl_mode == [MODE.IDLE MODE.POT_POS])));
        setif(jg.state, 'Enable', onoff(live && (p.ctrl_mode ~= MODE.IDLE || (~bitand(uint32(p.m7_fault), 8) && p.rail_state < 3))));
        if ~remote && ~homed, msg = 'POT: the pot drives. Pot velocity works now (bring the pot to centre first); Pot position needs Home rail (Setup tab).';
        elseif ~remote, msg = 'POT: the pot drives. Pot position: bring the pot to where the cart is and it takes over. Pot velocity: pot to centre first. Switch to REMOTE to drive from the panel.';
        elseif ~homed, msg = 'Velocity works now. Position needs Home rail first (Setup tab).';
        else, msg = sprintf('Soft limits %.1f to %.1f rev. Position moves are slewed and clamped by the firmware.', ...
                            SOFT_MARGIN, P.rail_travel - SOFT_MARGIN); end
        setif(jg.note, 'Text', msg);

        if live && homed && p.ctrl_mode ~= MODE.POT_POS && toc(s.pos_drag_t) > 0.5
            s.pos_sp = NaN;   % outside position mode the slider shows where the cart is
            setif(jg.pos, 'Value', round(min(max(p.cart_pos, 0), P.rail_travel), 2));
        end

        % On/off lamp: what the M7 is doing with the motor right now.
        if live && p.ctrl_mode ~= MODE.POT_VEL && toc(s.vel_drag_t) > 0.5
            s.vel_sp = 0; setif(jg.vel, 'Value', 0);   % no stale slider when velocity mode ends
        end
        if ~live,                         txt = 'NO LINK';  bg = T.raised; fg = T.muted;
        elseif p.ctrl_mode == MODE.IDLE,  txt = 'OFF  ·  click to arm'; bg = T.raised; fg = T.ink2;
        elseif p.ctrl_mode == MODE.SAFE_STOP, txt = 'STOPPING'; bg = T.red; fg = T.ink;
        elseif p.ctrl_mode == MODE.POT_VEL && remote
            txt = sprintf('ON  ·  velocity %+.2f rev/s', s.vel_sp); bg = T.green; fg = T.page;
        elseif p.ctrl_mode == MODE.POT_POS && remote && ~isnan(s.pos_sp)
            txt = sprintf('ON  ·  position \x2192 %.2f rev', s.pos_sp); bg = T.green; fg = T.page;
        elseif any(p.ctrl_mode == [MODE.POT_VEL MODE.POT_POS])
            txt = sprintf('ON  ·  %s, %s drives', ternary(p.ctrl_mode == MODE.POT_VEL, 'velocity', 'position'), src_name());
            bg = T.green; fg = T.page;
        else, txt = ['ON  ·  ' MODE_NAME{min(p.ctrl_mode + 1, numel(MODE_NAME))}]; bg = T.amber; fg = T.page;
        end
        if live && ~any(p.ctrl_mode == [MODE.IDLE MODE.SAFE_STOP]), txt = [txt '  ·  disarm']; end
        setif(jg.state, 'Text', txt); setif(jg.state, 'BackgroundColor', bg); setif(jg.state, 'FontColor', fg);
    end

    function refresh_identify(p, live)
        typ = idg.type.Value; driving = ~strcmp(typ, 'free');
        idle = live && p.ctrl_mode == 0;
        why = '';
        if ~idle, why = 'Needs Idle.';
        elseif isnan(s.theta0), why = 'Zero θ first (Setup tab), or the captured θ is meaningless.';
        elseif driving && p.rail_state == 0, why = 'Driving runs need a homed rail (Setup tab).';
        elseif bitand(uint32(p.m7_fault), 8), why = 'ODrive not on CAN.';
        end
        if s.run.active
            setif(idg.gate, 'Text', ''); enable(idg.run, false, false); enable(idg.abort, true, false);
        else
            setif(idg.gate, 'Text', why); enable(idg.run, isempty(why), isempty(why)); enable(idg.abort, false, false);
        end
    end

    function refresh_balance(p, live, odrv_ok)
        th = rad2deg(theta_rel(p)); x = p.cart_pos;
        lo = SOFT_MARGIN + ARM_XMARGIN; hi = P.rail_travel - SOFT_MARGIN - ARM_XMARGIN;
        idle = live && p.ctrl_mode == 0;
        g = [p.rail_state ~= 0, ~isnan(s.theta0), odrv_ok && p.m7_fault == 0, ...
             abs(th) < ARM_THETA_DEG, abs(s.thdot) < ARM_THDOT, abs(p.cart_vel) < ARM_XDOT, x >= lo && x <= hi, idle];
        g(isnan(g)) = false;
        vals = {RAIL_NAME{min(double(p.rail_state), 4) + 1}, ternary(isnan(s.theta0), 'no', 'yes'), ...
                ternary(g(3), 'ok', sprintf('0x%02X', p.m7_fault)), sprintf('%+.1f', th), sprintf('%+.2f', s.thdot), ...
                sprintf('%+.2f', p.cart_vel), sprintf('%.2f  [%.1f %.1f]', x, lo, hi), MODE_NAME{min(double(p.ctrl_mode), 6) + 1}};
        for k = 1:8
            L = LEVEL.(ternary(g(k), 'active', 'warn'));
            setif(bl.glyph(k), 'Text', L{1}); setif(bl.glyph(k), 'FontColor', L{2}); setif(bl.val(k), 'Text', vals{k});
        end
        enable(bl.bal, all(g), all(g));
        hanging = ~isnan(th) && abs(th) > 150;
        enable(bl.swing, all(g([1 2 3 7 8])) && hanging, false);
        setif(bl.ksum, 'Text', sprintf('sent so far:  %s', sprintf('K%d %+.2f  ', [0:5; s.kdelta])));
        enable(bl.kminus, live, false); enable(bl.kplus, live, false);
        setif(bl.rec, 'Enable', onoff(live || s.run.active));
    end

    function refresh_odrive_live()
        L = s.live;
        if isnan(L.vbus), setif(od.live, 'Text', 'Waiting for the first SDO answers ...'); return; end
        setif(od.live, 'Text', sprintf(['%s   table fw %s\nVbus %.2f V   Ibus %+.2f A   FET %.0f °C   motor %.0f °C\n' ...
            'axis %s\nactive errors: %s\nlast disarm:   %s'], L.ver, odr.fw, L.vbus, L.ibus, L.fet, L.mot, ...
            OdriveSdo.axis_state_name(L.state), OdriveSdo.error_names(L.err), OdriveSdo.error_names(L.disarm)));
        live = ~isempty(s.p) && (toc(s.t0) - s.t_last) < 0.5;
        idle = live && s.p.ctrl_mode == 0;
        enable(od.read, live, false); enable(od.write, idle, false); enable(od.save, idle, false);
    end

%% ======================================================================
%  Actions
%% ======================================================================
    function stop_now()
        % Sent three times: UDP can drop a packet, and a stop must not depend on one.
        for k = 1:3, send_mode(MODE.SAFE_STOP); end
        if s.run.active, finish_capture(true); end
    end

    function do_home()
        if ~have_link(), return; end
        send_cmd(7, [], 'HOME');
    end

    function do_zero()
        if ~have_link(), return; end
        % Captured hanging at rest: upright (θ = 0) is half a turn away, so
        % θ reads ±180 here. The straight chain zeroes joints 2 + 3 the same
        % way it would upright. Payload 1 tells the firmware it is hanging.
        send_cmd(8, uint8(1), 'ZERO θ (hanging; upright = +180°)');
        s.theta0 = wrap_pi(s.p.angle(1) + pi); s.th_prev = NaN; s.thdot = 0;
        s.joint0 = s.p.angle(2:3);   % joints 2 + 3 (radio): the firmware zeroes them on the same press
        add_log(sprintf('hanging captured at raw %.4f rad; upright = %.4f (firmware zero is RAM-only: redo after every reboot)', ...
                        s.p.angle(1), s.theta0));
    end

    function do_flip()
        if ~P.sign_checked
            sel = uiconfirm(fig, sprintf(['Swing the free end of link 1 towards the FAR end of the rail.\nθ now reads %+.1f deg.\n\n' ...
                'Did it go positive?'], rad2deg(theta_rel(s.p))), 'θ sign check', ...
                'Options', {'Yes, positive', 'No: flip the sign', 'Cancel'}, 'DefaultOption', 1, 'CancelOption', 3);
            if strcmp(sel, 'Cancel'), return; end
            if startsWith(sel, 'No'), P.theta_sign = -P.theta_sign; end
            P.sign_checked = true;
        else
            P.theta_sign = -P.theta_sign;
        end
        save_prefs(P);
        add_log(sprintf('θ sign set to %+d. Must match STATE_EST_THETA_SIGN in state_est.h.', P.theta_sign));
    end

    function constants_changed()
        P.rail_travel = su.k_travel.Value; P.pulley_circ = su.k_circ.Value;
        P.links_wired = round(su.k_links.Value); P.link_len = su.k_len.Value;
        save_prefs(P); jg.pos.Limits = [0 P.rail_travel]; jg.pos.MajorTicks = 0:2:P.rail_travel;
        ax_x.YLim = [-1 P.rail_travel + 1]; add_refs(ax_x, [SOFT_MARGIN P.rail_travel - SOFT_MARGIN]); build_rig();
        add_log('rig constants saved');
    end

    function set_src(val)
        if ~have_link(), return; end
        s.src_t = tic; s.vel_rearm = true; s.pos_rearm = true;
        send_cmd(6, uint8(strcmp(val, 'REMOTE')), ['CTRL_SRC ' val]);
        refocus();
    end

    function jog_pos(v, dragging)
        % The firmware holds the cart until a target arrives within 0.25 rev
        % of it after entering position mode, a POT/REMOTE handover or a limit
        % recovery (pot_ctrl.c position-match gate). Send the cart's own
        % position first, give the M7 a poll, then the target, which the
        % firmware slews toward and clamps to the soft limits.
        % While dragging, targets stream at up to 20 Hz without logging.
        if nargin < 2, dragging = false; end
        if dragging
            s.pos_drag_t = tic;
            if toc(s.pos_tx_t) < 0.05, return; end
        end
        if ~have_link(), return; end
        v = min(max(v, SOFT_MARGIN), P.rail_travel - SOFT_MARGIN);
        if s.p.ctrl_mode ~= MODE.POT_POS || s.pos_rearm
            send_mode(MODE.POT_POS);
            send_cmd(2, typecast(single(s.p.cart_pos), 'uint8'), ...
                     sprintf('position %.3f rev (the cart, passes the firmware match gate)', s.p.cart_pos));
            s.pos_rearm = false; pause(0.03);
        end
        send_cmd(2, typecast(single(v), 'uint8'), ternary(dragging, '', sprintf('position %.3f rev', v)));
        s.pos_tx_t = tic; s.pos_sp = v;
        if ~dragging, jg.pos.Value = v; refocus(); end
    end

    function jog_vel(v, dragging)
        % The firmware ignores a velocity setpoint until it has seen one near
        % zero after entering velocity mode or a POT/REMOTE handover
        % (pot_ctrl.c zero-crossing gate). Send 0 first, give the M7 a poll.
        % While dragging, setpoints stream at up to 20 Hz without logging;
        % the release sends (and logs) the final value.
        if nargin < 2, dragging = false; end
        if dragging
            s.vel_drag_t = tic;
            if toc(s.vel_tx_t) < 0.05, return; end
        end
        if ~have_link(), return; end
        if s.p.ctrl_mode ~= MODE.POT_VEL || s.vel_rearm
            send_mode(MODE.POT_VEL);
            send_cmd(2, typecast(single(0), 'uint8'), 'velocity 0 (passes the firmware zero gate)');
            s.vel_rearm = false; pause(0.03);
        end
        send_cmd(2, typecast(single(v), 'uint8'), ternary(dragging, '', sprintf('velocity %+.2f rev/s', v)));
        s.vel_tx_t = tic; s.vel_sp = v;
        if ~dragging, jg.vel.Value = v; refocus(); end
    end

    function arm_toggle()
        % The state lamp. Off: arm into a hold, the cart stays where it is (homed:
        % position mode at the cart; not homed: velocity 0), then follows whichever
        % control drives. On: idle, whatever is running (disarm).
        if ~have_link(), return; end
        if s.p.ctrl_mode ~= MODE.IDLE, send_mode(MODE.IDLE); return; end
        s.pos_rearm = true; s.vel_rearm = true;   % the next panel jog passes the firmware's entry gate first
        send_mode(ternary(s.p.rail_state ~= 0, MODE.POT_POS, MODE.POT_VEL));
    end

    function pot_mode(m)
        % POT keeps the pot in charge of the value; this only picks the mode, like the
        % Nucleo button. The firmware then waits for the pot to reach the cart (position)
        % or centre (velocity) before it moves anything (red LED on the Nucleo until then).
        if ~have_link(), return; end
        send_mode(m);
    end

    function jog_settings()
        % A jog setting changed: keep it, redraw the velocity slider, tell the firmware.
        for f = fieldnames(jg.jog)'
            h = jg.jog.(f{1});
            if isa(h, 'matlab.ui.control.Switch'), P.jog.(f{1}) = strcmp(h.Value, 'On'); else, P.jog.(f{1}) = h.Value; end
        end
        save_prefs(P);
        vel_limits();
        send_jog_profile(true);
        refocus();
    end

    function vel_limits()
        % Velocity slider range from the settings (zero always inside it, for the
        % zero gate and key 0). A jog running outside a narrowed range is pulled in.
        lo = P.jog.vel_min; hi = P.jog.vel_max;
        st = 0.1; for c = [0.2 0.5 1 2 5], if (hi - lo) / st > 8, st = c; end, end
        v = min(max(jg.vel.Value, lo), hi);
        jg.vel.Value = 0; jg.vel.Limits = [lo hi];
        jg.vel.MajorTicks = round((ceil(lo / st):floor(hi / st)) * st, 6); jg.vel.MinorTicks = [];
        jg.vel.Value = v;
        if v ~= s.vel_sp && ~isempty(s.p) && s.p.ctrl_mode == MODE.POT_VEL && s.p.ctrl_src == 1, jog_vel(v); end
    end

    function send_jog_profile(logit)
        % JOG_PROFILE (0x0C): the firmware ramps the velocity jog and runs the
        % position trapezoid, and its rail limits act after both. Off sends 0
        % (step / no accel limit). Also re-sent every second without logging,
        % so a board reset never leaves the jog on its defaults.
        j = P.jog;
        v = single([j.vel_ramp * j.vel_ramp_on, j.pos_vmax, j.pos_accel * j.pos_trap_on, j.pos_decel * j.pos_trap_on]);
        if logit
            send_cmd(12, typecast(v, 'uint8'), sprintf('jog profile: velocity %s; position %.1f rev/s, %s', ...
                     ternary(j.vel_ramp_on, sprintf('ramp %.1f rev/s²', j.vel_ramp), 'no ramp'), j.pos_vmax, ...
                     ternary(j.pos_trap_on, sprintf('accel %.1f, decel %.1f rev/s²', j.pos_accel, j.pos_decel), 'no accel limit')));
        else
            write(u_tx, [typecast(CMD_MAGIC, 'uint8'), uint8([12 0 0 0]), typecast(v, 'uint8')], P.stm32_ip, 5005);
        end
    end

    function nudge(sgn)
        if ~have_link(), return; end
        k = bl.kidx.Value; d = sgn * bl.kstep.Value;
        send_cmd(3, [uint8(k), uint8([0 0 0]), typecast(single(d), 'uint8')], sprintf('K%d %+.3f', k, d));
        s.kdelta(k + 1) = min(max(s.kdelta(k + 1) + d, -50), 50);
    end

    function id_type_changed()
        typ = idg.type.Value;
        use = struct('free', [0 1 0 0], 'chirp', [1 1 1 1], 'prbs', [1 1 0 1], 'step', [1 1 0 0]);
        what = struct('free', 'Axis unpowered; hand-start a swing, cart held still. Pendulum parameters.', ...
                      'chirp', 'Torque sweep f0 to f1. The full joint fit.', ...
                      'prbs', 'Broadband torque to f1. Keep one run for validation only.', ...
                      'step', 'Torque step of amp. Friction and mass check.');
        f = {'amp', 'dur', 'f0', 'f1'}; u = use.(typ);
        for k = 1:4, idg.(f{k}).Enable = onoff(u(k)); end
        idg.what.Text = what.(typ);
    end

    function id_run()
        if ~have_link(), return; end
        typ = idg.type.Value; a = struct();
        for f = {'amp', 'dur', 'f0', 'f1'}, a.(f{1}) = idg.(f{1}).Value; end
        P.id = a; P.id.type = typ; save_prefs(P);
        start_capture('id', typ, a);
        pkt = [uint8(find(strcmp(ID_TYPES, typ)) - 1), uint8([0 0 0]), typecast(single([a.amp a.dur a.f0 a.f1]), 'uint8')];
        send_cmd(9, pkt, sprintf('SYSID %s amp %.2f Nm, %.1f s, %.2f-%.2f Hz', typ, a.amp, a.dur, a.f0, a.f1));
    end

    function id_abort()
        send_mode(MODE.IDLE);
        if s.run.active, finish_capture(true); end
    end

    function rec_toggle(on)
        if on && ~s.run.active
            start_capture('bal', 'balance', struct('amp', NaN, 'dur', inf, 'f0', NaN, 'f1', NaN));
        elseif ~on && s.run.active
            finish_capture(false);
        end
    end

    function start_capture(kind, typ, a)
        if s.run.active, add_log('a capture is already running'); return; end
        try
            u_log = udpport("datagram", "LocalPort", 5007, "EnablePortSharing", true); flush(u_log);
        catch e
            add_log(['cannot open UDP 5007: ' e.message]); return
        end
        s.run = struct('active', true, 'kind', kind, 'type', typ, 'a', a, 't', tic, ...
                       'blob', {{}}, 'drops', 0, 'ns', 0);
        add_log(sprintf('capture started (%s)', typ));
    end

    function capture_step()
        n = u_log.NumDatagramsAvailable;
        if n > 0
            dg = read(u_log, n, "uint8");
            for k = 1:numel(dg)
                [bytes, dr] = idlog_parse(dg(k).Data);
                if dr < 0, continue; end
                s.run.drops = dr; s.run.blob{end+1} = bytes; s.run.ns = s.run.ns + numel(bytes) / 24;
            end
        end
        el = toc(s.run.t);
        setif(idg.prog, 'Text', sprintf('%s  %5.1f / %.0f s   %6d samples   %d drops', s.run.type, el, ...
              s.run.a.dur, s.run.ns, s.run.drops));
        if isfinite(s.run.a.dur) && el > s.run.a.dur + 2, finish_capture(false); end
    end

    function finish_capture(aborted)
        r = s.run; s.run = struct('active', false);
        u_log = [];   % releases UDP 5007
        if strcmp(r.kind, 'bal'), bl.rec.Value = false; end
        if isempty(r.blob)
            add_log(sprintf('capture %s: no samples (run refused? check the banner)', r.type)); return
        end
        meta = struct('action', r.type, 'amp', r.a.amp, 'dur', r.a.dur, 'f0', r.a.f0, 'f1', r.a.f1, ...
                      'drops', r.drops, 'captured', datetime('now'), 'aborted', aborted, 'source', 'pendulum_panel');
        data = idlog_to_data([r.blob{:}], meta);
        fname = sprintf('%s_%s_%s%s.mat', ternary(strcmp(r.kind, 'bal'), 'bal', 'id'), r.type, ...
                        char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')), ternary(aborted, '_aborted', ''));
        save(fullfile(FDIR, fname), '-struct', 'data');
        add_log(sprintf('saved %s: %d samples, %.1f s, %d drops', fname, numel(data.t), data.t(end), r.drops));
        refresh_files();
    end

    function refresh_files()
        d = [dir(fullfile(FDIR, 'id_*.mat')); dir(fullfile(FDIR, 'bal_*.mat'))];
        [~, o] = sort([d.datenum], 'descend'); d = d(o);
        rows = cell(numel(d), 4);
        for k = 1:numel(d)
            parts = split(erase(d(k).name, '.mat'), '_');
            rows(k, :) = {d(k).name, parts{2}, '', ''};
            try
                m = load(fullfile(FDIR, d(k).name), 't', 'meta');
                rows{k, 3} = numel(m.t); rows{k, 4} = m.meta.drops;
            catch
            end
        end
        idg.files.Data = rows;
    end

%% ---- ODrive over SDO --------------------------------------------------
    function sdo_enqueue(op, name, value, purpose)
        s.sdo_q{end+1} = {op, name, value, purpose};
    end

    function sdo_step()
        % One request in flight at a time (the M7 tracks one); live values
        % refresh round-robin when nothing else is queued.
        r = odr.poll();
        for k = 1:numel(r), sdo_answer(r(k)); end
        if ~isempty(s.sdo_inflight) && toc(s.sdo_inflight{2}) > 0.4
            add_log(sprintf('SDO %s: no answer (5008: %d replies in, %d unmatched)', s.sdo_inflight{1}, odr.n_rx, odr.n_unmatched));
            s.sdo_inflight = []; odr.drop_stale(0.4);
        end
        if ~isempty(s.sdo_inflight) || isempty(s.p) || (toc(s.t0) - s.t_last) > 0.5, return; end
        if isempty(s.sdo_q)
            now_s = toc(s.t0);
            k = find(now_s >= s.live_next, 1);
            if ~isempty(k)
                s.live_next(k) = now_s + LIVE_SDO{k, 2};
                sdo_enqueue(odr.OP_READ, LIVE_SDO{k, 1}, 0, 'live');
            end
        end
        if isempty(s.sdo_q), return; end
        q = s.sdo_q{1}; s.sdo_q(1) = [];
        id = odr.send(q{1}, q{2}, q{3});
        s.sdo_inflight = {q{2}, tic, id, q{4}};
    end

    function sdo_answer(r)
        if isempty(s.sdo_inflight) || r.id ~= s.sdo_inflight{3}, return; end
        purpose = s.sdo_inflight{4}; s.sdo_inflight = [];
        if r.status == 1
            if ischar(r.value), v = r.value; else, v = num2str(r.value, 6); end
            rec_text(sprintf('SDO %s = %s (%s)', r.name, v, purpose));
        end
        if r.status ~= 1
            add_log(sprintf('SDO %s: %s', r.name, OdriveSdo.STATUS{min(r.status, 4)})); return
        end
        switch purpose
            case 'version', s.live.ver = r.value; add_log(['ODrive ' r.value]);
            case {'live', 'fault'}
                map = {'vbus_voltage', 'vbus'; 'ibus', 'ibus'; 'axis0.motor.fet_thermistor.temperature', 'fet';
                       'axis0.motor.motor_thermistor.temperature', 'mot'; 'axis0.current_state', 'state';
                       'axis0.active_errors', 'err'; 'axis0.disarm_reason', 'disarm'};
                i = find(strcmp(map(:, 1), r.name), 1); s.live.(map{i, 2}) = r.value;
                if strcmp(purpose, 'fault') && r.value ~= 0
                    add_log(sprintf('ODrive %s: %s', strrep(r.name, 'axis0.', ''), OdriveSdo.error_names(r.value)));
                end
            case 'table'
                i = find(strcmp(od.rows(:, 1), r.name), 1); od.tbl.Data{i, 2} = num2str(r.value, 6);
            case 'write'
                add_log(sprintf('wrote %s = %g', r.name, r.value)); sdo_enqueue(odr.OP_READ, r.name, 0, 'table');
            case 'save', add_log('save_configuration sent; the ODrive may reboot (heartbeat gap is normal)');
        end
    end

    function od_read_all()
        for k = 1:size(od.rows, 1), sdo_enqueue(odr.OP_READ, od.rows{k, 1}, 0, 'table'); end
    end

    function od_write()
        d = od.tbl.Data; ch_ = {};
        for k = 1:size(d, 1)
            v = str2double(d{k, 4});
            if ~isnan(v), ch_(end+1, :) = {k, v}; end %#ok<AGROW>
        end
        if isempty(ch_), add_log('nothing typed in the "new" column'); return; end
        lst = strjoin(arrayfun(@(i) sprintf('%s: %s -> %g', d{ch_{i, 1}, 1}, d{ch_{i, 1}, 2}, ch_{i, 2}), ...
                      1:size(ch_, 1), 'UniformOutput', false), newline);
        if ~strcmp(uiconfirm(fig, ['Write to the ODrive (RAM until SAVE):' newline newline lst], 'Write settings', ...
                'Options', {'Write', 'Cancel'}, 'DefaultOption', 2, 'CancelOption', 2), 'Write'), return; end
        for i = 1:size(ch_, 1)
            sdo_enqueue(odr.OP_WRITE, od.rows{ch_{i, 1}, 1}, ch_{i, 2}, 'write'); d{ch_{i, 1}, 4} = '';
        end
        od.tbl.Data = d;
    end

    function od_save()
        if strcmp(uiconfirm(fig, 'Save the ODrive''s current settings to its flash? It may reboot.', 'Save', ...
                'Options', {'Save', 'Cancel'}, 'DefaultOption', 2, 'CancelOption', 2), 'Save')
            sdo_enqueue(odr.OP_WRITE, 'save_configuration', 0, 'save');
        end
    end

%% ---- Commands ---------------------------------------------------------
    function send_mode(m)
        send_cmd(1, uint8(m), ['SET_MODE ' MODE_NAME{m + 1}]);
    end

    function send_keepalive()
        % every tick: the M7 stops a run the panel drives if packets stop for 0.5 s
        % (M7_FAULT_LINK_LOST). Not recorded or logged: 20 a second.
        write(u_tx, [typecast(CMD_MAGIC, 'uint8'), uint8([11 0 0 0])], P.stm32_ip, 5005);
    end

    function send_cmd(id, payload, what)
        pkt = [typecast(CMD_MAGIC, 'uint8'), uint8(id), uint8([0 0 0]), uint8(payload)];
        write(u_tx, pkt, P.stm32_ip, 5005);
        rec_write(2, pkt);
        if ~isempty(what), add_log(['-> ' what]); end
    end

%% ---- Recorder: everything, for later inspection (rec_load.m reads it) ----
    % <stem>.bin: header 'PREC', u16 version, f64 posix start, f64 panel clock at start; then records
    % [u8 type, f64 panel clock s, u16 len, bytes]: 1 telemetry packet, 2 command sent, 4 text (UTF-8).
    % <stem>.log mirrors the text records (log lines + every SDO answer) for reading by eye.
    function rec_open()
        d = fullfile(FDIR, 'recordings');
        if ~exist(d, 'dir'), mkdir(d); end
        stem = fullfile(d, ['rec_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'))]);
        s.rec = fopen([stem '.bin'], 'w');
        if s.rec < 0, return; end
        s.rec_txt = fopen([stem '.log'], 'w'); s.rec_name = stem;
        fwrite(s.rec, [uint8('PREC'), typecast(uint16(1), 'uint8'), ...
                       typecast(posixtime(datetime('now')), 'uint8'), typecast(toc(s.t0), 'uint8')], 'uint8');
    end
    function rec_write(type, bytes)
        if s.rec < 0, return; end
        bytes = uint8(bytes(:)');
        fwrite(s.rec, [uint8(type), typecast(toc(s.t0), 'uint8'), typecast(uint16(numel(bytes)), 'uint8'), bytes], 'uint8');
    end
    function rec_text(msg)
        if s.rec < 0, return; end
        rec_write(4, unicode2native(msg, 'UTF-8'));
        if s.rec_txt >= 0, fprintf(s.rec_txt, '%11.3f  %s\n', toc(s.t0), msg); end
    end
    function rec_close()
        if s.rec >= 0, fclose(s.rec); s.rec = -1; end
        if s.rec_txt >= 0, fclose(s.rec_txt); s.rec_txt = -1; end
    end

    function hotkey_step()
        if mod(s.tick, 10) == 1, write(u_hk, uint8('PING'), '127.0.0.1', 5009); end
        n = u_hk.NumDatagramsAvailable;
        if n > 0
            dg = read(u_hk, n, "uint8");
            for k = 1:numel(dg)
                m = char(dg(k).Data(:)');
                if startsWith(m, 'PONG'), s.hk_t = tic;
                elseif startsWith(m, 'FIRED'), add_log(sprintf('%s global stop sent SAFE_STOP', P.stop_key));
                elseif startsWith(m, 'FAILED'), add_log(sprintf('global stop key %s is taken by another program', P.stop_key));
                end
            end
        end
        ok = ~isempty(s.hk_t) && toc(s.hk_t) < 5;
        setif(stop_btn, 'Text', ternary(ok, sprintf('STOP   Esc · %s', P.stop_key), 'STOP   Esc'));
        if isempty(s.hk_t) && ~s.hk_warned && toc(s.t0) > 8
            add_log(sprintf('global stop key not running (is %s on the PATH?). Esc works only while this window is active.', P.python));
            s.hk_warned = true;
        end
    end

    function on_key(~, e)
        % Esc stops from anywhere in the window; 0 zeroes the jog velocity.
        % Both the window and the figure route here, so focus on a component
        % does not swallow the stop.
        key = lower(char(e.Key)); chr = '';
        if isprop(e, 'Character') || isfield(e, 'Character'), chr = char(e.Character); end
        if strcmp(key, 'escape') || isequal(chr, char(27))
            stop_now();
        elseif any(strcmp(key, {'0', 'numpad0'})) || isequal(chr, '0')
            if ~isempty(s.p) && s.p.ctrl_mode == MODE.POT_VEL
                send_cmd(2, typecast(single(0), 'uint8'), 'velocity 0 (key 0)'); jg.vel.Value = 0; s.vel_sp = 0;
            else
                add_log('key 0 zeroes the jog velocity; the cart is not in velocity mode');
            end
        end
    end

    function add_log(msg)
        rec_text(msg);
        if ~exist('logbox', 'var') || ~isvalid(logbox), return; end
        v = [{sprintf('%s  %s', char(datetime('now', 'Format', 'HH:mm:ss')), msg)}; logbox.Value(:)];
        logbox.Value = v(1:min(end, 200));
    end

    function on_close(~, ~)
        % Closing the panel must not leave the cart moving on a setpoint
        % nobody can change any more: stop anything that is running.
        if ~isempty(s.p) && ~any(s.p.ctrl_mode == [MODE.IDLE MODE.SAFE_STOP]), stop_now(); end
        try, stop(tmr); delete(tmr); catch, end %#ok<NOCOM>
        if s.run.active, finish_capture(true); end
        save_prefs(P);
        try, write(u_hk, uint8('QUIT'), '127.0.0.1', 5009); catch, end %#ok<NOCOM>
        u_rx = []; u_tx = []; u_log = []; u_hk = []; delete(odr);
        add_log('panel closed'); rec_close();
        delete(fig);
    end

%% ---- Small helpers ----------------------------------------------------
    function h = lab(parent, txt, sz, col, weight, wrap)
        if nargin < 5 || isempty(weight), weight = 'normal'; end
        if nargin < 6, wrap = false; end
        h = uilabel(parent, 'Text', txt, 'FontSize', sz, 'FontColor', col, 'FontWeight', weight, ...
                    'FontName', F, 'WordWrap', onoff(wrap));
    end

    function b = btn(parent, txt, cb)
        b = uibutton(parent, 'Text', txt, 'FontSize', FM, 'FontName', F, 'BackgroundColor', T.raised, ...
                     'FontColor', T.ink, 'ButtonPushedFcn', @(src, e) then_refocus(cb, src, e));
    end

    function then_refocus(cb, src, e)
        % A clicked button (or slider, switch) keeps keyboard focus and Esc
        % then never reaches the window's key handler. Hand focus back.
        cb(src, e);
        refocus();
    end

    function refocus()
        try, focus(fig); catch, end %#ok<NOCOM>
    end

    function f = numrow(g, r, name, val, hint, lims)
        a = lab(g, name, FM, T.ink2); a.Layout.Row = r; a.Layout.Column = 1;
        f = uieditfield(g, 'numeric', 'Value', val, 'Limits', lims, 'FontSize', FM, ...
                        'BackgroundColor', T.sunken, 'FontColor', T.ink);
        f.Layout.Row = r; f.Layout.Column = 2;
        b = lab(g, hint, FS, T.muted); b.Layout.Row = r; b.Layout.Column = 3;
    end

    function enable(b, on, is_next)
        % Blocked controls go grey; the one next step goes blue.
        setif(b, 'Enable', onoff(on));
        if ~on, bgc = T.raised; elseif is_next, bgc = T.blue; else, bgc = T.raised; end
        setif(b, 'BackgroundColor', bgc);
    end

    function n = src_name()
        n = ternary(s.p.ctrl_src == 1, 'the panel', 'the pot');
    end
end

%% ===== File-scope helpers ================================================
function k = text_scale()
% Windows "Make text bigger" factor (Settings > Accessibility > Text size), 1 if unset.
k = 1;
try
    k = max(1, double(winqueryreg('HKEY_CURRENT_USER', 'Software\Microsoft\Accessibility', 'TextScaleFactor')) / 100);
catch
end
end

function P = load_prefs()
D = struct('stm32_ip', '192.168.1.10', 'local_ip', '192.168.1.5', 'rail_travel', 12, ...
           'pulley_circ', 0.072, 'links_wired', 1, 'link_len', 0.30, 'theta_sign', 1, ...
           'sign_checked', false, 'stop_key', 'F9', 'python', 'pythonw', ...
           'id', struct('type', 'free', 'amp', 0.2, 'dur', 15, 'f0', 0.2, 'f1', 15), ...
           'jog', struct('vel_ramp_on', true, 'vel_ramp', 10, 'vel_min', -15, 'vel_max', 15, ...
                         'pos_trap_on', true, 'pos_vmax', 10, 'pos_accel', 20, 'pos_decel', 20));
P = D;
if ispref('pendulum_panel', 'P')
    Q = getpref('pendulum_panel', 'P');
    for f = fieldnames(D)'
        if isfield(Q, f{1}), P.(f{1}) = Q.(f{1}); end
    end
end
for f = fieldnames(D.jog)'   % jog settings added later keep their defaults
    if ~isfield(P.jog, f{1}), P.jog.(f{1}) = D.jog.(f{1}); end
end
if P.jog.vel_min == -3 && P.jog.vel_max == 3, P.jog.vel_min = -15; P.jog.vel_max = 15; end   % first default was +-3
P.jog.vel_ramp_on = true;   % the velocity ramp starts on at every launch (the rate is kept)
lim = struct('vel_ramp', [0.1 200], 'vel_min', [-15 -0.1], 'vel_max', [0.1 15], ...   % = the Jog tab field limits
             'pos_vmax', [0.1 20], 'pos_accel', [0.1 100], 'pos_decel', [0.1 100]);
for f = fieldnames(lim)'   % a saved value outside its field's limits would stop the tab building
    P.jog.(f{1}) = min(max(P.jog.(f{1}), lim.(f{1})(1)), lim.(f{1})(2));
end
if strcmpi(P.stop_key, 'F12'), P.stop_key = 'F9'; end   % Windows reserves F12 for the debugger: it can never register
end

function save_prefs(P)
setpref('pendulum_panel', 'P', P);
end

function [lvl, txt] = enc_health(p)
raw = p.enc_raw(1); agc = bitand(p.enc_diaagc(1), 255);
magl = bitand(p.enc_diaagc(1), 2048) > 0; magh = bitand(p.enc_diaagc(1), 1024) > 0;
if raw == 0, lvl = 'fault'; txt = 'no SPI answer';
elseif magl, lvl = 'warn'; txt = sprintf('magnet weak · agc %d', agc);
elseif magh, lvl = 'warn'; txt = sprintf('magnet strong · agc %d', agc);
else, lvl = 'active'; txt = sprintf('agc %d', agc);
end
end

function h = enc_hint(p)
[lvl, txt] = enc_health(p);
switch lvl
    case 'active', h = sprintf('field OK (%s)', txt);
    case 'fault', h = 'no SPI answer: check MISO, power and CS (PD14)';
    otherwise
        if contains(txt, 'weak'), h = 'field too weak: fit the magnet or close the gap (0.5-2.5 mm)';
        else, h = 'field too strong: increase the gap'; end
end
end

function f = decode_faults(m7, m4)
% Bits from Common/Inc/shared_state.h.
d7 = {2, 'CAN TX failing (bus off or not wired)'; 3, 'No ODrive heartbeat on CAN'; ...
      0, 'Control loop overran its 200 us slot'; 1, 'Encoder SPI timeout'; 4, 'Rail limit hit'; ...
      5, 'Encoder frames rejected'; 6, 'ODrive axis fault or stale estimates during a run (run aborted)'; ...
      7, 'M7 in Error_Handler'; ...
      8, 'Home refused or failed (homing switch already open/pressed, or not found): rail UNHOMED'; ...
      9, 'Rail recovery refused: switch and cart position disagree, or stale zero. Check switches, Clear errors, Home'; ...
      10, 'Panel link lost during a run it drives: stopped'; 11, 'M4 heartbeat stalled: every run stopped'};
d4 = {0, 'M7 heartbeat stale'; 1, 'Malformed command rejected'; 2, 'ESP32 link CRC errors'; ...
      3, 'Inter-core semaphore timeout'; 4, 'UDP send failed'};
f = {};
for k = 1:size(d7, 1), if bitand(m7, bitshift(uint32(1), d7{k, 1})), f{end+1} = d7{k, 2}; end, end %#ok<AGROW>
for k = 1:size(d4, 1), if bitand(m4, bitshift(uint32(1), d4{k, 1})), f{end+1} = ['M4: ' d4{k, 2}]; end, end %#ok<AGROW>
end

function p = parse_packet(b)
p.seq = typecast(b(5:8), 'uint32'); p.ts = typecast(b(9:12), 'uint32');
p.angle = double(typecast(b(13:24), 'single'));
p.cart_pos = double(typecast(b(25:28), 'single')); p.cart_vel = double(typecast(b(29:32), 'single'));
p.motor_cmd = double(typecast(b(33:36), 'single')); p.odrv_pos = double(typecast(b(37:40), 'single'));
p.m7_hb = typecast(b(41:44), 'uint32'); p.loop_cnt = typecast(b(45:48), 'uint32');
p.overrun = typecast(b(49:52), 'uint32'); p.m7_fault = typecast(b(53:56), 'uint32');
p.m4_fault = typecast(b(57:60), 'uint32');
p.ctrl_mode = b(61); p.cmd_mode = b(62); p.ctrl_src = b(63); p.rail_state = b(64);
p.command_seq = typecast(b(73:76), 'uint32');
p.enc_raw = double(typecast(b(77:82), 'uint16')); p.enc_diaagc = double(typecast(b(83:88), 'uint16'));
if numel(b) >= 118                     % joints 2 + 3 radio health (firmware 2026-12-12 on)
    p.jr_frames = typecast(b(107:110), 'uint32'); p.jr_lost = typecast(b(111:114), 'uint32');
    p.jr_age_us = double(typecast(b(115:116), 'uint16')); p.jr_valid = double(b(117));
    p.jr_rssi = double(typecast(b(118), 'int8'));
end
end

function a = wrap_pi(a)
a = mod(a + pi, 2 * pi) - pi;
end

function c = hx(h)
c = double([hex2dec(h(1:2)), hex2dec(h(3:4)), hex2dec(h(5:6))]) / 255;
end

function v = ternary(c, a, b)
if c, v = a; else, v = b; end
end

function v = pick(c, i)
v = c{i};
end

function o = onoff(tf)
if tf, o = 'on'; else, o = 'off'; end
end

function setif(h, prop, val)
% Only touch the UI when a value changes (keeps a 20 Hz refresh cheap).
if ~isequal(h.(prop), val), h.(prop) = val; end
end
