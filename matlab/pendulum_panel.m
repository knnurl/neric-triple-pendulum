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
PKT_SIZE   = 106;
TICK_S     = 0.05;                          % panel refresh
WIN_S      = 30;                            % plot window
HIST_N     = 600;                           % 30 s at 20 Hz: every 5th telemetry packet (keeps the window responsive)
MODE = struct('IDLE', 0, 'SWINGUP', 1, 'BALANCE', 2, 'SAFE_STOP', 3, ...
              'POT_POS', 4, 'POT_VEL', 5, 'SYSID', 6);
MODE_NAME = {'IDLE', 'SWING-UP', 'BALANCING', 'STOPPED', 'JOG · position', 'JOG · velocity', 'IDENTIFYING'};
RAIL_NAME = {'not homed', 'homed', 'soft clamp', 'END SWITCH', 'LATCHED'};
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
           'red_t', hx('f0625a'), 'blue_t', hx('6a9cf0'));   % *_t: text/glyph versions, >= 4.5:1 on the surface
F = 'Segoe UI'; MONO = 'Consolas'; FL = 20; FM = 14; FS = 12;   % WCAG-checked colours, three sizes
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
           'theta0', NaN, 'th_prev', NaN, 'thdot', 0, 'kdelta', zeros(1, 6), ...
           'hist_t', nan(1, HIST_N), 'hist_th', nan(1, HIST_N), 'hist_x', nan(1, HIST_N), ...
           'hist_u', nan(1, HIST_N), 'hi', 0, 't0', tic, 'tick', 0, ...
           'run', struct('active', false), 'sdo_q', {{}}, 'sdo_inflight', [], ...
           'live', struct('vbus', NaN, 'ibus', NaN, 'fet', NaN, 'mot', NaN, 'state', NaN, ...
                          'err', NaN, 'disarm', NaN, 'ver', ''), 'live_i', 0, 'live_t', tic, ...
           'last_banner', '', 'prev_mode', -1, 'prev_fault', uint32(0), 'vel_rearm', true, 'src_t', tic, 'tick_ms', 0, 'hk_t', [], 'hk_warned', false, ...
           'prev_src', -1);

%% ---- Figure -------------------------------------------------------------
scr = get(groot, 'ScreenSize');                 % fit small and scaled screens
fig = uifigure('Name', 'Pendulum panel', 'Position', [8 40 min(1290, scr(3) - 16) min(830, scr(4) - 80)], 'Color', T.page, ...
               'WindowKeyPressFcn', @on_key, 'KeyPressFcn', @on_key, 'CloseRequestFcn', @on_close);
root = uigridlayout(fig, [4 1], 'RowHeight', {'fit', 78, '1x', 116}, 'Padding', [10 8 10 8], ...
                    'RowSpacing', 8, 'BackgroundColor', T.page);

% -- status chips: only things that can be wrong
chiprow = uigridlayout(root, [1 8], 'RowHeight', {'fit'}, 'ColumnWidth', {'fit', 'fit', 'fit', 'fit', 'fit', 'fit', '1x', 'fit'}, ...
                       'Padding', 0, 'ColumnSpacing', 6, 'BackgroundColor', T.page);
ch.link = chip(chiprow, 'LINK'); ch.odrv = chip(chiprow, 'ODRIVE'); ch.loop = chip(chiprow, 'M7 LOOP');
ch.enc = chip(chiprow, 'ENC L1'); ch.rail = chip(chiprow, 'RAIL'); ch.sup = chip(chiprow, 'SUPPLY');
uilabel(chiprow, 'Text', '');
ch.rec = chip(chiprow, 'REC');

% -- banner: state word + why + the next step
bpan = uipanel(root, 'BackgroundColor', T.surface, 'BorderType', 'none');
bg = uigridlayout(bpan, [2 2], 'ColumnWidth', {6, '1x'}, 'RowHeight', {'1.4x', '1x'}, ...
                  'Padding', [0 8 12 8], 'RowSpacing', 0, 'ColumnSpacing', 12, 'BackgroundColor', T.surface);
b_stripe = uipanel(bg, 'BackgroundColor', T.muted, 'BorderType', 'none');
b_stripe.Layout.Row = [1 2]; b_stripe.Layout.Column = 1;
b_state = lab(bg, 'WAITING', FL + 4, T.ink, 'bold'); b_state.Layout.Row = 1; b_state.Layout.Column = 2;
b_why = lab(bg, 'No telemetry yet', FM, T.ink2); b_why.Layout.Row = 2; b_why.Layout.Column = 2;

body = uigridlayout(root, [1 2], 'ColumnWidth', {'1x', '1.05x'}, 'Padding', 0, 'ColumnSpacing', 8, ...
                    'BackgroundColor', T.page);

% -- left: the rig, drawn live, and 30 s of history
left = uigridlayout(body, [2 1], 'RowHeight', {'1x', '1.15x'}, 'Padding', 0, 'RowSpacing', 8, ...
                    'BackgroundColor', T.page);
rigp = section(left, 'RIG  ·  live');
rg = uigridlayout(rigp, [2 2], 'RowHeight', {'1x', 'fit'}, 'ColumnWidth', {'1.7x', '1x'}, 'Padding', [8 4 8 6], ...
                  'ColumnSpacing', 10, 'RowSpacing', 6, 'BackgroundColor', T.surface);
ax = mkcanvas(rg);                                   % rail map: where the cart is between the limits
axp = mkcanvas(rg); axp.DataAspectRatio = [1 1 1];   % pendulum close-up, its own scale
vg = uigridlayout(rg, [2 4], 'RowHeight', {'fit', 'fit'}, 'Padding', 0, 'RowSpacing', 0, 'ColumnSpacing', 8, ...
                  'BackgroundColor', T.surface);
vg.Layout.Row = 2; vg.Layout.Column = [1 2];
caps = {'θ1  deg from upright', 'θ̇1  rad/s', 'cart  rev · mm', 'ẋ  rev/s'};
for kk = 1:4, lab(vg, caps{kk}, FS, T.muted); end
rv = gobjects(1, 4);
for kk = 1:4, rv(kk) = lab(vg, '—', FL, T.ink, 'bold'); rv(kk).FontName = MONO; end
draw = struct(); su = struct(); jg = struct(); idg = struct(); bl = struct(); od = struct();
build_rig();

plotp = section(left, sprintf('LAST %d s', WIN_S));
pg = uigridlayout(plotp, [3 1], 'Padding', [6 2 8 4], 'RowSpacing', 2, 'BackgroundColor', T.surface);
[ax_th, ln_th] = mkplot(pg, 'θ1  deg from upright', [-ABORT_THETA_DEG -ARM_THETA_DEG ARM_THETA_DEG ABORT_THETA_DEG], ...
                        {'', sprintf('arm ±%d°', ARM_THETA_DEG), '', sprintf('abort ±%d°', ABORT_THETA_DEG)});
[ax_x, ln_x] = mkplot(pg, 'cart  rev', [SOFT_MARGIN P.rail_travel - SOFT_MARGIN], {'', 'soft limits'});
[ax_u, ln_u] = mkplot(pg, 'u  Nm', [-U_CLAMP U_CLAMP], {'', sprintf('clamp ±%.1f', U_CLAMP)});

% -- right: workflow tabs
tg = uitabgroup(body);
tab_setup = mktab('SETUP'); tab_jog = mktab('JOG'); tab_id = mktab('IDENTIFY');
tab_bal = mktab('BALANCE'); tab_od = mktab('ODRIVE');
build_setup(); build_jog(); build_identify(); build_balance(); build_odrive();

% -- bottom: stop, idle, clear, log
bot = uigridlayout(root, [1 4], 'ColumnWidth', {250, 120, 140, '1x'}, 'Padding', 0, ...
                   'ColumnSpacing', 8, 'BackgroundColor', T.page);
stop_btn = uibutton(bot, 'Text', 'STOP NOW   (Esc)', 'FontSize', FL, 'FontWeight', 'bold', 'FontName', F, ...
         'BackgroundColor', T.red, 'FontColor', [1 1 1], 'ButtonPushedFcn', @(~, ~) stop_now());
uibutton(bot, 'Text', 'IDLE', 'FontSize', FM, 'FontName', F, 'BackgroundColor', T.raised, ...
         'FontColor', T.ink, 'ButtonPushedFcn', @(~, ~) send_mode(MODE.IDLE));
uibutton(bot, 'Text', 'CLEAR ERRORS', 'FontSize', FM, 'FontName', F, 'BackgroundColor', T.raised, ...
         'FontColor', T.ink, 'ButtonPushedFcn', @(~, ~) send_cmd(4, [], 'CLEAR ERRORS'));
logbox = uitextarea(bot, 'Editable', 'off', 'FontName', MONO, 'FontSize', FS, ...
                    'BackgroundColor', T.sunken, 'FontColor', T.ink2, 'Value', {''});

add_log('Panel started. Reading telemetry only; nothing is sent until you press a button.');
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

    function p = section(parent, title)
        p = uipanel(parent, 'BackgroundColor', T.surface, 'BorderType', 'none', 'Title', title, ...
                    'ForegroundColor', T.muted, 'FontSize', FS, 'FontWeight', 'bold', 'FontName', F);
    end

    function t = mktab(name)
        t = uitab(tg, 'Title', name, 'BackgroundColor', T.surface, 'ForegroundColor', T.ink);
    end

    function [a, ln] = mkplot(parent, ttl, refs, reflabels)
        a = uiaxes(parent, 'Color', T.sunken, 'XColor', T.muted, 'YColor', T.muted, 'FontSize', FS, ...
                   'Box', 'off', 'XLim', [-WIN_S 0], 'GridColor', T.line, 'GridAlpha', 1, 'GridLineStyle', '-', 'YGrid', 'on');
        a.Toolbar.Visible = 'off'; disableDefaultInteractivity(a); hold(a, 'on');
        % Reference lines are named in the title: a label inside the plot sits on the trace once the window fills.
        names = reflabels(~cellfun(@isempty, reflabels));
        a.Title.String = sprintf('%s     - -  %s', ttl, strjoin(names, ' · ')); a.Title.Color = T.muted; a.Title.FontSize = FS; a.Title.FontWeight = 'normal';
        a.TitleHorizontalAlignment = 'left';
        add_refs(a, refs);
        ln = plot(a, nan, nan, 'Color', T.ink, 'LineWidth', 2);
    end

    function add_refs(a, refs)
        delete(findobj(a, 'Type', 'ConstantLine'));
        for k = 1:numel(refs)
            yline(a, refs(k), '--', 'Color', T.ink2, 'LineWidth', 1.5, 'Alpha', 0.7);
        end
    end

    function a = mkcanvas(parent)
        a = uiaxes(parent, 'Color', T.sunken, 'XColor', 'none', 'YColor', 'none', 'Box', 'off');
        a.Toolbar.Visible = 'off'; disableDefaultInteractivity(a); hold(a, 'on');
    end

    function build_rig()
        % Rail map in rail rev: end switches (red), soft limits (amber), the
        % balance arm zone (green band), the cart and its velocity arrow.
        cla(ax); hold(ax, 'on'); Lr = P.rail_travel;
        ax.XLim = [-0.8, Lr + 0.8]; ax.YLim = [-1.7, 1.9];
        lo = SOFT_MARGIN + ARM_XMARGIN; hi = Lr - SOFT_MARGIN - ARM_XMARGIN;
        patch(ax, [lo hi hi lo], [-0.45 -0.45 0.45 0.45], T.green, 'FaceAlpha', 0.12, 'EdgeColor', 'none');
        plot(ax, [0 Lr], [0 0], '-', 'Color', T.line, 'LineWidth', 6);
        plot(ax, [0 0 nan Lr Lr], [-0.75 0.75 nan -0.75 0.75], '-', 'Color', T.red, 'LineWidth', 2);
        plot(ax, [SOFT_MARGIN SOFT_MARGIN nan Lr - SOFT_MARGIN Lr - SOFT_MARGIN], [-0.5 0.5 nan -0.5 0.5], ...
             '-', 'Color', T.amber, 'LineWidth', 1.5);
        text(ax, 0, -0.95, 'home', 'Color', T.muted, 'FontSize', FS, 'VerticalAlignment', 'top', 'HorizontalAlignment', 'center');
        text(ax, Lr, -0.95, 'far', 'Color', T.muted, 'FontSize', FS, 'VerticalAlignment', 'top', 'HorizontalAlignment', 'center');
        text(ax, (lo + hi) / 2, -0.95, 'balance arm zone', 'Color', T.green, 'FontSize', FS, ...
             'VerticalAlignment', 'top', 'HorizontalAlignment', 'center');
        draw.cart = rectangle(ax, 'Position', [0 -0.35 0.7 0.7], 'Curvature', 0.25, 'FaceColor', T.raised, ...
                              'EdgeColor', T.ink, 'LineWidth', 1.2);
        draw.vel = plot(ax, [0 0], [1.25 1.25], '-', 'Color', T.blue, 'LineWidth', 3);
        draw.velhead = plot(ax, 0, 1.25, '>', 'MarkerSize', 7, 'MarkerFaceColor', T.blue, 'MarkerEdgeColor', 'none');
        draw.unhomed = text(ax, Lr / 2, 1.05, {'not homed', 'cart position on the rail unknown'}, 'Color', T.amber, ...
                            'FontSize', FM, 'HorizontalAlignment', 'center', 'Visible', 'off');
        % Pendulum close-up: upright reference, arm (green) and abort (red) rays, the θ arc.
        cla(axp); hold(axp, 'on');
        R = P.links_wired * P.link_len * 1.15; axp.XLim = [-R R]; axp.YLim = [-R R];
        q = linspace(0, 2 * pi, 120); plot(axp, R / 1.15 * sin(q), R / 1.15 * cos(q), ':', 'Color', T.line);
        plot(axp, [0 0], [0 R], ':', 'Color', T.ink2);
        for d = [ARM_THETA_DEG -ARM_THETA_DEG], plot(axp, [0 R * sind(d)], [0 R * cosd(d)], '-', 'Color', [T.green 0.6]); end
        for d = [ABORT_THETA_DEG -ABORT_THETA_DEG], plot(axp, [0 R * sind(d)], [0 R * cosd(d)], '--', 'Color', [T.red 0.6]); end
        draw.arc = plot(axp, nan, nan, '-', 'Color', T.blue, 'LineWidth', 2);
        cols = {T.ink, T.ink2, T.muted};
        for k = 1:3
            draw.link(k) = plot(axp, [0 0], [0 0], '-', 'Color', cols{k}, 'LineWidth', 5 - k); %#ok<AGROW>
        end
        draw.tip = plot(axp, 0, 0, 'o', 'MarkerSize', 7, 'MarkerFaceColor', T.ink, 'MarkerEdgeColor', 'none');
        plot(axp, 0, 0, 'o', 'MarkerSize', 8, 'MarkerFaceColor', T.raised, 'MarkerEdgeColor', T.ink2);
        draw.pendtxt = text(axp, 0, -0.93 * R, '', 'Color', T.amber, 'FontSize', FS, 'HorizontalAlignment', 'center');
    end

    function build_setup()
        g = uigridlayout(tab_setup, [9 3], 'RowHeight', {'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', '1x'}, ...
                         'ColumnWidth', {'1x', 130, 130}, 'Padding', [12 10 12 10], 'RowSpacing', 4, ...
                         'BackgroundColor', T.surface);
        h = lab(g, 'BRING-UP  ·  in order; the next step is blue', FS, T.muted, 'bold'); h.Layout.Column = [1 3];
        names = {'Telemetry link', 'ODrive on CAN', 'Link 1 encoder', 'Rail homed', 'Upright zero', 'θ sign'};
        for k = 1:6
            r = uigridlayout(g, [2 2], 'ColumnWidth', {16, '1x'}, 'RowHeight', {'fit', 'fit'}, 'Padding', [0 3 0 3], ...
                             'RowSpacing', 0, 'ColumnSpacing', 4, 'BackgroundColor', T.surface);
            r.Layout.Row = k + 1; r.Layout.Column = 1;
            su.glyph(k) = lab(r, char(9679), FM, T.muted); su.glyph(k).Layout.Row = [1 2]; su.glyph(k).Layout.Column = 1;
            t1 = lab(r, names{k}, FM, T.ink, 'bold'); t1.Layout.Row = 1; t1.Layout.Column = 2;
            su.hint(k) = lab(r, '', FS, T.muted); su.hint(k).Layout.Row = 2; su.hint(k).Layout.Column = 2;
        end
        su.home = btn(g, 'HOME', @(~, ~) do_home()); su.home.Layout.Row = 5; su.home.Layout.Column = 2;
        su.zero = btn(g, 'ZERO θ', @(~, ~) do_zero()); su.zero.Layout.Row = 6; su.zero.Layout.Column = 2;
        su.flip = btn(g, 'FLIP SIGN', @(~, ~) do_flip()); su.flip.Layout.Row = 7; su.flip.Layout.Column = 2;
        h = lab(g, 'RIG CONSTANTS  ·  kept across launches; rail travel must match rail_limits.h', FS, T.muted, 'bold');
        h.Layout.Row = 8; h.Layout.Column = [1 3];
        cg = uigridlayout(g, [4 3], 'ColumnWidth', {'1x', 110, '1.4x'}, 'RowHeight', {'fit', 'fit', 'fit', 'fit'}, ...
                          'Padding', 0, 'RowSpacing', 4, 'BackgroundColor', T.surface);
        cg.Layout.Row = 9; cg.Layout.Column = [1 3];
        su.k_travel = numrow(cg, 1, 'rail travel', P.rail_travel, 'rev  home switch to far end', [2 40]);
        su.k_circ = numrow(cg, 2, 'pulley_circ', P.pulley_circ, 'm per motor rev  (36T: 0.072)', [0.01 0.2]);
        su.k_links = numrow(cg, 3, 'links wired', P.links_wired, 'encoders fitted (1 or 3)', [1 3]);
        su.k_len = numrow(cg, 4, 'link length', P.link_len, 'm, pivot to pivot', [0.05 1]);
        for f = {'k_travel', 'k_circ', 'k_links', 'k_len'}
            su.(f{1}).ValueChangedFcn = @(~, ~) constants_changed();
        end
    end

    function build_jog()
        g = uigridlayout(tab_jog, [8 4], 'RowHeight', {'fit', 'fit', 'fit', 40, 'fit', 'fit', 40, '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [12 10 12 10], ...
                         'RowSpacing', 6, 'BackgroundColor', T.surface);
        h = lab(g, 'WHO DRIVES THE SETPOINT', FS, T.muted, 'bold'); h.Layout.Column = [1 4];
        jg.src = uiswitch(g, 'Items', {'POT', 'REMOTE'}, 'FontColor', T.ink, 'FontSize', FM, ...
                          'ValueChangedFcn', @(sw, ~) set_src(sw.Value));
        jg.src.Layout.Row = 2; jg.src.Layout.Column = [1 2];
        jg.src_hint = lab(g, 'The panel only moves the cart in REMOTE.', FS, T.muted); jg.src_hint.Layout.Row = 2; jg.src_hint.Layout.Column = [3 4];
        h = lab(g, 'POSITION  ·  rail rev, needs a homed rail', FS, T.muted, 'bold'); h.Layout.Row = 3; h.Layout.Column = [1 4];
        jg.pos = uislider(g, 'Limits', [0 P.rail_travel], 'MajorTicks', 0:2:P.rail_travel, 'MinorTicks', [], ...
                          'FontColor', T.muted, 'FontSize', FS, ...
                          'ValueChangedFcn', @(sl, ~) jog_pos(sl.Value));
        jg.pos.Layout.Row = 4; jg.pos.Layout.Column = [1 4];
        jg.go_home = btn(g, 'home end', @(~, ~) jog_pos(SOFT_MARGIN)); jg.go_home.Layout.Row = 5; jg.go_home.Layout.Column = 1;
        jg.go_mid = btn(g, 'centre', @(~, ~) jog_pos(P.rail_travel / 2)); jg.go_mid.Layout.Row = 5; jg.go_mid.Layout.Column = 2;
        jg.go_far = btn(g, 'far end', @(~, ~) jog_pos(P.rail_travel - SOFT_MARGIN)); jg.go_far.Layout.Row = 5; jg.go_far.Layout.Column = 3;
        h = lab(g, 'VELOCITY  ·  rev/s, released = 0', FS, T.muted, 'bold'); h.Layout.Row = 6; h.Layout.Column = [1 4];
        jg.vel = uislider(g, 'Limits', [-3 3], 'MajorTicks', -3:3, 'MinorTicks', -3:0.5:3, 'FontColor', T.muted, 'FontSize', FS, ...
                          'ValueChangedFcn', @(sl, ~) jog_vel(sl.Value));
        jg.vel.Layout.Row = 7; jg.vel.Layout.Column = [1 3];
        jg.vel0 = btn(g, 'stop  (0)', @(~, ~) jog_vel(0)); jg.vel0.Layout.Row = 7; jg.vel0.Layout.Column = 4;
        jg.note = lab(g, '', FS, T.muted, '', true); jg.note.Layout.Row = 8; jg.note.Layout.Column = [1 4];
        jg.note.VerticalAlignment = 'top';
    end

    function build_identify()
        g = uigridlayout(tab_id, [9 4], 'RowHeight', {'fit', 'fit', 'fit', 'fit', 'fit', 44, 'fit', 'fit', '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [12 10 12 10], ...
                         'RowSpacing', 6, 'BackgroundColor', T.surface);
        h = lab(g, sprintf('RUN  ·  firmware clamps amp ≤ %.1f Nm, dur ≤ %d s', SYSID_AMP_MAX, SYSID_DUR_MAX), FS, T.muted, 'bold');
        h.Layout.Column = [1 4];
        idg.type = uidropdown(g, 'Items', ID_TYPES, 'Value', P.id.type, 'FontSize', FM, ...
                              'BackgroundColor', T.raised, 'FontColor', T.ink, 'ValueChangedFcn', @(~, ~) id_type_changed());
        idg.type.Layout.Row = 2; idg.type.Layout.Column = 1;
        idg.what = lab(g, '', FS, T.muted, '', true); idg.what.Layout.Row = 2; idg.what.Layout.Column = [2 4];
        pr = {'amp', 'Nm'; 'dur', 's'; 'f0', 'Hz'; 'f1', 'Hz'};
        for k = 1:4
            r = uigridlayout(g, [1 2], 'ColumnWidth', {56, '1x'}, 'Padding', 0, 'BackgroundColor', T.surface);
            r.Layout.Row = 3 + (k > 2); r.Layout.Column = 1 + 2 * mod(k - 1, 2) + [0 1];
            lab(r, [pr{k, 1} ' ' pr{k, 2}], FS, T.muted);
            idg.(pr{k, 1}) = uieditfield(r, 'numeric', 'Value', P.id.(pr{k, 1}), 'FontSize', FM, ...
                                         'BackgroundColor', T.sunken, 'FontColor', T.ink);
        end
        idg.amp.Limits = [0 SYSID_AMP_MAX]; idg.dur.Limits = [0.5 SYSID_DUR_MAX];
        idg.f0.Limits = [0.05 50]; idg.f1.Limits = [0.05 50];
        idg.gate = lab(g, '', FS, T.amber, '', true); idg.gate.Layout.Row = 5; idg.gate.Layout.Column = [1 4];
        idg.run = btn(g, 'RUN + CAPTURE', @(~, ~) id_run()); idg.run.Layout.Row = 6; idg.run.Layout.Column = [1 2];
        idg.run.FontWeight = 'bold';
        idg.abort = btn(g, 'ABORT', @(~, ~) id_abort()); idg.abort.Layout.Row = 6; idg.abort.Layout.Column = 3;
        idg.prog = lab(g, '', FM, T.ink2); idg.prog.Layout.Row = 7; idg.prog.Layout.Column = [1 4];
        idg.prog.FontName = MONO;
        h = lab(g, 'CAPTURES  ·  plan: free swing x3, step, chirp; one PRBS held out for validation', FS, T.muted, 'bold');
        h.Layout.Row = 8; h.Layout.Column = [1 4];
        idg.files = uitable(g, 'ColumnName', {'file', 'type', 'samples', 'drops'}, 'RowName', {}, ...
                            'ColumnWidth', {'1x', 60, 70, 50}, 'FontSize', FS, 'BackgroundColor', T.sunken, ...
                            'ForegroundColor', T.ink2);
        idg.files.Layout.Row = 9; idg.files.Layout.Column = [1 4];
        id_type_changed(); refresh_files();
    end

    function build_balance()
        g = uigridlayout(tab_bal, [10 4], 'RowHeight', {'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 'fit', 44, '1x'}, ...
                         'ColumnWidth', {'1x', '1x', '1x', '1x'}, 'Padding', [12 10 12 10], ...
                         'RowSpacing', 3, 'BackgroundColor', T.surface);
        h = lab(g, 'ARM GATES  ·  the firmware refuses BALANCE until every line is green', FS, T.muted, 'bold');
        h.Layout.Column = [1 4];
        gl = {'rail homed', 'upright zeroed', 'ODrive on CAN, no faults', ...
              sprintf('|θ| < %d deg', ARM_THETA_DEG), sprintf('|θ̇| < %.1f rad/s', ARM_THDOT), ...
              sprintf('|ẋ| < %.1f rev/s', ARM_XDOT), sprintf('≥ %.1f rev inside the soft limits', ARM_XMARGIN)};
        for k = 1:7
            r = uigridlayout(g, [1 3], 'RowHeight', {'fit'}, 'ColumnWidth', {16, '1x', 150}, 'Padding', [0 2 0 2], 'BackgroundColor', T.surface);
            r.Layout.Row = k + 1; r.Layout.Column = [1 4];
            bl.glyph(k) = lab(r, char(9679), FM, T.muted);
            lab(r, gl{k}, FM, T.ink2);
            bl.val(k) = lab(r, '', FM, T.ink, 'bold'); bl.val(k).FontName = MONO; bl.val(k).HorizontalAlignment = 'right';
        end
        bl.bal = btn(g, 'BALANCE', @(~, ~) send_mode(MODE.BALANCE)); bl.bal.Layout.Row = 9; bl.bal.Layout.Column = [1 2];
        bl.bal.FontWeight = 'bold';
        bl.swing = btn(g, 'SWING-UP', @(~, ~) send_mode(MODE.SWINGUP)); bl.swing.Layout.Row = 9; bl.swing.Layout.Column = 3;
        bl.rec = uibutton(g, 'state', 'Text', 'REC run', 'FontSize', FM, 'FontName', F, 'BackgroundColor', T.raised, ...
                          'FontColor', T.ink, 'ValueChangedFcn', @(b, ~) rec_toggle(b.Value));
        bl.rec.Layout.Row = 9; bl.rec.Layout.Column = 4;
        kg = uigridlayout(g, [3 6], 'RowHeight', {'fit', 32, 'fit'}, 'ColumnWidth', {70, 80, 50, 50, '1x', 10}, ...
                          'Padding', [0 6 0 0], 'RowSpacing', 4, 'BackgroundColor', T.surface);
        kg.Layout.Row = 10; kg.Layout.Column = [1 4];
        h = lab(kg, 'GAIN NUDGES  ·  added to the compiled K; the firmware sums them, reset on reboot', FS, T.muted, 'bold');
        h.Layout.Column = [1 6];
        bl.kidx = uidropdown(kg, 'Items', {'K0 x', 'K1 ẋ', 'K2 θ', 'K3 θ̇', 'K4', 'K5'}, 'ItemsData', 0:5, ...
                             'FontSize', FM, 'BackgroundColor', T.raised, 'FontColor', T.ink);
        bl.kstep = uieditfield(kg, 'numeric', 'Value', 0.05, 'Limits', [0 1], 'FontSize', FM, ...
                               'BackgroundColor', T.sunken, 'FontColor', T.ink);
        bl.kminus = btn(kg, '−', @(~, ~) nudge(-1)); bl.kplus = btn(kg, '+', @(~, ~) nudge(+1));
        bl.ksum = lab(kg, '', FS, T.ink2); bl.ksum.Layout.Row = 3; bl.ksum.Layout.Column = [1 6];
        bl.ksum.FontName = MONO;
    end

    function build_odrive()
        g = uigridlayout(tab_od, [5 3], 'RowHeight', {'fit', 'fit', 'fit', '1x', 40}, 'ColumnWidth', {'1x', '1x', '1x'}, ...
                         'Padding', [12 10 12 10], 'RowSpacing', 6, 'BackgroundColor', T.surface);
        od.hdr = lab(g, 'ODRIVE S1  ·  over the STM32 SDO bridge (USB not needed)', FS, T.muted, 'bold');
        od.hdr.Layout.Column = [1 3];
        od.live = lab(g, '', FM, T.ink2, '', true); od.live.Layout.Row = 2; od.live.Layout.Column = [1 3];
        od.live.FontName = MONO; od.live.VerticalAlignment = 'top';
        h = lab(g, 'SETTINGS  ·  type a new value, WRITE (idle only), then SAVE', FS, T.muted, 'bold');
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
        od.read = btn(g, 'READ ALL', @(~, ~) od_read_all()); od.read.Layout.Row = 5; od.read.Layout.Column = 1;
        od.write = btn(g, 'WRITE CHANGED', @(~, ~) od_write()); od.write.Layout.Row = 5; od.write.Layout.Column = 2;
        od.save = btn(g, 'SAVE TO FLASH', @(~, ~) od_save()); od.save.Layout.Row = 5; od.save.Layout.Column = 3;
    end

%% ======================================================================
%  Tick
%% ======================================================================
    function tick(~, ~)
        if ~isvalid(fig), return; end
        s.tick = s.tick + 1;
        t_tick = tic;
        try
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
            if numel(b) ~= PKT_SIZE || typecast(b(1:4), 'uint32') ~= TELE_MAGIC
                s.rx_bad = s.rx_bad + 1; continue
            end
            p = parse_packet(b);
            if s.rx_ok > 0
                gap = double(p.seq) - double(s.last_seq);
                if gap > 1 && gap < 1000, s.drop = s.drop + gap - 1; end
            end
            s.last_seq = p.seq; s.rx_ok = s.rx_ok + 1; s.rate_n = s.rate_n + 1;
            s.p = p; s.t_last = toc(s.t0);
            th = theta_rel(p);
            if ~isnan(th) && ~isnan(s.th_prev)
                s.thdot = 0.8 * s.thdot + 0.2 * (th - s.th_prev) / 0.01;     % 100 Hz telemetry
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
            set_chip(ch.link, 'fault', 'NO DATA');
        elseif s.drop > 0 && s.rate < 90
            set_chip(ch.link, 'warn', sprintf('%.0f pk/s · %d lost', s.rate, s.drop));
        else
            set_chip(ch.link, 'active', sprintf('%.0f pk/s', s.rate));
        end
        if isempty(p), block_controls(); refresh_banner(false); return; end
        m7 = uint32(p.m7_fault); m4 = uint32(p.m4_fault);
        odrv_ok = live && ~bitand(m7, 8) && ~bitand(m7, 4);
        if ~live, set_chip(ch.odrv, 'normal', '—');
        elseif bitand(m7, 8), set_chip(ch.odrv, 'fault', 'NO HEARTBEAT');
        elseif bitand(m7, 4), set_chip(ch.odrv, 'fault', 'CAN TX FAIL');
        elseif bitand(m7, 64), set_chip(ch.odrv, 'fault', 'AXIS FAULT');
        else
            st = s.live.state;
            if isnan(st), set_chip(ch.odrv, 'active', 'on CAN');
            else, set_chip(ch.odrv, ternary(st == 8, 'active', 'normal'), lower(OdriveSdo.axis_state_name(st))); end
        end
        if ~isnan(s.loop_hz)
            set_chip(ch.loop, ternary(abs(s.loop_hz - 5000) < 50 && p.overrun == 0, 'active', 'warn'), ...
                     sprintf('%.0f Hz · %d over', s.loop_hz, p.overrun));
        end
        [enc_lvl, enc_txt] = enc_health(p);
        set_chip(ch.enc, enc_lvl, enc_txt);
        rs = min(double(p.rail_state), 4);
        set_chip(ch.rail, pick({'warn', 'active', 'warn', 'fault', 'fault'}, rs + 1), RAIL_NAME{rs + 1});
        v = s.live.vbus;
        if isnan(v), set_chip(ch.sup, 'normal', '—');
        else
            lvl = ternary(v < 41 || v > 49, 'warn', 'active');
            set_chip(ch.sup, lvl, sprintf('%.1f V · %.2f A', v, s.live.ibus));
        end
        if s.run.active, set_chip(ch.rec, 'active', s.run.kind); else, set_chip(ch.rec, 'normal', 'off'); end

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
            if m7, add_log(['M7 faults: ' strjoin(decode_faults(m7, uint32(0)), '; ')]); end
            s.prev_fault = m7;
        end
        if ~live, block_controls(); end
        refresh_banner(live, odrv_ok, enc_lvl, m7, m4);
    end

    function block_controls()
        % No telemetry: nothing can be confirmed, so every command control is
        % blocked (STOP NOW, IDLE and CLEAR ERRORS stay available).
        for h = {su.home, su.zero, su.flip, jg.src, jg.pos, jg.go_home, jg.go_mid, jg.go_far, jg.vel, jg.vel0, ...
                 idg.run, idg.abort, bl.bal, bl.swing, bl.kminus, bl.kplus, od.read, od.write, od.save}
            setif(h{1}, 'Enable', 'off');
            if isprop(h{1}, 'BackgroundColor') && ~isa(h{1}, 'matlab.ui.control.Slider'), setif(h{1}, 'BackgroundColor', T.raised); end
        end
        if ~s.run.active, setif(bl.rec, 'Enable', 'off'); end
    end

    function ok = have_link()
        ok = ~isempty(s.p) && (toc(s.t0) - s.t_last) < 0.5;
        if ~ok, add_log(sprintf('no telemetry (last packet %.2f s ago): command not sent', toc(s.t0) - s.t_last)); end
    end

    function refresh_banner(live, odrv_ok, enc_lvl, m7, m4)
        % State word + why + the next step. Priority: link, faults, end
        % switches, active mode, then the first unmet bring-up step.
        if nargin < 2 || ~live
            set_banner('NO LINK', 'fault', sprintf('No telemetry from %s. This PC must be %s on the STM32 link.', ...
                       P.stm32_ip, P.local_ip));
            return
        end
        p = s.p; mode = min(double(p.ctrl_mode), 6);
        if bitand(m7, 128)
            set_banner('FAULT', 'fault', 'M7 hit Error_Handler: reset the board.'); return
        end
        if p.rail_state >= 3
            set_banner('END SWITCH', 'fault', 'Power was cut at a rail end. Move the cart off the switch, then CLEAR ERRORS.'); return
        end
        f = decode_faults(m7, m4);
        if ~isempty(f) && ~(numel(f) == 1 && bitand(m7, 8) && mode == 0)
            set_banner('FAULT', 'fault', [f{1} '  →  CLEAR ERRORS once fixed.']); return
        end
        if mode ~= 0 && mode ~= 3
            set_banner(upper(MODE_NAME{mode + 1}), 'active', mode_detail(mode)); return
        end
        [k, hint] = next_step(live, odrv_ok, enc_lvl);
        if k == 0
            set_banner('READY', 'active', 'Bring-up complete. Jog, identify or balance from the tabs.');
        else
            set_banner('SETUP', 'next', hint);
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
            case MODE.POT_POS, txt = sprintf('Cart %.3f rev, target from %s. STOP NOW or IDLE ends it.', p.cart_pos, src_name());
            case MODE.POT_VEL, txt = sprintf('Cart %+.3f rev/s, setpoint from %s. STOP NOW or IDLE ends it.', p.cart_vel, src_name());
            case MODE.BALANCE, txt = sprintf('Holding upright: θ %+.1f deg, cart %.2f rev. Aborts past %d deg.', rad2deg(theta_rel(p)), p.cart_pos, ABORT_THETA_DEG);
            case MODE.SWINGUP, txt = 'Pumping energy into link 1; hands clear of the rail.';
            case MODE.SYSID,   txt = 'Excitation running; capture on the IDENTIFY tab.';
            otherwise, txt = '';
        end
    end

    function [k, hint] = next_step(live, odrv_ok, enc_lvl)
        p = s.p;
        steps = {live, 'Telemetry link'; odrv_ok, 'Power the ODrive and check the CAN wiring (node 0, 1 Mbit/s).';
                 strcmp(enc_lvl, 'active'), ['Link 1 encoder: ' enc_hint(p)];
                 p.rail_state ~= 0, 'Home the rail (SETUP). Check the PE13 switch first; unwired it zeroes where the cart is.';
                 ~isnan(s.theta0), 'Hold link 1 vertical and press ZERO θ (SETUP).';
                 P.sign_checked, 'Tip link 1 towards the far end: θ must go positive. Then FLIP SIGN or confirm on SETUP.'};
        k = find(~[steps{:, 1}], 1);
        if isempty(k), k = 0; hint = ''; else, hint = steps{k, 2}; end
    end

    function refresh_rig(p)
        homed = p.rail_state ~= 0; zeroed = ~isnan(s.theta0);
        x = min(max(p.cart_pos, -0.6), P.rail_travel + 0.6); v = p.cart_vel;
        set(draw.cart, 'Visible', onoff(homed), 'Position', [x - 0.35, -0.35, 0.7, 0.7]);
        moving = homed && abs(v) > 0.05;
        set(draw.vel, 'Visible', onoff(moving), 'XData', [x, x + 0.6 * v]);
        set(draw.velhead, 'Visible', onoff(moving), 'XData', x + 0.6 * v, 'Marker', ternary(v > 0, '>', '<'));
        set(draw.unhomed, 'Visible', onoff(~homed));
        if zeroed, phi = theta_rel(p); else, phi = P.theta_sign * wrap_pi(p.angle(1)); end
        x0 = 0; y0 = 0; ang = phi;
        for k = 1:3
            if k <= P.links_wired
                if k > 1, ang = ang + P.theta_sign * wrap_pi(p.angle(k)); end   % placeholder until 2/3 are wired
                x1 = x0 + P.link_len * sin(ang); y1 = y0 + P.link_len * cos(ang);
                set(draw.link(k), 'XData', [x0 x1], 'YData', [y0 y1], 'Visible', 'on');
                x0 = x1; y0 = y1;
            else
                set(draw.link(k), 'Visible', 'off');
            end
        end
        set(draw.tip, 'XData', x0, 'YData', y0);
        setif(draw.link(1), 'Color', ternary(zeroed, T.ink, T.amber));
        a = linspace(0, phi, 40); r = 0.4 * P.link_len;
        set(draw.arc, 'XData', r * sin(a), 'YData', r * cos(a), 'Visible', onoff(zeroed));
        set(draw.pendtxt, 'String', ternary(zeroed, '', 'not zeroed: raw encoder angle'));
        th = rad2deg(theta_rel(p));
        setif(rv(1), 'Text', ternary(zeroed, sprintf('%+.1f', th), '—'));
        setif(rv(1), 'FontColor', ternary(zeroed && abs(th) < ARM_THETA_DEG, T.green, T.ink));
        setif(rv(2), 'Text', ternary(zeroed, sprintf('%+.2f', s.thdot), '—'));
        setif(rv(3), 'Text', ternary(homed, sprintf('%.2f · %.0f', p.cart_pos, p.cart_pos * P.pulley_circ * 1000), ...
                                     sprintf('%.2f motor', p.cart_pos)));
        setif(rv(4), 'Text', sprintf('%+.2f', v));
        if abs(ax.XLim(2) - (P.rail_travel + 0.8)) > 1e-6, build_rig(); end
    end

    function refresh_plots()
        if s.hi == 0, return; end
        idx = [s.hi + 1:HIST_N, 1:s.hi];
        t = s.hist_t(idx) - s.t_last;
        set(ln_th, 'XData', t, 'YData', s.hist_th(idx));
        set(ln_x, 'XData', t, 'YData', s.hist_x(idx));
        set(ln_u, 'XData', t, 'YData', s.hist_u(idx));
    end

    function refresh_setup(p, live, odrv_ok, enc_lvl)
        ok = [live, odrv_ok, strcmp(enc_lvl, 'active'), p.rail_state ~= 0, ~isnan(s.theta0), P.sign_checked];
        hints = {sprintf('%.0f pk/s from %s, %d lost', s.rate, P.stm32_ip, s.drop), ...
                 ternary(odrv_ok, sprintf('heartbeat OK · %s', s.live.ver), 'no heartbeat: ODrive off, CAN wiring, node id'), ...
                 enc_hint(p), ...
                 ternary(p.rail_state ~= 0, sprintf('zero set; cart at %.3f rev', p.cart_pos), 'HOME creeps onto the PE13 switch'), ...
                 ternary(isnan(s.theta0), 'hold link 1 vertical, then ZERO θ', sprintf('captured; θ1 now %+.1f deg', rad2deg(theta_rel(p)))), ...
                 ternary(P.sign_checked, sprintf('sign %+d confirmed', P.theta_sign), 'tip towards the far end: θ must go +')};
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
        su.flip.Text = ternary(first == 6, 'CONFIRM / FLIP', 'FLIP SIGN');
    end

    function refresh_jog(p, live)
        remote = p.ctrl_src == 1;
        if p.ctrl_src ~= s.prev_src, s.vel_rearm = true; s.prev_src = p.ctrl_src; end   % handover re-arms the zero gate
        if toc(s.src_t) > 1 && ~strcmp(jg.src.Value, ternary(remote, 'REMOTE', 'POT'))
            jg.src.Value = ternary(remote, 'REMOTE', 'POT');
        end
        setif(jg.src, 'Enable', onoff(live));
        ok = live && remote && ~bitand(uint32(p.m7_fault), 8) && p.rail_state < 3;
        homed = p.rail_state ~= 0;
        for h = {jg.pos, jg.go_home, jg.go_mid, jg.go_far}, setif(h{1}, 'Enable', onoff(ok && homed)); end
        for h = {jg.vel, jg.vel0}, setif(h{1}, 'Enable', onoff(ok)); end
        if ~remote, msg = 'Switch to REMOTE to drive from the panel (the pot drives in POT).';
        elseif ~homed, msg = 'Velocity works now; position needs HOME first.';
        else, msg = sprintf('Soft limits %.1f to %.1f rev. Position moves are slewed and clamped by the firmware.', ...
                            SOFT_MARGIN, P.rail_travel - SOFT_MARGIN); end
        setif(jg.note, 'Text', msg);
    end

    function refresh_identify(p, live)
        typ = idg.type.Value; driving = ~strcmp(typ, 'free');
        idle = live && p.ctrl_mode == 0;
        why = '';
        if ~idle, why = 'Needs IDLE.';
        elseif isnan(s.theta0), why = 'Zero θ first (SETUP), or the captured θ is meaningless.';
        elseif driving && p.rail_state == 0, why = 'Driving runs need a homed rail (SETUP).';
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
        g = [p.rail_state ~= 0, ~isnan(s.theta0), odrv_ok && p.m7_fault == 0, ...
             abs(th) < ARM_THETA_DEG, abs(s.thdot) < ARM_THDOT, abs(p.cart_vel) < ARM_XDOT, x >= lo && x <= hi];
        g(isnan(g)) = false;
        vals = {RAIL_NAME{min(double(p.rail_state), 4) + 1}, ternary(isnan(s.theta0), 'no', 'yes'), ...
                ternary(g(3), 'ok', sprintf('0x%02X', p.m7_fault)), sprintf('%+.1f', th), sprintf('%+.2f', s.thdot), ...
                sprintf('%+.2f', p.cart_vel), sprintf('%.2f  [%.1f %.1f]', x, lo, hi)};
        for k = 1:7
            L = LEVEL.(ternary(g(k), 'active', 'warn'));
            setif(bl.glyph(k), 'Text', L{1}); setif(bl.glyph(k), 'FontColor', L{2}); setif(bl.val(k), 'Text', vals{k});
        end
        idle = live && p.ctrl_mode == 0;
        enable(bl.bal, idle && all(g), idle && all(g));
        hanging = ~isnan(th) && abs(th) > 150;
        enable(bl.swing, idle && all(g([1 2 3 7])) && hanging, false);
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
        send_cmd(8, [], 'ZERO θ');
        s.theta0 = s.p.angle(1); s.th_prev = NaN; s.thdot = 0;
        add_log(sprintf('upright captured here at raw %.4f rad (firmware zero is RAM-only: redo after every reboot)', s.theta0));
    end

    function do_flip()
        if ~P.sign_checked
            sel = uiconfirm(fig, sprintf(['Tip link 1 towards the FAR end of the rail.\nθ now reads %+.1f deg.\n\n' ...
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
        add_refs(ax_x, [SOFT_MARGIN P.rail_travel - SOFT_MARGIN]); build_rig();
        add_log('rig constants saved');
    end

    function set_src(val)
        if ~have_link(), return; end
        s.src_t = tic; s.vel_rearm = true;
        send_cmd(6, uint8(strcmp(val, 'REMOTE')), ['CTRL_SRC ' val]);
    end

    function jog_pos(v)
        if ~have_link(), return; end
        v = min(max(v, SOFT_MARGIN), P.rail_travel - SOFT_MARGIN);
        if s.p.ctrl_mode ~= MODE.POT_POS, send_mode(MODE.POT_POS); end
        send_cmd(2, typecast(single(v), 'uint8'), sprintf('position %.3f rev', v));
        jg.pos.Value = v;
    end

    function jog_vel(v)
        % The firmware ignores a velocity setpoint until it has seen one near
        % zero after entering velocity mode or a POT/REMOTE handover
        % (pot_ctrl.c zero-crossing gate). Send 0 first, give the M7 a poll.
        if ~have_link(), return; end
        if s.p.ctrl_mode ~= MODE.POT_VEL || s.vel_rearm
            send_mode(MODE.POT_VEL);
            send_cmd(2, typecast(single(0), 'uint8'), 'velocity 0 (passes the firmware zero gate)');
            s.vel_rearm = false; pause(0.03);
        end
        send_cmd(2, typecast(single(v), 'uint8'), sprintf('velocity %+.2f rev/s', v));
        jg.vel.Value = v;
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
            add_log(sprintf('SDO %s: no answer', s.sdo_inflight{1})); s.sdo_inflight = []; odr.drop_stale(0.4);
        end
        if ~isempty(s.sdo_inflight) || isempty(s.p) || (toc(s.t0) - s.t_last) > 0.5, return; end
        if isempty(s.sdo_q) && toc(s.live_t) > 0.25
            live_names = {'vbus_voltage', 'ibus', 'axis0.motor.fet_thermistor.temperature', ...
                          'axis0.motor.motor_thermistor.temperature', 'axis0.current_state', ...
                          'axis0.active_errors', 'axis0.disarm_reason'};
            s.live_i = mod(s.live_i, numel(live_names)) + 1; s.live_t = tic;
            sdo_enqueue(odr.OP_READ, live_names{s.live_i}, 0, 'live');
        end
        if isempty(s.sdo_q), return; end
        q = s.sdo_q{1}; s.sdo_q(1) = [];
        id = odr.send(q{1}, q{2}, q{3});
        s.sdo_inflight = {q{2}, tic, id, q{4}};
    end

    function sdo_answer(r)
        if isempty(s.sdo_inflight) || r.id ~= s.sdo_inflight{3}, return; end
        purpose = s.sdo_inflight{4}; s.sdo_inflight = [];
        if r.status ~= 1
            add_log(sprintf('SDO %s: %s', r.name, OdriveSdo.STATUS{min(r.status, 4)})); return
        end
        switch purpose
            case 'version', s.live.ver = r.value; add_log(['ODrive ' r.value]);
            case 'live'
                map = {'vbus_voltage', 'vbus'; 'ibus', 'ibus'; 'axis0.motor.fet_thermistor.temperature', 'fet';
                       'axis0.motor.motor_thermistor.temperature', 'mot'; 'axis0.current_state', 'state';
                       'axis0.active_errors', 'err'; 'axis0.disarm_reason', 'disarm'};
                i = find(strcmp(map(:, 1), r.name), 1); s.live.(map{i, 2}) = r.value;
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

    function send_cmd(id, payload, what)
        write(u_tx, [typecast(CMD_MAGIC, 'uint8'), uint8(id), uint8([0 0 0]), uint8(payload)], P.stm32_ip, 5005);
        add_log(['-> ' what]);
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
        setif(stop_btn, 'Text', ternary(ok, sprintf('STOP NOW   Esc · %s', P.stop_key), 'STOP NOW   (Esc)'));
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
                send_cmd(2, typecast(single(0), 'uint8'), 'velocity 0 (key 0)'); jg.vel.Value = 0;
            else
                add_log('key 0 zeroes the jog velocity; the cart is not in velocity mode');
            end
        end
    end

    function add_log(msg)
        if ~exist('logbox', 'var') || ~isvalid(logbox), return; end
        v = [{sprintf('%s  %s', char(datetime('now', 'Format', 'HH:mm:ss')), msg)}; logbox.Value(:)];
        logbox.Value = v(1:min(end, 200));
    end

    function on_close(~, ~)
        try, stop(tmr); delete(tmr); catch, end %#ok<NOCOM>
        if s.run.active, finish_capture(true); end
        save_prefs(P);
        try, write(u_hk, uint8('QUIT'), '127.0.0.1', 5009); catch, end %#ok<NOCOM>
        u_rx = []; u_tx = []; u_log = []; u_hk = []; delete(odr);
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
                     'FontColor', T.ink, 'ButtonPushedFcn', cb);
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
function P = load_prefs()
D = struct('stm32_ip', '192.168.1.10', 'local_ip', '192.168.1.5', 'rail_travel', 12, ...
           'pulley_circ', 0.072, 'links_wired', 1, 'link_len', 0.30, 'theta_sign', 1, ...
           'sign_checked', false, 'stop_key', 'F9', 'python', 'pythonw', ...
           'id', struct('type', 'free', 'amp', 0.2, 'dur', 15, 'f0', 0.2, 'f1', 15));
P = D;
if ispref('pendulum_panel', 'P')
    Q = getpref('pendulum_panel', 'P');
    for f = fieldnames(D)'
        if isfield(Q, f{1}), P.(f{1}) = Q.(f{1}); end
    end
end
if strcmpi(P.stop_key, 'F12'), P.stop_key = 'F9'; end   % Windows reserves F12 for the debugger: it can never register
end

function save_prefs(P)
setpref('pendulum_panel', 'P', P);
end

function [lvl, txt] = enc_health(p)
raw = p.enc_raw(1); agc = bitand(p.enc_diaagc(1), 255);
magl = bitand(p.enc_diaagc(1), 2048) > 0; magh = bitand(p.enc_diaagc(1), 1024) > 0;
if raw == 0, lvl = 'fault'; txt = 'DEAD BUS';
elseif magl, lvl = 'warn'; txt = sprintf('MAGNET WEAK · agc %d', agc);
elseif magh, lvl = 'warn'; txt = sprintf('MAGNET STRONG · agc %d', agc);
else, lvl = 'active'; txt = sprintf('agc %d', agc);
end
end

function h = enc_hint(p)
[lvl, txt] = enc_health(p);
switch lvl
    case 'active', h = sprintf('field OK (%s)', txt);
    case 'fault', h = 'no SPI answer: check MISO, power and CS (PD14)';
    otherwise
        if contains(txt, 'WEAK'), h = 'field too weak: fit the magnet or close the gap (0.5-2.5 mm)';
        else, h = 'field too strong: increase the gap'; end
end
end

function f = decode_faults(m7, m4)
% Bits from Common/Inc/shared_state.h.
d7 = {2, 'CAN TX failing (bus off or not wired)'; 3, 'No ODrive heartbeat on CAN'; ...
      0, 'Control loop overran its 200 us slot'; 1, 'Encoder SPI timeout'; 4, 'Rail limit hit'; ...
      5, 'Encoder frames rejected'; 6, 'ODrive axis fault or stale estimates during a run (run aborted)'; ...
      7, 'M7 in Error_Handler'};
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
