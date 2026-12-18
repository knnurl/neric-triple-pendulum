classdef OdriveSdo < handle
%ODRIVESDO  Read and write ODrive S1 settings through the STM32 SDO bridge.
%
%  The S1's USB is not reachable on the rig, so settings travel
%  PC -> UDP 5005 (cmd 0x0A) -> M4 -> M7 -> CAN RxSdo -> ODrive, and the answer
%  comes back on UDP 5008. Endpoint ids come from the release's
%  flat_endpoints.json; they change between ODrive firmware versions.
%
%  Command line:
%    o = OdriveSdo();                        % default IPs, S1 fw 0.6.11 table
%    o.version()                             % 'hw 5.2  fw 0.6.11'
%    v = o.read('axis0.controller.config.vel_limit')
%    o.write('axis0.controller.config.vel_limit', 12)   % refused unless idle
%    o.save()                                % save_configuration on the ODrive
%
%  Non-blocking (the panel): id = o.send(op, name, value); then call
%  o.poll() from a timer; it returns answered requests as a struct array.

    properties (Constant)
        CMD_MAGIC   = uint32(hex2dec('44434D50'))   % 'PCMD'
        REPLY_MAGIC = uint32(hex2dec('524F4453'))   % 'SDOR'
        OP_READ = 0; OP_WRITE = 1; OP_VERSION = 2;
        STATUS = {'ok', 'timeout', 'refused (not idle)', 'CAN send failed'};
    end
    properties
        stm32_ip = '192.168.1.10'
        cmd_port = 5005
        fw = ''                 % firmware version string of the loaded table
        n_rx = 0                % reply datagrams received on 5008 (diagnostic)
        n_unmatched = 0         % of those: bad magic, or an id no request is waiting for
    end
    properties (Access = private)
        u_tx; u_rx; ep; next_id; pending
    end

    methods
        function o = OdriveSdo(stm32_ip, local_ip, table_file)
            if nargin < 1 || isempty(stm32_ip), stm32_ip = '192.168.1.10'; end
            if nargin < 2 || isempty(local_ip), local_ip = '192.168.1.5'; end
            if nargin < 3 || isempty(table_file)
                table_file = fullfile(fileparts(mfilename('fullpath')), 'odrive_endpoints_S1_0.6.11.json');
            end
            o.stm32_ip = stm32_ip;
            j = jsondecode(fileread(table_file));
            o.ep = j.endpoints;          % field names: dots replaced by underscores
            o.fw = j.fw_version;
            try
                o.u_tx = udpport("byte", "LocalHost", local_ip);
            catch
                o.u_tx = udpport("byte");
            end
            % Bind the PC's link address, not 0.0.0.0: Windows hands a unicast
            % datagram to the most specific binding, so a wildcard socket can
            % be starved by any other socket on 5008 (2026-12-15: the panel's
            % wildcard socket saw no replies while a specific one got them all).
            try
                o.u_rx = udpport("datagram", "LocalHost", local_ip, "LocalPort", 5008, "EnablePortSharing", true);
            catch
                o.u_rx = udpport("datagram", "LocalPort", 5008, "EnablePortSharing", true);
            end
            o.next_id = uint32(mod(floor(now * 86400), 2^24));
            o.pending = struct('id', {}, 'name', {}, 'type', {}, 'op', {}, 't0', {});
        end

        function delete(o)
            clear o.u_tx o.u_rx
        end

        function e = endpoint(o, name)
            f = matlab.lang.makeValidName(name, 'ReplacementStyle', 'underscore');
            if ~isfield(o.ep, f)
                error('OdriveSdo:name', 'No endpoint "%s" in the fw %s table', name, o.fw);
            end
            e = o.ep.(f);
        end

        function id = send(o, op, name, value)
            % Queue one request; returns its id. Answers come from poll().
            if nargin < 4, value = 0; end
            if op == o.OP_VERSION
                epid = 0; typ = 'version';
            else
                e = o.endpoint(name); epid = e.id; typ = e.type;
            end
            raw = OdriveSdo.encode(typ, value);
            o.next_id = o.next_id + 1; id = o.next_id;
            pkt = [typecast(o.CMD_MAGIC, 'uint8'), uint8(10), uint8([0 0 0]), ...
                   uint8(op), uint8(0), typecast(uint16(epid), 'uint8'), ...
                   typecast(raw, 'uint8'), typecast(id, 'uint8')];
            write(o.u_tx, pkt, o.stm32_ip, o.cmd_port);
            o.pending(end+1) = struct('id', id, 'name', name, 'type', typ, 'op', op, 't0', tic);
        end

        function out = poll(o)
            % Drain replies; returns struct array (id, name, op, status, value).
            out = struct('id', {}, 'name', {}, 'op', {}, 'status', {}, 'value', {});
            n = o.u_rx.NumDatagramsAvailable;
            if n == 0, return; end
            dg = read(o.u_rx, n, "uint8");
            o.n_rx = o.n_rx + numel(dg);
            for k = 1:numel(dg)
                b = uint8(dg(k).Data(:))';
                if numel(b) < 16 || typecast(b(1:4), 'uint32') ~= o.REPLY_MAGIC, o.n_unmatched = o.n_unmatched + 1; continue; end
                id  = typecast(b(5:8), 'uint32');
                raw = typecast(b(9:12), 'uint32');
                epr = typecast(b(13:14), 'uint16');
                st  = double(b(15));
                i = find([o.pending.id] == id, 1);
                if isempty(i), o.n_unmatched = o.n_unmatched + 1; continue; end
                r = o.pending(i); o.pending(i) = [];
                if r.op == o.OP_VERSION
                    v = sprintf('hw %d.%d  fw %d.%d.%d', bitshift(epr, -8), bitand(epr, 255), ...
                                bitand(raw, 255), bitand(bitshift(raw, -8), 255), bitand(bitshift(raw, -16), 255));
                else
                    v = OdriveSdo.decode(r.type, raw);
                end
                out(end+1) = struct('id', id, 'name', r.name, 'op', r.op, ...
                                    'status', st, 'value', v); %#ok<AGROW>
            end
        end

        function n = n_pending(o)
            n = numel(o.pending);
        end

        function drop_stale(o, seconds)
            keep = arrayfun(@(p) toc(p.t0) < seconds, o.pending);
            o.pending = o.pending(keep);
        end

        % ---- blocking convenience (command line) ----
        function v = read(o, name)
            v = o.wait(o.send(o.OP_READ, name));
        end
        function write(o, name, value)
            o.wait(o.send(o.OP_WRITE, name, value));
        end
        function save(o)
            o.wait(o.send(o.OP_WRITE, 'save_configuration', 0));
        end
        function v = version(o)
            v = o.wait(o.send(o.OP_VERSION, ''));
        end
    end

    methods (Access = private)
        function v = wait(o, id)
            t = tic;
            while toc(t) < 0.6
                r = o.poll();
                i = find([r.id] == id, 1);
                if ~isempty(i)
                    if r(i).status ~= 1
                        error('OdriveSdo:status', '%s: %s', r(i).name, o.STATUS{min(r(i).status, 4)});
                    end
                    v = r(i).value; return
                end
                pause(0.01);
            end
            error('OdriveSdo:noReply', 'No reply from the STM32 bridge (is the panel or firmware running?)');
        end
    end

    methods (Static)
        function raw = encode(typ, value)
            switch typ
                case 'float',  raw = typecast(single(value), 'uint32');
                case 'int32',  raw = typecast(int32(value), 'uint32');
                otherwise,     raw = uint32(value);
            end
        end
        function v = decode(typ, raw)
            switch typ
                case 'float',  v = double(typecast(uint32(raw), 'single'));
                case 'int32',  v = double(typecast(uint32(raw), 'int32'));
                case {'bool', 'uint8'}, v = double(bitand(raw, 255));
                case 'uint16', v = double(bitand(raw, 65535));
                otherwise,     v = double(raw);
            end
        end
        function txt = error_names(word)
            % ODrive.Error bits, from odrive-interface.yaml for fw 0.6.11.
            B = {0 'INITIALIZING'; 1 'SYSTEM_LEVEL'; 2 'TIMING_ERROR'; 3 'MISSING_ESTIMATE';
                 4 'BAD_CONFIG'; 5 'DRV_FAULT'; 6 'MISSING_INPUT'; 8 'DC_BUS_OVER_VOLTAGE';
                 9 'DC_BUS_UNDER_VOLTAGE'; 10 'DC_BUS_OVER_CURRENT'; 11 'DC_BUS_OVER_REGEN_CURRENT';
                 12 'CURRENT_LIMIT_VIOLATION'; 13 'MOTOR_OVER_TEMP'; 14 'INVERTER_OVER_TEMP';
                 15 'VELOCITY_LIMIT_VIOLATION'; 16 'POSITION_LIMIT_VIOLATION'; 24 'WATCHDOG_TIMER_EXPIRED';
                 25 'ESTOP_REQUESTED'; 26 'SPINOUT_DETECTED'; 27 'BRAKE_RESISTOR_DISARMED';
                 28 'THERMISTOR_DISCONNECTED'; 30 'CALIBRATION_ERROR'};
            word = uint32(word); names = {};
            for k = 1:size(B, 1)
                if bitand(word, bitshift(uint32(1), B{k, 1})), names{end+1} = B{k, 2}; end %#ok<AGROW>
            end
            if isempty(names), txt = 'none'; else, txt = strjoin(names, ', '); end
        end
        function txt = axis_state_name(v)
            S = {0 'UNDEFINED'; 1 'IDLE'; 2 'STARTUP'; 3 'FULL_CALIBRATION'; 4 'MOTOR_CALIBRATION';
                 6 'INDEX_SEARCH'; 7 'ENCODER_OFFSET_CAL'; 8 'CLOSED_LOOP'; 9 'LOCKIN_SPIN'; 10 'ENCODER_DIR_FIND'};
            i = find([S{:, 1}] == v, 1);
            if isempty(i), txt = sprintf('state %d', v); else, txt = S{i, 2}; end
        end
    end
end
