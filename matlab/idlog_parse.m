function [bytes, drops] = idlog_parse(b)
%IDLOG_PARSE  Sample bytes from one UDP 5007 datagram (idlog_tx.c).
%
%  Packet: u32 magic 'IDLG', u32 seq, u16 n, u16 drops, n x 24-byte sample.
%  Returns the n*24 sample bytes (row vector, empty if the packet is not a
%  valid ID-log packet) and the firmware's running ring-drop count (-1 if
%  invalid). Shared by id_logger.m and pendulum_panel.m; convert the
%  concatenated bytes with idlog_to_data.m.

LOG_MAGIC = uint32(hex2dec('474C4449'));   % 'IDLG'
HDR_B = 12; SAMPLE_B = 24;
bytes = uint8([]); drops = -1;
b = uint8(b(:))';
if numel(b) < HDR_B || typecast(b(1:4), 'uint32') ~= LOG_MAGIC, return; end
ns = double(typecast(b(9:10), 'uint16'));
need = HDR_B + ns * SAMPLE_B;
if numel(b) < need, return; end
drops = double(typecast(b(11:12), 'uint16'));
bytes = b(HDR_B+1 : need);
end
