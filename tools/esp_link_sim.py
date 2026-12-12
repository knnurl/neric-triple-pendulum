"""Stand-in for the STM32's USART2 end of the display link (esp_link), over TCP.

Used by tools/joint_link_sim: the display firmware's UART becomes a TCP
connection to this script. It behaves like the M4 (CM4/Core/Src/esp_link.c):
  - sends 50 Hz telemetry frames (type 0x10, EspTelemetry_t)
  - parses every frame byte by byte like the M4 (sync, type, len, CRC-8 Maxim)
  - ACKs the command types the M4 knows
  --m4 current : an M4 without that handler. Unknown types, including 0x30, get a BAD_TYPE
                 ACK. Models the M4's single TX buffer (a frame is dropped if the
                 previous one is still on the wire at 921600 baud) to measure
                 what 1 kHz joint frames would cost the telemetry.
  --m4 joints  : the M4 with the 0x30 handler (joint_link.c): accepted silently; every sample's time is
                 rebuilt from the frame's arrival, fwd_us and age_us, and checked
                 against the motion the harness's simulated sensors follow
                 (joint 2: 150 + 100 sin(pi t) deg, joint 3: 4 rev/s, t = host QPC s).

Run: python esp_link_sim.py [--m4 joints|current] [--port 5011] [--seconds 30]
                            [--latency-us 425] [--report FILE]
"""
import argparse, ctypes, json, math, socket, struct, sys, threading, time

ap = argparse.ArgumentParser()
ap.add_argument('--m4', choices=['joints', 'current'], default='joints')
ap.add_argument('--port', type=int, default=5011)
ap.add_argument('--seconds', type=float, default=30)
ap.add_argument('--latency-us', type=float, default=425, help='radio link latency assumed when rebuilding sample times')
ap.add_argument('--report', default='')
ap.add_argument('--display-report', default='', help="harness's display counters, to cross-check")
A = ap.parse_args()

_qpc_f = ctypes.c_int64(); ctypes.windll.kernel32.QueryPerformanceFrequency(ctypes.byref(_qpc_f))
def qpc_us():
    c = ctypes.c_int64(); ctypes.windll.kernel32.QueryPerformanceCounter(ctypes.byref(c))
    return c.value // _qpc_f.value * 1_000_000 + c.value % _qpc_f.value * 1_000_000 // _qpc_f.value

BAUD = 921600
SYNC0, SYNC1 = 0xAA, 0x55
T_TELEM, T_ACK, T_SET_MODE, T_JOINTS = 0x10, 0x11, 0x20, 0x30
KNOWN_CMDS = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25}
ACK_OK, ACK_BAD_TYPE = 0, 2
TELEM_FMT = '<2I7f4I4B'                      # EspTelemetry_t, 56 bytes
FWD_FMT = '<8B2I' + '3H' * 3 + 'HbB'         # JrForward_t, 38 bytes
assert struct.calcsize(TELEM_FMT) == 56 and struct.calcsize(FWD_FMT) == 38
RAW_MASK, RAW_WEAK, RAW_BAD = 0x3FFF, 0x4000, 0x8000

def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8): c = (c >> 1) ^ 0x8C if c & 1 else c >> 1
    return c

def frame(typ, payload):
    return bytes([SYNC0, SYNC1, typ, len(payload)]) + payload + bytes([crc8(bytes([typ, len(payload)]) + payload)])

def log(msg): print(f'stm32| {msg}', flush=True)

# ---- connection -------------------------------------------------------------
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(('127.0.0.1', A.port)); srv.listen(1); srv.settimeout(A.seconds)
log(f'listening on 127.0.0.1:{A.port} as the STM32 USART2 end, M4 = {A.m4}')
conn, _ = srv.accept(); conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
log('display connected')

lock = threading.Lock()
tx = dict(busy_until=0, telem_try=0, telem_drop=0, ack_try=0, ack_drop=0, bytes=0, cmd_seq=0)
def m4_send(typ, payload, now):
    """The M4 has one TX buffer: a frame is dropped while the last is still going out."""
    f = frame(typ, payload)
    with lock:
        key = 'telem' if typ == T_TELEM else 'ack'
        tx[key + '_try'] += 1
        if now < tx['busy_until']: tx[key + '_drop'] += 1; return
        tx['busy_until'] = now + len(f) * 10 / BAUD * 1e6
        tx['bytes'] += len(f)
        try: conn.sendall(f)
        except OSError: pass

stop = threading.Event()
def telemetry_task():
    seq, nxt = 0, qpc_us()
    while not stop.is_set():
        nxt += 20000
        while qpc_us() < nxt and not stop.is_set(): time.sleep(0.001)
        seq += 1
        p = struct.pack(TELEM_FMT, seq, seq * 20, 0.01, 0.0, 0.0, 6.0, 0.0, 0.0, 6.0,
                        seq * 100, 0, 0, 0, 0, 0, 1, 0)
        m4_send(T_TELEM, p, qpc_us())
threading.Thread(target=telemetry_task, daemon=True).start()

# ---- parser (same states as the M4) ------------------------------------------
st = dict(frames=0, crc_err=0, by_type={}, joints=0)
samples = {}          # seq -> (raw2, raw3, t_rebuilt_us)
copies_mismatch = 0
foreign = 0
first_arrival = None

def truth_j2(t_s): return 150.0 + 100.0 * math.sin(2 * math.pi * 0.5 * t_s)
def wrap180(a): return (a + 180.0) % 360.0 - 180.0

def on_joints(p, t_arr):
    global copies_mismatch, foreign
    v = struct.unpack(FWD_FMT, p)
    magic, ver, d2, d3, a2, a3, sfail, _, seq, t_send = v[:10]
    s = [v[10 + 3 * k: 13 + 3 * k] for k in range(3)]
    fwd_us, rssi = v[19], v[20]
    if magic != 0x4A or ver != 1: log(f'bad joints payload magic {magic:#x} ver {ver}'); return
    if seq >= 500000: foreign += 1                     # the harness's foreign node
    for k in range(3):
        age, r2, r3 = s[k]
        if age == 0xFFFF: continue
        t_s = t_arr - fwd_us - A.latency_us - age      # no UART time over TCP
        q = seq - k
        if q in samples:
            if samples[q][:2] != (r2, r3): copies_mismatch += 1
        else:
            samples[q] = (r2, r3, t_s)

buf = bytearray(); state = 'S0'; typ = ln = 0; pl = bytearray()
def feed(b, now):
    global state, typ, ln, pl
    if state == 'S0':
        if b == SYNC0: state = 'S1'
    elif state == 'S1':
        state = 'TY' if b == SYNC1 else ('S1' if b == SYNC0 else 'S0')
    elif state == 'TY': typ = b; state = 'LN'
    elif state == 'LN':
        ln = b; pl = bytearray()
        if ln > 200: state = 'S0'
        else: state = 'CR' if ln == 0 else 'PL'
    elif state == 'PL':
        pl.append(b)
        if len(pl) >= ln: state = 'CR'
    elif state == 'CR':
        state = 'S0'
        if crc8(bytes([typ, ln]) + pl) != b: st['crc_err'] += 1; return
        st['frames'] += 1; st['by_type'][typ] = st['by_type'].get(typ, 0) + 1
        if typ in KNOWN_CMDS:
            tx['cmd_seq'] += 1
            m4_send(T_ACK, struct.pack('<BBHI', ACK_OK, typ, 0, tx['cmd_seq']), now)
        elif typ == T_JOINTS and A.m4 == 'joints' and ln == 38:
            on_joints(bytes(pl), now)
        else:
            m4_send(T_ACK, struct.pack('<BBHI', ACK_BAD_TYPE, typ, 0, tx['cmd_seq']), now)

conn.settimeout(0.5)
t_start = time.time(); last_rx = time.time(); got_any = False
while time.time() - t_start < A.seconds:
    try: chunk = conn.recv(4096)
    except socket.timeout:
        if got_any and time.time() - last_rx > 1.5: break
        continue
    except OSError: break
    if not chunk: break
    now = qpc_us(); got_any = True; last_rx = time.time()
    for b in chunk: feed(b, now)
stop.set()

# ---- report ------------------------------------------------------------------
R = dict(m4=A.m4, frames=st['frames'], crc_err=st['crc_err'],
         by_type={f'{k:#04x}': v for k, v in sorted(st['by_type'].items())},
         telem_sent=tx['telem_try'] - tx['telem_drop'], telem_dropped=tx['telem_drop'],
         acks_sent=tx['ack_try'] - tx['ack_drop'], acks_dropped=tx['ack_drop'])
dur_s = max(1e-9, time.time() - t_start)
R['m4_tx_line_busy_pct'] = round(100 * tx['bytes'] * 10 / BAUD / dur_s, 1)
fails = []
if A.m4 == 'joints' and samples:
    seqs = sorted(samples); lo, hi = seqs[0], seqs[-1]
    missing = (hi - lo + 1) - len(seqs)
    xs, ys, aerr = [], [], []
    n_bad = [0, 0]; n_weak = [0, 0]
    for q in seqs:
        r2, r3, t_s = samples[q]
        for j, r in enumerate((r2, r3)):
            if r & RAW_BAD: n_bad[j] += 1
            elif r & RAW_WEAK: n_weak[j] += 1
        if (r3 | r2) & RAW_BAD: continue
        a3 = (r3 & RAW_MASK) * 360.0 / 16384
        # joint 3 turns at 1440 deg/s, so its angle says when the sample was taken:
        # the timing error is how far the rebuilt time is from that instant
        err_us = wrap180(1440.0 * t_s / 1e6 - a3) / 1440.0 * 1e6
        xs.append(t_s / 1e6); ys.append(err_us)
        a2 = (r2 & RAW_MASK) * 360.0 / 16384
        aerr.append(abs(wrap180(a2 - truth_j2((t_s - err_us) / 1e6))))
    terr = sorted(ys); aerr.sort()
    med = terr[len(terr) // 2]
    pct = lambda v, p: v[min(len(v) - 1, int(p * len(v)))]
    # drift check: slope of the timing error over the run, us per s
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    R.update(samples=len(seqs), seq_first=lo, seq_last=hi, samples_missing=missing,
             copies_mismatch=copies_mismatch, foreign_frames=foreign,
             bad=n_bad, weak=n_weak,
             time_err_us=dict(median=round(med), p01=round(pct(terr, 0.01) - med),
                              p99=round(pct(terr, 0.99) - med), min=round(terr[0] - med), max=round(terr[-1] - med)),
             time_err_slope_us_per_s=round(slope, 2),
             j2_angle_err_deg=dict(p50=round(pct(aerr, 0.5), 3), p99=round(pct(aerr, 0.99), 3), max=round(aerr[-1], 3)))
    if st['crc_err']: fails.append('CRC errors on the display stream')
    if copies_mismatch: fails.append('repeated samples differ between packets')
    if foreign: fails.append('frames from the foreign node were forwarded')
    if R['j2_angle_err_deg']['max'] > 0.5: fails.append('joint 2 angle off the truth by more than 0.5 deg')
    if abs(slope) > 5: fails.append('timing error drifts: clocks are leaking into the sample times')
    if st['by_type'].get(T_SET_MODE, 0) != 10: fails.append('expected exactly 10 SET_MODE frames from the display')
    # harness script: first sample of each joint is BAD (offset loop state unknown),
    # joint 2 MAGL for 0.5 s plus one flipped bit, joint 3 unplugged for 0.3 s
    if n_bad[0] != 2: fails.append(f'joint 2: expected 2 BAD samples (startup + flipped bit), got {n_bad[0]}')
    if not 495 <= n_weak[0] <= 505: fails.append(f'joint 2: expected ~500 WEAK samples, got {n_weak[0]}')
    if not 298 <= n_bad[1] <= 306: fails.append(f'joint 3: expected ~302 BAD samples, got {n_bad[1]}')
    if n_weak[1]: fails.append(f'joint 3: expected no WEAK samples, got {n_weak[1]}')
    if A.display_report:
        for _ in range(50):
            try: D = json.load(open(A.display_report)); break
            except (OSError, ValueError): time.sleep(0.1)
        else: D = None
        if D is None: fails.append('no display report to cross-check')
        else:
            R['display_lost_samples'] = D['tot_lost_samples']
            # samples lost before the first or after the last forwarded one can't show as gaps here
            if missing != D['tot_lost_samples']: fails.append(f"missing samples {missing} != display's lost samples {D['tot_lost_samples']}")
elif A.m4 == 'joints':
    fails.append('no joint samples received')
R['fails'] = fails
log('report ' + json.dumps(R))
log('RESULT ' + ('PASS' if not fails else 'FAIL: ' + '; '.join(fails)))
if A.report: json.dump(R, open(A.report, 'w'), indent=1)
sys.exit(1 if fails else 0)
