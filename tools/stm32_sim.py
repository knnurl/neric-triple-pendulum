"""Stand-in for the STM32 on 127.0.0.1, for testing the MATLAB panel without the rig.

Sends 100 Hz telemetry (UDP 5006), accepts panel commands (5005), answers ODrive
SDO requests (5008) and streams ID-log samples during SYSID runs (5007). It mimics
the firmware gates the panel depends on (pot_ctrl.c, rail_limits.h):
  - POT_POSITION refused until homed; position setpoints only act in REMOTE
  - velocity setpoints ignored until one near zero arrives (zero-crossing gate)
  - SAFE_STOP / IDLE always honoured; SYSID only from IDLE, driving types need homing
  - SDO writes refused unless idle
Every command and the simulator's decision is printed, so a test can check both.

Run:  python stm32_sim.py [seconds]      then in MATLAB point the panel at 127.0.0.1
"""
import math, socket, struct, sys, time

HOST = '127.0.0.1'
DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 600
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind((HOST, 5005)); rx.setblocking(False)
FMT = '<3I3f4f5I4B2fI15H' + 'IIHBb'   # + joints 2 + 3 radio health (118 B, firmware 2026-12-12 on)
SDO_VALUES = {1: ('f', 43.8), 2: ('f', 0.02), 556: ('f', 24.0), 582: ('f', 22.0), 207: ('I', 0), 208: ('I', 0),
              162: ('f', 50.0), 161: ('f', 40.0), 163: ('f', 2.5), 164: ('f', -1.0), 160: ('f', 0.0), 195: ('I', 1),
              196: ('f', 2.0), 305: ('f', 15.0), 306: ('f', 22.0), 292: ('f', 0.0827), 374: ('f', 12.0), 234: ('I', 1),
              233: ('f', 0.5), 265: ('I', 2), 264: ('I', 100)}
st = dict(zeroed=False, mode=0, cmd_mode=0, src=0, rail=0, x=-9.2, v=0.0, target=None, centred=False, seq=0, cmd_seq=0,
          sysid_end=0.0, sysid_type=0, faults=0, cmd_rx=0)
t0 = time.time(); loop = 0; logseq = 0; ring = []

def log(msg): print(f"{time.time():.3f}  {msg}", flush=True)

def handle(d, now):
    st['cmd_rx'] += 1
    if len(d) < 8 or struct.unpack('<I', d[:4])[0] != 0x44434D50: log('bad packet'); return
    cid, p = d[4], d[8:]; st['cmd_seq'] += 1
    if cid == 1:
        m = p[0]
        if m in (0, 3): st.update(mode=0, v=0.0, target=None); log(f'SET_MODE {m} -> IDLE')
        elif m == 4:
            if st['rail'] == 0: log('SET_MODE POT_POSITION refused: not homed')
            else: st.update(mode=4, cmd_mode=4, target=st['x']); log('SET_MODE POT_POSITION ok')
        elif m == 5: st.update(mode=5, cmd_mode=5, centred=False, v=0.0); log('SET_MODE POT_VELOCITY ok (waiting for a ~0 setpoint)')
        elif m in (1, 2):
            if st['rail'] == 0: log(f'SET_MODE {m} refused: not homed')
            else: st['mode'] = m; log(f'SET_MODE {m} ok')
        else: log(f'SET_MODE {m} rejected (range)')
    elif cid == 2:
        sp = struct.unpack('<f', p[:4])[0]
        if st['src'] != 1: log(f'SETPOINT {sp:.3f} ignored: POT owns the setpoint'); return
        if st['mode'] == 4 and st['cmd_mode'] == 4: st['target'] = sp; log(f'SETPOINT pos {sp:.3f} applied')
        elif st['mode'] == 5 and st['cmd_mode'] == 5:
            if not st['centred'] and abs(sp) < 0.05: st['centred'] = True
            if st['centred']: st['v'] = max(-10, min(10, sp)); log(f'SETPOINT vel {sp:.3f} applied')
            else: log(f'SETPOINT vel {sp:.3f} IGNORED: zero-crossing gate not passed')
        else: log(f'SETPOINT {sp:.3f} ignored in mode {st["mode"]}')
    elif cid == 3: log(f'LQR_DELTA K{p[0]} {struct.unpack("<f", p[4:8])[0]:+.3f}')
    elif cid == 4: st['faults'] = 0; log('CLEAR_ERRORS')
    elif cid == 6: st['src'] = p[0]; log(f'CTRL_SRC {"REMOTE" if p[0] else "POT"}')
    elif cid == 7:
        if st['mode'] == 0: st.update(rail=1, x=0.0); log('HOME ok (unwired: zero here)')
        else: log('HOME refused: not idle')
    elif cid == 8: st['zeroed'] = True; log('ZERO_UPRIGHT (joints 2 + 3 zeroed too)')
    elif cid == 9:
        typ = p[0]; amp, dur, f0, f1 = struct.unpack('<4f', p[4:20])
        if st['mode'] != 0: log('SYSID refused: not idle')
        elif typ != 0 and st['rail'] == 0: log('SYSID refused: driving type needs homing')
        else: st.update(mode=6, sysid_end=now + dur, sysid_type=typ); log(f'SYSID type {typ} amp {amp:.2f} dur {dur:.1f} started')
    elif cid == 10:
        op, ep = p[0], struct.unpack('<H', p[2:4])[0]; rid = struct.unpack('<I', p[8:12])[0]
        if op == 2: status, val, epr = 1, (0 | 6 << 8 | 11 << 16), (5 << 8 | 2)
        elif op == 1: status, val, epr = (1 if st['mode'] == 0 else 3), struct.unpack('<I', p[4:8])[0], ep
        else:
            if ep == 213: kind, v = 'I', (8 if st['mode'] in (2, 4, 5, 6) else 1)
            else: kind, v = SDO_VALUES.get(ep, ('I', 0))
            status, val, epr = 1, struct.unpack('<I', struct.pack('<' + kind, v))[0], ep
        tx.sendto(struct.pack('<IIIHBx', 0x524F4453, rid, val, epr, status), (HOST, 5008))
        if op != 0: log(f'SDO op {op} ep {ep} -> status {status}')
    else: log(f'unknown command {cid}')

last = time.time()
while time.time() - t0 < DUR:
    now = time.time()
    try:
        while True: handle(rx.recv(256), now)
    except BlockingIOError: pass
    dt = now - last; last = now; loop += int(dt * 5000)
    if st['mode'] == 5: st['x'] += st['v'] * dt
    if st['mode'] == 4 and st['target'] is not None: st['x'] += max(-2 * dt, min(2 * dt, st['target'] - st['x']))
    if st['mode'] == 6 and now > st['sysid_end']: st['mode'] = 0; log('SYSID finished -> IDLE')
    th = 1.25 + 0.05 * math.sin(now)
    if st['mode'] == 6:                                   # 1 kHz ID-log samples, batched like idlog_tx.c
        for _ in range(int(dt * 1000)):
            ring.append(struct.pack('<I5f', loop, th, 0.05 * math.cos(now), st['x'], st['v'], 0.1 * math.sin(7 * now)))
        while len(ring) >= 10:
            batch = ring[:40]; del ring[:40]; logseq += 1
            tx.sendto(struct.pack('<IIHH', 0x474C4449, logseq, len(batch), 0) + b''.join(batch), (HOST, 5007))
    st['seq'] += 1
    jr_frames = int((now - t0) * 1000)                     # radio joints: 1 kHz, nothing lost
    j2, j3 = 0.3 + 0.2 * math.sin(1.3 * now), 5.9 + 0.15 * math.sin(0.9 * now)   # raw joint angles, rad
    pkt = struct.pack(FMT, 0x54454C45, st['seq'], int((now - t0) * 1000) & 0xFFFFFFFF, th, j2, j3,
                      st['x'], st['v'] if st['mode'] == 5 else 0.0, 0.0, st['x'], loop, loop, 0, st['faults'], 0,
                      st['mode'], st['cmd_mode'], st['src'], st['rail'], float(st['cmd_rx']), 0.0, st['cmd_seq'],
                      0x9123, 0x9123, 0x9123, 0x0080, 0x0080, 0x0080, *([0] * 9),
                      jr_frames, 0, 1500, 0x3 | (0x4 if st['zeroed'] else 0), -45)
    tx.sendto(pkt, (HOST, 5006))
    time.sleep(0.01)
