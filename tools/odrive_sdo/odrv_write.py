import json, sys, struct, time
sys.path.insert(0, '.')
from sdo import request
E = json.load(open(sys.argv[1]))['endpoints']
CHANGES = [('config.dc_bus_overvoltage_trip_level', 50.0), ('config.dc_bus_undervoltage_trip_level', 40.0),
           ('config.dc_max_positive_current', 2.5), ('axis0.config.motor.current_soft_max', 15.0),
           ('axis0.config.motor.current_hard_max', 22.0), ('axis0.controller.config.vel_limit', 12.0),
           ('axis0.config.can.encoder_msg_rate_ms', 2)]
def raw(t, v): return struct.unpack('<I', struct.pack('<f', v))[0] if t == 'float' else int(v)
def dec(t, r):
    if t == 'float': return struct.unpack('<f', struct.pack('<I', r))[0]
    return r & {'bool': 0xFF, 'uint8': 0xFF, 'uint16': 0xFFFF}.get(t, 0xFFFFFFFF)
def rd(k):
    e = E[k]; st, _, v = request(0, e['id']); return (dec(e['type'], v) if st == 1 else f'status {st}')
st, _, _ = request(0, E['axis0.current_state']['id'])
print('axis state before:', rd('axis0.current_state'))
ok = True
for k, v in CHANGES:
    e = E[k]; st, _, _ = request(1, e['id'], raw(e['type'], v))
    back = rd(k)
    good = st == 1 and isinstance(back, (int, float)) and abs(back - v) < 1e-4
    ok &= good
    print(f'{k:45s} write {v:<6} status {st}  read back {back}  {"OK" if good else "MISMATCH"}')
if not ok: sys.exit('not saving: a write did not verify')
st, _, _ = request(1, E['save_configuration']['id'], 0)
print('save_configuration sent, status', st)
