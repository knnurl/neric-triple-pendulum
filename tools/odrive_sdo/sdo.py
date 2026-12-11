"""ODrive SDO over the STM32 bridge. sdo.py version | read <ep> [type] | write <ep> <value> <type>"""
import socket, struct, sys, time
STM, CMD_PORT, REPLY_PORT = '192.168.1.10', 5005, 5008
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(('192.168.1.5', REPLY_PORT)); rx.settimeout(0.5)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
_id = int(time.time()) & 0xFFFFFF
FMT = {'float': '<f', 'uint32': '<I', 'int32': '<i', 'bool': '<I', 'uint8': '<I', 'uint16': '<I', 'endpoint_ref': '<I'}
def request(op, ep=0, raw=0, tries=3):
    global _id
    for _ in range(tries):
        _id += 1
        tx.sendto(struct.pack('<IB3xBxHII', 0x44434D50, 0x0A, op, ep, raw, _id), (STM, CMD_PORT))
        t0 = time.time()
        while time.time() - t0 < 0.5:
            try: d, _ = rx.recvfrom(64)
            except socket.timeout: break
            magic, rid, val, rep, st = struct.unpack('<IIIHBx', d[:16])
            if magic == 0x524F4453 and rid == _id: return st, rep, val
    return None, None, None
def read(ep, typ='float'):
    st, rep, val = request(0, ep)
    if st != 1: return None
    return struct.unpack(FMT.get(typ, '<I'), struct.pack('<I', val))[0]
if __name__ == '__main__':
    if sys.argv[1] == 'version':
        st, rep, val = request(2)
        b = struct.pack('<I', val) if val is not None else b''
        print('status', st, 'hw', (rep >> 8, rep & 0xFF) if rep is not None else None, 'fw', tuple(b))
    elif sys.argv[1] == 'read':
        print(read(int(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else 'float'))
