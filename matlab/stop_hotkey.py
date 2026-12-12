"""Global stop key for pendulum_panel.m.

Registers one key system-wide with Windows (RegisterHotKey) and, when it is
pressed, sends SET_MODE SAFE_STOP to the STM32 three times over UDP. It does not
need the panel window to have focus and does not go through MATLAB, so it still
works while MATLAB is busy or hung. The panel starts it and stops it; it also
exits on its own when the MATLAB process ends.

  pythonw stop_hotkey.py <stm32_ip> <local_ip> <key> <matlab_pid>

Status on 127.0.0.1:5009: 'PING' -> 'PONG <key>' and 'QUIT'. Each stop sent is
reported as 'FIRED' to 127.0.0.1:5010 so the panel can log it. Standard library only.
"""
import ctypes, ctypes.wintypes as wt, socket, struct, sys, threading

stm32, local, key, parent = sys.argv[1], sys.argv[2], sys.argv[3].upper(), int(sys.argv[4])   # not F12: Windows reserves it for the debugger
VK = {'F12': 0x7B, 'F11': 0x7A, 'F10': 0x79, 'F9': 0x78, 'PAUSE': 0x13, 'SCROLL': 0x91}
WM_HOTKEY, WM_QUIT, MOD_NOREPEAT, SYNCHRONIZE = 0x0312, 0x0012, 0x4000, 0x00100000
user32, kernel32 = ctypes.windll.user32, ctypes.windll.kernel32
main_tid = kernel32.GetCurrentThreadId()

tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    tx.bind((local, 0))
except OSError:
    pass                                  # fall back to OS routing
STOP = struct.pack('<IB3xB', 0x44434D50, 1, 3)   # 'PCMD', SET_MODE, SAFE_STOP

status = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
status.bind(('127.0.0.1', 5009))

def quit_loop():
    user32.PostThreadMessageW(main_tid, WM_QUIT, 0, 0)

def serve_status():
    while True:
        try:
            d, a = status.recvfrom(64)
        except OSError:
            return
        if d.startswith(b'PING'):
            status.sendto(b'PONG ' + key.encode(), a)
        elif d.startswith(b'QUIT'):
            quit_loop(); return

def watch_parent():
    h = kernel32.OpenProcess(SYNCHRONIZE, False, parent)
    if h:
        kernel32.WaitForSingleObject(h, 0xFFFFFFFF)
    quit_loop()

if not user32.RegisterHotKey(None, 1, MOD_NOREPEAT, VK.get(key, 0x78)):
    status.sendto(b'FAILED ' + key.encode(), ('127.0.0.1', 5010))   # key taken by another program
    sys.exit(1)
threading.Thread(target=serve_status, daemon=True).start()
threading.Thread(target=watch_parent, daemon=True).start()

msg = wt.MSG()
while user32.GetMessageW(ctypes.byref(msg), None, 0, 0) > 0:
    if msg.message == WM_HOTKEY:
        for _ in range(3):
            tx.sendto(STOP, (stm32, 5005))
        status.sendto(b'FIRED', ('127.0.0.1', 5010))
user32.UnregisterHotKey(None, 1)
