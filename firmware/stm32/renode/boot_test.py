#!/usr/bin/env python3
"""Boots the real STM32 binary in Renode and talks to it over the emulated ESP32 link (USART3).

No sensors or servos exist in the emulator, so the correct behaviour is: boot, run all tasks, report telemetry,
answer commands, refuse to stand, and keep the actuators off. RENODE=/path/to/renode python renode/boot_test.py"""
import ctypes as C, os, socket, struct, subprocess, sys, time
from pathlib import Path
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parents[2] / "python"))
from xivix.core import STATES, build
L = build(); L.xv_link_encode.restype = C.c_size_t; L.xv_link_feed.restype = C.c_bool
class Msg(C.Structure): _fields_ = [("type", C.c_uint8), ("seq", C.c_uint8), ("data", C.POINTER(C.c_uint8)), ("len", C.c_uint16)]
elf = HERE.parent / "build/mini/xivix.elf"; port = 34567
cmds = f"$elf=@{elf}; i @{HERE}/xivix.resc; emulation CreateServerSocketTerminal {port} \"link\" false; connector Connect sysbus.usart3 link; logLevel 3; start"
p = subprocess.Popen([os.environ.get("RENODE", "renode"), "--disable-xwt", "--plain", "-P", "0", "-e", cmds], cwd=HERE.parent, stdin=subprocess.PIPE, stdout=open("/tmp/renode.log", "w"), stderr=subprocess.STDOUT)
def enc(t, seq, d): o = (C.c_uint8*260)(); return bytes(o[:L.xv_link_encode(o, 260, t, seq, d, len(d))])
try:
    for _ in range(120):
        try: s = socket.create_connection(("127.0.0.1", port), 1); break
        except OSError: time.sleep(.5)
    else: sys.exit("Renode did not start: " + open("/tmp/renode.log").read()[-1500:])
    s.settimeout(1); rx = (C.c_uint8*300)(); m = Msg(); tel, acks, ver, t0, sent = [], {}, None, time.time(), 0
    while time.time() - t0 < 45 and not (len(tel) > 40 and len(acks) >= 2 and ver):
        if len(tel) > 5 and sent < 3: s.sendall([enc(6, 1, b""), enc(2, 2, struct.pack("<Bfff", 1, 0, 0, 0)), enc(2, 3, struct.pack("<Bfff", 4, 0, 0, 0))][sent]); sent += 1; time.sleep(.2)
        try: d = s.recv(4096)
        except TimeoutError: continue
        for b in d:
            if L.xv_link_feed(rx, b, C.byref(m)):
                x = bytes(m.data[:m.len])
                if m.type == 1: tel.append((struct.unpack_from("<IBBI", x), m.seq))
                if m.type == 3: acks[x[0]] = x[1]
                if m.type == 6: ver = x.rstrip(b"\0").decode()
    (a, st, _, f0), (b, st2, _, faults) = tel[0][0], tel[-1][0]; rate = (len(tel)-1)/((b-a)/1000); gaps = sum((y[1]-x[1]) % 256 not in (1, 2, 3) for x, y in zip(tel, tel[1:]))
    print(f"telemetry {len(tel)} frames, {rate:.1f} Hz, lost frames {gaps}, state {STATES[st2]}, faults {faults:#x}, version {ver}, acks {acks}")
    ok = 19 < rate < 21 and gaps == 0 and STATES[st2] == "fault" and faults & 16 and ver == "1.0.0" and acks == {2: 0, 3: 1}
    print("PASS" if ok else "FAIL"); sys.exit(not ok)
finally: p.terminate()
