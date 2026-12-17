"""Simulator X11 window damage events as a display refresh proxy."""
import ctypes as c
import subprocess, re, time

tree = subprocess.check_output(['xwininfo','-root','-tree'],text=True)
window = int(re.search(r'(0x\w+) "Simulator": \("Simulator.x86_64"',tree)[1],16)
x = c.CDLL('libX11.so.6')
d = c.CDLL('libXdamage.so.1')
x.XOpenDisplay.restype = c.c_void_p
display = c.c_void_p(x.XOpenDisplay(None))
assert display.value
base, err = c.c_int(), c.c_int()
assert d.XDamageQueryExtension(display,c.byref(base),c.byref(err))
d.XDamageCreate(display,window,0)
event = (c.c_long*24)()
while True:
    x.XNextEvent(display,event)
    if event[0] & 0xffffffff == base.value:
        print(time.monotonic_ns(),flush=True)
