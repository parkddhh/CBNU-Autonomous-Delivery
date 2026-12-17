"""Request normal Tk window closure for a newly opened test map."""
import ctypes as c
import re, subprocess, sys

def windows():
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    return set(re.findall(r'(0x[0-9a-f]+) "Chungbuk Campus - .*GPS & Destination": \("tk" "Tk"\)',tree))
if len(sys.argv)==1:
    print(*windows())
    sys.exit()
new=windows()-set(sys.argv[2:])
if len(new)!=1:
    sys.exit(1)
w=int(new.pop(),16)
x=c.CDLL('libX11.so.6')
x.XOpenDisplay.restype=c.c_void_p
d=c.c_void_p(x.XOpenDisplay(None))
class Event(c.Structure):
    _fields_=[('kind',c.c_int),('serial',c.c_ulong),('send',c.c_int),('display',c.c_void_p),
              ('window',c.c_ulong),('atom',c.c_ulong),('format',c.c_int),('data',c.c_long*24)]
event=Event(33,0,1,d,w,x.XInternAtom(d,b'WM_PROTOCOLS',0),32)
event.data[0]=x.XInternAtom(d,b'WM_DELETE_WINDOW',0)
x.XSendEvent(d,w,0,0,c.byref(event))
x.XSync(d,0)
