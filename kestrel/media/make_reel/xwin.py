"""Move/resize an X window on display :1 by id: xwin.py WID X Y W H."""
import ctypes
import sys

x11 = ctypes.cdll.LoadLibrary("libX11.so.6")
x11.XOpenDisplay.restype = ctypes.c_void_p
x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
x11.XMoveResizeWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int,
                                  ctypes.c_uint, ctypes.c_uint]
x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
x11.XFlush.argtypes = [ctypes.c_void_p]
x11.XCloseDisplay.argtypes = [ctypes.c_void_p]

wid, x, y, w, h = int(sys.argv[1], 0), *map(int, sys.argv[2:6])
d = x11.XOpenDisplay(b":1")
if not d:
    sys.exit("cannot open :1")
x11.XMoveResizeWindow(d, wid, x, y, w, h)
x11.XRaiseWindow(d, wid)
x11.XFlush(d)
x11.XCloseDisplay(d)
