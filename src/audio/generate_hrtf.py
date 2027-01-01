"""Generate kemar.inc with libmysofa (Debian MIT KEMAR normal pinna)."""
import ctypes as c
import math

lib = c.CDLL('libmysofa.so.1')
lib.mysofa_open.restype = c.c_void_p
n, error = c.c_int(), c.c_int()
handle = c.c_void_p(lib.mysofa_open(b'/usr/share/libmysofa/MIT_KEMAR_normal_pinna.sofa',
                                  c.c_float(48000), c.byref(n), c.byref(error)))
assert handle.value, error.value
print('// MIT KEMAR, Bill Gardner and Keith Martin, Copyright 1994 MIT Media Laboratory.')
print('static constexpr short kLeft[5][24][96] = {')
for elevation in (-40, -20, 0, 20, 40):
    print('{')
    for azimuth in range(0, 360, 15):
        a, e = map(math.radians, (azimuth, elevation))
        xyz = [math.cos(a)*math.cos(e), math.sin(a)*math.cos(e), math.sin(e)]
        l, r = (c.c_float*n.value)(), (c.c_float*n.value)()
        dl, dr = c.c_float(), c.c_float()
        lib.mysofa_getfilter_float(handle, *map(c.c_float, xyz), l, r, c.byref(dl), c.byref(dr))
        assert dl.value == dr.value == 0
        taps = [round(x*16384) for x in l[:96]]
        assert max(map(abs,taps)) < 32768
        print('{'+','.join(map(str,taps))+'},')
    print('},')
print('};')
lib.mysofa_close(handle)
