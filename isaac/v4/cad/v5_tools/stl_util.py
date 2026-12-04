import numpy as np, struct
def read_stl(path):
    b = open(path, 'rb').read()
    n = struct.unpack('<I', b[80:84])[0]
    if len(b) == 84 + 50 * n:
        a = np.frombuffer(b, dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]), count=n, offset=84)
        return a['v'].astype(float)
    raise ValueError("ascii stl")
