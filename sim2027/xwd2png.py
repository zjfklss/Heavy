"""Convert an XWD (xwd -id/-root) dump to PNG without ImageMagick."""
import struct, sys
import numpy as np
from PIL import Image

def load(path):
    data = open(path, "rb").read()
    h = struct.unpack(">25I", data[:100])
    (hdr, ver, fmt, depth, w, hh, xoff, order, unit, bitorder, pad, bpp,
     bpl, vclass, rmask, gmask, bmask, bits_rgb, ncmap_entries, ncolors,
     ww, wh, wx, wy, bdr) = h
    off = hdr + ncolors * 12
    buf = np.frombuffer(data[off:off + bpl * hh], dtype=np.uint8).reshape(hh, bpl)
    return buf, (w, hh, bpp, bpl, order, rmask, gmask, bmask)

def to_rgb(buf, meta):
    w, hh, bpp, bpl, order, rmask, gmask, bmask = meta
    if bpp == 32:
        px = buf[:, : w * 4].reshape(hh, w, 4).astype(np.uint32)
        px = px.reshape(hh, w, 4)
        if order == 0:  # LSBFirst: bytes are B,G,R,A
            b, g, r = px[:, :, 0], px[:, :, 1], px[:, :, 2]
        else:
            r, g, b = px[:, :, 0], px[:, :, 1], px[:, :, 2]
    elif bpp == 24:
        px = buf[:, : w * 3].reshape(hh, w, 3)
        if order == 0:
            b, g, r = px[:, :, 0], px[:, :, 1], px[:, :, 2]
        else:
            r, g, b = px[:, :, 0], px[:, :, 1], px[:, :, 2]
    else:
        raise SystemExit(f"unsupported bpp {bpp}")
    return np.dstack([r, g, b]).astype(np.uint8)

if __name__ == "__main__":
    buf, meta = load(sys.argv[1])
    Image.fromarray(to_rgb(buf, meta)).save(sys.argv[2])
    print("wrote", sys.argv[2], meta[:2])
