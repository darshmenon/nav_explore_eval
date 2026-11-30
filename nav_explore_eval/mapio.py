"""Occupancy grids as numpy arrays: -1 unknown, 0 free, 100 occupied (OccupancyGrid semantics)."""
import os
from dataclasses import dataclass

import numpy as np


@dataclass
class Grid:
    data: np.ndarray       # (h, w) int8, row 0 = lowest y
    resolution: float
    ox: float              # world x of cell (0,0) corner
    oy: float

    @property
    def shape(self):
        return self.data.shape


def from_msg(msg):
    i = msg.info
    d = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)
    return Grid(d, float(i.resolution), float(i.origin.position.x), float(i.origin.position.y))


def _read_pgm(path):
    with open(path, 'rb') as f:
        raw = f.read()
    toks, pos = [], 0
    while len(toks) < 4:                       # magic, w, h, maxval
        while pos < len(raw) and raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            nl = raw.find(b'\n', pos)
            pos = len(raw) if nl < 0 else nl + 1
            continue
        end = pos
        while end < len(raw) and not raw[end:end + 1].isspace():
            end += 1
        if end == pos:
            raise ValueError(f'{path}: truncated PGM header')
        toks.append(raw[pos:end])
        pos = end
    magic = toks[0]
    try:
        w, h, mx = int(toks[1]), int(toks[2]), int(toks[3])
    except ValueError:
        raise ValueError(f'{path}: bad PGM header {toks[1:]}') from None
    if w < 1 or h < 1 or not 0 < mx < 65536:
        raise ValueError(f'{path}: bad PGM size {w}x{h} or maxval {mx}')
    if magic == b'P5':
        dt = np.dtype('u1') if mx < 256 else np.dtype('>u2')
        n = w * h * dt.itemsize
        if len(raw) - (pos + 1) < n:
            raise ValueError(f'{path}: PGM pixel data is shorter than {w}x{h}')
        pix = np.frombuffer(raw[pos + 1:pos + 1 + n], dtype=dt)
    elif magic == b'P2':
        try:
            pix = np.array(raw[pos:].split(), dtype=np.uint32)[:w * h]
        except ValueError:
            raise ValueError(f'{path}: PGM pixel data is not numeric') from None
        if len(pix) < w * h:
            raise ValueError(f'{path}: PGM pixel data is shorter than {w}x{h}')
    else:
        raise ValueError(f'{path}: only PGM (P2/P5) maps supported')
    return pix.reshape(h, w).astype(float) / mx


def load_yaml_map(yaml_path):
    import yaml
    with open(yaml_path) as f:
        y = yaml.safe_load(f)
    if not isinstance(y, dict):
        raise ValueError(f'{yaml_path}: not a map YAML (expected image, resolution and origin)')
    missing = [k for k in ('image', 'resolution', 'origin') if k not in y]
    if missing:
        raise ValueError(f'{yaml_path}: map YAML lacks {", ".join(missing)}')
    try:
        res, org = float(y['resolution']), [float(y['origin'][0]), float(y['origin'][1])]
    except (TypeError, ValueError, IndexError):
        raise ValueError(f'{yaml_path}: bad resolution or origin') from None
    if not res > 0:
        raise ValueError(f'{yaml_path}: resolution must be positive, got {res}')
    img = y['image']
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img)
    v = _read_pgm(img)
    p = v if y.get('negate', 0) else 1.0 - v           # occupancy probability
    occ_t, free_t = y.get('occupied_thresh', 0.65), y.get('free_thresh', 0.196)
    g = np.full(p.shape, -1, dtype=np.int8)
    g[p > occ_t] = 100
    g[p < free_t] = 0
    # Nav2's map_saver writes unknown as grey 205 (p = 0.196), which a free_thresh of 0.25 would read as FREE
    # and inflate coverage. Trinary maps keep unknown as unknown.
    if str(y.get('mode', 'trinary')) == 'trinary':
        g[np.abs(v - 205.0 / 255.0) < 0.005] = -1
    g = g[::-1].copy()                                  # image row 0 is top
    return Grid(g, res, org[0], org[1])
