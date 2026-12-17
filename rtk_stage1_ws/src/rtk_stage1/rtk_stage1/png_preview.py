"""Minimal dependency-free PNG scatter preview for alignment diagnostics."""
import math
import struct
import zlib


def _png_chunk(tag, data):
    return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)


def write_scatter_png(path, series, width=640, height=480, title_points=None):
    """series: list of dict(points=[(x,y,z)...], color=(r,g,b)). XY projection fit."""
    img = bytearray([255] * (width * height * 3))
    all_xy = []
    for item in series:
        for p in item.get('points', []):
            if all(math.isfinite(float(v)) for v in p):
                all_xy.append((float(p[0]), float(p[1])))
    if not all_xy:
        all_xy = [(0.0, 0.0), (1.0, 1.0)]
    xs = [p[0] for p in all_xy]
    ys = [p[1] for p in all_xy]
    minx, maxx = min(xs), max(xs)
    miny, maxy = min(ys), max(ys)
    pad = 20
    spanx = max(1e-6, maxx - minx)
    spany = max(1e-6, maxy - miny)
    scale = min((width - 2 * pad) / spanx, (height - 2 * pad) / spany)
    def to_px(x, y):
        px = int(pad + (x - minx) * scale + ((width - 2 * pad) - spanx * scale) / 2)
        py = int(height - pad - (y - miny) * scale - ((height - 2 * pad) - spany * scale) / 2)
        return px, py
    def plot_dot(px, py, color, radius=1):
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                x, y = px + dx, py + dy
                if 1 <= x < width - 1 and 1 <= y < height - 1:
                    idx = (y * width + x) * 3
                    img[idx:idx + 3] = bytes(color)
    for item in series:
        color = tuple(item.get('color', (0, 0, 0)))
        for p in item.get('points', []):
            if all(math.isfinite(float(v)) for v in p):
                px, py = to_px(float(p[0]), float(p[1]))
                plot_dot(px, py, color, 1)
    raw = bytearray()
    for y in range(height):
        raw.append(0)
        raw.extend(img[y * width * 3:(y + 1) * width * 3])
    png = b'\x89PNG\r\n\x1a\n'
    png += _png_chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
    png += _png_chunk(b'IDAT', zlib.compress(bytes(raw), 6))
    png += _png_chunk(b'IEND', b'')
    with open(path, 'wb') as stream:
        stream.write(png)
    return path
