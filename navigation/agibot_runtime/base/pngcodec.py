"""PNG 编解码：把栅格涂成颜色、按行压缩成 PNG，以及把底图上下翻正。

纯函数，只吃 bytes / 数列，不碰 GDK，也不碰缓存。
"""
import struct
import zlib

PNG_MAGIC = b"\x89PNG\r\n\x1a\n"
# 空闲=米白，障碍=墨绿，未知=浅灰。网页底图与实时栅格共用这套配色。
COLORS = {0: bytes((248, 246, 241)), 100: bytes((36, 48, 42))}
UNKNOWN = bytes((214, 208, 198))


def _png_chunk(tag, data):
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)


def _png_rows(width, height, data, colors, unknown, occupancy):
    """按行刷色。右是 +X，上是 +Y：图片行从下往上取。"""
    rows = []
    for y in range(height - 1, -1, -1):
        row = bytearray(b"\x00")
        base = y * width
        for x in range(width):
            value = data[base + x]
            if occupancy and value == 255:
                value = -1
            row += colors.get(value, unknown)
        rows.append(row)
    return rows


def _png_encode(width, height, rows, level=1):
    raw = b"".join(rows)
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        PNG_MAGIC
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", zlib.compress(raw, level))
        + _png_chunk(b"IEND", b"")
    )


def _occupancy_png(grid):
    """实时栅格（0 空闲 / 100 障碍 / 255 未知）→ PNG。"""
    info = grid.info
    width, height = int(info.width), int(info.height)
    raw = grid.data
    data = list(raw) if not isinstance(raw, (bytes, bytearray)) else list(raw)
    if width <= 0 or height <= 0 or len(data) < width * height:
        raise RuntimeError("空栅格")
    rows = _png_rows(width, height, data, COLORS, UNKNOWN, True)
    return _png_encode(width, height, rows, 1)


def _png_size(blob):
    if len(blob) < 24 or blob[:8] != PNG_MAGIC:
        raise RuntimeError("不是 PNG")
    return struct.unpack(">II", blob[16:24])


def _paeth(left, up, corner):
    estimate = left + up - corner
    nearest = min((abs(estimate - left), left), (abs(estimate - up), up), (abs(estimate - corner), corner))
    return nearest[1]


def _png_pixels(blob):
    """解回 (width, height, channels, rows)。只处理 8bit 彩色/带 alpha。"""
    if blob[:8] != PNG_MAGIC:
        raise RuntimeError("不是 PNG")
    pos = 8
    width = height = color = 0
    data = b""
    while pos + 8 <= len(blob):
        size, tag = struct.unpack(">I4s", blob[pos:pos + 8])
        chunk = blob[pos + 8:pos + 8 + size]
        pos += 12 + size
        if tag == b"IHDR":
            width, height, depth, color = struct.unpack(">IIBB", chunk[:10])
            if depth != 8 or color not in (2, 6):
                raise RuntimeError("只处理彩色图")
        elif tag == b"IDAT":
            data += chunk
        elif tag == b"IEND":
            break
    channels = 3 if color == 2 else 4
    raw = zlib.decompress(data)
    stride = width * channels
    rows = []
    index = 0
    previous = bytearray(stride)
    for _ in range(height):
        kind = raw[index]
        index += 1
        row = bytearray(raw[index:index + stride])
        index += stride
        for i, value in enumerate(row):
            left = row[i - channels] if i >= channels else 0
            up = previous[i]
            corner = previous[i - channels] if i >= channels else 0
            if kind == 1:
                value = (value + left) & 255
            elif kind == 2:
                value = (value + up) & 255
            elif kind == 3:
                value = (value + ((left + up) // 2)) & 255
            elif kind == 4:
                value = (value + _paeth(left, up, corner)) & 255
            row[i] = value
        previous = row
        rows.append(bytes(row))
    return width, height, channels, rows


def _flip_png_y(blob):
    """彩色图和栅格原序是反的。翻一次，才和平板上按原序画的图一致。"""
    width, height, channels, rows = _png_pixels(blob)
    out = []
    for src in reversed(rows):
        row = bytearray(b"\x00")
        row += src
        out.append(bytes(row))
    color = 2 if channels == 3 else 6
    ihdr = struct.pack(">IIBBBBB", width, height, 8, color, 0, 0, 0)
    return (
        PNG_MAGIC
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", zlib.compress(b"".join(out), 1))
        + _png_chunk(b"IEND", b"")
    )
