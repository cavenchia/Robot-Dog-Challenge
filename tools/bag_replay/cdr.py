"""Minimal ROS 2 CDR decoding for the few message types the replay needs (no ROS install)."""

import sqlite3
import struct


class Reader:
    def __init__(self, buf):
        self.b = buf
        self.o = 4                       # skip the encapsulation header

    def align(self, n):
        self.o += (-(self.o - 4)) % n

    def u8(self):
        v = self.b[self.o]
        self.o += 1
        return v

    def u32(self):
        self.align(4)
        v = struct.unpack_from('<I', self.b, self.o)[0]
        self.o += 4
        return v

    def i32(self):
        self.align(4)
        v = struct.unpack_from('<i', self.b, self.o)[0]
        self.o += 4
        return v

    def f64(self, n):
        self.align(8)
        v = struct.unpack_from('<%dd' % n, self.b, self.o)
        self.o += 8 * n
        return v

    def string(self):
        n = self.u32()
        v = bytes(self.b[self.o:self.o + n - 1]).decode()
        self.o += n
        return v

    def header(self):
        sec = self.i32()
        nsec = self.u32()
        return sec + nsec * 1e-9, self.string()

    def blob(self):
        n = self.u32()
        v = self.b[self.o:self.o + n]
        self.o += n
        return v


def tf_message(buf):
    """[(stamp, parent, child, (tx, ty, tz), (qx, qy, qz, qw))]"""
    r = Reader(buf)
    out = []
    for _ in range(r.u32()):
        t, parent = r.header()
        child = r.string()
        out.append((t, parent, child, r.f64(3), r.f64(4)))
    return out


def imu(buf):
    """(stamp, frame, orientation (x, y, z, w), linear_acceleration (3,))"""
    r = Reader(buf)
    t, frame = r.header()
    q = r.f64(4)
    r.f64(9)
    r.f64(3)
    r.f64(9)
    return t, frame, q, r.f64(3)


def image(buf):
    """(stamp, frame, height, width, encoding, step, data)"""
    r = Reader(buf)
    t, frame = r.header()
    h, w = r.u32(), r.u32()
    enc = r.string()
    r.u8()
    step = r.u32()
    return t, frame, h, w, enc, step, r.blob()


def camera_info(buf):
    """(stamp, frame, height, width, K (9,))"""
    r = Reader(buf)
    t, frame = r.header()
    h, w = r.u32(), r.u32()
    r.string()
    n = r.u32()
    if n:
        r.f64(n)
    return t, frame, h, w, r.f64(9)


def point_cloud2(buf):
    """(stamp, frame, fields [(name, offset, datatype, count)], point_step, data)"""
    r = Reader(buf)
    t, frame = r.header()
    r.u32()
    r.u32()
    fields = []
    for _ in range(r.u32()):
        name = r.string()
        fields.append((name, r.u32(), r.u8(), r.u32()))
    r.u8()
    step = r.u32()
    r.u32()
    return t, frame, fields, step, r.blob()


def open_bag(db3):
    con = sqlite3.connect('file:%s?mode=ro' % db3, uri=True)
    topics = {name: i for i, name in con.execute('select id, name from topics')}
    return con, topics
