# SPDX-License-Identifier: BSD-3-Clause
"""Host tests of the TX manager's ATX mode (HT TX A-MPDUs: wifi_mac/wmac_atx.c + wmac_txm.c + wmac_txphy.c, the firmware
sources compiled for the host with test/atx_shim.c; la9310-wifi docs/AMPDU_TX.md). The VSPA side (a station image built
with make STA_ATX=1) is modelled from its contract: one TX command per new SEQ (word 31; the PSDU job from TXC words
8 / 9 / 27 / 28), the answer in its status block (word 12 = result | SEQ << 8, 15 = level, 1 st_head + 1, 0 = the
answer's record index), the answer's record (16 words: word 3 the status, FCS ok 0x100; words 8..15 the PSDU's first
32 octets). The A-MPDU framing reference is written out here (and = la9310-wifi tools/m4ld/atx_model.py, checked when
LA9310_WIFI points at that tree).

    python3 -m pytest -q Demo/CORTEX_M4_NXP_LA9310_GCC/wifi_mac/test/test_wmac_atx.py
"""
import ctypes as C
import os
import shutil
import struct
import subprocess
import sys
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
WM = os.path.dirname(HERE)
BUILD = os.path.join(HERE, "build")
TXC, SB = 0x68 // 4, 0x100 // 4
RQ_MAGIC = 0x51545834
TF_NEED_ACK, TF_DSSS, TF_CCA, TF_HT, TF_AGG = 1, 2, 4, 16, 32
ACK, NOACK, CCA_TO, DROPPED = 1, 2, 3, 4
WJ_DESC = 0x40000
OWN = bytes.fromhex("029c310af101")
AP = bytes.fromhex("c8f09ea69761")
OWN0, OWN1 = struct.unpack("<IH", OWN)
ASM = (0x10000, 0x13000)
SLOT0, SLOTB = 0x1000, 0x800                 # MPDU slot k at SLOT0 + k * SLOTB (+ 64: the PSDU)
GAIN = (0x11, 0x22, 0x33)
BARG = (0x44, 0x55, 0x66)
NDBPS = (26, 52, 78, 104, 156, 208, 234, 260)
C_AMPDUS, C_MPDUS, C_BA_OK, C_BA_NONE, C_BARS, C_BAR_OK, C_RETRY, C_DROP, C_BA_BAD, C_WAITS = range(10)


# ---------------------------------------------------------------------------------------------- the reference framing
def crc8(v16):
    c = 0xFF
    for i in range(16):
        fb = ((v16 >> i) & 1) ^ (c >> 7)
        c = ((c << 1) & 0xFF) ^ (0x07 if fb else 0)
    c ^= 0xFF
    return sum(((c >> (7 - i)) & 1) << i for i in range(8))


def delim(ln):
    v = (ln & 0xFFF) << 4
    return bytes([v & 255, v >> 8, crc8(v), 0x4E])


def fcs(b):
    return struct.pack("<I", zlib.crc32(b) & 0xFFFFFFFF)


def mpdu(sn, tid=0, n=100, retry=False, seed=1):
    fc = 0x0188 | (0x0800 if retry else 0)
    b = struct.pack("<HH", fc, 44) + AP + OWN + AP + struct.pack("<HH", sn << 4, tid) + \
        bytes((7 * k + 3 * sn + seed) & 255 for k in range(n))
    return b


def ampdu_ref(mpdus):
    """MPDUs WITH FCS -> the M4's A-MPDU PSDU (null delimiters to 32-octet aligned MPDUs, pad 0)"""
    out = b""
    for i, mm in enumerate(mpdus):
        b = (len(out) + 4 + 31) & ~31
        out += delim(0) * ((b - 4 - len(out)) // 4) + delim(len(mm)) + mm
        if i + 1 < len(mpdus):
            out += bytes(-len(mm) % 4)
    return out


def walk(psdu):
    """-> [(offset of the MPDU, MPDU)]"""
    out, i = [], 0
    while i + 4 <= len(psdu):
        assert psdu[i + 3] == 0x4E and psdu[i + 2] == crc8(psdu[i] | psdu[i + 1] << 8), "bad delimiter at %d" % i
        ln = (psdu[i] | psdu[i + 1] << 8) >> 4
        if ln == 0:
            i += 4
            continue
        out.append((i + 4, psdu[i + 4:i + 4 + ln]))
        i += 4 + ln + (-ln % 4)
    return out


def ba_psdu(tid, ssn, bitmap, ra=OWN, ta=AP):
    b = struct.pack("<HH", 0x0094, 0) + ra + ta + struct.pack("<HH", tid << 12 | 5, ssn << 4) + bitmap.to_bytes(8, "little")
    return b + fcs(b)


def bar_psdu(tid, ssn):
    b = struct.pack("<HH", 0x0084, 0) + AP + OWN + struct.pack("<HH", tid << 12 | 4, ssn << 4)
    return b + fcs(b)


# ---------------------------------------------------------------------------------------------- the harness
@pytest.fixture()
def h():
    os.makedirs(BUILD, exist_ok=True)
    so = os.path.join(BUILD, "libwmatx.so")
    cc = os.environ.get("CC", "cc")
    if not shutil.which(cc):
        pytest.skip("no host C compiler")
    subprocess.run([cc, "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", "-I", WM,
                    os.path.join(HERE, "atx_shim.c"), os.path.join(WM, "wmac_txm.c"), os.path.join(WM, "wmac_atx.c"),
                    os.path.join(WM, "wmac_txphy.c"), "-o", so], check=True)
    L = C.CDLL(so)
    for f in ("h_ring", "h_win", "h_stat", "h_ba", "h_rec", "h_rec_ok", "h_t"):
        getattr(L, f).restype = C.POINTER(C.c_uint32)
    for f in ("h_step", "h_crc", "h_retry_fcs", "h_delim", "h_ht", "h_ofdm", "h_cnt", "h_tail", "h_stat_head", "h_busy",
              "h_copies"):
        getattr(L, f).restype = C.c_uint32
    L.h_crc.argtypes = [C.c_char_p, C.c_uint32]
    L.h_ht.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32, C.c_uint32, C.POINTER(C.c_uint32)]
    L.h_ofdm.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32, C.POINTER(C.c_uint32)]
    for f, n in (("h_ring", 32 * 16), ("h_win", 0x8000), ("h_stat", 32 * 4), ("h_ba", 20), ("h_rec", 64 * 16),
                 ("h_rec_ok", 64)):
        p = getattr(L, f)()
        for i in range(n):
            p[i] = 0
    L.h_init(0xACE1, OWN0, OWN1, 31)
    return L


class Rig:
    """the host (ring, MPDU slots, sessions) and the VSPA (TX commands, answers, records)"""

    def __init__(self, h):
        self.h, self.head, self.taken, self.cmds, self.rec_k, self.frames = h, 0, 0, [], 0, {}
        self.win = h.h_win()
        ba = h.h_ba()
        for i in range(3):
            ba[16 + i] = BARG[i]

    def wbytes(self, off, b):
        b = b + bytes(-len(b) % 4)
        for i in range(0, len(b), 4):
            self.win[(off + i) // 4] = struct.unpack_from("<I", b, i)[0]

    def rbytes(self, off, n):
        return b"".join(struct.pack("<I", self.win[(off + i) // 4]) for i in range(0, n + 3, 4))[:n]

    def session(self, tid, ssn, buf=64, max_len=65535, max_sub=0, on=1):
        ba = self.h.h_ba()
        ba[2 * tid] = on | buf << 8 | ssn << 16
        ba[2 * tid + 1] = max_len | max_sub << 24
        ba[19] += 1

    def post(self, m, agg=True, mcs=5, tid=0, rlim=4, flags=None, rate=None, cookie=None):
        """an MPDU (without FCS) into the next slot + ring entry"""
        k = self.head & 31
        off = SLOT0 + SLOTB * k + 64
        mm = m + fcs(m)
        self.wbytes(off, mm + bytes(36))
        sn = struct.unpack_from("<H", m, 22)[0] >> 4
        fl = flags if flags is not None else (TF_NEED_ACK | TF_CCA | TF_HT | (TF_AGG if agg else 0))
        w = [RQ_MAGIC, fl, mcs if rate is None else rate, len(mm), off, 0, rlim, 15 | 1023 << 16, 0x5D,
             cookie if cookie is not None else 0xC000 + self.head] + list(GAIN) + \
            [struct.unpack_from("<I", m, 0)[0], struct.unpack("<I", fcs(m))[0], sn | tid << 12]
        r = self.h.h_ring()
        for i in range(16):
            r[16 * k + i] = w[i]
        self.frames[self.head] = mm
        self.head += 1
        return mm

    def step(self):
        return self.h.h_step(self.head)

    def take(self):
        """the TX command just written: (cmd words, the PSDU it points at)"""
        seq = self.win[TXC + 31]
        assert seq and seq != self.taken, "no new TX command"
        self.taken = seq
        cmd = [self.win[TXC + i] for i in range(32)]
        self.cmds.append(cmd)
        return cmd

    def psdu(self, cmd, ln=None):
        """the PSDU of a TX command (its length from the parameter block: 8 LENGTH + 22 = N_SYM N_DBPS - N_PAD)"""
        if ln is None:
            nd, npad, nsym = cmd[17] & 0xFFFF, cmd[18] & 0xFFFF, cmd[18] >> 16
            ln = (nsym * nd - npad - 22) // 8
        return self.rbytes(cmd[8] + 32, ln)

    def sns(self, cmd):
        return [struct.unpack_from("<H", m, 22)[0] >> 4 for _, m in walk(self.psdu(cmd))]

    def answer(self, res, ba=None, level=0x3F000000):
        """the attempt's answer; ba: the answer's PSDU (32 octets) -> the record the status names"""
        k = self.rec_k
        if ba is not None:
            rec = [0] * 16
            rec[3] = 0x100
            for i in range(8):
                rec[8 + i] = struct.unpack_from("<I", ba + bytes(32), 4 * i)[0]
            rr = self.h.h_rec()
            for i in range(16):
                rr[16 * (k & 63) + i] = rec[i]
            self.h.h_rec_ok()[k & 63] = 1
            self.rec_k += 1
        self.win[SB + 0] = k
        self.win[SB + 2] = self.rec_k
        self.win[SB + 12] = res | self.taken << 8
        self.win[SB + 15] = level
        self.win[SB + 1] += 1
        return self.step()

    def statuses(self):
        s = self.h.h_stat()
        return [tuple(s[4 * (i & 31) + j] for j in range(4)) for i in range(self.h.h_stat_head())]


def expect_ht(h, cmd, mcs, ln, agg=1):
    b = (C.c_uint32 * 12)()
    assert h.h_ht(mcs, ln, 0x5D, agg, b)
    assert cmd[16:27] == list(b)[:11]
    assert cmd[2] == TF_NEED_ACK | TF_CCA                      # (the VSPA's flags: OFDM, need-ACK, CCA)
    nb = (32 + ln + 36 + 7) & ~7
    assert cmd[9] == min(nb, 1088) | WJ_DESC
    assert cmd[27] == (nb - 1024 if nb > 1024 else 0) and cmd[28] == cmd[8] + 1024


# ---------------------------------------------------------------------------------------------- tests
def test_crc_delim_retry_fcs(h):
    for n in (1, 7, 24, 100, 1500):
        b = bytes((31 * i + 7) & 255 for i in range(n))
        assert h.h_crc(b, n) == zlib.crc32(b)
    for ln in (0, 1, 4, 100, 1538, 4095):
        assert struct.pack("<I", h.h_delim(ln)) == delim(ln)
    for n in (10, 40, 333, 1500):
        m = mpdu(7, n=n)
        r = bytes([m[0], m[1] | 8]) + m[2:]
        assert h.h_retry_fcs(len(m) + 4) == zlib.crc32(m) ^ zlib.crc32(r)


def test_atx_model_is_this_framing():
    root = os.environ.get("LA9310_WIFI")
    if not root or not os.path.exists(os.path.join(root, "tools", "m4ld", "atx_model.py")):
        pytest.skip("set LA9310_WIFI to the la9310-wifi tree (tools/m4ld/atx_model.py)")
    sys.path.insert(0, os.path.join(root, "tools", "m4ld"))
    import atx_model as A
    ms = [mpdu(100 + i, n=50 + 13 * i) for i in range(5)]
    assert A.ampdu(ms)[0] == ampdu_ref([m + fcs(m) for m in ms])
    assert A.bar_frame(AP, OWN, 0, 100) == bar_psdu(0, 100)
    assert A.ba_frame(OWN, AP, 3, 77, 0x5) == ba_psdu(3, 77, 0x5)


@pytest.mark.parametrize("mcs,n,size", [(4, 2, 1400), (5, 4, 1000), (6, 6, 1200), (7, 8, 1000), (7, 3, 60)])
def test_ampdu_framed_and_ba_acks_all(h, mcs, n, size):
    g = Rig(h)
    g.session(0, 500)
    ms = [g.post(mpdu(500 + i, n=size - 30 + 3 * i), mcs=mcs) for i in range(n)]
    assert g.step() == 1
    cmd = g.take()
    exp = ampdu_ref(ms)
    assert cmd[8] + 32 in (ASM[0] + 32, ASM[1] + 32)
    assert g.psdu(cmd, len(exp)) == exp
    assert [m for _, m in walk(exp)] == ms
    assert all((cmd[8] + 32 + o) % 32 == 0 for o, _ in walk(exp))      # every MPDU 32-octet aligned (its eDMA copy)
    assert g.rbytes(cmd[8] + 32 + len(exp) + (-len(exp) % 4), 36) == bytes(36)
    expect_ht(h, cmd, mcs, len(exp))
    assert cmd[12:15] == list(GAIN)
    g.answer(ACK, ba_psdu(0, 500, (1 << n) - 1))
    st = g.statuses()
    assert [e[0] for e in st] == [0xC000 + i for i in range(n)]
    assert [e[1] & 0xFFFF for e in st] == [ACK | 1 << 8] * n
    assert st[0][1] >> 16 == n | n << 8 and all(e[1] >> 16 == 0 for e in st[1:])   # the PPDU's counts on its first
    assert h.h_cnt(C_AMPDUS) == 1 and h.h_cnt(C_MPDUS) == n and h.h_cnt(C_BA_OK) == 1
    assert g.win[TXC + 27] == 0                                     # (the stream cleared once answered)


def test_ba_with_holes_retransmits_with_retry_bit(h):
    g = Rig(h)
    g.session(0, 1000)
    ms = [g.post(mpdu(1000 + i, n=300 + 10 * i), mcs=6) for i in range(5)]
    g.step()
    g.take()
    bm = 0b10101                                                    # 1001 and 1003 missing
    assert g.answer(ACK, ba_psdu(0, 1000, bm)) == 1
    st = g.statuses()
    assert [e[0] & 0xFF for e in st] == [0]                         # in order: 1000 done, 1001 holds the rest
    cmd = g.take()
    rt = []
    for i in (1, 3):
        m = ms[i][:-4]
        r = bytes([m[0], m[1] | 8]) + m[2:]
        rt.append(r + fcs(r))
    exp = ampdu_ref(rt)
    assert g.psdu(cmd, len(exp)) == exp                             # Retry bit, FCS corrected on the M4
    expect_ht(h, cmd, 6, len(exp))
    g.answer(ACK, ba_psdu(0, 1001, 0b101))
    st = g.statuses()
    assert [e[0] - 0xC000 for e in st] == [0, 1, 2, 3, 4]
    assert [(e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in st] == [(ACK, 1), (ACK, 2), (ACK, 1), (ACK, 2), (ACK, 1)]
    assert st[0][1] >> 16 == 5 | 3 << 8 and st[1][1] >> 16 == 2 | 2 << 8
    assert h.h_cnt(C_RETRY) == 2 and h.h_cnt(C_AMPDUS) == 2


def test_no_ba_bar_then_ba(h):
    g = Rig(h)
    g.session(2, 77)
    ms = [g.post(mpdu(77 + i, tid=2, n=200), tid=2, mcs=7) for i in range(3)]
    g.step()
    g.take()
    assert g.answer(NOACK) == 1                                     # no Block Ack: a BlockAckReq first
    cmd = g.take()
    assert g.psdu(cmd, 24) == bar_psdu(2, 77)
    assert cmd[12:15] == list(BARG) and cmd[2] == TF_NEED_ACK | TF_CCA
    b = (C.c_uint32 * 8)()
    assert h.h_ofdm(0x9, 24, 0x5D, b) and cmd[16:23] == list(b)[:7]
    g.answer(ACK, ba_psdu(2, 77, 0b011))                            # 77, 78 received; 79 not
    cmd = g.take()                                                  # 79 again, Retry bit
    m = ms[2][:-4]
    r = bytes([m[0], m[1] | 8]) + m[2:]
    assert g.psdu(cmd, len(ampdu_ref([r + fcs(r)]))) == ampdu_ref([r + fcs(r)])
    g.answer(ACK, ba_psdu(2, 79, 1))
    st = g.statuses()
    assert [(e[0] - 0xC000, e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in st] == [(0, ACK, 1), (1, ACK, 1), (2, ACK, 2)]
    assert h.h_cnt(C_BA_NONE) == 1 and h.h_cnt(C_BARS) == 1 and h.h_cnt(C_BAR_OK) == 1


def test_bar_unanswered_retries_then_ampdu_again(h):
    g = Rig(h)
    g.session(0, 10)
    for i in range(2):
        g.post(mpdu(10 + i, n=100), mcs=4)
    g.step()
    g.take()
    g.answer(NOACK)
    g.take()                                                        # BAR 1
    assert g.answer(NOACK) == 1
    cmd = g.take()                                                  # BAR 2 (WMAC_ATX_BAR_RLIM)
    assert g.psdu(cmd, 24) == bar_psdu(0, 10)
    g.answer(NOACK)
    cmd = g.take()                                                  # both MPDUs again in an A-MPDU, Retry bit
    assert g.sns(cmd) == [10, 11] and all(m[1] & 8 for _, m in walk(g.psdu(cmd)))
    g.answer(ACK, ba_psdu(0, 10, 3))
    st = g.statuses()
    assert [(e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in st] == [(ACK, 2), (ACK, 2)]


def test_given_up_mpdu_moves_the_window_with_a_bar(h):
    g = Rig(h)
    g.session(0, 200)
    g.post(mpdu(200, n=80), mcs=5, rlim=2)
    g.post(mpdu(201, n=80), mcs=5, rlim=2)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 200, 0b10))                            # 200 missing (try 1)
    g.take()
    g.answer(ACK, ba_psdu(0, 200, 0b00))                            # 200 missing again: given up
    cmd = g.take()                                                  # the BAR: SSN past it (201 is done: 202)
    assert g.psdu(cmd, 24) == bar_psdu(0, 202)
    g.answer(ACK, ba_psdu(0, 202, 0))
    st = g.statuses()
    assert [(e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in st] == [(NOACK, 2), (ACK, 1)]
    assert h.h_cnt(C_DROP) == 1


def test_window_and_limits(h):
    g = Rig(h)
    g.session(0, 4000, buf=4)                                       # a 4-MPDU window across the SN wrap
    for i in range(6):
        g.post(mpdu((4000 + i) & 0xFFF, n=60), mcs=5)
    g.step()
    cmd = g.take()
    assert g.sns(cmd) == [4000, 4001, 4002, 4003]
    g.answer(ACK, ba_psdu(0, 4000, 0xF))
    cmd = g.take()
    assert g.sns(cmd) == [4004, 4005]
    g.answer(ACK, ba_psdu(0, 4004, 3))
    assert len(g.statuses()) == 6
    g.session(1, 50, max_sub=2)                                     # the peer's subframe limit
    for i in range(3):
        g.post(mpdu(50 + i, tid=1, n=500), tid=1, mcs=7)
    g.step()
    cmd = g.take()
    assert g.sns(cmd) == [50, 51]
    g.answer(ACK, ba_psdu(1, 50, 3))
    cmd = g.take()
    assert g.sns(cmd) == [52]
    g.answer(ACK, ba_psdu(1, 52, 1))
    g.session(1, 53, max_len=1200)                                  # the peer's A-MPDU length
    for i in range(3):
        g.post(mpdu(53 + i, tid=1, n=500), tid=1, mcs=7)
    g.step()
    cmd = g.take()
    assert g.sns(cmd) == [53, 54] and len(g.psdu(cmd)) <= 1200
    g.answer(ACK, ba_psdu(1, 53, 3))
    cmd = g.take()
    assert g.sns(cmd) == [55]
    g.answer(ACK, ba_psdu(1, 55, 1))
    g.session(2, 0)                                                 # the PPDU time (MCS0: 3 N_SYM + 9 <= 4095)
    for i in range(4):
        g.post(mpdu(i, tid=2, n=1500), tid=2, mcs=0)
    g.step()
    cmd = g.take()
    assert g.sns(cmd) == [0, 1] and 3 * (cmd[18] >> 16) + 9 <= 4095


def test_single_frames_and_mixed_queue(h):
    g = Rig(h)
    g.session(0, 300)
    g.post(mpdu(300, n=500), mcs=5)
    mm = g.post(mpdu(9, n=1400), agg=False, flags=TF_NEED_ACK | TF_CCA, rate=0xC)    # a legacy 54 Mbit/s frame
    g.post(mpdu(301, n=500), mcs=5)
    g.step()
    c1 = g.take()                                                   # the A-MPDU of 300 (and 301: same TID behind)
    assert len(walk(g.psdu(c1, len(ampdu_ref([g.frames[0], g.frames[2]]))))) == 2
    g.answer(ACK, ba_psdu(0, 300, 3))
    c2 = g.take()                                                   # the legacy frame, its stream words
    nb = (32 + len(mm) + 36 + 7) & ~7
    assert c2[8] + 32 == SLOT0 + SLOTB * 1 + 64 and c2[9] == 1088 | WJ_DESC and c2[27] == nb - 1024
    g.answer(NOACK)
    c3 = g.take()                                                   # attempt 2: the Retry bit set in place, FCS fixed
    m = mm[:-4]
    r = bytes([m[0], m[1] | 8]) + m[2:]
    assert g.rbytes(c3[8] + 32, len(mm)) == r + fcs(r) and c3[8] == c2[8]
    g.answer(ACK, b"\xd4\x00" + bytes(30))
    st = g.statuses()
    assert [(e[0] - 0xC000, e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in st] == [(0, ACK, 1), (1, ACK, 2), (2, ACK, 1)]


def test_ack_for_one_mpdu_ampdu_and_bad_records(h):
    g = Rig(h)
    g.session(0, 5)
    g.post(mpdu(5, n=40), mcs=3)
    g.step()
    g.take()
    g.answer(ACK, b"\xd4\x00\x00\x00" + OWN + bytes(22))            # an ACK answers a one-MPDU A-MPDU
    assert [(e[1] & 0xFF) for e in g.statuses()] == [ACK]
    g.post(mpdu(6, n=40), mcs=3)
    g.post(mpdu(7, n=40), mcs=3)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 6, 3, ra=AP))                          # a BA to someone else: refused -> a BAR
    assert h.h_cnt(C_BA_BAD) == 1
    cmd = g.take()
    assert g.psdu(cmd, 24) == bar_psdu(0, 6)


def test_record_not_there_waits(h):
    g = Rig(h)
    g.session(0, 40)
    g.post(mpdu(40, n=40), mcs=4)
    g.post(mpdu(41, n=40), mcs=4)
    g.step()
    g.take()
    k = g.rec_k
    g.win[SB + 0] = k
    g.win[SB + 12] = ACK | g.taken << 8
    g.win[SB + 1] += 1
    assert g.step() == 2 and h.h_busy() == 1                       # the BA's record has not landed: again soon
    assert g.step() == 2
    ba = ba_psdu(0, 40, 3)
    rr = h.h_rec()
    rec = [0, 0, 0, 0x100, 0, 0, 0, 0] + [struct.unpack_from("<I", ba, 4 * i)[0] for i in range(8)]
    for i in range(16):
        rr[16 * k + i] = rec[i]
    h.h_rec_ok()[k] = 1
    assert g.step() == 0 and len(g.statuses()) == 2 and h.h_cnt(C_WAITS) == 2


def test_restart_resends_the_ampdu(h):
    g = Rig(h)
    g.session(0, 60)
    for i in range(3):
        g.post(mpdu(60 + i, n=100), mcs=5)
    g.step()
    c1 = g.take()
    first = g.psdu(c1)
    h.h_reset()                                                     # the station restarts with the A-MPDU in work
    assert g.win[TXC + 31] == 0 and g.win[TXC + 27] == 0
    g.taken = 0
    assert g.step() == 1
    c2 = g.take()
    assert g.psdu(c2) == first == ampdu_ref([g.frames[0], g.frames[1], g.frames[2]])   # the same, no Retry bit
    g.answer(ACK, ba_psdu(0, 60, 7))
    assert [(e[1] & 0xFF, (e[1] >> 8) & 0xFF) for e in g.statuses()] == [(ACK, 1)] * 3


def test_bad_requests_complete_in_order(h):
    g = Rig(h)
    g.session(0, 0)
    g.post(mpdu(0, n=40), mcs=5)
    r = h.h_ring()
    r[16 * 0 + 1] = TF_NEED_ACK | TF_AGG                            # TF_AGG without TF_HT: refused
    g.post(mpdu(1, n=40), mcs=5)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 1, 1))
    st = g.statuses()
    assert [(e[1] & 0xFF) for e in st] == [DROPPED, ACK]


def test_ht_block_long_psdus_match_the_model(h):
    """A-MPDU PSDUs above 4 095 octets: the HT block (16-bit HT LENGTH) = la9310-wifi's m4tx_model.txphy_ht, refused
    by both where the spoofed L-SIG LENGTH 3 N_SYM + 9 passes 4 095 (aPPDUMaxTime)"""
    root = os.environ.get("LA9310_WIFI")
    if not root or not os.path.exists(os.path.join(root, "tools", "m4ld", "m4tx_model.py")):
        pytest.skip("set LA9310_WIFI to the la9310-wifi tree (tools/m4ld/m4tx_model.py)")
    sys.path.insert(0, os.path.join(root, "tools", "m4ld"))
    import m4tx_model as M
    n = 0
    for mcs in range(8):
        for ln in (4095, 4096, 4426, 4427, 8000, 8191, 12000, 17000, 44000, 65535, 65536):
            b = (C.c_uint32 * 12)()
            ns = h.h_ht(mcs, ln, 0x5D, 1, b)
            pn, pb = M.txphy_ht(mcs, ln, 0x5D, 1)
            assert ns == pn and (not ns or list(b)[:11] == pb), (mcs, ln)
            assert not ns or 3 * ns + 9 <= 4095
            n += bool(ns)
    assert n > 20
