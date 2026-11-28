# SPDX-License-Identifier: BSD-3-Clause
"""Host tests of the M4 RX path (wifi_mac/wmac_rx.c + wmac_ampdu.c, the firmware sources compiled for the host by
harness.c) on synthetic TCMU images: HT stage-2 A-MPDUs (la9310-wifi docs/ST2_VSPA.md 6, docs/ST2_HOST.md) with 1..9
subframes, padding, zero-length delimiters, a bad delimiter (CRC-8), a bad FCS, a truncated MPDU, more than 63
MPDUs, ring back-pressure, an eDMA error; the plain-PSDU and DSSS paths in stage-2 mode and the M3 path without it.

    python3 -m pytest -q Demo/CORTEX_M4_NXP_LA9310_GCC/wifi_mac/test

The VSPA side is modelled here from the specification alone (la9310-wifi kernels/wifi_rx/python/wifi_rx_model.py
walk() is the bit-exact twin; la9310-wifi host/tests/test_kdrv_st2.py runs this harness on the twin's streams too):
every word where a delimiter is expected becomes (verdict of the MPDU before << 12) | validated length.
The expectations come from the A-MPDU builder, not from that model."""
import ctypes as C
import os
import shutil
import struct
import subprocess
import zlib

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
WM = os.path.dirname(HERE)
BUILD = os.path.join(HERE, "build")

TCMU_REC, TCMU_PSDU = 0x20001400, 0x20002000
RXS, RXS2, RXC = 0x20001380, 0x200011C0, 0x20001300
WIN_EP, SB_OFF, RING = 0xB0001000, 0x80, 0x1F000
HREC, HPSDU, HSLOT, HMASK = 0xC200, 0xCA00, 2048, 31
F_EN, F_PSDU, F_FLUSH, F_REC, F_ALL, F_AMPDU, F_HTAIL = 1, 4, 8, 16, 32, 128, 256
RESIDUE = 0xDEBB20E3
OWN = bytes.fromhex("029c310af101")
AP = bytes.fromhex("3c37125b6777")
OTHER = b"\x02" * 6
RX2 = dict(magic=0, ampdus=1, mpdus=2, ok=3, bad=4, trunc=5, over=6, ring_full=7, tail_reads=8, toolong=9, empty=10,
           max_mpdus=11, cyc_max=12, own_reads=13, ba=14, copied=15)
DV_OK, DV_TRUNC, DV_FIRST, DV_LAST, DV_AMPDU, DV_BA, DV_DSSS, DV_M4 = 1, 4, 8, 16, 32, 64, 256, 512


# ------------------------------------------------------------------------------------------------ build + memory
@pytest.fixture(scope="module")
def h():
    os.makedirs(os.path.join(BUILD, "src"), exist_ok=True)
    shutil.copy(os.path.join(WM, "wmac_rx.c"), os.path.join(BUILD, "src", "wmac_rx.c"))
    shutil.copytree(os.path.join(HERE, "stub", "drivers"), os.path.join(BUILD, "drivers"), dirs_exist_ok=True)
    so = os.path.join(BUILD, "libwmrx.so")
    cc = os.environ.get("CC", "cc")
    try:
        subprocess.run([cc, "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-int-to-pointer-cast", "-Werror", "-fPIC", "-shared",
                        "-DLA9310_WIFI_MAC", "-I", os.path.join(HERE, "stub"), "-I", BUILD,
                        "-I", os.path.join(BUILD, "src"), "-I", WM, os.path.join(HERE, "harness.c"), "-o", so],
                       check=True)
    except (OSError, subprocess.CalledProcessError) as e:
        pytest.skip(f"cannot build the harness: {e}")
    L = C.CDLL(so)
    L.h_config.argtypes = [C.POINTER(C.c_uint32), C.c_uint32]
    L.h_config.restype = C.c_uint32
    L.h_service.restype = C.c_uint32
    L.h_stat.restype = C.c_uint32
    L.h_walk.argtypes = [C.c_uint32, C.c_uint32, C.c_uint32, C.POINTER(C.c_uint32), C.c_uint32]
    L.h_walk.restype = C.c_uint32
    L.h_dma_fail_at.argtypes = [C.c_uint32]
    if L.h_init() != 0:
        pytest.skip("cannot map 0x20000000 / 0xB0000000 in this process")
    return L


def wr(a, b):
    C.memmove(a, bytes(b), len(b))


def rd(a, n):
    return C.string_at(a, n)


def wr32(a, v):
    wr(a, struct.pack("<I", v & 0xFFFFFFFF))


def rd32(a):
    return struct.unpack("<I", rd(a, 4))[0]


def rx2(name):
    return rd32(RXS2 + 4 * RX2[name])


def config(h, flags, pshift=2, tslot=2048):
    C.memset(0x20001400, 0, 0x8C00)    # TCMU record + PSDU logs
    C.memset(WIN_EP, 0, 0x20000)
    wr(WIN_EP + 16, OWN + b"\0\0")                       # host config words 4, 5: own MAC
    w = [0x5852344D, 0, flags, TCMU_REC, 15, WIN_EP, SB_OFF, HREC, HMASK, RING, TCMU_PSDU, tslot, HPSDU, HSLOT, 6, 0,
         pshift]
    a = (C.c_uint32 * len(w))(*w)
    h.h_dma_fail_at(0xFFFFFFFF)
    return h.h_config(a, len(w))


# ------------------------------------------------------------------------------------------------ frames, VSPA model
def crc8x(v):
    x = (v & 0xFFFF) ^ 0xFF
    for _ in range(16):
        x = (x >> 1) ^ 0xE0 if x & 1 else x >> 1
    return x


def delim(ln):
    v = (ln & 0xFFF) << 4
    return struct.pack("<HBB", v, 0xFF ^ crc8x(v), 0x4E)


def crc8_ok(x):
    return ((x >> 16) ^ crc8x(x & 0xFFFF)) == 0x4EFF


def fcs(b):
    return b + struct.pack("<I", zlib.crc32(b))


def qos(seq, n, a1=OWN, tid=0, policy=0, retry=False, fill=0):
    h = struct.pack("<BBH", 0x88, 0x02 | (0x08 if retry else 0), 120) + a1 + AP + AP + struct.pack("<H", seq << 4)
    return fcs(h + bytes([tid | policy << 5, 0]) + bytes((13 * k + 7 * seq + 3 + fill) & 255 for k in range(n)))


def ampdu(subs):
    """subs: dicts(mpdu=bytes, bad_fcs, bad_delim, zero=n) -> PSDU, expected MPDUs [(offset, L, ok, mpdu)]"""
    out, exp = b"", []
    for i, s in enumerate(subs):
        out += delim(0) * s.get("zero", 0)
        m = s["mpdu"]
        if s.get("bad_fcs"):
            m = m[:-1] + bytes([m[-1] ^ 0x5A])
        d = delim(len(m))
        if s.get("bad_delim"):
            d = d[:2] + bytes([d[2] ^ 0x21]) + d[3:]
        else:
            exp.append((len(out) + 4, len(m), not s.get("bad_fcs"), m, s))
        out += d + m
        if i + 1 < len(subs):
            out += bytes(-len(m) % 4)
    return out, exp


def vspa_stream(psdu):
    """the VSPA's PSDU stream of an A-MPDU (docs/ST2_VSPA.md 6.1) and the last verdict (record word 7)"""
    L = len(psdu)
    b = psdu + bytes(-L % 4)
    w = list(struct.unpack("<%dI" % (len(b) // 4), b))
    j = rem = tk = lok = cur = 0
    while j < len(w):
        if rem:
            rem -= 1
            j += 1
            if not rem and not tk:
                lok = cur
            continue
        if tk:
            w[j] &= (1 << 8 * tk) - 1
            tk = 0
            j += 1
            lok = cur
            continue
        x = w[j]
        ln = (x & 0xFFFF) >> 4 if crc8_ok(x) else 0
        w[j] = (lok << 12) | ln
        j += 1
        rem, tk = ln >> 2, ln & 3
        if ln:
            m = psdu[4 * j:4 * j + ln]
            cur = int(len(m) == ln and zlib.crc32(m[:-4]) == struct.unpack("<I", m[-4:])[0])
    return struct.pack("<%dI" % len(w), *w)[:L], lok


def record(seq, length, w7, status_bit8, mcs=7, ht=True, g=b""):
    sig = (0xC | length << 5 | (0x80 | mcs) << 24) if ht else (0xC | length << 5 | 54 << 24)
    g = (g + bytes(32))[:32]
    return [seq, 1000 + seq, sig, 0x100 if status_bit8 else 0, 0, 0x42000000, 0, w7] + list(struct.unpack("<8I", g))


def slot_addr(seq, dsss=0, pshift=2):
    return TCMU_PSDU + ((((2 * seq + dsss) << pshift) & 15) * 2048)


def put(h, k, rec, stream=None, seq=None, dsss=0, pshift=2):
    if stream is not None:
        wr(slot_addr(rec[4] if dsss else rec[0], dsss, pshift), stream)
    wr(TCMU_REC + 64 * (k & 15), struct.pack("<16I", *rec))
    wr32(WIN_EP + SB_OFF + 8, k + 1)


def descs(n0, n1):
    out = []
    for d in range(n0, n1):
        out.append(struct.unpack("<8I", rd(WIN_EP + RING + 0x40 + 32 * (d & 31), 32)))
    return out


def head():
    return rd32(WIN_EP + RING)


def bit8(exp):
    """the VSPA's record status bit 8 for an A-MPDU: a good MPDU's header latched and not (to us without a BA due)"""
    good = [e for e in exp if e[2]]
    counted = [e for e in good if e[3][4:10] == OWN]
    due = 0
    for e in counted:
        due |= 2 if (e[3][24] & 0x60) == 0 else 1
    return bool(good) and due != 1


def check_ampdu(h, d0, k, rec, exp, all_copied=False, n_stored=None):
    m = min(len(exp), 63) if n_stored is None else n_stored
    ds = descs(d0, d0 + m)
    for i, (dw, e) in enumerate(zip(ds, exp)):
        off, ln, ok, mp, s = e
        assert dw[0] == (0x4D44 | ((d0 + i) & 0xFFFF) << 16)
        assert dw[1] == k
        assert dw[3] == ln | i << 14 | min(len(exp), 63) << 20 | 1 << 26, (i, hex(dw[3]))
        v = dw[4]
        assert bool(v & DV_OK) == ok and v & DV_AMPDU and not v & DV_DSSS
        assert bool(v & DV_FIRST) == (i == 0) and bool(v & DV_LAST) == (i == m - 1)
        assert (v >> 12) & 0xF == rec[3] & 0xF
        assert bool(v & DV_BA) == bool(ok and (rec[3] & 0x100) and mp[4:10] == OWN), i
        assert dw[6] == rec[2]
        if ok:
            sc = struct.unpack("<H", mp[22:24])[0]
            assert dw[5] == sc | (mp[24] & 15) << 16 | 1 << 31
        else:
            assert dw[5] == 0
        if ok or all_copied:
            assert v & DV_M4 and dw[2], i
            assert rd(WIN_EP + dw[2], ln) == mp, i
            src = slot_addr(rec[0]) + off
            assert dw[2] % 32 == src % 32                              # the 32-B aligned span around the MPDU
            assert HPSDU + ((d0 + i) & 31) * HSLOT <= dw[2] < HPSDU + ((d0 + i) & 31) * HSLOT + HSLOT
        else:
            assert dw[2] == 0 and not v & DV_M4
    assert h.h_stat(2) == 0                                            # no misaligned eDMA
    return ds


# ------------------------------------------------------------------------------------------------ tests
def test_walk_direct(h):
    """the pure walk over a stream in TCMU: offsets, lengths, verdicts (P of the next word, w7 for the last)"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    subs = [dict(mpdu=qos(1, 33)), dict(mpdu=qos(2, 10), bad_fcs=1), dict(mpdu=qos(3, 51), zero=2)]
    psdu, exp = ampdu(subs)
    st, lok = vspa_stream(psdu)
    wr(TCMU_PSDU, st)
    ent = (C.c_uint32 * 63)()
    n = h.h_walk(TCMU_PSDU, len(st), lok, ent, 63)
    assert n == 3 and lok == 1
    got = [(e & 0x1FFF, (e >> 13) & 0xFFF, bool(e >> 25 & 1)) for e in ent[:n]]
    assert got == [(o, l, ok) for o, l, ok, _, _ in exp]


@pytest.mark.parametrize("nsub", list(range(1, 10)))
def test_ampdu_1_to_9_subframes(h, nsub):
    """1..9 QoS data MPDUs to us of odd sizes (padding), every one good: one descriptor + eDMA each, BA bit on all"""
    assert config(h, F_EN | F_PSDU | F_REC | F_AMPDU | F_HTAIL) == 0x100
    subs = [dict(mpdu=qos(100 + i, 37 + 61 * i + (i % 3), tid=5)) for i in range(nsub)]
    psdu, exp = ampdu(subs)
    st, lok = vspa_stream(psdu)
    rec = record(4, len(st), lok, bit8(exp), mcs=nsub % 8, g=exp[0][3][:28])
    put(h, 0, rec, st)
    assert h.h_service() == 1
    check_ampdu(h, 0, 0, rec, exp)
    assert head() == nsub and rx2("mpdus") == nsub and rx2("ok") == nsub and rx2("ba") == nsub
    assert rx2("ampdus") == 1 and rx2("copied") == nsub and rx2("own_reads") == 1
    rh = struct.unpack("<16I", rd(WIN_EP + HREC, 64))
    assert list(rh) == rec                                              # the record forwarded unchanged


def test_bad_delimiter_bad_fcs_zero_delimiters_padding(h):
    """N1/N2/N4-like: a zero-length delimiter, a bad FCS (not copied, verdict 0), a lost MPDU behind a bad CRC-8
    (the search re-finds the next delimiter), odd sizes"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU | F_HTAIL)
    subs = [dict(mpdu=qos(109, 180), bad_delim=1), dict(mpdu=qos(110, 210), zero=1), dict(mpdu=qos(111, 64)),
            dict(mpdu=qos(112, 300), bad_fcs=1), dict(mpdu=qos(113, 77), zero=3), dict(mpdu=qos(114, 5), bad_fcs=1)]
    psdu, exp = ampdu(subs)
    st, lok = vspa_stream(psdu)
    assert lok == 0                                                    # the last one is bad: record word 7 = 0
    rec = record(7, len(st), lok, bit8(exp), g=exp[0][3][:28])
    put(h, 0, rec, st)
    h.h_service()
    check_ampdu(h, 0, 0, rec, exp)
    assert [bool(e[2]) for e in exp] == [True, True, False, True, False]
    assert head() == 5 and rx2("bad") == 2 and rx2("ok") == 3 and rx2("copied") == 3


def test_bad_fcs_copied_with_psdu_all(h):
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU | F_ALL)
    subs = [dict(mpdu=qos(1, 90)), dict(mpdu=qos(2, 91), bad_fcs=1), dict(mpdu=qos(3, 92))]
    psdu, exp = ampdu(subs)
    st, lok = vspa_stream(psdu)
    rec = record(2, len(st), lok, bit8(exp))
    put(h, 0, rec, st)
    h.h_service()
    check_ampdu(h, 0, 0, rec, exp, all_copied=True)
    assert rx2("copied") == 3


def test_other_station_and_block_ack_policy(h):
    """to another station: no BA bit (the VSPA sent none); to us with the Block Ack policy: status bit 8 = 0"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    psdu, exp = ampdu([dict(mpdu=qos(200 + i, 150, a1=OTHER)) for i in range(3)])
    st, lok = vspa_stream(psdu)
    rec = record(0, len(st), lok, bit8(exp))
    assert rec[3] & 0x100
    put(h, 0, rec, st)
    psdu2, exp2 = ampdu([dict(mpdu=qos(120 + i, 100, policy=3)) for i in range(2)])
    st2, lok2 = vspa_stream(psdu2)
    rec2 = record(1, len(st2), lok2, bit8(exp2))
    assert not rec2[3] & 0x100
    put(h, 1, rec2, st2)
    h.h_service()
    check_ampdu(h, 0, 0, rec, exp)
    check_ampdu(h, 3, 1, rec2, exp2)
    assert rx2("ba") == 0 and head() == 5 and rx2("own_reads") == 1   # (no own-MAC read without a latched header)


def test_every_mpdu_bad_and_empty_ampdu(h):
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    psdu, exp = ampdu([dict(mpdu=qos(122, 100), bad_fcs=1), dict(mpdu=qos(123, 100), bad_fcs=1)])
    st, lok = vspa_stream(psdu)
    rec = record(0, len(st), lok, bit8(exp))
    put(h, 0, rec, st)
    # an A-MPDU whose only delimiter is bad: no MPDU at all -> one kind-0 descriptor (the record)
    psdu2, exp2 = ampdu([dict(mpdu=qos(124, 60), bad_delim=1)])
    st2, lok2 = vspa_stream(psdu2)
    rec2 = record(1, len(st2), 0, False)
    put(h, 1, rec2, st2)
    h.h_service()
    check_ampdu(h, 0, 0, rec, exp)
    dw = descs(2, 3)[0]
    assert dw[1] == 1 and dw[2] == 0 and dw[3] == 0 and dw[4] == DV_AMPDU and dw[6] == rec2[2]
    assert rx2("empty") == 1 and head() == 3 and rx2("copied") == 0


def test_truncated_mpdu(h):
    """a delimiter whose MPDU runs past LENGTH: reported truncated and bad; the MPDU before it keeps its own verdict"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    psdu, exp = ampdu([dict(mpdu=qos(1, 100)), dict(mpdu=qos(2, 400))])
    cut = exp[1][0] + 100
    st, lok = vspa_stream(psdu[:cut])
    assert lok == 1
    rec = record(0, cut, lok, True)
    put(h, 0, rec, st)
    h.h_service()
    a, b = descs(0, 2)
    assert a[4] & DV_OK and a[3] & 0xFFF == exp[0][1]
    assert b[4] & DV_TRUNC and not b[4] & DV_OK and b[2] == 0 and b[4] & DV_LAST and rx2("trunc") == 1


def test_more_than_63_mpdus(h):
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    psdu, exp = ampdu([dict(mpdu=qos(i, 10)) for i in range(70)])
    st, lok = vspa_stream(psdu)
    assert len(st) < 8192
    rec = record(0, len(st), lok, True)
    put(h, 0, rec, st)
    h.h_service()
    assert h.h_stat(4) == 63 and rx2("over") == 7 and rx2("max_mpdus") == 63 and head() == 63
    last = descs(62, 63)[0]
    assert last[3] == exp[62][1] | 62 << 14 | 63 << 20 | 1 << 26 and last[4] & DV_LAST


def test_ring_back_pressure(h):
    """WMAC_RXF_HTAIL: the M4 never overwrites a descriptor the host has not taken; it drops and counts instead"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU | F_HTAIL)
    k = 0
    for r in range(4):                                               # 4 x 9 = 36 MPDUs, the host takes none
        psdu, exp = ampdu([dict(mpdu=qos(10 * r + i, 50)) for i in range(9)])
        st, lok = vspa_stream(psdu)
        put(h, k, record(r, len(st), lok, True), st)
        k += 1
        h.h_service()
    assert h.h_stat(4) == 32 and rx2("ring_full") == 4 and head() == 32
    assert descs(0, 1)[0][1] == 0                                     # descriptor 0 not overwritten
    cut = descs(27, 32)
    assert [bool(d[4] & DV_LAST) for d in cut] == [False] * 4 + [True] and cut[4][3] >> 20 & 63 == 9
    wr32(WIN_EP + RING + 4, 32)                                       # the host took everything
    psdu, exp = ampdu([dict(mpdu=qos(99, 50)) for _ in range(3)])
    st, lok = vspa_stream(psdu)
    rec = record(9, len(st), lok, True)
    put(h, k, rec, st)
    h.h_service()
    check_ampdu(h, 32, k, rec, exp)
    assert head() == 35


def test_edma_error(h):
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    h.h_dma_fail_at(1)
    psdu, exp = ampdu([dict(mpdu=qos(i, 200)) for i in range(3)])
    st, lok = vspa_stream(psdu)
    put(h, 0, record(0, len(st), lok, True), st)
    h.h_service()
    a, b, c = descs(0, 3)
    assert a[2] and not b[2] and c[2] and b[4] & DV_OK and not b[4] & DV_M4
    assert rd32(RXS + 4 * 19) == 1                                    # RXS dma_err


def test_plain_psdu_and_dsss_in_stage2_mode(h):
    """w7 = the residue: the plain path (one descriptor, PSDU from the slot (2 seq << 2) & 15, host slot = d & 31);
    DSSS records from slot ((2 seq + 1) << 2) & 15"""
    config(h, F_EN | F_PSDU | F_REC | F_AMPDU)
    f = qos(55, 1400)
    rec = record(3, len(f), RESIDUE, True, mcs=5)
    put(h, 0, rec, f)
    g = fcs(bytes([0x08, 0x02, 0, 0]) + OWN + AP + AP + b"\x10\x00" + bytes(range(60)))
    drec = [0, 0, 0, 0x1000, 6, 3, 110, 0, len(g) | 1 << 16, 0, 0, 0, 0, 0, 0, 0]
    put(h, 1, drec, g, dsss=1)
    h.h_service()
    a, b = descs(0, 2)
    assert a[3] == len(f) | 1 << 20 | 1 << 26 and a[4] == DV_OK | DV_FIRST | DV_LAST | DV_M4 and a[6] == 0
    assert a[2] == HPSDU and rd(WIN_EP + a[2], len(f)) == f
    assert b[4] & DV_DSSS and b[2] == HPSDU + HSLOT and rd(WIN_EP + b[2], len(g)) == g
    assert rx2("ampdus") == 0


def test_m3_path_without_stage2_unchanged(h):
    """no WMAC_RXF_AMPDU: the M3 behaviour of M4_RX_PATH.md (slot (2 seq + phy) & 15 of 2 KB, host slot k & 31)"""
    config(h, F_EN | F_PSDU | F_REC, pshift=7)                         # (pshift ignored without the flag)
    f = qos(7, 300)
    rec = record(9, len(f), RESIDUE, True)
    wr(TCMU_PSDU + ((2 * 9) & 15) * 2048, f)
    put(h, 5, rec)
    wr32(WIN_EP + SB_OFF + 8, 6)
    h.h_service()
    a = descs(0, 1)[0]
    assert a[1] == 5 and a[2] == HPSDU + 5 * HSLOT and rd(WIN_EP + a[2], len(f)) == f
    assert a[4] == DV_OK | DV_FIRST | DV_LAST | DV_M4 and a[3] == len(f) | 1 << 20 | 1 << 26


def test_config_refusals(h):
    assert config(h, F_EN | F_REC | F_AMPDU) & 0xFF == 5                # stage 2 without the TCMU PSDU log
    assert config(h, F_EN | F_PSDU | F_REC | F_AMPDU, pshift=4) & 0xFF == 5
    assert config(h, F_EN | F_PSDU | F_REC | F_AMPDU, tslot=4096) & 0xFF == 5
    assert config(h, F_EN | F_PSDU | F_REC | F_AMPDU) == 0x100
    assert rd32(RXS2) == 0x3252344D
