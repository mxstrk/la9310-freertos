# SPDX-License-Identifier: BSD-3-Clause
"""Host tests of ATX2 (la9310-wifi docs/W32_ATX2.md) on the firmware's wmac_atx.c: the prebuild of the next A-MPDU while
a PPDU is on air (ulWmacAtxPre), the holes copied in front of the prebuilt part, the rebuild when there is no room in
front, the trim to the limits; the per-MPDU two-rate chain (RQ_RATE = MCS0 | MCS1 << 8 | n0 << 12); rate-control
probes (TF_SOLO) as single MPDUs outside A-MPDUs; the minstrel_ht report (per-MCS sums, never lost with MPDUs that
stay pending). Same rig as test_wmac_atx.py (the VSPA played from its contract).

    python3 -m pytest -q Demo/CORTEX_M4_NXP_LA9310_GCC/wifi_mac/test/test_wmac_atx2.py
"""
import ctypes as C
import struct

import pytest

from test_wmac_atx import (ACK, ASM, NOACK, TF_AGG, TF_CCA, TF_HT, TF_NEED_ACK, TXC, Rig, ampdu_ref, ba_psdu, expect_ht,
                           fcs, h, mpdu, walk)  # noqa: F401  (h: the rig's fixture)

TF_SOLO = 64
X_PB_PPDUS, X_PB_MPDUS, X_PB_FRONT, X_PB_REBUILD, X_CPY_PRE, X_CPY_GAP, X_SOLOS, X_FALLBACKS, X_PB_N = range(9)


@pytest.fixture(autouse=True)
def _ext(h):
    for f in ("h_pre", "h_x", "h_copied", "h_mis32", "h_ok64", "h_copies"):
        getattr(h, f).restype = C.c_uint32
    h.h_gain.restype = C.POINTER(C.c_uint32)


def retry(mm):
    """an MPDU with FCS -> the same with the Retry bit and its FCS"""
    m = mm[:-4]
    r = bytes([m[0], m[1] | 8]) + m[2:]
    return r + fcs(r)


def chain(mcs0, mcs1=0, n0=0):
    return mcs0 | mcs1 << 8 | n0 << 12


def status(e):
    """(index, result, tries, ampdu_len, ampdu_ack)"""
    return (e[0] - 0xC000, e[1] & 0xFF, (e[1] >> 8) & 0xFF, (e[1] >> 16) & 0xFF, e[1] >> 24)


def ampdu_len(cmd):
    nd, npad, nsym = cmd[17] & 0xFFFF, cmd[18] & 0xFFFF, cmd[18] >> 16
    return (nsym * nd - npad - 22) // 8


def test_prebuilt_ampdu_goes_out_without_a_copy_in_the_gap(h):
    g = Rig(h)
    g.session(0, 100)
    a = [g.post(mpdu(100 + i, n=1000), mcs=4) for i in range(3)]
    assert g.step() == 1
    c1 = g.take()
    assert g.psdu(c1, len(ampdu_ref(a))) == ampdu_ref(a) and c1[8] + 32 == ASM[1] + 32
    b = [g.post(mpdu(103 + i, n=1000), mcs=4) for i in range(3)]
    g.step()                                                         # (intake while on air: nothing to send)
    assert h.h_pre(32) == 3 and h.h_x(X_PB_N) == 3                 # prebuilt into the free buffer
    pre, gap = h.h_x(X_CPY_PRE), h.h_x(X_CPY_GAP)
    assert pre == sum((len(m) + 31) & ~31 for m in b) and h.h_pre(32) == 0                     # (nothing more to take)
    assert g.answer(ACK, ba_psdu(0, 100, 7)) == 1
    c2 = g.take()
    assert c2[8] + 32 == ASM[0] + 32
    assert g.psdu(c2, len(ampdu_ref(b))) == ampdu_ref(b)            # = a fresh assembly of the same MPDUs
    expect_ht(h, c2, 4, len(ampdu_ref(b)))
    assert h.h_x(X_CPY_GAP) == gap                                  # no copy between the answer and the kick
    assert h.h_x(X_PB_PPDUS) == 1 and h.h_x(X_PB_MPDUS) == 3 and h.h_x(X_PB_FRONT) == 0
    g.answer(ACK, ba_psdu(0, 103, 7))
    assert [status(e)[:3] for e in g.statuses()] == [(i, ACK, 1) for i in range(6)]


def test_holes_go_in_front_of_the_prebuilt_part(h):
    """buffer 1 prebuilt, the PPDU before it in buffer 0: the BA's holes are copied into buffer 0's tail right in front
    of it (the buffers are back to back): one PSDU = the holes first, then the new MPDUs, byte for byte a fresh
    assembly; only the holes are copied in the gap"""
    g = Rig(h)
    g.session(0, 200)
    g.post(mpdu(199, n=100), mcs=5)                                 # (one PPDU first so that the next is in buffer 0)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 199, 1))
    a = [g.post(mpdu(200 + i, n=700 + 40 * i), mcs=5) for i in range(4)]
    g.step()
    c1 = g.take()
    assert c1[8] + 32 == ASM[0] + 32 and g.sns(c1) == [200, 201, 202, 203]
    b = [g.post(mpdu(204 + i, n=900), mcs=5) for i in range(3)]
    g.step()
    assert h.h_pre(32) == 3
    gap = h.h_x(X_CPY_GAP)
    assert g.answer(ACK, ba_psdu(0, 200, 0b0101)) == 1                # 201, 203 missing
    c2 = g.take()
    exp = ampdu_ref([retry(a[1]), retry(a[3])] + b)
    assert g.psdu(c2, len(exp)) == exp and ampdu_len(c2) == len(exp)
    assert c2[8] + 32 < ASM[1] + 32 and (c2[8] + 32) % 32 == 0       # starts in buffer 0's tail
    assert all((c2[8] + 32 + o) % 32 == 0 for o, _ in walk(exp))
    assert h.h_x(X_CPY_GAP) - gap == sum((len(m) + 31) & ~31 for m in (a[1], a[3]))   # only the holes
    assert h.h_x(X_PB_FRONT) == 2 and h.h_x(X_PB_MPDUS) == 3 and h.h_x(X_PB_REBUILD) == 0
    expect_ht(h, c2, 5, len(exp))
    # the next prebuild goes into buffer 0 below the PPDU on air (its front reaches into buffer 0)
    c = g.post(mpdu(207, n=900), mcs=5)
    g.step()
    assert h.h_pre(32) == 1
    g.answer(ACK, ba_psdu(0, 201, 0b111111111))
    c3 = g.take()
    assert g.psdu(c3, len(ampdu_ref([c]))) == ampdu_ref([c]) and c3[8] + 32 + len(ampdu_ref([c])) + 36 <= c2[8]
    g.answer(ACK, ba_psdu(0, 207, 1))
    st = [status(e)[:3] for e in g.statuses()]
    assert st == [(0, ACK, 1)] + [(1 + i, ACK, 2 if i in (1, 3) else 1) for i in range(8)]


def test_no_room_in_front_rebuilds(h):
    """buffer 0 prebuilt (nothing in front of it): holes -> the part is dropped and the A-MPDU assembled anew; the PSDU is the same holes-first A-MPDU"""
    g = Rig(h)
    g.session(0, 300)
    a = [g.post(mpdu(300 + i, n=800), mcs=5) for i in range(3)]
    g.step()
    c1 = g.take()
    assert c1[8] + 32 == ASM[1] + 32
    b = [g.post(mpdu(303 + i, n=800), mcs=5) for i in range(2)]
    g.step()
    assert h.h_pre(32) == 2
    g.answer(ACK, ba_psdu(0, 300, 0b110))                           # 300 missing
    c2 = g.take()
    exp = ampdu_ref([retry(a[0])] + b)
    assert g.psdu(c2, len(exp)) == exp and c2[8] + 32 in (ASM[0] + 32, ASM[1] + 32)
    assert h.h_x(X_PB_REBUILD) == 1 and h.h_x(X_PB_PPDUS) == 0


def test_trim_to_the_limits_keeps_the_holes(h):
    """holes + prebuilt above the peer's subframe limit: the prebuilt part's tail waits for the next PPDU"""
    g = Rig(h)
    g.session(0, 10, max_sub=4)
    g.post(mpdu(9, n=60), mcs=6)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 9, 1))
    a = [g.post(mpdu(10 + i, n=300), mcs=6) for i in range(4)]
    g.step()
    c1 = g.take()
    assert c1[8] + 32 == ASM[0] + 32
    b = [g.post(mpdu(14 + i, n=300), mcs=6) for i in range(4)]
    g.step()
    assert h.h_pre(32) == 4
    g.answer(ACK, ba_psdu(0, 10, 0b0110))                           # 10, 13 missing
    c2 = g.take()
    exp = ampdu_ref([retry(a[0]), retry(a[3]), b[0], b[1]])
    assert g.psdu(c2, len(exp)) == exp and g.sns(c2) == [10, 13, 14, 15]
    assert g.rbytes(c2[8] + 32 + len(exp) + (-len(exp) % 4), 36) == bytes(36)   # the tail behind the trimmed end
    g.answer(ACK, ba_psdu(0, 10, 0b1111111))
    c3 = g.take()
    assert g.sns(c3) == [16, 17]
    g.answer(ACK, ba_psdu(0, 16, 3))
    assert len(g.statuses()) == 9


def test_prebuild_stops_at_the_answer_and_keeps_the_window(h):
    g = Rig(h)
    g.session(0, 50, buf=4)
    for i in range(4):
        g.post(mpdu(50 + i, n=200), mcs=4)
    g.step()
    g.take()
    for i in range(2):
        g.post(mpdu(54 + i, n=200), mcs=4)
    g.step()
    assert h.h_pre(32) == 0                                         # 54, 55 outside [50, 54): wait for the BA
    g.answer(ACK, ba_psdu(0, 50, 0xF))
    g.take()
    g.post(mpdu(56, n=200), mcs=4)
    g.step()
    g.win[0x100 // 4 + 1] += 1                                      # the answer's status-block word moved
    assert h.h_pre(32) == 0                                         # (the answer first)


def test_probe_goes_alone_then_falls_back_into_an_ampdu(h):
    """a sampling frame (TF_SOLO, MCS 7 once, then MCS 4): one MPDU, no aggregation bit, from its slot; not acked ->
    in the next A-MPDU at MCS 4 (Retry bit) with the frames behind it; its own report = its probe try; the A-MPDU's
    report on the first non-probe MPDU"""
    g = Rig(h)
    g.session(0, 700)
    p = g.post(mpdu(700, n=1200), mcs=chain(7, 4, 1), flags=TF_NEED_ACK | TF_CCA | TF_HT | TF_AGG | TF_SOLO, rlim=6)
    a = [g.post(mpdu(701 + i, n=1200), mcs=chain(4, 3, 4), rlim=6) for i in range(2)]
    assert g.step() == 1
    c1 = g.take()
    assert g.rbytes(c1[8] + 32, len(p)) == p and c1[8] + 32 == 0x1000 + 64       # from its slot
    expect_ht(h, c1, 7, len(p), agg=0)
    assert h.h_x(X_SOLOS) == 1 and h.h_x(X_CPY_GAP) == 0
    assert g.answer(NOACK) == 1                                     # no ACK: no BAR, the fallback A-MPDU
    c2 = g.take()
    exp = ampdu_ref([retry(p)] + a)
    assert g.psdu(c2, len(exp)) == exp
    expect_ht(h, c2, 4, len(exp))
    g.answer(ACK, ba_psdu(0, 700, 7))
    st = [status(e) for e in g.statuses()]
    assert st == [(0, ACK, 2, 1, 0), (1, ACK, 1, 3, 3), (2, ACK, 1, 0, 0)]
    assert h.h_cnt(4) == 0 and h.h_x(X_FALLBACKS) == 1               # (no BAR; one try at the second rate)


def test_probe_acked_reports_success(h):
    g = Rig(h)
    g.session(0, 800)
    g.post(mpdu(800, n=300), mcs=chain(6, 4, 1), flags=TF_NEED_ACK | TF_CCA | TF_HT | TF_AGG | TF_SOLO, rlim=6)
    g.step()
    g.take()
    g.answer(ACK, b"\xd4\x00\x00\x00" + struct.pack("<IH", *struct.unpack("<IH", bytes.fromhex("029c310af101"))) +
             bytes(22))
    assert [status(e) for e in g.statuses()] == [(0, ACK, 1, 1, 1)]


def test_two_rate_chain_and_no_give_up_after_one_ampdu(h):
    """n0 = 2 tries at MCS 5, then MCS 3: the MPDU is not given up after its A-MPDU at MCS 5 failed"""
    g = Rig(h)
    g.session(0, 900)
    m = [g.post(mpdu(900 + i, n=400), mcs=chain(5, 3, 2), rlim=4) for i in range(2)]
    g.step()
    c = g.take()
    expect_ht(h, c, 5, ampdu_len(c))
    g.answer(ACK, ba_psdu(0, 900, 0b10))                            # 900 missing (try 1 at MCS 5)
    c = g.take()
    assert g.sns(c) == [900]
    expect_ht(h, c, 5, ampdu_len(c))
    g.answer(ACK, ba_psdu(0, 900, 0b10))                            # missing again (try 2)
    c = g.take()
    assert g.sns(c) == [900] and g.psdu(c, len(ampdu_ref([retry(m[0])]))) == ampdu_ref([retry(m[0])])
    expect_ht(h, c, 3, ampdu_len(c))                                # try 3 at MCS 3
    g.answer(ACK, ba_psdu(0, 900, 1))
    st = [status(e) for e in g.statuses()]
    assert st[0][:3] == (0, ACK, 3) and st[1][:3] == (1, ACK, 1)
    # the report: MCS 5 sums 2 + 1 MPDUs / 1 acked -> on 901 (the first completed at MCS 5), MCS 3 1 / 1 on 900
    assert st[1][3:] == (2, 1) and st[0][3:] == (1, 1) and h.h_x(16 + 5) == 1 and h.h_x(24 + 5) == 0
    assert h.h_x(X_FALLBACKS) == 1


def test_report_of_an_ampdu_whose_mpdus_all_stay_pending_is_not_lost(h):
    g = Rig(h)
    g.session(0, 40)
    for i in range(3):
        g.post(mpdu(40 + i, n=200), mcs=4)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 40, 0))                                # all three missing: nothing completes
    assert g.statuses() == [] and h.h_x(16 + 4) == 3
    c = g.take()
    assert g.sns(c) == [40, 41, 42]
    g.answer(ACK, ba_psdu(0, 40, 7))
    st = [status(e) for e in g.statuses()]
    assert st[0][3:] == (6, 3) and all(e[3:] == (0, 0) for e in st[1:])   # 6 transmissions, 3 acked: on the first
    assert h.h_x(16 + 4) == 0 and h.h_x(24 + 4) == 0


def test_bar_ba_acks_count_for_the_earlier_ampdu(h):
    g = Rig(h)
    g.session(0, 60)
    for i in range(3):
        g.post(mpdu(60 + i, n=200), mcs=7)
    g.step()
    g.take()
    g.answer(NOACK)                                                 # no BA
    g.take()                                                        # the BAR
    g.answer(ACK, ba_psdu(0, 60, 0b011))
    st = [status(e) for e in g.statuses()]
    assert st == [(0, ACK, 1, 3, 2), (1, ACK, 1, 0, 0)]             # 3 sent, 2 acked (the BAR's BA)
    c = g.take()
    g.answer(ACK, ba_psdu(0, 62, 1))
    assert [status(e) for e in g.statuses()][2] == (2, ACK, 2, 1, 1)


def test_gain_words_follow_the_ppdu_mcs(h):
    """with the host's table (TXM 72..83) a fallback A-MPDU at MCS 3 (16-QAM) takes 16-QAM gains, not the request's
    MCS 6 (64-QAM) ones"""
    tab = h.h_gain()
    for i in range(12):
        tab[i] = 0x100 + i
    g = Rig(h)
    g.session(0, 20)
    g.post(mpdu(20, n=300), mcs=chain(6, 3, 1), rlim=3)
    g.step()
    c = g.take()
    assert c[12:15] == [0x100 + 9, 0x100 + 10, 0x100 + 11]          # 64-QAM
    g.answer(ACK, ba_psdu(0, 20, 0))
    c = g.take()
    expect_ht(h, c, 3, ampdu_len(c))
    assert c[12:15] == [0x100 + 6, 0x100 + 7, 0x100 + 8]            # 16-QAM


def test_edma_alignment_rules_hold_for_every_copy(h):
    """every window -> window copy (fresh, prebuilt, in front) is 32-octet aligned at both ends with a 32-multiple
    size (the 32-B accesses of wmac_tx.c vAtxCopy); 64-B accesses (config error ES 0xF0 on silicon, M4_MAC_BRINGUP
    P4) would also need 64-octet aligned MPDU starts: here 15 of 48 copies have them"""
    g = Rig(h)
    g.session(0, 0)
    for r in range(6):
        for i in range(5):
            g.post(mpdu(5 * r + i, n=300 + 97 * i + 13 * r), mcs=5)
        g.step()
        h.h_pre(32)
        while g.win[TXC + 31] != g.taken:
            g.take()
            g.answer(ACK, ba_psdu(0, 5 * r, 0b11111 if r % 2 else 0b10110))
            h.h_pre(32)
    assert h.h_copies() > 30 and h.h_mis32() == 0
    assert 0.25 < h.h_ok64() / h.h_copies() < 0.75
