# SPDX-License-Identifier: BSD-3-Clause
"""Host tests of ATX3 (la9310-wifi docs/W34_RC3.md) on the firmware's wmac_atx.c:

* a probe's solo MPDU answered by the AP's ACK counts as acked although no record says so (on silicon the M4 RX
  task notes only Block Acks: iWmacRxBa gives -1 for the ACK's record, 0 before it is forwarded); W33: every acked probe
  went as "unanswered" (ba_bad), minstrel_ht saw 0 % at each probe rate and stayed at MCS 0;
* an MPDU behind the BA's SSN (the recipient's WinStartR has passed it) is delivered, not sent again;
* the tries of a PPDU without BA count for the minstrel_ht report only when the BAR's BA tells.

    python3 -m pytest -q Demo/CORTEX_M4_NXP_LA9310_GCC/wifi_mac/test/test_wmac_atx3.py
"""
from test_wmac_atx import ACK, NOACK, TF_AGG, TF_CCA, TF_HT, TF_NEED_ACK, TXC, Rig, ba_psdu, h, mpdu  # noqa: F401
from test_wmac_atx2 import TF_SOLO, _ext, chain, status  # noqa: F401  (_ext: the rig's extra restypes)

X_SOLO_ACKS, X_BEHIND = 9, 10
C_BA_OK, C_BA_BAD, C_WAITS = 2, 8, 9


def answer_gone(g, res):
    """the answer names record k, which the RX task forwarded but did not note (no Block Ack: the AP's ACK)"""
    g.h.h_rec_ok()[g.rec_k & 63] = 2
    r = g.answer(res)
    g.rec_k += 1
    return r


def idle(g):
    return g.win[TXC + 31] == g.taken


def probe(g, sn, mcs=5):
    g.post(mpdu(sn, n=600), mcs=chain(mcs, 3, 1), flags=TF_NEED_ACK | TF_CCA | TF_HT | TF_AGG | TF_SOLO, rlim=6)


def test_probe_acked_without_a_record_is_acked(h):
    """silicon: the ACK's record is forwarded to the host but not noted -> acked at once, its own report 1 / 1, no
    second transmission, not a bad BA"""
    g = Rig(h)
    g.session(0, 500)
    probe(g, 500)
    assert g.step() == 1
    c = g.take()
    assert c[2] == TF_NEED_ACK | TF_CCA
    answer_gone(g, ACK)
    assert [status(e) for e in g.statuses()] == [(0, ACK, 1, 1, 1)]
    assert h.h_x(X_SOLO_ACKS) == 1 and h.h_cnt(C_BA_BAD) == 0 and idle(g)


def test_probe_acked_before_its_record_landed_does_not_wait(h):
    """the record not mirrored yet (iWmacRxBa 0): a solo does not wait for it (there is no BA to read)"""
    g = Rig(h)
    g.session(0, 510)
    probe(g, 510, mcs=6)
    g.step()
    g.take()
    w0 = h.h_cnt(C_WAITS)
    g.answer(ACK)                                                   # no record at all
    assert [status(e) for e in g.statuses()] == [(0, ACK, 1, 1, 1)]
    assert h.h_cnt(C_WAITS) == w0 and h.h_x(X_SOLO_ACKS) == 1


def test_probe_not_acked_still_falls_back(h):
    g = Rig(h)
    g.session(0, 520)
    probe(g, 520, mcs=7)
    g.step()
    g.take()
    g.answer(NOACK)
    c = g.take()
    assert g.sns(c) == [520]
    g.answer(ACK, ba_psdu(0, 520, 1))
    assert [status(e) for e in g.statuses()] == [(0, ACK, 2, 1, 0)] and h.h_x(X_SOLO_ACKS) == 0


def test_mpdu_behind_the_ba_ssn_is_delivered(h):
    """the A-MPDU 600..602, the AP's BA starts at 601 (its WinStartR passed 600): 600 is done, not sent again"""
    g = Rig(h)
    g.session(0, 600)
    for i in range(3):
        g.post(mpdu(600 + i, n=300), mcs=4)
    g.step()
    g.take()
    g.answer(ACK, ba_psdu(0, 601, 0b11))
    st = [status(e) for e in g.statuses()]
    assert [e[:3] for e in st] == [(0, ACK, 1), (1, ACK, 1), (2, ACK, 1)]
    assert h.h_x(X_BEHIND) == 1 and idle(g)
    assert st[0][3:] == (3, 3)                                      # (the report: 3 transmissions, 3 delivered)


def test_tries_without_any_answer_are_not_counted(h):
    """no BA and no BA to either BAR: the A-MPDU's tries stay out of the report; the next try counts"""
    g = Rig(h)
    g.session(0, 700)
    for i in range(2):
        g.post(mpdu(700 + i, n=300), mcs=4, rlim=6)
    g.step()
    g.take()
    g.answer(NOACK)                                                 # no BA
    assert h.h_x(16 + 4) == 0                                       # (not yet counted)
    g.take()                                                        # BAR 1
    g.answer(NOACK)
    g.take()                                                        # BAR 2
    g.answer(NOACK)
    assert h.h_x(16 + 4) == 0                                       # nobody answered: not counted
    c = g.take()
    assert g.sns(c) == [700, 701]
    g.answer(ACK, ba_psdu(0, 700, 0b11))
    st = [status(e) for e in g.statuses()]
    assert [e[:3] for e in st] == [(0, ACK, 2), (1, ACK, 2)] and st[0][3:] == (2, 2)


def test_tries_without_ba_count_with_the_bar_answer(h):
    g = Rig(h)
    g.session(0, 800)
    for i in range(3):
        g.post(mpdu(800 + i, n=300), mcs=4, rlim=6)
    g.step()
    g.take()
    g.answer(NOACK)
    g.take()                                                        # the BAR
    g.answer(ACK, ba_psdu(0, 800, 0b101))
    st = [status(e) for e in g.statuses()]
    assert st[0] == (0, ACK, 1, 3, 2) and h.h_x(16 + 4) == 0       # 3 counted with the BAR's BA, 2 acked
