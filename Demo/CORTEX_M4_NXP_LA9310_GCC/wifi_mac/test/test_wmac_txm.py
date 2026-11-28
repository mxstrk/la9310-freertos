# SPDX-License-Identifier: BSD-3-Clause
"""Host tests of the M4 TX manager's core (wifi_mac/wmac_txm.c + wmac_txphy.c, the firmware sources compiled for the
host with test/txm_shim.c; la9310-wifi docs/PH3.md). The VSPA side (an image built with make M4TX=1) is modelled here
from its contract: it takes the TX command once per new SEQ (word 31), and answers each attempt in its status block
(word 12 = result | SEQ << 8, word 15 = level, word 1 st_head + 1).

    python3 -m pytest -q Demo/CORTEX_M4_NXP_LA9310_GCC/wifi_mac/test/test_wmac_txm.py
"""
import ctypes as C
import os
import shutil
import subprocess

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
WM = os.path.dirname(HERE)
BUILD = os.path.join(HERE, "build")
TXC, SB = 0x68 // 4, 0x100 // 4
SEQ, FLAGS, REM, OFF0, N0, GAIN, PAR = 31, 2, 3, 8, 9, 12, 16
RQ_MAGIC = 0x51545834
TF_NEED_ACK, TF_DSSS, TF_CCA, TF_HT = 1, 2, 4, 16
ACK, NOACK, CCA_TO, DROPPED = 1, 2, 3, 4
# WmacTxm word offsets (wmac_txm.h)
T_BUSY, T_ATT, T_CW, T_SEQ, T_STH, T_LFSR, T_REISSUE, T_TAIL, T_SHEAD = 16, 17, 18, 19, 20, 21, 22, 23, 24
T_ATTEMPTS, T_ACKED, T_NOACK, T_CCA, T_DROPPED, T_RETRIES, T_BAD, T_KICKS, T_STALE = range(25, 34)


@pytest.fixture()
def h():
    os.makedirs(BUILD, exist_ok=True)
    so = os.path.join(BUILD, "libwmtxm.so")
    cc = os.environ.get("CC", "cc")
    if not shutil.which(cc):
        pytest.skip("no host C compiler")
    subprocess.run([cc, "-O1", "-g", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared", "-I", WM,
                    os.path.join(HERE, "txm_shim.c"), os.path.join(WM, "wmac_txm.c"), os.path.join(WM, "wmac_atx.c"), os.path.join(WM, "wmac_txphy.c"),
                    "-o", so], check=True)
    L = C.CDLL(so)
    for f in ("h_ring", "h_win", "h_stat", "h_t"):
        getattr(L, f).restype = C.POINTER(C.c_uint32)
    for f in ("h_step", "h_stage", "h_ofdm", "h_dsss", "h_t_words", "h_next", "h_wake", "h_ht"):
        getattr(L, f).restype = C.c_uint32
    L.h_init(0xACE1)
    for f in ("h_ring", "h_win", "h_stat"):
        p = getattr(L, f)()
        n = {"h_ring": 64, "h_win": 0x4000, "h_stat": 32}[f]
        for i in range(n):
            p[i] = 0
    return L


def lfsr(s):
    return (s >> 1) ^ 0xB400 if s & 1 else s >> 1


def post(h, k, flags, rate, ln, off0=0x1040, off1=0x1840, rlim=4, cw=(15, 1023), seed=0x5D, cookie=0xC0, gain=(1, 2, 3),
         short=0):
    r = h.h_ring()
    w = [RQ_MAGIC, flags | short << 8, rate, ln, off0, off1, rlim, cw[0] | cw[1] << 16, seed, cookie + k] + list(gain)
    for i in range(16):
        r[16 * (k & 3) + i] = w[i] if i < len(w) else 0


class Vspa:
    """the station's side: takes a command per new SEQ, answers it from a script"""
    def __init__(self, h):
        self.h, self.taken, self.cmds = h, 0, []

    def run(self, results, head):
        w = self.h.h_win()
        kicks = self.h.h_step(head)
        for res in results:
            assert w[TXC + SEQ] != self.taken, "no new command"
            self.taken = w[TXC + SEQ]
            self.cmds.append([w[TXC + i] for i in range(32)])
            w[SB + 12] = res | (self.taken << 8)
            w[SB + 15] = 0x3F000000
            w[SB + 1] += 1
            kicks += self.h.h_step(head)
        return kicks


def t(h, k):
    return h.h_t()[k]


def test_ofdm_ack_first_attempt(h):
    post(h, 0, TF_NEED_ACK | TF_CCA, 0xB, 100)
    v = Vspa(h)
    assert v.run([ACK], 1) == 1
    c = v.cmds[0]
    blk = (C.c_uint32 * 8)()
    assert h.h_ofdm(0xB, 100, 0x5D, blk) == (8 * 100 + 22 + 23) // 24
    assert c[PAR:PAR + 7] == list(blk)[:7]
    assert c[FLAGS] == TF_NEED_ACK | TF_CCA and c[GAIN:GAIN + 3] == [1, 2, 3]
    assert c[OFF0] == 0x1040 - 32 and c[N0] == ((32 + 100 + 36 + 7) & ~7) | 0x40000
    assert c[REM] == (lfsr(0xACE1) & 15) * 180
    s = h.h_stat()
    assert [s[0], s[1], s[2]] == [0xC0, ACK | 1 << 8, 0x3F000000]
    assert t(h, T_TAIL) == 1 and t(h, T_SHEAD) == 1 and t(h, T_BUSY) == 0 and t(h, T_ACKED) == 1


def test_noack_retries_cw_doubling_retry_copy(h):
    post(h, 0, TF_NEED_ACK, 0x9, 1500, rlim=4, cw=(15, 63))
    v = Vspa(h)
    v.run([NOACK, NOACK, NOACK, NOACK], 1)
    assert len(v.cmds) == 4
    x, cws = 0xACE1, [15, 31, 63, 63]
    for k, c in enumerate(v.cmds):
        x = lfsr(x)
        assert c[REM] == (x & cws[k]) * 180, k
        assert c[OFF0] == (0x1040 if k == 0 else 0x1840) - 32
    s = h.h_stat()
    assert s[1] == NOACK | 4 << 8 and t(h, T_RETRIES) == 3 and t(h, T_NOACK) == 1 and t(h, T_ATTEMPTS) == 4


def test_ack_on_second_attempt_then_next_request(h):
    post(h, 0, TF_NEED_ACK, 0xC, 300)
    post(h, 1, TF_NEED_ACK, 0xB, 40)
    v = Vspa(h)
    v.run([NOACK, ACK, ACK], 2)
    s = h.h_stat()
    assert s[0:2] == [0xC0, ACK | 2 << 8] and s[4:6] == [0xC1, ACK | 1 << 8]
    assert t(h, T_TAIL) == 2 and v.cmds[2][N0] & 0xFFFF == (32 + 40 + 36 + 7) & ~7


def test_cca_timeout_ends_the_request(h):
    post(h, 0, TF_NEED_ACK | TF_CCA, 0xB, 60)
    Vspa(h).run([CCA_TO], 1)
    assert h.h_stat()[1] == CCA_TO | 1 << 8 and t(h, T_CCA) == 1 and t(h, T_RETRIES) == 0


def test_dsss_plcp_words_in_front_of_each_copy(h):
    post(h, 0, TF_NEED_ACK | TF_DSSS, 2, 100, short=1)
    v = Vspa(h)
    v.run([NOACK, ACK], 1)
    blk, pl = (C.c_uint32 * 8)(), (C.c_uint32 * 6)()
    assert h.h_dsss(2, 1, 100, blk, pl) == (96 + 400) // 4
    w = h.h_win()
    for off in (0x1040, 0x1840):
        assert [w[(off - 24) // 4 + k] for k in range(6)] == list(pl)
    for k, c in enumerate(v.cmds):
        assert c[PAR:PAR + 6] == list(blk)[:6] and c[GAIN:GAIN + 3] == [0, 0, 0]
        assert c[N0] == ((32 + 100 + 7) & ~7) | 0x40000
        assert c[REM] % 400 == 0                      # the DSSS slot


def test_stale_answer_is_ignored(h):
    post(h, 0, TF_NEED_ACK, 0xB, 60)
    w = h.h_win()
    h.h_step(1)
    w[SB + 12] = ACK | (w[TXC + SEQ] + 5) << 8        # an answer for another SEQ
    w[SB + 1] += 1
    h.h_step(1)
    assert t(h, T_BUSY) == 1 and t(h, T_STALE) == 1 and t(h, T_SHEAD) == 0


def test_restart_reissues_the_attempt(h):
    post(h, 0, TF_NEED_ACK, 0xB, 60)
    w = h.h_win()
    h.h_step(1)
    s1 = w[TXC + SEQ]
    h.h_reset()
    assert w[TXC + SEQ] == 0 and t(h, T_REISSUE) == 1
    w[SB + 1] = 0                                     # the restarted image: st_head from 0
    assert h.h_step(1) == 1 and w[TXC + SEQ] == s1 + 1
    w[SB + 12] = ACK | w[TXC + SEQ] << 8
    w[SB + 1] = 1
    h.h_step(1)
    assert h.h_stat()[1] == ACK | 1 << 8 and t(h, T_ATTEMPTS) == 2


def test_bad_requests_are_dropped(h):
    post(h, 0, TF_NEED_ACK, 0xB, 2000)                # longer than the PSDU buffer
    post(h, 1, TF_NEED_ACK, 0xB, 60, off0=0x1044)     # not 32-byte aligned
    post(h, 2, TF_NEED_ACK, 0x3, 60)                  # not an OFDM rate code
    h.h_ring()[16 * 3] = 0                            # no magic
    assert h.h_step(4) == 0
    s = h.h_stat()
    assert [s[4 * k + 1] & 0xFF for k in range(4)] == [DROPPED] * 4 and t(h, T_BAD) == 4 and t(h, T_TAIL) == 4


def test_seq_wraps_at_24_bits_skipping_zero(h):
    h.h_t()[T_SEQ] = 0xFFFFFF
    post(h, 0, TF_NEED_ACK, 0xB, 60)
    h.h_step(1)
    assert h.h_win()[TXC + SEQ] == 1


def test_stage_blocks(h):
    n = h.h_stage(0x400, 0x5D, 1)
    w = h.h_win()
    assert n == 6 + 2 * 3 * 7
    blk, pl = (C.c_uint32 * 8)(), (C.c_uint32 * 6)()
    h.h_dsss(1, 0, 14, blk, pl)
    st = 0x400 // 4
    assert [w[st + 10 + k] for k in range(6)] == list(pl) and [w[st + 32 + k] for k in range(6)] == list(blk)[:6]
    o = st + 38
    for ln in (14, 32):
        for code in (0xB, 0xA, 0x9):
            h.h_ofdm(code, ln, 0x5D, blk)
            assert [w[o + k] for k in range(7)] == list(blk)[:7], (ln, code)
            o += 7
    assert h.h_stage(0x400, 0x5D, 0) == 27


def test_restart_with_st_head_unmoved_reissues_on_the_first_step(h):
    """PH3_HOST 4.1: the restarted image's st_head is 0 and was 0 -- the re-issue does not wait for an answer or a
    timeout: the first step after the reset builds it (the loader notifies the TX task after the wake)."""
    post(h, 0, TF_NEED_ACK, 0xB, 60)
    w = h.h_win()
    assert h.h_step(1) == 1 and w[SB + 1] == 0
    s1 = w[TXC + SEQ]
    h.h_reset()
    assert h.h_step(1) == 1 and w[TXC + SEQ] == s1 + 1 and t(h, T_REISSUE) == 0


def test_wake_compares_each_input_so_nothing_cancels(h):
    """PH3_HOST 4.2: the old wake word st_head ^ TM_HEAD ^ TM_GEN stays equal when st_head and TM_HEAD both go
    0 -> 1 in one idle interval; the per-input compare wakes. A restart (sequence + 1) wakes with nothing else moved."""
    old = lambda sth, head, gen: sth ^ head ^ gen
    assert old(0, 0, 1) == old(1, 1, 1)                    # the case that cancelled
    assert h.h_wake(0, 0, 1, 0) == 1                       # (first look)
    assert h.h_wake(0, 0, 1, 0) == 0                       # nothing moved: no wake
    assert h.h_wake(1, 1, 1, 0) == 1                       # st_head and the host's head together
    assert h.h_wake(1, 1, 1, 0) == 0
    assert h.h_wake(2, 2, 2, 0) == 1                       # all three at once
    assert h.h_wake(2, 2, 2, 1) == 1                       # a restart alone
    assert h.h_wake(2, 2, 2, 1) == 0


def test_next_index_lets_a_reattached_host_post_without_a_skip(h):
    """PH3_HOST 4.3: a host that re-attaches while request 0 is in work aligns its head to TM_NEXT (= tail + busy = 1),
    posts its first new request at index 1; the M4 finishes request 0, then takes request 1 (none skipped). TM_NEXT
    does not move when the request in work finishes."""
    post(h, 0, TF_NEED_ACK, 0xB, 60, cookie=0xA0)
    v = Vspa(h)
    assert h.h_step(1) == 1 and t(h, T_BUSY) == 1 and t(h, T_TAIL) == 0
    assert h.h_next() == 1                                 # TM_TAIL alone (0) would put the new request onto index 0
    head = h.h_next()                                      # the re-attached host: TM_HEAD := TM_NEXT
    post(h, 1, TF_NEED_ACK, 0xB, 80, cookie=0xA0)         # its first request: index 1, cookie 0xA1
    head += 1
    w = h.h_win()
    v.taken = w[TXC + SEQ]
    w[SB + 12] = ACK | (v.taken << 8)                      # the old request's answer
    w[SB + 1] += 1
    assert h.h_step(head) == 1                             # finishes 0, takes 1 in the same step
    assert t(h, T_TAIL) == 1 and t(h, T_BUSY) == 1 and h.h_next() == 2 and t(h, T_BAD) == 0
    v.run([ACK], head)
    s = h.h_stat()
    assert [s[0], s[4]] == [0xA0, 0xA1] and t(h, T_TAIL) == 2 and h.h_next() == 2


def test_host_head_behind_the_tail_takes_nothing(h):
    """a re-attach that read a stale index (head = tail - 1): no lap of stale ring entries (signed compare)"""
    post(h, 0, TF_NEED_ACK, 0xB, 60)
    Vspa(h).run([ACK], 1)
    assert t(h, T_TAIL) == 1
    assert h.h_step(0) == 0 and t(h, T_TAIL) == 1 and t(h, T_BAD) == 0 and t(h, T_DROPPED) == 0


def test_ht_request_block_and_flags(h):
    """an HT-mixed own frame (la9310-wifi docs/HT_TX.md): MCS in the rate word, the 11-word HT block in TXC 16..26, the
    VSPA's flags OFDM (TF_HT stays on the M4), the OFDM job with the 9 pad words, the OFDM slot; the aggregation bit
    (flags bit 9) reaches the HT-SIG; a legacy request after it leaves words 23..26 zero; MCS 8 is a bad request"""
    post(h, 0, TF_NEED_ACK | TF_CCA | TF_HT, 7, 1536)
    post(h, 1, TF_HT | 1 << 9, 3, 200)
    post(h, 2, TF_CCA, 0xB, 60)
    post(h, 3, TF_HT, 8, 100)
    v = Vspa(h)
    v.run([ACK, ACK, ACK], 4)
    blk = (C.c_uint32 * 12)()
    assert h.h_ht(7, 1536, 0x5D, 0, blk) == -(-(8 * 1536 + 22) // 260)
    c = v.cmds[0]
    assert c[PAR:PAR + 11] == list(blk)[:11]
    assert blk[3] == 1 << 24 | 1 << 20 | 6 << 16 | (48 + 9) and blk[6] == 0x5D | 10 << 24
    assert c[FLAGS] == TF_NEED_ACK | TF_CCA and c[N0] == ((32 + 1536 + 36 + 7) & ~7) | 0x40000
    assert c[REM] == (lfsr(0xACE1) & 15) * 180
    b2 = (C.c_uint32 * 12)()
    h.h_ht(3, 200, 0x5D, 1, b2)
    b3 = (C.c_uint32 * 12)()
    h.h_ht(3, 200, 0x5D, 0, b3)
    assert v.cmds[1][PAR:PAR + 11] == list(b2)[:11] and list(b2)[7:11] != list(b3)[7:11]
    assert v.cmds[2][PAR + 7:PAR + 11] == [0, 0, 0, 0] and v.cmds[2][PAR + 3] == 1 << 24 | 1 << 16 | (-(-(8 * 60 + 22) // 24) + 5)
    s = h.h_stat()
    assert s[4 * 3 + 1] & 0xFF == DROPPED and t(h, T_BAD) == 1
