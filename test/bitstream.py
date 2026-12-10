"""
Python Bitstream Compiler & Example Circuit Library for the 12-CLB Mini-FPGA.

Hardware fabric summary (matches src/project.v):
  - 12 CLBs in 3 feed-forward stages x 4 CLBs:
      Stage 0 (CLB 0..3):  pool = [ui_in[0..3], user_q[8..11]]
      Stage 1 (CLB 4..7):  pool = [clb_out[0..3], ui_in[4..7]]
      Stage 2 (CLB 8..11): pool = [clb_out[4..7], user_q[8..11]]
  - 18 config bits per CLB (216 bits total):
      bits [7:0]   : LUT3 truth table (indexed by {in2, in1, in0})
      bit  [8]     : use_dff (0 = combinational, 1 = registered user_q)
      bits [11:9]  : sel0 (3-bit index into stage pool)
      bits [14:12] : sel1
      bits [17:15] : sel2
  - Bitstream is shifted MSB-first into cfg_reg[215:0].
"""

from dataclasses import dataclass
from typing import Callable, List

NUM_CLBS = 12
BITS_PER_CLB = 18
TOTAL_CFG_BITS = NUM_CLBS * BITS_PER_CLB  # 216

# Named signal indices for each stage's 8-input routing pool
S0_UI0, S0_UI1, S0_UI2, S0_UI3 = 0, 1, 2, 3
S0_Q8, S0_Q9, S0_Q10, S0_Q11 = 4, 5, 6, 7

S1_C0, S1_C1, S1_C2, S1_C3 = 0, 1, 2, 3
S1_UI4, S1_UI5, S1_UI6, S1_UI7 = 4, 5, 6, 7

S2_C4, S2_C5, S2_C6, S2_C7 = 0, 1, 2, 3
S2_Q8, S2_Q9, S2_Q10, S2_Q11 = 4, 5, 6, 7


def lut3(fn: Callable[[int, int, int], int]) -> int:
    """Compile a 3-input boolean function f(a, b, c) -> {0,1} into an 8-bit LUT3."""
    table = 0
    for idx in range(8):
        a = (idx >> 0) & 1  # in0
        b = (idx >> 1) & 1  # in1
        c = (idx >> 2) & 1  # in2
        if fn(a, b, c) & 1:
            table |= 1 << idx
    return table


@dataclass
class CLBConfig:
    lut: int = 0
    use_dff: bool = False
    sel0: int = 0
    sel1: int = 0
    sel2: int = 0

    def pack(self) -> int:
        assert 0 <= self.lut <= 0xFF
        assert 0 <= self.sel0 <= 7
        assert 0 <= self.sel1 <= 7
        assert 0 <= self.sel2 <= 7
        return (
            (self.lut & 0xFF)
            | ((1 if self.use_dff else 0) << 8)
            | ((self.sel0 & 0x7) << 9)
            | ((self.sel1 & 0x7) << 12)
            | ((self.sel2 & 0x7) << 15)
        )


class MiniFPGABitstream:
    """Builder for 216-bit Mini-FPGA bitstreams."""

    def __init__(self) -> None:
        self.clbs: List[CLBConfig] = [CLBConfig() for _ in range(NUM_CLBS)]

    def set_clb(
        self,
        clb_idx: int,
        fn: Callable[[int, int, int], int],
        in0: int = 0,
        in1: int = 0,
        in2: int = 0,
        use_dff: bool = False,
    ) -> "MiniFPGABitstream":
        assert 0 <= clb_idx < NUM_CLBS
        self.clbs[clb_idx] = CLBConfig(
            lut=lut3(fn),
            use_dff=use_dff,
            sel0=in0,
            sel1=in1,
            sel2=in2,
        )
        return self

    def to_int(self) -> int:
        val = 0
        for i, clb in enumerate(self.clbs):
            val |= clb.pack() << (i * BITS_PER_CLB)
        return val

    def to_bits_msb_first(self) -> List[int]:
        val = self.to_int()
        return [(val >> bit) & 1 for bit in range(TOTAL_CFG_BITS - 1, -1, -1)]


# ---------------------------------------------------------------------------
# Example Bitstream Designs ("Programs" for the 12-CLB Mini-FPGA)
# ---------------------------------------------------------------------------

def build_counter4_with_enable() -> MiniFPGABitstream:
    """
    4-bit synchronous binary counter with enable on ui_in[0].
    Output: uo_out[3:0] = count[3:0] (Stage 2 registered Q[11:8]).
    Also exposes carry bits on uo_out[7:4].
    """
    bs = MiniFPGABitstream()
    # Stage 0: compute carry signals from enable (ui_in[0]) and Q[10:8]
    bs.set_clb(0, lambda en, _b, _c: en, in0=S0_UI0)
    bs.set_clb(1, lambda en, q0, _c: en & q0, in0=S0_UI0, in1=S0_Q8)
    bs.set_clb(2, lambda en, q0, q1: en & q0 & q1, in0=S0_UI0, in1=S0_Q8, in2=S0_Q9)
    bs.set_clb(3, lambda q2, _b, _c: q2, in0=S0_Q10)

    # Stage 1: pass c0, c1, c2 and compute c3 = c2 & q2
    bs.set_clb(4, lambda c0, _b, _c: c0, in0=S1_C0)
    bs.set_clb(5, lambda c1, _b, _c: c1, in0=S1_C1)
    bs.set_clb(6, lambda c2, _b, _c: c2, in0=S1_C2)
    bs.set_clb(7, lambda c2, q2, _c: c2 & q2, in0=S1_C2, in1=S1_C3)

    # Stage 2 (registered): Q[i] <= Q[i] ^ carry[i]
    bs.set_clb(8,  lambda q0, c0, _c: q0 ^ c0, in0=S2_Q8,  in1=S2_C4, use_dff=True)
    bs.set_clb(9,  lambda q1, c1, _c: q1 ^ c1, in0=S2_Q9,  in1=S2_C5, use_dff=True)
    bs.set_clb(10, lambda q2, c2, _c: q2 ^ c2, in0=S2_Q10, in1=S2_C6, use_dff=True)
    bs.set_clb(11, lambda q3, c3, _c: q3 ^ c3, in0=S2_Q11, in1=S2_C7, use_dff=True)
    return bs


def build_2bit_adder_and_logic() -> MiniFPGABitstream:
    """
    Purely combinational 2-bit full adder + bitwise XOR/AND:
      A = ui_in[1:0], B = ui_in[3:2], Cin = ui_in[4]
      Outputs:
        uo_out[4] (CLB4) = Sum[0]
        uo_out[5] (CLB5) = Carry0
        uo_out[0] (CLB8) = Sum[0]
        uo_out[1] (CLB9) = Sum[1]
        uo_out[2] (CLB10) = Cout
        uo_out[3] (CLB11) = Parity(A[0], A[1], B[0]) ^ B[1] (4-bit even parity of ui_in[3:0])
    """
    bs = MiniFPGABitstream()
    # Stage 0: pass A[0], A[1], B[0], B[1] and compute partial parity
    bs.set_clb(0, lambda a0, b0, _c: a0 ^ b0, in0=S0_UI0, in1=S0_UI2)          # p0 = A0 ^ B0
    bs.set_clb(1, lambda a0, b0, _c: a0 & b0, in0=S0_UI0, in1=S0_UI2)          # g0 = A0 & B0
    bs.set_clb(2, lambda a1, b1, _c: a1 ^ b1, in0=S0_UI1, in1=S0_UI3)          # p1 = A1 ^ B1
    bs.set_clb(3, lambda a1, b1, _c: a1 & b1, in0=S0_UI1, in1=S0_UI3)          # g1 = A1 & B1

    # Stage 1: incorporate Cin = ui_in[4]
    bs.set_clb(4, lambda p0, cin, _c: p0 ^ cin, in0=S1_C0, in1=S1_UI4)         # Sum0 = p0 ^ Cin
    bs.set_clb(5, lambda g0, p0, cin: g0 | (p0 & cin), in0=S1_C1, in1=S1_C0, in2=S1_UI4)  # C1
    bs.set_clb(6, lambda p1, _b, _c: p1, in0=S1_C2)                            # p1
    bs.set_clb(7, lambda g1, p0, p1: g1, in0=S1_C3, in1=S1_C0, in2=S1_C2)      # g1

    # Stage 2: finalize Sum1, Cout, and 3-bit XOR parity of (Sum0, p1, Cin) == parity(ui_in[3:0])
    bs.set_clb(8,  lambda s0, _b, _c: s0, in0=S2_C4)                           # Sum0
    bs.set_clb(9,  lambda p1, c1, _c: p1 ^ c1, in0=S2_C6, in1=S2_C5)           # Sum1
    bs.set_clb(10, lambda g1, p1, c1: g1 | (p1 & c1), in0=S2_C7, in1=S2_C6, in2=S2_C5)  # Cout
    bs.set_clb(11, lambda s0, p1, _c: s0 ^ p1, in0=S2_C4, in1=S2_C6)           # parity(ui_in[4:0])
    return bs


def build_sequence_detector_1011() -> MiniFPGABitstream:
    """
    Overlapping Mealy/Moore FSM detecting serial bit sequence '1011' on ui_in[0].
    State encoding in Stage 2 DFFs Q[9:8]:
      00 (0): idle
      01 (1): matched '1'
      10 (2): matched '10'
      11 (3): matched '101'
    Output:
      uo_out[4] (CLB4, comb) = match pulse (high when state==11 and ui_in[0]==1)
      uo_out[2] (CLB10, reg) = registered match pulse (1 cycle after '1011')
      uo_out[1:0] (CLB9:8)   = current FSM state Q[9:8]
    """
    bs = MiniFPGABitstream()

    def next_s0(x: int, s0: int, s1: int) -> int:
        # State transitions for overlapping '1011':
        # 00 +1->01, +0->00
        # 01 +1->01, +0->10
        # 10 +1->11, +0->00
        # 11 +1->01 (match!), +0->10
        state = (s1 << 1) | s0
        nxt = {
            (0, 0): 0, (0, 1): 1,
            (1, 0): 2, (1, 1): 1,
            (2, 0): 0, (2, 1): 3,
            (3, 0): 2, (3, 1): 1,
        }[(state, x)]
        return nxt & 1

    def next_s1(x: int, s0: int, s1: int) -> int:
        state = (s1 << 1) | s0
        nxt = {
            (0, 0): 0, (0, 1): 1,
            (1, 0): 2, (1, 1): 1,
            (2, 0): 0, (2, 1): 3,
            (3, 0): 2, (3, 1): 1,
        }[(state, x)]
        return (nxt >> 1) & 1

    # Stage 0: next-state and match logic from (ui_in[0], Q8, Q9)
    bs.set_clb(0, next_s0, in0=S0_UI0, in1=S0_Q8, in2=S0_Q9)
    bs.set_clb(1, next_s1, in0=S0_UI0, in1=S0_Q8, in2=S0_Q9)
    bs.set_clb(2, lambda x, s0, s1: x & s0 & s1, in0=S0_UI0, in1=S0_Q8, in2=S0_Q9)

    # Stage 1: pass signals through (CLB4 = combinational match on uo_out[4])
    bs.set_clb(4, lambda m, _b, _c: m, in0=S1_C2)
    bs.set_clb(5, lambda ns0, _b, _c: ns0, in0=S1_C0)
    bs.set_clb(6, lambda ns1, _b, _c: ns1, in0=S1_C1)

    # Stage 2: state DFFs Q8, Q9 and registered match Q10
    bs.set_clb(8,  lambda ns0, _b, _c: ns0, in0=S2_C5, use_dff=True)
    bs.set_clb(9,  lambda ns1, _b, _c: ns1, in0=S2_C6, use_dff=True)
    bs.set_clb(10, lambda m, _b, _c: m,     in0=S2_C4, use_dff=True)
    return bs


def build_shift_register_3stage() -> MiniFPGABitstream:
    """
    3-stage pipelined 4-bit shift register:
      ui_in[3:0] -> Stage 0 (Q[3:0]) -> Stage 1 (Q[7:4]) -> Stage 2 (Q[11:8])
    Verifies registered operation across ALL 12 CLBs simultaneously.
    """
    bs = MiniFPGABitstream()
    for i in range(4):
        bs.set_clb(i,     lambda a, _b, _c: a, in0=i, use_dff=True)
        bs.set_clb(4 + i, lambda a, _b, _c: a, in0=i, use_dff=True)
        bs.set_clb(8 + i, lambda a, _b, _c: a, in0=i, use_dff=True)
    return bs


def build_lfsr4() -> MiniFPGABitstream:
    """
    4-bit maximal-length XNOR LFSR (period = 15, self-starting from 0000!)
    Polynomial: x^4 + x^3 + 1 (feedback = ~(q3 ^ q2))
    State in Stage 2 Q[11:8], visible on uo_out[3:0].
    """
    bs = MiniFPGABitstream()
    # Stage 0: compute XNOR feedback ~(Q11 ^ Q10)
    bs.set_clb(0, lambda q3, q2, _c: (~(q3 ^ q2)) & 1, in0=S0_Q11, in1=S0_Q10)
    # Stage 1: pass feedback to Stage 2
    bs.set_clb(4, lambda fb, _b, _c: fb, in0=S1_C0)
    # Stage 2: shift Q8 <- fb, Q9 <- Q8, Q10 <- Q9, Q11 <- Q10
    bs.set_clb(8,  lambda fb, _b, _c: fb, in0=S2_C4,  use_dff=True)
    bs.set_clb(9,  lambda q0, _b, _c: q0, in0=S2_Q8,  use_dff=True)
    bs.set_clb(10, lambda q1, _b, _c: q1, in0=S2_Q9,  use_dff=True)
    bs.set_clb(11, lambda q2, _b, _c: q2, in0=S2_Q10, use_dff=True)
    return bs


if __name__ == "__main__":
    for name, fn in [
        ("counter4", build_counter4_with_enable),
        ("adder2", build_2bit_adder_and_logic),
        ("seq1011", build_sequence_detector_1011),
        ("shift3", build_shift_register_3stage),
        ("lfsr4", build_lfsr4),
    ]:
        val = fn().to_int()
        print(f"{name:10s}: 0x{val:054x}")
