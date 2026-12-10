# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from bitstream import (
    MiniFPGABitstream,
    S0_UI0,
    S0_UI1,
    S0_UI2,
    S1_C0,
    S1_UI4,
    S2_C4,
    TOTAL_CFG_BITS,
    build_2bit_adder_and_logic,
    build_counter4_with_enable,
    build_lfsr4,
    build_sequence_detector_1011,
    build_shift_register_3stage,
)


def make_uio_in(cfg_en=0, cfg_clk=0, cfg_data=0, user_rst=0, user_pause=0):
    return (
        ((cfg_en & 1) << 0)
        | ((cfg_clk & 1) << 1)
        | ((cfg_data & 1) << 2)
        | ((user_rst & 1) << 3)
        | ((user_pause & 1) << 4)
    )


async def reset_chip(dut):
    """Global active-low reset of the entire chip (clears config and user DFFs)."""
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def shift_bits(dut, bits_msb_first, user_rst=0):
    """Shift a sequence of bits into cfg_reg and return the bits shifted out on cfg_out."""
    dut.uio_in.value = make_uio_in(cfg_en=1, cfg_clk=0, cfg_data=0, user_rst=user_rst)
    await ClockCycles(dut.clk, 2)

    shifted_out = []
    for bit in bits_msb_first:
        # Capture current MSB (cfg_out = uio_out[5]) before it is shifted out
        shifted_out.append((int(dut.uio_out.value) >> 5) & 1)
        # Rising edge of cfg_clk (held 2 clk cycles so edge detector fires)
        dut.uio_in.value = make_uio_in(
            cfg_en=1, cfg_clk=1, cfg_data=bit, user_rst=user_rst
        )
        await ClockCycles(dut.clk, 2)
        # Falling edge of cfg_clk
        dut.uio_in.value = make_uio_in(
            cfg_en=1, cfg_clk=0, cfg_data=bit, user_rst=user_rst
        )
        await ClockCycles(dut.clk, 1)

    # Exit config mode
    dut.uio_in.value = make_uio_in(cfg_en=0, cfg_clk=0, cfg_data=0, user_rst=user_rst)
    await ClockCycles(dut.clk, 1)
    return shifted_out


async def load_bitstream(dut, bs: MiniFPGABitstream, clear_user_q=True):
    """Load a 216-bit MiniFPGABitstream and optionally reset user DFFs."""
    await shift_bits(dut, bs.to_bits_msb_first(), user_rst=1 if clear_user_q else 0)
    if clear_user_q:
        dut.uio_in.value = make_uio_in(user_rst=1)
        await ClockCycles(dut.clk, 2)
        dut.uio_in.value = make_uio_in(user_rst=0)
        await Timer(1, unit="ns")


@cocotb.test()
async def test_reset_and_io_directions(dut):
    """Verify uio_oe pin directions and clean zero state after global reset."""
    clock = Clock(dut.clk, 20, unit="ns")  # 50 MHz
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    assert int(dut.uio_oe.value) == 0b1110_0000
    assert int(dut.uo_out.value) == 0
    assert (int(dut.uio_out.value) >> 5) & 0x7 == 0


@cocotb.test()
async def test_config_scan_chain_loopback(dut):
    """Verify all 216 config flip-flops via serial scan-in -> cfg_out loopback."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Deterministic pseudo-random 216-bit pattern
    pattern = [((i * 73 + 19) ^ (i >> 2)) & 1 for i in range(TOTAL_CFG_BITS)]
    first_out = await shift_bits(dut, pattern)
    assert first_out == [0] * TOTAL_CFG_BITS, "Expected zeros after reset"

    # Toggle cfg_clk while cfg_en=0 and verify config is NOT corrupted
    for _ in range(5):
        dut.uio_in.value = make_uio_in(cfg_en=0, cfg_clk=1, cfg_data=1)
        await ClockCycles(dut.clk, 2)
        dut.uio_in.value = make_uio_in(cfg_en=0, cfg_clk=0, cfg_data=1)
        await ClockCycles(dut.clk, 1)

    # Shift out by pushing 216 zeros and compare bit-for-bit
    readback = await shift_bits(dut, [0] * TOTAL_CFG_BITS)
    assert readback == pattern, "Scan-chain readback mismatch!"


@cocotb.test()
async def test_lut3_and_routing_exhaustive(dut):
    """Test arbitrary asymmetric LUT3 truth tables across Stage 0 -> 1 -> 2."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    # Asymmetric 3-input function: f(a, b, c) = (a & ~b) | (b & c)
    fn_s0 = lambda a, b, c: (a & (b ^ 1)) | (b & c)
    bs = MiniFPGABitstream()
    bs.set_clb(0, fn_s0, in0=S0_UI0, in1=S0_UI1, in2=S0_UI2)  # Stage 0 -> uio_out[6]
    bs.set_clb(4, lambda c0, u4, _c: c0 ^ u4, in0=S1_C0, in1=S1_UI4)  # Stage 1 -> uo_out[4]
    bs.set_clb(8, lambda c4, _b, _c: c4 ^ 1, in0=S2_C4)  # Stage 2 -> uo_out[0]
    await load_bitstream(dut, bs)

    for ui in range(32):  # sweep ui_in[4:0]
        dut.ui_in.value = ui
        await Timer(2, unit="ns")
        a = (ui >> 0) & 1
        b = (ui >> 1) & 1
        c = (ui >> 2) & 1
        u4 = (ui >> 4) & 1
        exp_c0 = fn_s0(a, b, c)
        exp_c4 = exp_c0 ^ u4
        exp_c8 = exp_c4 ^ 1

        got_c0 = (int(dut.uio_out.value) >> 6) & 1
        got_c4 = (int(dut.uo_out.value) >> 4) & 1
        got_c8 = (int(dut.uo_out.value) >> 0) & 1
        assert got_c0 == exp_c0, f"Stage 0 mismatch for ui={ui:05b}"
        assert got_c4 == exp_c4, f"Stage 1 mismatch for ui={ui:05b}"
        assert got_c8 == exp_c8, f"Stage 2 mismatch for ui={ui:05b}"


@cocotb.test()
async def test_counter4_enable_pause_user_rst(dut):
    """Load 4-bit counter bitstream; test enable, wrap-around, pause, and user_rst."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await load_bitstream(dut, build_counter4_with_enable())
    assert (int(dut.uo_out.value) & 0xF) == 0

    # Enable counting (ui_in[0] = 1) for 20 cycles -> wraps 0..15..0..4
    dut.ui_in.value = 1
    for expected in range(1, 21):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        assert (int(dut.uo_out.value) & 0xF) == (expected & 0xF)

    # Disable via ui_in[0] = 0 -> count must hold at 4
    dut.ui_in.value = 0
    await ClockCycles(dut.clk, 4)
    await Timer(1, unit="ns")
    assert (int(dut.uo_out.value) & 0xF) == 4

    # Re-enable ui_in[0] = 1 but assert user_pause -> must stay at 4
    dut.ui_in.value = 1
    dut.uio_in.value = make_uio_in(user_pause=1)
    await ClockCycles(dut.clk, 4)
    await Timer(1, unit="ns")
    assert (int(dut.uo_out.value) & 0xF) == 4

    # Pulse user_rst -> clears user DFFs to 0 WITHOUT erasing bitstream!
    dut.uio_in.value = make_uio_in(user_rst=1)
    await ClockCycles(dut.clk, 2)
    dut.uio_in.value = make_uio_in(user_rst=0)
    await Timer(1, unit="ns")
    assert (int(dut.uo_out.value) & 0xF) == 0

    # Resume counting immediately (proves bitstream survived user_rst)
    for expected in range(1, 6):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        assert (int(dut.uo_out.value) & 0xF) == expected


@cocotb.test()
async def test_reprogram_2bit_adder_and_parity(dut):
    """Reprogram FPGA into 2-bit full adder + 5-bit parity; exhaustively verify all 32 inputs."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await load_bitstream(dut, build_2bit_adder_and_logic())

    for a in range(4):
        for b in range(4):
            for cin in range(2):
                ui = (cin << 4) | (b << 2) | a
                dut.ui_in.value = ui
                await Timer(2, unit="ns")

                total = a + b + cin
                exp_sum = total & 0x3
                exp_cout = (total >> 2) & 1
                exp_parity = bin(ui).count("1") & 1

                uo = int(dut.uo_out.value)
                assert (uo & 0x3) == exp_sum, f"Sum mismatch for a={a}, b={b}, cin={cin}"
                assert ((uo >> 2) & 1) == exp_cout, f"Cout mismatch for a={a}, b={b}, cin={cin}"
                assert ((uo >> 3) & 1) == exp_parity, f"Parity mismatch for ui={ui:05b}"


@cocotb.test()
async def test_reprogram_sequence_detector_1011(dut):
    """Reprogram FPGA into overlapping '1011' sequence detector FSM and verify detections."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await load_bitstream(dut, build_sequence_detector_1011())

    # Input stream with overlapping '1011' matches at indices 4 and 7
    stream = [0, 1, 0, 1, 1, 0, 1, 1, 1, 0, 1, 0, 1, 1]
    expected_comb_match = [0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0, 0, 0, 1]

    prev_match = 0
    for idx, bit in enumerate(stream):
        dut.ui_in.value = bit
        await Timer(2, unit="ns")
        uo = int(dut.uo_out.value)
        comb_match = (uo >> 4) & 1
        reg_match = (uo >> 2) & 1
        assert comb_match == expected_comb_match[idx], f"Comb match error at idx={idx}"
        assert reg_match == prev_match, f"Reg match error at idx={idx}"
        prev_match = comb_match
        await RisingEdge(dut.clk)


@cocotb.test()
async def test_3stage_pipelined_shift_register(dut):
    """Verify registered DFF operation across ALL 12 CLBs in a 3-stage pipeline."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await load_bitstream(dut, build_shift_register_3stage())

    nibbles = [0xA, 0x5, 0xF, 0x3, 0x9, 0x0, 0xC]
    pipe = [0, 0, 0]
    for nib in nibbles:
        dut.ui_in.value = nib
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        pipe = [nib, pipe[0], pipe[1]]

        uo = int(dut.uo_out.value)
        uio = int(dut.uio_out.value)
        assert ((uio >> 6) & 0x3) == (pipe[0] & 0x3), "Stage 0 pipeline mismatch"
        assert ((uo >> 4) & 0xF) == pipe[1], "Stage 1 pipeline mismatch"
        assert (uo & 0xF) == pipe[2], "Stage 2 pipeline mismatch"


@cocotb.test()
async def test_lfsr4_maximal_period(dut):
    """Verify 4-bit XNOR LFSR self-starts from 0 and visits all 15 states before repeating."""
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())
    await reset_chip(dut)

    await load_bitstream(dut, build_lfsr4())

    seen = []
    for _ in range(15):
        seen.append(int(dut.uo_out.value) & 0xF)
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")

    assert len(set(seen)) == 15, f"Expected 15 unique LFSR states, got {seen}"
    assert 0xF not in seen, "XNOR LFSR must not enter lock-up state 0xF"
    assert (int(dut.uo_out.value) & 0xF) == seen[0], "LFSR did not repeat after 15 cycles"
