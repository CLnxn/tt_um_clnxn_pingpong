# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")

    # 25 MHz VGA pixel clock (40 ns period)
    clock = Clock(dut.clk, 40, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset
    dut._log.info("Reset")
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)

    # Bidirectional pins should be disabled (input mode)
    assert int(dut.uio_oe.value) == 0
    assert int(dut.uio_out.value) == 0

    dut._log.info("Verify VGA horizontal sync pulse over one scanline")
    hsync_seen_low = False
    hsync_seen_high = False
    for _ in range(850):
        await ClockCycles(dut.clk, 1)
        uo = int(dut.uo_out.value)
        hsync = (uo >> 7) & 1
        if hsync == 0:
            hsync_seen_low = True
        else:
            hsync_seen_high = True

    assert hsync_seen_low, "HSYNC never went low during a full scanline"
    assert hsync_seen_high, "HSYNC never went high during a full scanline"
