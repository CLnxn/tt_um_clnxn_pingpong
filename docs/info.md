<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is a **12-CLB Layered Mini-FPGA** fabricated as a real reconfigurable digital fabric on a `1x1` Tiny Tapeout tile.

- **12 Configurable Logic Blocks (CLBs)** arranged in **3 feed-forward stages × 4 CLBs**:
  - **Stage 0 (`CLB[0..3]`):** Routing pool `{user_q[11:8], ui_in[3:0]}`
  - **Stage 1 (`CLB[4..7]`):** Routing pool `{ui_in[7:4], clb_out[3:0]}`
  - **Stage 2 (`CLB[8..11]`):** Routing pool `{user_q[11:8], clb_out[7:4]}`
- **Each CLB** contains a **3-input LUT (8 bits)**, a **bypassable user DFF (1 bit)**, and **three 8:1 input routing muxes (9 bits)** — 18 configuration bits per CLB (**216 bits total**).
- **Zero combinational loops:** Feedback is only routed from registered `user_q[11:8]` flip-flop outputs, guaranteeing clean static timing analysis in LibreLane while supporting arbitrary synchronous FSMs, counters, shift registers, LFSRs, and combinational glue logic.
- **Single clock domain:** `CFG_CLK` (`uio_in[1]`) is synchronously rising-edge detected on `clk`. Asserting `USER_RST` (`uio_in[3]`) resets only the 12 user flip-flops while preserving the loaded bitstream.

## How to test

1. Release global reset (`rst_n = 1`).
2. Assert `CFG_EN = 1` (`uio_in[0]`), shift a **216-bit bitstream MSB-first** into `CFG_DATA` (`uio_in[2]`) by toggling `CFG_CLK` (`uio_in[1]`). Read back `CFG_OUT` (`uio_out[5]`) after 216 shifts to verify scan-chain integrity.
3. Deassert `CFG_EN = 0` to enter run mode. Pulse `USER_RST` (`uio_in[3]`) to clear user flip-flops without erasing configuration, or assert `USER_PAUSE` (`uio_in[4]`) to freeze user state.
4. Drive `ui_in[7:0]` and observe outputs on `uo_out[7:0]` (`{CLB[7:4], CLB[11:8]}`) and `uio_out[7:6]` (`{CLB[1], CLB[0]}`).

Example bitstreams (4-bit counter with enable, 2-bit full adder + parity, `'1011'` sequence detector FSM, 3-stage shift register, and 4-bit maximal-length LFSR) are provided in `test/bitstream.py`.

## External hardware

No special external hardware is required — the Tiny Tapeout demo board's onboard RP2040 can shift bitstreams over `uio[2:0]` and test designs directly via `ui_in`/`uo_out`.
