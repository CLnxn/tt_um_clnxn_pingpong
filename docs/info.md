<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Combo Breakout is a 1-player block-clearing Pong (Breakout) game rendered at 640×480 @ 60 Hz VGA using 6-bit RGB222 color.

- **32 bricks** are arranged in 4 rows × 8 columns.
- **Rally combo scoring:** Each brick cleared before the ball touches the paddle again increments the combo multiplier (`1` to `9`) and adds `combo` points to the 3-digit score (`+1`, `+2`, `+3`, ...), rewarding multi-brick bounces. Hitting the paddle or missing the ball resets the combo back to `0`.
- **Paddle aiming:** Hitting the left or right third of the paddle steers the ball left or right.
- **On-screen HUD:** Displays the 3-digit score on the top-left and a glowing combo bar + multiplier digit on the top-right. Clearing all 32 bricks turns the border green.

## How to test

Connect a TinyVGA PMOD to the output header (`uo_out`), supply a 25.175 MHz clock, and release reset (`rst_n = 1`):

- `ui_in[0]`: Move paddle left
- `ui_in[1]`: Move paddle right
- `ui_in[2]`: Restart game

## External hardware

- [TinyVGA PMOD](https://github.com/mole99/tiny-vga) connected to `uo_out[7:0]`
- 3 pushbuttons or switches on `ui_in[2:0]` for paddle control and restart
