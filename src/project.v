/*
 * Combo Breakout - 1-Player Block-Clearing Pong for Tiny Tapeout VGA
 * Controls:
 *   ui_in[0] = Paddle Left
 *   ui_in[1] = Paddle Right
 *   ui_in[2] = Restart Game
 */

`default_nettype none

module tt_um_clnxn_pingpong(
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs
  input  wire [7:0] uio_in,   // IOs: Input path
  output wire [7:0] uio_out,  // IOs: Output path
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when powered
  input  wire       clk,      // 25.175 MHz pixel clock
  input  wire       rst_n     // active-low reset
);

  // VGA signals
  wire hsync, vsync, video_active;
  wire [9:0] pix_x, pix_y;
  reg  [1:0] R, G, B;

  // TinyVGA PMOD pinout
  assign uo_out  = {hsync, B[0], G[0], R[0], vsync, B[1], G[1], R[1]};
  assign uio_out = 8'd0;
  assign uio_oe  = 8'd0;

  hvsync_generator hvsync_gen(
    .clk(clk),
    .reset(~rst_n),
    .hsync(hsync),
    .vsync(vsync),
    .display_on(video_active),
    .hpos(pix_x),
    .vpos(pix_y)
  );

  // -------------------------------------------------------------------------
  // Game State
  // -------------------------------------------------------------------------
  reg        vsync_prev;
  wire       frame_tick = vsync & ~vsync_prev;

  reg [31:0] bricks;          // 4 rows x 8 cols (1 = alive)
  reg [9:0]  paddle_x;        // Paddle X (width = 96, Y = 432..443)
  reg [9:0]  ball_x, ball_y;  // Ball top-left (8x8 px)
  reg        ball_dx, ball_dy;// 0 = right/down, 1 = left/up

  reg [3:0]  combo;           // Bricks cleared since last paddle hit (0..9)
  reg [3:0]  sc0, sc1, sc2;   // 3-digit BCD score (ones, tens, hundreds)

  wire all_cleared = (bricks == 32'd0);

  // Next ball position & center for collision detection
  wire [9:0] next_x = ball_dx ? (ball_x - 10'd3) : (ball_x + 10'd3);
  wire [9:0] next_y = ball_dy ? (ball_y - 10'd3) : (ball_y + 10'd3);
  wire [9:0] cx     = next_x + 10'd4;
  wire [9:0] cy     = next_y + 10'd4;

  // Brick grid bounds: X in [64, 576), Y in [64, 192) -> 8x4 bricks of 64x32 px
  wire       in_grid   = (cx >= 10'd64) && (cx < 10'd576) &&
                         (cy >= 10'd64) && (cy < 10'd192);
  wire [9:0] cx_off    = cx - 10'd64;
  wire [9:0] cy_off    = cy - 10'd64;
  wire [4:0] hit_idx   = {cy_off[6:5], cx_off[8:6]};
  wire       hit_brick = in_grid && bricks[hit_idx];
  wire       hit_side  = (cx_off[5:0] < 6'd6 || cx_off[5:0] >= 6'd58) &&
                         (cy_off[4:0] >= 5'd4 && cy_off[4:0] < 5'd28);

  wire [3:0] combo_next = (combo < 4'd9) ? (combo + 4'd1) : 4'd9;

  // -------------------------------------------------------------------------
  // Game Update (once per frame on vsync rising edge)
  // -------------------------------------------------------------------------
  always @(posedge clk) begin
    if (!rst_n || ui_in[2]) begin
      vsync_prev <= 1'b0;
      bricks     <= 32'hFFFF_FFFF;
      paddle_x   <= 10'd272;
      ball_x     <= 10'd316;
      ball_y     <= 10'd360;
      ball_dx    <= 1'b0;
      ball_dy    <= 1'b1; // Start moving upward
      combo      <= 4'd0;
      sc0        <= 4'd0;
      sc1        <= 4'd0;
      sc2        <= 4'd0;
    end else begin
      vsync_prev <= vsync;

      if (frame_tick) begin
        // 1. Paddle movement (speed = 5 px/frame)
        if (ui_in[0] && paddle_x > 10'd16)
          paddle_x <= paddle_x - 10'd5;
        else if (ui_in[1] && paddle_x < 10'd528)
          paddle_x <= paddle_x + 10'd5;

        // 2. Ball movement & collisions (freeze ball once all bricks cleared)
        if (!all_cleared) begin
          ball_x <= next_x;
          ball_y <= next_y;

          // Left / Right walls
          if (ball_dx && ball_x <= 10'd16)
            ball_dx <= 1'b0;
          else if (!ball_dx && ball_x >= 10'd616)
            ball_dx <= 1'b1;

          // Top wall (below HUD)
          if (ball_dy && ball_y <= 10'd44)
            ball_dy <= 1'b0;

          // Paddle bounce -> resets combo multiplier
          if (!ball_dy &&
              next_y + 10'd8 >= 10'd432 && next_y <= 10'd444 &&
              next_x + 10'd8 >= paddle_x && next_x < paddle_x + 10'd96) begin
            ball_dy <= 1'b1;
            combo   <= 4'd0;
            // Aim left/right based on where ball hits paddle
            if (cx < paddle_x + 10'd32)
              ball_dx <= 1'b1;
            else if (cx >= paddle_x + 10'd64)
              ball_dx <= 1'b0;
          end

          // Missed paddle (bottom of screen) -> respawn ball & reset combo
          if (!ball_dy && ball_y >= 10'd468) begin
            ball_x  <= paddle_x + 10'd44;
            ball_y  <= 10'd416;
            ball_dy <= 1'b1;
            combo   <= 4'd0;
          end

          // Brick hit -> clear brick, increment combo, add combo_next to score
          if (hit_brick) begin
            bricks[hit_idx] <= 1'b0;
            if (hit_side)
              ball_dx <= ~ball_dx;
            else
              ball_dy <= ~ball_dy;

            combo <= combo_next;

            // BCD score += combo_next (1..9)
            if ({1'b0, sc0} + {1'b0, combo_next} >= 5'd10) begin
              sc0 <= sc0 + combo_next - 4'd10;
              if (sc1 == 4'd9) begin
                sc1 <= 4'd0;
                if (sc2 < 4'd9) sc2 <= sc2 + 4'd1;
              end else begin
                sc1 <= sc1 + 4'd1;
              end
            end else begin
              sc0 <= sc0 + combo_next;
            end
          end
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Tiny 3x5 Pixel Font for HUD Digits (0..9)
  // -------------------------------------------------------------------------
  function [14:0] digit_bitmap(input [3:0] d);
    case (d)
      4'd0: digit_bitmap = 15'b111_101_101_101_111;
      4'd1: digit_bitmap = 15'b010_110_010_010_111;
      4'd2: digit_bitmap = 15'b111_001_111_100_111;
      4'd3: digit_bitmap = 15'b111_001_111_001_111;
      4'd4: digit_bitmap = 15'b101_101_111_001_001;
      4'd5: digit_bitmap = 15'b111_100_111_001_111;
      4'd6: digit_bitmap = 15'b111_100_111_101_111;
      4'd7: digit_bitmap = 15'b111_001_001_001_001;
      4'd8: digit_bitmap = 15'b111_101_111_101_111;
      4'd9: digit_bitmap = 15'b111_101_111_001_111;
      default: digit_bitmap = 15'b000_000_000_000_000;
    endcase
  endfunction

  // -------------------------------------------------------------------------
  // Pixel Rendering
  // -------------------------------------------------------------------------
  // Brick drawing coordinates
  wire       in_brick_area = (pix_x >= 10'd64) && (pix_x < 10'd576) &&
                             (pix_y >= 10'd64) && (pix_y < 10'd192);
  wire [9:0] bx            = pix_x - 10'd64;
  wire [9:0] by            = pix_y - 10'd64;
  wire [1:0] draw_row      = by[6:5];
  wire [4:0] draw_idx      = {draw_row, bx[8:6]};
  wire       draw_brick    = in_brick_area && bricks[draw_idx] &&
                             (bx[5:0] < 6'd60) && (by[4:0] < 5'd28);

  // Paddle & ball
  wire draw_paddle = (pix_y >= 10'd432) && (pix_y < 10'd444) &&
                     (pix_x >= paddle_x) && (pix_x < paddle_x + 10'd96);
  wire draw_ball   = (pix_x >= ball_x) && (pix_x < ball_x + 10'd8) &&
                     (pix_y >= ball_y) && (pix_y < ball_y + 10'd8);

  // Playfield border
  wire draw_border = (pix_y >= 10'd40 && pix_y < 10'd44) ||
                     (pix_y >= 10'd40 && (pix_x < 10'd12 || pix_x >= 10'd628));

  // HUD: Score digits (top-left: X=16..63, Y=12..31)
  wire        in_hud_y   = (pix_y >= 10'd12) && (pix_y < 10'd32);
  wire [9:0]  hy         = pix_y - 10'd12;
  wire [2:0]  fy         = hy[4:2];

  wire        in_score   = in_hud_y && (pix_x >= 10'd16) && (pix_x < 10'd64);
  wire [9:0]  sx         = pix_x - 10'd16;
  wire [1:0]  s_fx       = sx[3:2];
  wire [3:0]  s_digit    = (sx[5:4] == 2'd0) ? sc2 :
                           (sx[5:4] == 2'd1) ? sc1 : sc0;
  wire [3:0]  s_bit_idx  = 4'd14 - ({fy, 1'b0} + {1'b0, fy} + {2'b0, s_fx});
  wire [14:0] s_bitmap   = digit_bitmap(s_digit);
  wire        draw_score = in_score && (s_fx < 2'd3) && s_bitmap[s_bit_idx];

  // HUD: Combo digit (top-right: X=608..619, Y=12..31)
  wire        in_cdig    = in_hud_y && (pix_x >= 10'd608) && (pix_x < 10'd620);
  wire [9:0]  cdx        = pix_x - 10'd608;
  wire [1:0]  c_fx       = cdx[3:2];
  wire [3:0]  c_bit_idx  = 4'd14 - ({fy, 1'b0} + {1'b0, fy} + {2'b0, c_fx});
  wire [14:0] c_bitmap   = digit_bitmap(combo);
  wire        draw_cdig  = in_cdig && (c_fx < 2'd3) && c_bitmap[c_bit_idx];

  // HUD: Combo bar (9 glowing segments: X=448..591, Y=16..27)
  wire        in_cbar    = (pix_y >= 10'd16) && (pix_y < 10'd28) &&
                           (pix_x >= 10'd448) && (pix_x < 10'd592);
  wire [9:0]  cbx        = pix_x - 10'd448;
  wire        draw_cbar  = in_cbar && (cbx[3:0] < 4'd12) && (cbx[7:4] < combo);

  // Final RGB mux
  always @(*) begin
    if (!video_active) begin
      R = 2'b00; G = 2'b00; B = 2'b00;
    end else if (draw_ball) begin
      R = 2'b11; G = 2'b11; B = 2'b11; // White ball
    end else if (draw_paddle) begin
      R = 2'b00; G = 2'b11; B = 2'b11; // Cyan paddle
    end else if (draw_brick) begin
      case (draw_row)
        2'd0: begin R = 2'b11; G = 2'b01; B = 2'b01; end // Red-pink
        2'd1: begin R = 2'b11; G = 2'b10; B = 2'b00; end // Orange
        2'd2: begin R = 2'b11; G = 2'b11; B = 2'b00; end // Yellow
        2'd3: begin R = 2'b01; G = 2'b11; B = 2'b01; end // Green
      endcase
    end else if (draw_score) begin
      R = 2'b11; G = 2'b11; B = 2'b11; // White score
    end else if (draw_cdig || draw_cbar) begin
      // Combo color heats up as multiplier climbs
      R = 2'b11;
      G = (combo >= 4'd5) ? 2'b00 : (combo >= 4'd3) ? 2'b10 : 2'b11;
      B = (combo == 4'd0) ? 2'b11 : 2'b00;
    end else if (draw_border) begin
      R = all_cleared ? 2'b00 : 2'b01;
      G = all_cleared ? 2'b11 : 2'b01;
      B = all_cleared ? 2'b01 : 2'b10;
    end else begin
      R = 2'b00; G = 2'b00; B = 2'b01; // Deep navy background
    end
  end

  // Suppress unused signal warnings
  wire _unused_ok = &{ena, ui_in[7:3], uio_in, cx_off[9], cy_off[9:7],
                      bx[9], by[9:7], hy[9:5], sx[9:6], cdx[9:4], cbx[9:8]};

endmodule
