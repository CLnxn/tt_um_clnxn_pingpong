/*
 * NES-Class 4-Channel Stereo Chiptune Synthesizer + Standalone UART TX/RX
 * Target: Tiny Tapeout GF180 1x1 tile @ 25 MHz
 *
 * Modes (uio_in[0] = UART_MODE):
 *   - UART_MODE = 0 (Chiptune Synth Mode):
 *       4 hardware sound channels (2x Pulse, Triangle Bass, LFSR Noise Drums)
 *       controlled via 2-byte UART RX (ui_in[0]) or built-in 16-step demo (ui_in[2]=1).
 *       True stereo 1-bit Delta-Sigma DACs on uio_out[7] (L/Mono) & uio_out[6] (R).
 *       Live 7-segment VU meter on uo_out[6:0] + activity LED on uo_out[7].
 *   - UART_MODE = 1 (Standalone Bidirectional UART Mode):
 *       8N1 UART RX (ui_in[0]) latches received bytes onto uo_out[7:0] without
 *       modifying synth registers. 8N1 UART TX on uio_out[4] either auto-echoes
 *       RX bytes (ui_in[2]=1) or transmits {3'b010, ui_in[7:3]} on uio_in[1] rising edge.
 */

`default_nettype none

module tt_um_clnxn_pingpong (
  input  wire [7:0] ui_in,    // Dedicated inputs
  output wire [7:0] uo_out,   // Dedicated outputs (VU meter or UART RX byte)
  input  wire [7:0] uio_in,   // IOs: Input path (UART_MODE, TX_SEND)
  output wire [7:0] uio_out,  // IOs: Output path (Audio L/R, UART_ACT, UART_TX)
  output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
  input  wire       ena,      // always 1 when powered
  input  wire       clk,      // 25 MHz system clock
  input  wire       rst_n     // active-low reset
);

  // -------------------------------------------------------------------------
  // Control Inputs
  // -------------------------------------------------------------------------
  wire uart_mode   = uio_in[0]; // 0: Chiptune Synth Mode, 1: Standalone UART TX/RX Mode
  wire tx_send_pin = uio_in[1]; // Rising edge triggers manual UART TX in Standalone mode

  wire uart_rx_pin = ui_in[0];
  wire baud_sel    = ui_in[1]; // 0: 115,200 baud (217 clks), 1: 31,250 baud (800 clks)
  wire demo_en     = !uart_mode && ui_in[2]; // Synth mode: built-in 16-step demo loop
  wire tx_echo_en  =  uart_mode && ui_in[2]; // UART mode: auto-echo RX bytes out TX
  wire mute_ch0    = ui_in[3];
  wire mute_ch1    = ui_in[4];
  wire mute_ch2    = ui_in[5];
  wire mute_ch3    = ui_in[6];
  wire stereo_en   = ui_in[7]; // 1: stereo panning, 0: mono on both L & R

  // -------------------------------------------------------------------------
  // Timing Dividers (25 MHz -> 24.414 kHz sample tick -> envelope & demo ticks)
  // -------------------------------------------------------------------------
  reg [9:0]  sample_cnt;
  wire       sample_tick = (sample_cnt == 10'd1023);

  reg [9:0]  env_cnt;
  reg [1:0]  decay_speed; // 0 = fastest (~190 Hz), 3 = slowest (~24 Hz)
  wire       env_base_tick = sample_tick && (env_cnt[6:0] == 7'h7F); // ~190.7 Hz

  reg        env_tick;
  always @(*) begin
    case (decay_speed)
      2'd0: env_tick = env_base_tick;
      2'd1: env_tick = env_base_tick && (env_cnt[7]   == 1'b1);
      2'd2: env_tick = env_base_tick && (env_cnt[8:7] == 2'b11);
      2'd3: env_tick = env_base_tick && (env_cnt[9:7] == 3'b111);
    endcase
  end

  // Demo sequencer step (~8 steps/sec = ~120 BPM 16th notes)
  reg        demo_en_prev;
  reg [1:0]  demo_div;
  reg [2:0]  demo_step;
  wire       demo_step_tick = env_base_tick && (env_cnt[9:7] == 3'b111) && (demo_div == 2'd2);
  wire       demo_trigger   = demo_en && (demo_step_tick || !demo_en_prev);

  // -------------------------------------------------------------------------
  // Half-Duplex UART RX + TX (8N1, 25 MHz clock, shared 10-bit baud counter)
  // -------------------------------------------------------------------------
  wire [9:0] baud_clks      = baud_sel ? 10'd799 : 10'd216;
  wire [9:0] baud_half_clks = baud_sel ? 10'd399 : 10'd108;

  reg        rx_d1, rx_d2;
  reg        uart_busy;
  reg [9:0]  uart_cnt;
  reg [3:0]  uart_bit;
  reg [7:0]  uart_shreg;

  reg [3:0]  cmd_addr;
  reg        cmd_armed;
  reg [1:0]  uart_act_cnt;

  wire       uart_byte_done = uart_busy && (uart_cnt == 10'd0) && (uart_bit == 4'd9);
  wire       uart_rx_valid  = uart_byte_done && (rx_d2 == 1'b1);

  // UART TX state (reuses uart_cnt when !uart_busy)
  reg        tx_send_d1;
  wire       tx_send_rise = tx_send_pin && !tx_send_d1;
  reg        tx_busy;
  reg [3:0]  tx_bit;
  reg [7:0]  tx_shreg;
  reg        tx_out;

  // -------------------------------------------------------------------------
  // 4-Channel Synth State Registers (14-bit phase accumulators @ 24.414 kHz)
  // -------------------------------------------------------------------------
  // Ch0: Pulse 1
  reg [13:0] ch0_phase;
  reg [6:0]  ch0_note;
  reg [1:0]  ch0_duty;
  reg        ch0_decay;
  reg [3:0]  ch0_vol;

  // Ch1: Pulse 2
  reg [13:0] ch1_phase;
  reg [6:0]  ch1_note;
  reg [1:0]  ch1_duty;
  reg        ch1_decay;
  reg [3:0]  ch1_vol;

  // Ch2: Triangle Bass
  reg [13:0] ch2_phase;
  reg [6:0]  ch2_note;
  reg        ch2_decay;
  reg [3:0]  ch2_vol;

  // Ch3: 11-bit LFSR Noise Drums
  reg [10:0] lfsr;
  reg [5:0]  noise_cnt;
  reg [3:0]  ch3_rate;
  reg        ch3_short;
  reg        ch3_decay;
  reg [3:0]  ch3_vol;

  // -------------------------------------------------------------------------
  // Built-in 8-Step Demo Song ROM (C-major / A-minor upbeat chiptune loop)
  // -------------------------------------------------------------------------
  reg [6:0] demo_n0, demo_n1, demo_n2;
  reg [3:0] demo_v0, demo_v1, demo_v2, demo_v3, demo_nr;
  reg       demo_nshort;

  always @(*) begin
    demo_n0 = 7'h00; demo_v0 = 4'd13;
    demo_n1 = 7'h00; demo_v1 = 4'd9;
    demo_n2 = 7'h00; demo_v2 = 4'd12;
    demo_v3 = 4'd0;  demo_nr = 4'd2; demo_nshort = 1'b0;

    case (demo_step)
      3'd0: begin demo_n0 = 7'h50; demo_n1 = 7'h44; demo_n2 = 7'h30; demo_v3 = 4'd12; demo_nr = 4'd9; end
      3'd1: begin demo_n0 = 7'h54; demo_n1 = 7'h44; demo_n2 = 7'h30; demo_v3 = 4'd5;  demo_nr = 4'd1; end
      3'd2: begin demo_n0 = 7'h57; demo_n1 = 7'h47; demo_n2 = 7'h37; demo_v3 = 4'd6;  demo_nr = 4'd1; end
      3'd3: begin demo_n0 = 7'h60; demo_n1 = 7'h47; demo_n2 = 7'h37; demo_v3 = 4'd4;  demo_nr = 4'd0; end
      3'd4: begin demo_n0 = 7'h59; demo_n1 = 7'h45; demo_n2 = 7'h35; demo_v3 = 4'd13; demo_nr = 4'd4; end
      3'd5: begin demo_n0 = 7'h57; demo_n1 = 7'h45; demo_n2 = 7'h35; demo_v3 = 4'd5;  demo_nr = 4'd1; end
      3'd6: begin demo_n0 = 7'h55; demo_n1 = 7'h49; demo_n2 = 7'h39; demo_v3 = 4'd8;  demo_nr = 4'd2; demo_nshort = 1'b1; end
      3'd7: begin demo_n0 = 7'h54; demo_n1 = 7'h4B; demo_n2 = 7'h37; demo_v3 = 4'd10; demo_nr = 4'd5; end
    endcase
  end

  // -------------------------------------------------------------------------
  // 12-TET Note-to-Phase-Increment Lookup (fs = 24,414.06 Hz, 14-bit phase)
  // f = inc * 24414.0625 / 16384 = inc * 1.490116 Hz
  // -------------------------------------------------------------------------
  function [11:0] note_to_inc(input [6:0] note);
    reg [11:0] base_inc;
    reg [2:0]  oct;
    reg [3:0]  semi;
    begin
      oct  = note[6:4];
      semi = note[3:0];
      case (semi)
        4'd0:  base_inc = 12'd1405; // C7  2093.0 Hz
        4'd1:  base_inc = 12'd1488; // C#7 2217.5 Hz
        4'd2:  base_inc = 12'd1577; // D7  2349.3 Hz
        4'd3:  base_inc = 12'd1670; // D#7 2489.0 Hz
        4'd4:  base_inc = 12'd1770; // E7  2637.0 Hz
        4'd5:  base_inc = 12'd1875; // F7  2793.8 Hz
        4'd6:  base_inc = 12'd1986; // F#7 2960.0 Hz
        4'd7:  base_inc = 12'd2105; // G7  3136.0 Hz
        4'd8:  base_inc = 12'd2230; // G#7 3322.4 Hz
        4'd9:  base_inc = 12'd2362; // A7  3520.0 Hz
        4'd10: base_inc = 12'd2503; // A#7 3729.3 Hz
        4'd11: base_inc = 12'd2652; // B7  3951.1 Hz
        default: base_inc = 12'd0;
      endcase
      if (note == 7'd0)
        note_to_inc = 12'd0;
      else
        note_to_inc = base_inc >> (3'd7 - oct);
    end
  endfunction

  // Time-multiplex ONE shared note_to_inc ROM + barrel shifter across Ch0..Ch2
  wire [6:0]  active_note = (sample_cnt[1:0] == 2'd0) ? ch0_note :
                            (sample_cnt[1:0] == 2'd1) ? ch1_note : ch2_note;
  wire [11:0] shared_inc  = note_to_inc(active_note);

  // -------------------------------------------------------------------------
  // Waveform Synthesis (Combinational, Zero Multipliers!)
  // -------------------------------------------------------------------------
  function pulse_wave(input [2:0] p_top, input [1:0] duty);
    begin
      case (duty)
        2'b00: pulse_wave = (p_top == 3'd0); // 12.5%
        2'b01: pulse_wave = (p_top <  3'd2); // 25.0%
        2'b10: pulse_wave = (p_top <  3'd4); // 50.0%
        2'b11: pulse_wave = (p_top <  3'd6); // 75.0%
      endcase
    end
  endfunction

  wire [3:0] s0 = (mute_ch0 || ch0_note == 7'd0) ? 4'd0 :
                  (pulse_wave(ch0_phase[13:11], ch0_duty) ? ch0_vol : 4'd0);

  wire [3:0] s1 = (mute_ch1 || ch1_note == 7'd0) ? 4'd0 :
                  (pulse_wave(ch1_phase[13:11], ch1_duty) ? ch1_vol : 4'd0);

  wire [3:0] tri_raw = ch2_phase[13] ? ~ch2_phase[12:9] : ch2_phase[12:9];
  reg  [3:0] s2;
  always @(*) begin
    if (mute_ch2 || ch2_note == 7'd0 || ch2_vol == 4'd0)
      s2 = 4'd0;
    else if (ch2_vol >= 4'd12)
      s2 = tri_raw;
    else if (ch2_vol >= 4'd8)
      s2 = {1'b0, tri_raw[3:1]} + {2'b00, tri_raw[3:2]};
    else if (ch2_vol >= 4'd4)
      s2 = {1'b0, tri_raw[3:1]};
    else
      s2 = {2'b00, tri_raw[3:2]};
  end

  wire [3:0] s3 = mute_ch3 ? 4'd0 : (lfsr[0] ? ch3_vol : 4'd0);

  // Stereo / Mono Mixer (max = 240, fits in 8 bits cleanly)
  wire [7:0] mono_mix = {2'b00, s0, 2'b00} + {2'b00, s1, 2'b00} +
                        {2'b00, s2, 2'b00} + {2'b00, s3, 2'b00};

  wire [7:0] s0_x6 = {2'b00, s0, 2'b00} + {3'b000, s0, 1'b0};
  wire [7:0] s0_x2 = {3'b000, s0, 1'b0};
  wire [7:0] s1_x6 = {2'b00, s1, 2'b00} + {3'b000, s1, 1'b0};
  wire [7:0] s1_x2 = {3'b000, s1, 1'b0};
  wire [7:0] s2_x4 = {2'b00, s2, 2'b00};
  wire [7:0] s3_x4 = {2'b00, s3, 2'b00};

  wire [7:0] mix_l = stereo_en ? (s0_x6 + s1_x2 + s2_x4 + s3_x4) : mono_mix;
  wire [7:0] mix_r = stereo_en ? (s0_x2 + s1_x6 + s2_x4 + s3_x4) : mono_mix;

  // -------------------------------------------------------------------------
  // Stereo 1-Bit Delta-Sigma DACs (25 MHz oversampling)
  // -------------------------------------------------------------------------
  reg  [7:0] dac_acc_l, dac_acc_r;
  reg        dac_out_l, dac_out_r;
  wire [8:0] dac_sum_l = {1'b0, dac_acc_l} + {1'b0, mix_l};
  wire [8:0] dac_sum_r = {1'b0, dac_acc_r} + {1'b0, mix_r};

  // -------------------------------------------------------------------------
  // Sequential Logic (Single 25 MHz Clock Domain, Native GF180 Async Reset)
  // -------------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sample_cnt   <= 10'd0;
      env_cnt      <= 10'd0;
      decay_speed  <= 2'd1;
      demo_en_prev <= 1'b0;
      demo_div     <= 2'd0;
      demo_step    <= 3'd0;

      rx_d1        <= 1'b1;
      rx_d2        <= 1'b1;
      uart_busy    <= 1'b0;
      uart_cnt     <= 10'd0;
      uart_bit     <= 4'd0;
      uart_shreg   <= 8'd0;
      cmd_addr     <= 4'd0;
      cmd_armed    <= 1'b0;
      uart_act_cnt <= 2'd0;

      tx_send_d1   <= 1'b0;
      tx_busy      <= 1'b0;
      tx_bit       <= 4'd0;
      tx_shreg     <= 8'd0;
      tx_out       <= 1'b1;

      ch0_phase    <= 14'd0;
      ch0_note     <= 7'd0;
      ch0_duty     <= 2'b01;
      ch0_decay    <= 1'b0;
      ch0_vol      <= 4'd0;

      ch1_phase    <= 14'd0;
      ch1_note     <= 7'd0;
      ch1_duty     <= 2'b10;
      ch1_decay    <= 1'b0;
      ch1_vol      <= 4'd0;

      ch2_phase    <= 14'd0;
      ch2_note     <= 7'd0;
      ch2_decay    <= 1'b0;
      ch2_vol      <= 4'd0;

      lfsr         <= 11'h7FF;
      noise_cnt    <= 6'd0;
      ch3_rate     <= 4'd2;
      ch3_short    <= 1'b0;
      ch3_decay    <= 1'b0;
      ch3_vol      <= 4'd0;

      dac_acc_l    <= 8'd0;
      dac_acc_r    <= 8'd0;
      dac_out_l    <= 1'b0;
      dac_out_r    <= 1'b0;
    end else begin
      // 1. Delta-Sigma DACs update every 25 MHz clock
      dac_acc_l <= dac_sum_l[7:0];
      dac_out_l <= dac_sum_l[8];
      dac_acc_r <= dac_sum_r[7:0];
      dac_out_r <= dac_sum_r[8];

      // 2. Sample, Envelope, and Demo timing counters
      sample_cnt <= sample_cnt + 10'd1;

      // Time-multiplexed phase updates using ONE shared note_to_inc LUT+shifter
      if (sample_cnt == 10'd0)
        ch0_phase <= ch0_phase + {2'b00, shared_inc};
      else if (sample_cnt == 10'd1)
        ch1_phase <= ch1_phase + {2'b00, shared_inc};
      else if (sample_cnt == 10'd2)
        ch2_phase <= ch2_phase + {2'b00, shared_inc};

      if (sample_tick) begin
        env_cnt <= env_cnt + 10'd1;

        if (noise_cnt == 6'd0) begin
          noise_cnt <= {ch3_rate, 2'b00};
          lfsr <= {ch3_short ? (lfsr[0] ^ lfsr[4]) : (lfsr[0] ^ lfsr[2]), lfsr[10:1]};
        end else begin
          noise_cnt <= noise_cnt - 6'd1;
        end
      end

      if (env_base_tick) begin
        if (uart_act_cnt != 2'd0)
          uart_act_cnt <= uart_act_cnt - 2'd1;
        if (env_cnt[9:7] == 3'b111) begin
          if (demo_div == 2'd2) begin
            demo_div <= 2'd0;
            if (demo_en)
              demo_step <= demo_step + 3'd1;
          end else begin
            demo_div <= demo_div + 2'd1;
          end
        end
      end

      // 3. Hardware Auto-Decay Envelopes
      if (env_tick) begin
        if (ch0_decay && ch0_vol != 4'd0) ch0_vol <= ch0_vol - 4'd1;
        if (ch1_decay && ch1_vol != 4'd0) ch1_vol <= ch1_vol - 4'd1;
        if (ch2_decay && ch2_vol != 4'd0) ch2_vol <= ch2_vol - 4'd1;
        if (ch3_decay && ch3_vol != 4'd0) ch3_vol <= ch3_vol - 4'd1;
      end

      // 4. Built-in Demo Sequencer
      demo_en_prev <= demo_en;
      if (demo_trigger) begin
        ch0_note  <= demo_n0;
        ch0_duty  <= 2'b01;
        ch0_decay <= 1'b1;
        ch0_vol   <= demo_v0;

        ch1_note  <= demo_n1;
        ch1_duty  <= 2'b10;
        ch1_decay <= 1'b1;
        ch1_vol   <= demo_v1;

        ch2_note  <= demo_n2;
        ch2_decay <= 1'b0;
        ch2_vol   <= demo_v2;

        ch3_rate  <= demo_nr;
        ch3_short <= demo_nshort;
        ch3_decay <= 1'b1;
        ch3_vol   <= demo_v3;
      end

      // 5. Half-Duplex UART RX & TX (shares single 10-bit baud counter uart_cnt)
      rx_d1      <= uart_rx_pin;
      rx_d2      <= rx_d1;
      tx_send_d1 <= tx_send_pin;

      if (uart_busy) begin
        if (uart_cnt == 10'd0) begin
          if (uart_bit == 4'd0) begin
            if (rx_d2 == 1'b0) begin
              uart_bit <= 4'd1;
              uart_cnt <= baud_clks;
            end else begin
              uart_busy <= 1'b0;
            end
          end else if (uart_bit <= 4'd8) begin
            uart_shreg <= {rx_d2, uart_shreg[7:1]};
            uart_bit   <= uart_bit + 4'd1;
            uart_cnt   <= baud_clks;
          end else begin
            uart_busy <= 1'b0;
            // Immediately kick off auto-echo TX on the shared baud counter
            if (uart_mode && tx_echo_en && (rx_d2 == 1'b1)) begin
              tx_busy  <= 1'b1;
              tx_shreg <= uart_shreg;
              tx_bit   <= 4'd0;
              uart_cnt <= baud_clks;
              tx_out   <= 1'b0; // Start bit
            end
          end
        end else begin
          uart_cnt <= uart_cnt - 10'd1;
        end
      end else if (tx_busy) begin
        if (uart_cnt == 10'd0) begin
          uart_cnt <= baud_clks;
          if (tx_bit < 4'd8) begin
            tx_out   <= tx_shreg[0];
            tx_shreg <= {1'b1, tx_shreg[7:1]};
            tx_bit   <= tx_bit + 4'd1;
          end else if (tx_bit == 4'd8) begin
            tx_out <= 1'b1; // Stop bit
            tx_bit <= 4'd9;
          end else begin
            tx_busy <= 1'b0;
            tx_out  <= 1'b1;
          end
        end else begin
          uart_cnt <= uart_cnt - 10'd1;
        end
      end else begin
        tx_out <= 1'b1;
        if (rx_d2 == 1'b0) begin
          uart_busy <= 1'b1;
          uart_cnt  <= baud_half_clks;
          uart_bit  <= 4'd0;
        end else if (uart_mode && !tx_echo_en && tx_send_rise) begin
          tx_busy  <= 1'b1;
          tx_shreg <= {3'b010, ui_in[7:3]};
          tx_bit   <= 4'd0;
          uart_cnt <= baud_clks;
          tx_out   <= 1'b0; // Start bit
        end
      end

      // 6. 2-Byte Synth Register Parser (Synth Mode only)
      if (uart_rx_valid) begin
        uart_act_cnt <= 2'd3;
        if (!uart_mode) begin
          if (uart_shreg[7]) begin
            cmd_addr  <= uart_shreg[3:0];
            cmd_armed <= 1'b1;
          end else if (cmd_armed) begin
            cmd_armed <= 1'b0;
            case (cmd_addr)
              4'd0: ch0_note <= uart_shreg[6:0];
              4'd1: begin
                ch0_duty  <= uart_shreg[6:5];
                ch0_decay <= uart_shreg[4];
                ch0_vol   <= uart_shreg[3:0];
              end
              4'd2: ch1_note <= uart_shreg[6:0];
              4'd3: begin
                ch1_duty  <= uart_shreg[6:5];
                ch1_decay <= uart_shreg[4];
                ch1_vol   <= uart_shreg[3:0];
              end
              4'd4: ch2_note <= uart_shreg[6:0];
              4'd5: begin
                ch2_decay <= uart_shreg[4];
                ch2_vol   <= uart_shreg[3:0];
              end
              4'd6: begin
                ch3_short <= uart_shreg[4];
                ch3_rate  <= uart_shreg[3:0];
              end
              4'd7: begin
                ch3_decay <= uart_shreg[4];
                ch3_vol   <= uart_shreg[3:0];
              end
              4'd8: decay_speed <= uart_shreg[1:0];
              default: ;
            endcase
          end
        end
      end
    end
  end

  // -------------------------------------------------------------------------
  // Live 7-Segment / Bargraph VU Meter on uo_out[7:0]
  // -------------------------------------------------------------------------
  wire [2:0] vu_lvl = mono_mix[7:5];
  reg  [6:0] vu_bar;
  always @(*) begin
    case (vu_lvl)
      3'd0: vu_bar = 7'b0000000;
      3'd1: vu_bar = 7'b0000001;
      3'd2: vu_bar = 7'b0000011;
      3'd3: vu_bar = 7'b0000111;
      3'd4: vu_bar = 7'b0001111;
      3'd5: vu_bar = 7'b0011111;
      3'd6: vu_bar = 7'b0111111;
      3'd7: vu_bar = 7'b1111111;
    endcase
  end

  wire uart_act = (uart_act_cnt != 2'd0);

  assign uo_out  = uart_mode ? uart_shreg : {uart_act | (demo_en & demo_step[0]), vu_bar};
  assign uio_out = {dac_out_l, dac_out_r, uart_act, tx_out, 4'b0000};
  assign uio_oe  = 8'b1111_0000;

  // Suppress unused input warnings
  wire _unused_ok = &{ena, uio_in[7:2]};

endmodule
