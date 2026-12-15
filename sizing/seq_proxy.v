/*
 * SPDX-License-Identifier: Apache-2.0
 * M2 SIZING PROXY ONLY - not the real sequencer (that is M3, from the ISA YAML).
 * It has the parts the §4.5 sequencer needs, at their real widths, so its
 * area is representative:
 *   PC 8 bit + 2-bit slot, prefetch IR (16), R0..R3 x 16, 32 event flags,
 *   WAIT with timeout (counts down the named R), JMP cond, JTAB, ADD/CMP/DEC, MOV between
 *   FIFO / shift / R / config field, 3 action fields x 5 bits -> 32 strobes,
 *   config write port, debug halt/step.
 * IMEM is the external SRAM macro (imem_addr / imem_q).
 */
`default_nettype none

module seq_proxy (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        halt,
    input  wire        step,
    input  wire [1:0]  slot,
    output reg  [9:0]  imem_addr,
    input  wire [15:0] imem_q,
    input  wire [31:0] events,
    input  wire [31:0] mov_src_a,     // e.g. RX FIFO head
    input  wire [31:0] mov_src_b,     // e.g. shift register
    output reg  [31:0] actions,
    output wire [31:0] mov_data,
    output reg         mov_to_fifo,
    output reg         mov_to_shift,
    output reg         cfg_wr,
    output wire [7:0]  cfg_waddr,
    output wire [7:0]  cfg_wdata,
    output reg         irq,
    output wire [7:0]  dbg_pc
);

  reg [7:0]  pc;
  reg [15:0] ir;
  reg [15:0] r [0:3];
  reg [31:0] flags;
  reg        waiting;
  reg [3:0]  dly;

  assign dbg_pc = pc;
  assign cfg_waddr = imm;
  assign cfg_wdata = ra[7:0];
  assign mov_data = (ir[7:6] == 2'd0) ? mov_src_a : (ir[7:6] == 2'd1) ? mov_src_b :
                    (ir[7:6] == 2'd2) ? {16'd0, r[ir[11:10]]} : {r[ir[11:10]], r[ir[9:8]]};

  wire [3:0] op  = ir[15:12];
  wire [1:0] rd  = ir[11:10];
  wire [1:0] rs  = ir[9:8];
  wire [7:0] imm = ir[7:0];
  wire [4:0] ev  = ir[4:0];

  wire [15:0] ra = r[rd];
  wire [15:0] rb = r[rs];
  wire [16:0] sum = {1'b0, ra} + {1'b0, (op == 4'h7) ? {8'd0, imm} : rb};
  wire [16:0] dif = {1'b0, ra} - {1'b0, rb};

  reg  [7:0]  pc_n;
  reg         take;
  always @(*) begin
    take = 1'b0;
    case (ir[11:9])
      3'd0: take = 1'b1;
      3'd1: take = flags[ir[4:0]];
      3'd2: take = (r[ir[8:7]] == 16'd0);
      3'd3: take = (r[ir[8:7]] != 16'd0);
      3'd4: take = ~flags[ir[4:0]];
      3'd5: take = dif[16];
      default: take = 1'b0;
    endcase
  end

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      pc <= 8'd0; ir <= 16'd0; flags <= 32'd0; waiting <= 1'b0; dly <= 4'd0;
      for (i = 0; i < 4; i = i + 1) r[i] <= 16'd0;
      actions <= 32'd0; mov_to_fifo <= 1'b0; mov_to_shift <= 1'b0;
      cfg_wr <= 1'b0; irq <= 1'b0; imem_addr <= 10'd0;
    end else begin
      flags        <= flags | events;
      actions      <= 32'd0;
      mov_to_fifo  <= 1'b0;
      mov_to_shift <= 1'b0;
      cfg_wr       <= 1'b0;
      if (!halt || step) begin
        if (dly != 4'd0) dly <= dly - 4'd1;
        else if (waiting) begin
          if (flags[ev]) begin waiting <= 1'b0; flags[ev] <= 1'b0; pc <= pc + 8'd1; end
          else if (r[rs] == 16'd1) begin waiting <= 1'b0; pc <= imm; end   // timeout counts down Rn
          else if (r[rs] != 16'd0) r[rs] <= r[rs] - 16'd1;
        end else begin
          ir  <= imem_q;
          dly <= ir[3:0] & {4{op == 4'h1}};
          case (op)
            4'h1: begin // ACT a1,a2,a3
              actions[ir[4:0]]   <= 1'b1;
              actions[ir[9:5]]   <= 1'b1;
              actions[{ir[14:12] ^ ir[11:10], ir[11:10]}] <= 1'b1;
              pc <= pc + 8'd1;
            end
            4'h2: waiting <= 1'b1;                                             // WAIT
            4'h3: pc <= take ? imm : pc + 8'd1;                                // JMP
            4'h4: pc <= imm + r[rd][7:0];                                      // JTAB
            4'h5: begin                                                        // MOV
              if (ir[5]) r[rd] <= mov_src_a[15:0];
              if (ir[4]) r[rd] <= mov_src_b[15:0];
              mov_to_fifo  <= ir[3];
              mov_to_shift <= ir[2];
              pc <= pc + 8'd1;
            end
            4'h6: begin cfg_wr <= 1'b1; pc <= pc + 8'd1; end                  // CFG
            4'h7: begin r[rd] <= sum[15:0]; pc <= pc + 8'd1; end               // ADDI
            4'h8: begin r[rd] <= ra - 16'd1; pc <= (ra == 16'd1) ? pc + 8'd1 : imm; end // DJNZ
            4'h9: begin r[rd] <= {8'd0, imm}; pc <= pc + 8'd1; end             // LDI
            4'hA: begin flags[5:0] <= {dif[16], dif[15:0] == 16'd0, 4'd0}; pc <= pc + 8'd1; end // CMP
            4'hB: begin irq <= 1'b1; pc <= pc + 8'd1; end                      // IRQ
            4'hF: ;                                                            // HALT
            default: pc <= pc + 8'd1;
          endcase
          imem_addr <= {slot, pc + 8'd1};
        end
      end
    end
  end

endmodule
