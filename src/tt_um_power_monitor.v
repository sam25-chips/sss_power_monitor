//==============================================================================
// Tiny Tapeout 1x1 power monitor -- reduced-area RMS protection core
//
// Retained:
//   * SPI sample input and readback
//   * 16-sample RMS-squared windows for voltage and current
//   * OV, UV and OC latched protection outputs with programmable limits
//
// Removed to fit one tile:
//   * real-power measurement/protection
//   * peak-current protection
//   * inverse-time thermal model/protection
//   * programmable debounce counters
//   * 64-sample window (reduced to 16 samples)
//
// SPI frame: 24 bits, MSB first = {cmd[7:0], data[15:0]}
//   01 sample {signed V[7:0], signed I[7:0]}
//   02 OV squared limit, 03 UV squared limit, 04 OC squared limit
// Readback select ui_in[5:4]: 0 mean(V^2), 1 mean(I^2), 2/3 zero.
// uo_out[0]=OV, [1]=UV, [2]=OC, [6]=any trip, [7]=window toggle.
//==============================================================================
`default_nettype none

module tt_um_power_monitor (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    localparam [3:0] ST_IDLE  = 4'd0;
    localparam [3:0] ST_MUL_V = 4'd1;
    localparam [3:0] ST_MUL_I = 4'd2;
    localparam [3:0] ST_ACC_V = 4'd3;
    localparam [3:0] ST_ACC_I = 4'd4;
    localparam [3:0] ST_OV    = 4'd5;
    localparam [3:0] ST_UV    = 4'd6;
    localparam [3:0] ST_OC    = 4'd7;

    reg [3:0] state;

    // Synchronize external serial/control inputs.
    reg [2:0] sck_s, cs_s;
    reg [1:0] mosi_s, clr_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_s  <= 3'b000;
            cs_s   <= 3'b111;
            mosi_s <= 2'b00;
            clr_s  <= 2'b00;
        end else begin
            sck_s  <= {sck_s[1:0], ui_in[0]};
            cs_s   <= {cs_s[1:0], ui_in[1]};
            mosi_s <= {mosi_s[0], ui_in[2]};
            clr_s  <= {clr_s[0], ui_in[3]};
        end
    end

    wire clear    = clr_s[1];
    wire sck_rise = ~cs_s[1] && (sck_s[2:1] == 2'b01);
    wire cs_fall  = (cs_s[2:1] == 2'b10);
    wire cs_rise  = (cs_s[2:1] == 2'b01);

    // SPI shift register and stable RMS readback snapshots.
    reg [23:0] sr;
    reg [4:0] nbits;
    reg [15:0] ms_v, ms_i;
    wire [15:0] read_word = (ui_in[5:4] == 2'd0) ? ms_v :
                            (ui_in[5:4] == 2'd1) ? ms_i : 16'd0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr    <= 24'd0;
            nbits <= 5'd0;
        end else if (cs_fall) begin
            sr    <= {read_word, 8'h00};
            nbits <= 5'd0;
        end else if (sck_rise) begin
            sr <= {sr[22:0], mosi_s[1]};
            if (nbits != 5'd31)
                nbits <= nbits + 1'b1;
        end
    end

    wire frame_ok = cs_rise && (nbits == 5'd24);
    wire [7:0] cmd = sr[23:16];
    wire [15:0] data = sr[15:0];
    wire sample_start = frame_ok && (cmd == 8'h01) && (state == ST_IDLE);

    // Three retained programmable limits.
    reg [15:0] ov2, uv2, oc2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ov2 <= 16'hFFFF;
            uv2 <= 16'd0;
            oc2 <= 16'hFFFF;
        end else if (frame_ok) begin
            case (cmd)
                8'h02: ov2 <= data;
                8'h03: uv2 <= data;
                8'h04: oc2 <= data;
                default: ;
            endcase
        end
    end

    // Absolute sample magnitudes.
    wire [7:0] v_mag = data[15] ? (~data[15:8] + 8'd1) : data[15:8];
    wire [7:0] i_mag = data[7]  ? (~data[7:0]  + 8'd1) : data[7:0];
    reg [7:0] v_abs, i_abs;

    // One iterative 8x8 shift/add multiplier, reused for V^2 and I^2.
    reg [7:0] mul_mcand;
    reg [15:0] mul_work;
    reg [2:0] mul_count;
    wire [8:0] mul_sum = {1'b0, mul_work[15:8]} +
                         (mul_work[0] ? {1'b0, mul_mcand} : 9'd0);
    wire [15:0] mul_next = {mul_sum[7:0], mul_work[7:1]};
    reg [15:0] v_square;

    // Sixteen samples: max sum = 16 * 128^2 = 262144 (19 bits).
    reg [18:0] acc_v, acc_i;
    reg [3:0] sample_count;
    wire [18:0] acc_i_next = acc_i + {3'b000, mul_work};
    wire [18:0] acc_v_next = acc_v + {3'b000, v_square};

    // Shared comparison operand mux for the three protection checks.
    wire [15:0] cmp_a = (state == ST_OV) ? ms_v :
                        (state == ST_UV) ? ms_v : ms_i;
    wire [15:0] cmp_b = (state == ST_OV) ? ov2 :
                        (state == ST_UV) ? uv2 : oc2;
    wire cmp_gt = (cmp_a > cmp_b);
    wire cmp_lt = (cmp_a < cmp_b);

    reg [2:0] flags;
    reg beat;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flags <= 3'd0;
        end else if (clear) begin
            flags <= 3'd0;
        end else begin
            case (state)
                ST_OV: if (cmp_gt) flags[0] <= 1'b1;
                ST_UV: if (cmp_lt) flags[1] <= 1'b1;
                ST_OC: if (cmp_gt) flags[2] <= 1'b1;
                default: ;
            endcase
        end
    end

    // Sample processing controller.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_IDLE;
            v_abs        <= 8'd0;
            i_abs        <= 8'd0;
            mul_mcand    <= 8'd0;
            mul_work     <= 16'd0;
            mul_count    <= 3'd0;
            v_square     <= 16'd0;
            acc_v        <= 19'd0;
            acc_i        <= 19'd0;
            sample_count <= 4'd0;
            ms_v         <= 16'd0;
            ms_i         <= 16'd0;
            beat         <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (sample_start) begin
                        v_abs     <= v_mag;
                        i_abs     <= i_mag;
                        mul_mcand <= v_mag;
                        mul_work  <= {8'd0, v_mag};
                        mul_count <= 3'd0;
                        state     <= ST_MUL_V;
                    end
                end

                ST_MUL_V: begin
                    mul_work <= mul_next;
                    if (mul_count == 3'd7) begin
                        v_square  <= mul_next;
                        mul_mcand <= i_abs;
                        mul_work  <= {8'd0, i_abs};
                        mul_count <= 3'd0;
                        state     <= ST_MUL_I;
                    end else begin
                        mul_count <= mul_count + 1'b1;
                    end
                end

                ST_MUL_I: begin
                    mul_work <= mul_next;
                    if (mul_count == 3'd7) begin
                        state <= ST_ACC_V;
                    end else begin
                        mul_count <= mul_count + 1'b1;
                    end
                end

                ST_ACC_V: begin
                    acc_v <= acc_v_next;
                    state <= ST_ACC_I;
                end

                ST_ACC_I: begin
                    acc_i <= acc_i_next;
                    if (sample_count == 4'd15) begin
                        // Divide each 16-sample sum by 16 for mean-square.
                        ms_v <= {1'b0, acc_v[18:4]};
                        ms_i <= {1'b0, acc_i_next[18:4]};
                        acc_v <= 19'd0;
                        acc_i <= 19'd0;
                        sample_count <= 4'd0;
                        state <= ST_OV;
                        beat <= ~beat;
                    end else begin
                        sample_count <= sample_count + 1'b1;
                        state <= ST_IDLE;
                    end
                end

                ST_OV: state <= ST_UV;
                ST_UV: state <= ST_OC;
                ST_OC: state <= ST_IDLE;
                default: state <= ST_IDLE;
            endcase
        end
    end

    assign uo_out  = {beat, (|flags), 3'b000, flags};
    assign uio_out = {7'd0, sr[23]};
    assign uio_oe  = 8'h01;

    wire _unused = &{ena, uio_in, ui_in[7:6], 1'b0};
endmodule

`default_nettype wire
