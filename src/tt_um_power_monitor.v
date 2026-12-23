//==============================================================================
// Tiny Tapeout 1x1 power monitor -- compact RMS protection core
//
// Retained: SPI sample input, 16-sample V/I mean-square windows,
//           programmable OV/UV/OC limits and three latched trip outputs.
// Removed: real-power, peak-current and thermal functions, debounce,
//          measurement readback and 64-sample windows.
//
// SPI frame: 24 bits, MSB first = {cmd[7:0], data[15:0]}
//   01 sample {signed V[7:0], signed I[7:0]}
//   02 OV squared limit, 03 UV squared limit, 04 OC squared limit.
// Limits are mean-square units. Readback is disabled.
// uo_out[0]=OV, [1]=UV, [2]=OC, [6]=any trip, [7]=window toggle.
//==============================================================================
`default_nettype none

module tt_um_sam25_power_monitor (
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
    localparam [3:0] ST_ACC_V = 4'd2;
    localparam [3:0] ST_MUL_I = 4'd3;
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

    // Receive-only SPI shift register.
    reg [23:0] sr;
    reg [4:0] nbits;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr    <= 24'd0;
            nbits <= 5'd0;
        end else if (cs_fall) begin
            sr    <= 24'd0;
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

    // Three 15-bit mean-square limits. Maximum signed-byte square is 16384.
    reg [14:0] ov2, uv2, oc2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ov2 <= 15'h7FFF;
            uv2 <= 15'd0;
            oc2 <= 15'h7FFF;
        end else if (frame_ok) begin
            case (cmd)
                8'h02: ov2 <= data[14:0];
                8'h03: uv2 <= data[14:0];
                8'h04: oc2 <= data[14:0];
                default: ;
            endcase
        end
    end

    // Latch both magnitudes before the next SPI frame arrives.
    wire [7:0] v_mag = data[15] ? (~data[15:8] + 8'd1) : data[15:8];
    wire [7:0] i_mag = data[7]  ? (~data[7:0]  + 8'd1) : data[7:0];
    reg [7:0] v_abs, i_abs;

    // Shared iterative multiplier. The multiplicand is selected from the
    // latched sample, so no separate multiplier operand register is needed.
    reg [15:0] mul_work;
    reg [2:0] mul_count;
    wire [7:0] mul_mcand = (state == ST_MUL_V) ? v_abs : i_abs;
    wire [8:0] mul_sum = {1'b0, mul_work[15:8]} +
                         (mul_work[0] ? {1'b0, mul_mcand} : 9'd0);
    wire [15:0] mul_next = {mul_sum[7:0], mul_work[7:1]};

    // 16 samples * 128^2 = 262144, so 19-bit accumulators are sufficient.
    reg [18:0] acc_v, acc_i;
    reg [3:0] sample_count;
    wire [18:0] acc_v_next = acc_v + {3'b000, mul_work};
    wire [18:0] acc_i_next = acc_i + {3'b000, mul_work};

    // One shared subtract/compare path, comparing accumulated sums against
    // the corresponding mean-square limit multiplied by the 16-sample count.
    wire [18:0] cmp_a = (state == ST_OC) ? acc_i : acc_v;
    wire [18:0] cmp_b = (state == ST_OV) ? {ov2, 4'b0000} :
                        (state == ST_UV) ? {uv2, 4'b0000} :
                                           {oc2, 4'b0000};
    wire [19:0] cmp_diff = {1'b0, cmp_a} - {1'b0, cmp_b};
    wire cmp_lt = cmp_diff[19];
    wire cmp_eq = !(|cmp_diff[18:0]);
    wire cmp_gt = !cmp_diff[19] && !cmp_eq;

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
            mul_work     <= 16'd0;
            mul_count    <= 3'd0;
            acc_v        <= 19'd0;
            acc_i        <= 19'd0;
            sample_count <= 4'd0;
            beat         <= 1'b0;
        end else begin
            case (state)
                ST_IDLE: begin
                    if (sample_start) begin
                        v_abs     <= v_mag;
                        i_abs     <= i_mag;
                        mul_work  <= {8'd0, v_mag};
                        mul_count <= 3'd0;
                        state     <= ST_MUL_V;
                    end
                end

                ST_MUL_V: begin
                    mul_work <= mul_next;
                    if (mul_count == 3'd7) begin
                        state <= ST_ACC_V;
                    end else begin
                        mul_count <= mul_count + 1'b1;
                    end
                end

                ST_ACC_V: begin
                    // Accumulate V^2, then reuse the multiplier for I^2.
                    acc_v     <= acc_v_next;
                    mul_work  <= {8'd0, i_abs};
                    mul_count <= 3'd0;
                    state     <= ST_MUL_I;
                end

                ST_MUL_I: begin
                    mul_work <= mul_next;
                    if (mul_count == 3'd7) begin
                        state <= ST_ACC_I;
                    end else begin
                        mul_count <= mul_count + 1'b1;
                    end
                end

                ST_ACC_I: begin
                    acc_i <= acc_i_next;
                    if (sample_count == 4'd15) begin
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
                ST_OC: begin
                    // Keep accumulators at the completed window until the
                    // checks have consumed them; then clear for next window.
                    acc_v <= 19'd0;
                    acc_i <= 19'd0;
                    state <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    assign uo_out  = {beat, (|flags), 3'b000, flags};
    assign uio_out = 8'd0;
    assign uio_oe  = 8'd0;

    wire _unused = &{ena, uio_in, ui_in[7:6], 1'b0};
endmodule

`default_nettype wire
