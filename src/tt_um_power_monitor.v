//==============================================================================
// Tiny Tapeout power monitor -- byte-serial 1x1 architecture
//
// Architecture:
//   * SPI input/output register and programmable protection limits
//   * one iterative 8x8 shift/add multiplier shared by V^2, I^2 and V*I
//   * one 8-bit carry datapath, reused over three byte cycles for every
//     21/22/24-bit accumulation and thermal update
//   * one shared 24-bit subtract/compare datapath for all window checks
//   * 64-sample windows, stable readback snapshots and six latched protections
//
// SPI frame: 24 bits, MSB first = {cmd[7:0], data[15:0]}
//   01 sample {signed V[7:0], signed I[7:0]}
//   02 OV squared limit       03 UV squared limit
//   04 OC squared limit       05 absolute real-power limit
//   06 peak current magnitude 07 debounce windows
//   08 pickup current squared 09 thermal limit / 256
// Readback select ui_in[5:4]: 0 mean(V^2), 1 mean(I^2), 2 signed mean power,
//                             3 thermal accumulator[23:8]
// uo_out[5:0] = thermal, peak, OP, OC, UV, OV; bit 6 any trip; bit 7 window.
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
    localparam [3:0] ST_IDLE       = 4'd0;
    localparam [3:0] ST_MUL        = 4'd1;
    localparam [3:0] ST_ACC_INIT   = 4'd2;
    localparam [3:0] ST_ACC_BYTES  = 4'd3;
    localparam [3:0] ST_OV         = 4'd4;
    localparam [3:0] ST_UV         = 4'd5;
    localparam [3:0] ST_OC         = 4'd6;
    localparam [3:0] ST_OP         = 4'd7;
    localparam [3:0] ST_PICKUP     = 4'd8;
    localparam [3:0] ST_TH_ADD     = 4'd9;
    localparam [3:0] ST_TH_CMP     = 4'd10;
    localparam [3:0] ST_COOL       = 4'd11;

    reg [3:0] state;

    // Synchronize asynchronous serial/control inputs.
    reg [2:0] sck_s, cs_s;
    reg [1:0] mosi_s, clr_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sck_s <= 3'b000;
            cs_s <= 3'b111;
            mosi_s <= 2'b00;
            clr_s <= 2'b00;
        end else begin
            sck_s <= {sck_s[1:0], ui_in[0]};
            cs_s <= {cs_s[1:0], ui_in[1]};
            mosi_s <= {mosi_s[0], ui_in[2]};
            clr_s <= {clr_s[0], ui_in[3]};
        end
    end

    wire clear = clr_s[1];
    wire sck_rise = ~cs_s[1] && (sck_s[2:1] == 2'b01);
    wire cs_fall = (cs_s[2:1] == 2'b10);
    wire cs_rise = (cs_s[2:1] == 2'b01);

    // SPI shift register also supplies the MISO readback stream.
    reg [23:0] sr;
    reg [4:0] nbits;
    reg [15:0] ms_v, ms_i;
    reg signed [15:0] p_mean;
    reg [23:0] heat;

    wire [15:0] read_word =
        (ui_in[5:4] == 2'd0) ? ms_v :
        (ui_in[5:4] == 2'd1) ? ms_i :
        (ui_in[5:4] == 2'd2) ? p_mean : heat[23:8];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sr <= 24'd0;
            nbits <= 5'd0;
        end else if (cs_fall) begin
            sr <= {read_word, 8'h00};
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

    // Programmable protection thresholds.
    reg [15:0] ov2, uv2, oc2, op_lim, pick2, heat_lim;
    reg [7:0] peak_lim;
    reg [3:0] trip_win;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ov2 <= 16'hFFFF;
            uv2 <= 16'h0000;
            oc2 <= 16'hFFFF;
            op_lim <= 16'hFFFF;
            pick2 <= 16'hFFFF;
            heat_lim <= 16'hFFFF;
            peak_lim <= 8'hFF;
            trip_win <= 4'd1;
        end else if (frame_ok) begin
            case (cmd)
                8'h02: ov2 <= data;
                8'h03: uv2 <= data;
                8'h04: oc2 <= data;
                8'h05: op_lim <= data;
                8'h06: peak_lim <= data[7:0];
                8'h07: trip_win <= data[3:0];
                8'h08: pick2 <= data;
                8'h09: heat_lim <= data;
                default: ;
            endcase
        end
    end

    // Window accumulators and sample state.
    reg [20:0] acc_v2, acc_i2;
    reg signed [21:0] acc_p;
    reg [5:0] sample_count;
    reg [7:0] v_abs, i_abs;
    reg p_negative;
    reg [1:0] mul_op;
    reg [2:0] mul_count;
    reg [7:0] mul_mcand;
    reg [15:0] mul_work, product;

    wire [7:0] v_magnitude = data[15] ? (~data[15:8] + 8'd1) : data[15:8];
    wire [7:0] i_magnitude = data[7] ? (~data[7:0] + 8'd1) : data[7:0];
    wire [8:0] mul_add = {1'b0, mul_work[15:8]} +
                         (mul_work[0] ? {1'b0, mul_mcand} : 9'd0);
    wire [15:0] mul_shifted = {mul_add[7:0], mul_work[7:1]};

    // The sole wide arithmetic resource is a byte adder. ser_a rotates the
    // partial result so three byte cycles leave the 24-bit result in place.
    reg [23:0] ser_a, ser_b;
    reg ser_sub, ser_carry;
    reg [1:0] byte_count;
    wire [7:0] ser_b_byte = ser_b[7:0] ^ {8{ser_sub}};
    wire [8:0] ser_sum = {1'b0, ser_a[7:0]} + {1'b0, ser_b_byte} + ser_carry;
    wire [23:0] ser_final = {ser_sum[7:0], ser_a[23:8]};

    // Shared unsigned compare: subtract once, then decode borrow/equality.
    reg [23:0] cmp_a, cmp_b;
    wire [24:0] cmp_diff = {1'b0, cmp_a} - {1'b0, cmp_b};
    wire cmp_lt = cmp_diff[24];
    wire cmp_eq = !(|cmp_diff[23:0]);
    wire cmp_gt = !cmp_diff[24] && !cmp_eq;
    wire cmp_ge = !cmp_diff[24];
    wire [15:0] p_abs = p_mean[15] ? (~p_mean + 16'd1) : p_mean;

    // Select operands for the shared comparator.
    always @* begin
        cmp_a = 24'd0;
        cmp_b = 24'd0;
        case (state)
            ST_OV: begin cmp_a = {8'd0, ms_v}; cmp_b = {8'd0, ov2}; end
            ST_UV: begin cmp_a = {8'd0, ms_v}; cmp_b = {8'd0, uv2}; end
            ST_OC: begin cmp_a = {8'd0, ms_i}; cmp_b = {8'd0, oc2}; end
            ST_OP: begin cmp_a = {8'd0, p_abs}; cmp_b = {8'd0, op_lim}; end
            ST_PICKUP: begin cmp_a = {8'd0, ms_i}; cmp_b = {8'd0, pick2}; end
            ST_TH_CMP: begin cmp_a = heat; cmp_b = {heat_lim, 8'd0}; end
            default: ;
        endcase
    end

    // Protection state.
    reg [4:0] flags;
    reg trip_thermal;
    reg [3:0] db_ov, db_uv, db_oc, db_op;
    reg [3:0] db_selected;
    wire [4:0] db_inc = {1'b0, db_selected} + 5'd1;
    wire db_reached = db_inc >= {1'b0, trip_win};
    always @* begin
        case (state)
            ST_OV: db_selected = db_ov;
            ST_UV: db_selected = db_uv;
            ST_OC: db_selected = db_oc;
            default: db_selected = db_op;
        endcase
    end

    // Peak protection is checked as the sample is accepted.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flags <= 5'd0;
            trip_thermal <= 1'b0;
            db_ov <= 4'd0;
            db_uv <= 4'd0;
            db_oc <= 4'd0;
            db_op <= 4'd0;
        end else if (clear) begin
            flags <= 5'd0;
            trip_thermal <= 1'b0;
            db_ov <= 4'd0;
            db_uv <= 4'd0;
            db_oc <= 4'd0;
            db_op <= 4'd0;
        end else begin
            if (sample_start && (i_magnitude > peak_lim))
                flags[4] <= 1'b1;
            case (state)
                ST_OV: begin
                    if (!cmp_gt) db_ov <= 4'd0;
                    else begin
                        if (db_reached) flags[0] <= 1'b1;
                        if (!(&db_ov)) db_ov <= db_inc[3:0];
                    end
                end
                ST_UV: begin
                    if (!cmp_lt) db_uv <= 4'd0;
                    else begin
                        if (db_reached) flags[1] <= 1'b1;
                        if (!(&db_uv)) db_uv <= db_inc[3:0];
                    end
                end
                ST_OC: begin
                    if (!cmp_gt) db_oc <= 4'd0;
                    else begin
                        if (db_reached) flags[2] <= 1'b1;
                        if (!(&db_oc)) db_oc <= db_inc[3:0];
                    end
                end
                ST_OP: begin
                    if (!cmp_gt) db_op <= 4'd0;
                    else begin
                        if (db_reached) flags[3] <= 1'b1;
                        if (!(&db_op)) db_op <= db_inc[3:0];
                    end
                end
                default: ;
            endcase
            if ((state == ST_TH_CMP) && (heat_lim != 16'hFFFF) && cmp_ge)
                trip_thermal <= 1'b1;
        end
    end

    // Main datapath/controller. All long-word additions use the same 8-bit
    // byte engine; no 21/22/24-bit adders are inferred for the data path.
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= ST_IDLE;
            sample_count <= 6'd0;
            mul_op <= 2'd0;
            mul_count <= 3'd0;
            mul_mcand <= 8'd0;
            mul_work <= 16'd0;
            product <= 16'd0;
            v_abs <= 8'd0;
            i_abs <= 8'd0;
            p_negative <= 1'b0;
            ser_a <= 24'd0;
            ser_b <= 24'd0;
            ser_sub <= 1'b0;
            ser_carry <= 1'b0;
            byte_count <= 2'd0;
            acc_v2 <= 21'd0;
            acc_i2 <= 21'd0;
            acc_p <= 22'sd0;
            ms_v <= 16'd0;
            ms_i <= 16'd0;
            p_mean <= 16'sd0;
            heat <= 24'd0;
        end else begin
            if (clear)
                heat <= 24'd0;

            case (state)
                ST_IDLE: begin
                    if (sample_start) begin
                        v_abs <= v_magnitude;
                        i_abs <= i_magnitude;
                        p_negative <= data[15] ^ data[7];
                        mul_op <= 2'd0;
                        mul_count <= 3'd0;
                        mul_mcand <= v_magnitude;
                        mul_work <= {8'd0, v_magnitude};
                        state <= ST_MUL;
                    end
                end

                ST_MUL: begin
                    mul_work <= mul_shifted;
                    // When the multiplier's top bit is zero, the seventh
                    // add/shift is followed only by a final shift. Fold that
                    // last shift into this cycle and save one controller beat.
                    if ((mul_count == 3'd6) && !mul_work[1]) begin
                        product <= {1'b0, mul_shifted[15:1]};
                        state <= ST_ACC_INIT;
                    end else if (mul_count == 3'd7) begin
                        product <= mul_shifted;
                        state <= ST_ACC_INIT;
                    end else begin
                        mul_count <= mul_count + 1'b1;
                    end
                end

                ST_ACC_INIT: begin
                    if (mul_op == 2'd0)
                        ser_a <= {3'd0, acc_v2};
                    else if (mul_op == 2'd1)
                        ser_a <= {3'd0, acc_i2};
                    else
                        ser_a <= {{2{acc_p[21]}}, acc_p};
                    ser_b <= {8'd0, product};
                    ser_sub <= (mul_op == 2'd2) && p_negative;
                    ser_carry <= (mul_op == 2'd2) && p_negative;
                    byte_count <= 2'd0;
                    state <= ST_ACC_BYTES;
                end

                ST_ACC_BYTES: begin
                    ser_a <= ser_final;
                    ser_b <= {8'd0, ser_b[23:8]};
                    ser_carry <= ser_sum[8];
                    if (byte_count == 2'd2) begin
                        if (mul_op == 2'd0)
                            acc_v2 <= ser_final[20:0];
                        else if (mul_op == 2'd1)
                            acc_i2 <= ser_final[20:0];
                        else
                            acc_p <= ser_final[21:0];

                        if (mul_op != 2'd2) begin
                            mul_op <= mul_op + 1'b1;
                            mul_count <= 3'd0;
                            if (mul_op == 2'd0) begin
                                mul_mcand <= i_abs;
                                mul_work <= {8'd0, i_abs};
                            end else begin
                                mul_mcand <= v_abs;
                                mul_work <= {8'd0, i_abs};
                            end
                            state <= ST_MUL;
                        end else begin
                            if (sample_count == 6'd63) begin
                                // Snapshot the completed window. The power
                                // result includes the just-computed high byte.
                                ms_v <= {1'b0, acc_v2[20:6]};
                                ms_i <= {1'b0, acc_i2[20:6]};
                                p_mean <= $signed(ser_final[21:6]);
                                acc_v2 <= 21'd0;
                                acc_i2 <= 21'd0;
                                acc_p <= 22'sd0;
                                sample_count <= 6'd0;
                                state <= ST_OV;
                            end else begin
                                sample_count <= sample_count + 1'b1;
                                state <= ST_IDLE;
                            end
                        end
                    end else begin
                        byte_count <= byte_count + 1'b1;
                    end
                end

                ST_OV: state <= ST_UV;
                ST_UV: state <= ST_OC;
                ST_OC: state <= ST_OP;
                ST_OP: state <= ST_PICKUP;

                ST_PICKUP: begin
                    if (cmp_gt) begin
                        // The shared subtract result is exactly ms_i-pick2.
                        ser_a <= heat;
                        ser_b <= {8'd0, cmp_diff[15:0]};
                        ser_sub <= 1'b0;
                        ser_carry <= 1'b0;
                        byte_count <= 2'd0;
                        state <= ST_TH_ADD;
                    end else if (heat != 24'd0) begin
                        ser_a <= heat;
                        ser_b <= heat >> 10;
                        ser_sub <= 1'b1;
                        ser_carry <= 1'b1;
                        byte_count <= 2'd0;
                        state <= ST_COOL;
                    end else begin
                        state <= ST_IDLE;
                    end
                end

                ST_TH_ADD: begin
                    ser_a <= ser_final;
                    ser_b <= {8'd0, ser_b[23:8]};
                    ser_carry <= ser_sum[8];
                    if (byte_count == 2'd2) begin
                        if (!clear) heat <= ser_sum[8] ? 24'hFFFFFF : ser_final;
                        state <= ST_TH_CMP;
                    end else begin
                        byte_count <= byte_count + 1'b1;
                    end
                end

                ST_TH_CMP: state <= ST_IDLE;

                ST_COOL: begin
                    ser_a <= ser_final;
                    ser_b <= {8'd0, ser_b[23:8]};
                    ser_carry <= ser_sum[8];
                    if (byte_count == 2'd2) begin
                        if (!clear) heat <= ser_final;
                        state <= ST_IDLE;
                    end else begin
                        byte_count <= byte_count + 1'b1;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Beat toggles on each completed 64-sample window.
    reg beat;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            beat <= 1'b0;
        else if ((state == ST_ACC_BYTES) && (byte_count == 2'd2) &&
                 (mul_op == 2'd2) && (sample_count == 6'd63))
            beat <= ~beat;
    end

    assign uo_out = {beat, (|flags) | trip_thermal, trip_thermal, flags};
    assign uio_out = {7'd0, sr[23]};
    assign uio_oe = 8'h01;

    wire _unused = &{ena, uio_in, ui_in[7:6], 1'b0};
endmodule
`default_nettype wire
