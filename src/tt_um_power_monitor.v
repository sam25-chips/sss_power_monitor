//==============================================================================
// tt_um_power_monitor : compact sequential power monitor / protection
//
// 1x1 redesign:
//   * one 24-bit add/subtract datapath shared by multiplication, accumulation,
//     signed magnitude conversion and thermal arithmetic
//   * the same datapath performs all protection comparisons
//   * one iterative 8x8 shift-add multiplier computes V*V, I*I and V*I
//   * window accumulators are held during serial protection evaluation; no
//     duplicate eval_v/eval_i/eval_p snapshot bank
//   * internal datapath registers use validity/clear sequencing where possible
//
// External SPI protocol, 8-bit signed samples, 64-sample windows, thresholds,
// readback fields and protection outputs are retained.
//
// SPI frame: 24 bits, MSB first = {cmd[7:0], data[15:0]}
//   01 sample {v[15:8], i[7:0]}     02 ov_limit^2      03 uv_limit^2
//   04 oc_limit^2                   05 op_limit |P|    06 peak |i|
//   07 debounce windows             08 pickup_current^2
//   09 heat_limit / 256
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
    localparam [3:0] COOL_SHIFT = 4'd10;

    // Single controller. The sample path is deliberately short enough to
    // finish before the next permitted SPI frame/readback begins.
    localparam [3:0] ST_IDLE       = 4'd0;
    localparam [3:0] ST_ABS_V      = 4'd1;
    localparam [3:0] ST_ABS_I      = 4'd2;
    localparam [3:0] ST_PEAK       = 4'd3;
    localparam [3:0] ST_MUL        = 4'd4;
    localparam [3:0] ST_ACC        = 4'd5;
    localparam [3:0] ST_OV         = 4'd6;
    localparam [3:0] ST_UV         = 4'd7;
    localparam [3:0] ST_OC         = 4'd8;
    localparam [3:0] ST_OP         = 4'd9;
    localparam [3:0] ST_PICKUP     = 4'd10;
    localparam [3:0] ST_HEAT_DELTA = 4'd11;
    localparam [3:0] ST_HEAT_ADD   = 4'd12;
    localparam [3:0] ST_HEAT_CMP   = 4'd13;
    localparam [3:0] ST_HEAT_COOL  = 4'd14;

    reg [3:0] state;

    //---------------- input synchronisers -------------------------------------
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
            cs_s   <= {cs_s[1:0],  ui_in[1]};
            mosi_s <= {mosi_s[0],  ui_in[2]};
            clr_s  <= {clr_s[0],   ui_in[3]};
        end
    end

    wire clear    = clr_s[1];
    wire sck_rise = ~cs_s[1] & (sck_s[2:1] == 2'b01);
    wire cs_fall  = (cs_s[2:1] == 2'b10);
    wire cs_rise  = (cs_s[2:1] == 2'b01);

    //---------------- serial shift register -----------------------------------
    reg [23:0] sr;
    reg [4:0]  nbits;
    reg [15:0] ms_v, ms_i;
    reg signed [15:0] p_mean;
    reg [23:0] heat;

    reg out_valid;
    reg heat_valid;

    wire [15:0] rd =
        (ui_in[5:4] == 2'd0) ? (out_valid ? ms_v : 16'd0) :
        (ui_in[5:4] == 2'd1) ? (out_valid ? ms_i : 16'd0) :
        (ui_in[5:4] == 2'd2) ? (out_valid ? p_mean : 16'd0) :
                              (heat_valid ? heat[23:8] : 16'd0);

    always @(posedge clk) begin
        if (cs_fall)
            sr <= {rd, 8'h00};
        else if (sck_rise)
            sr <= {sr[22:0], mosi_s[1]};
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            nbits <= 5'd0;
        else if (cs_fall)
            nbits <= 5'd0;
        else if (sck_rise && nbits != 5'd31)
            nbits <= nbits + 1'b1;
    end

    wire        frame_ok = cs_rise && (nbits == 5'd24);
    wire [7:0]  cmd      = sr[23:16];
    wire [15:0] data     = sr[15:0];
    wire        new_sample = frame_ok && (cmd == 8'h01);

    //---------------- programmable protection limits -------------------------
    reg [15:0] ov2, uv2, oc2, op_lim, pick2, heat_lim;
    reg [7:0]  peak_lim;
    reg [3:0]  trip_win;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ov2      <= 16'hFFFF;
            uv2      <= 16'h0000;
            oc2      <= 16'hFFFF;
            op_lim   <= 16'hFFFF;
            peak_lim <= 8'hFF;
            trip_win <= 4'd1;
            pick2    <= 16'hFFFF;
            heat_lim <= 16'hFFFF;
        end else if (frame_ok) begin
            case (cmd)
                8'h02: ov2      <= data;
                8'h03: uv2      <= data;
                8'h04: oc2      <= data;
                8'h05: op_lim   <= data;
                8'h06: peak_lim <= data[7:0];
                8'h07: trip_win <= data[3:0];
                8'h08: pick2    <= data;
                8'h09: heat_lim <= data;
                default: ;
            endcase
        end
    end

    //---------------- shared sample and multiplier registers -----------------
    reg [7:0] va, ia;
    reg       p_neg;
    reg [1:0] op;                  // 0: V*V, 1: I*I, 2: V*I
    reg [2:0] bitn;
    reg [15:0] prod;

    wire [7:0] mcand = (op == 2'd1) ? ia : va;
    wire [8:0] mul_sum = alu_ext[8:0];
    wire [15:0] nxt_prod = {mul_sum, prod[7:1]};

    //---------------- window accumulators -------------------------------------
    // 21 bits are sufficient for 64 * 128^2; signed power needs 22 bits.
    reg [20:0] acc_v2, acc_i2;
    reg signed [21:0] acc_p;
    reg [5:0] scnt;
    reg acc_valid;

    wire [21:0] acc_base =
        (op == 2'd0) ? {1'b0, acc_v2} :
        (op == 2'd1) ? {1'b0, acc_i2} : acc_p;

    wire [15:0] w_v = {1'b0, acc_v2[20:6]};
    wire [15:0] w_i = {1'b0, acc_i2[20:6]};
    wire signed [15:0] p_word = acc_p[21:6];
    // For negative P, |P| > L is equivalent to ~P >= L. This avoids
    // a separate 16-bit absolute-value adder.
    wire [15:0] p_cmp = p_word[15] ? ~p_word : p_word;

    //---------------- shared 24-bit ALU and comparison datapath ---------------
    reg [23:0] alu_a, alu_b;
    reg        alu_sub, alu_cin;
    reg        cmp_less, cmp_ge;

    wire [24:0] alu_ext =
        {1'b0, alu_a} +
        {1'b0, (alu_b ^ {24{alu_sub}})} +
        alu_cin;

    wire [23:0] alu_y = alu_ext[23:0];

    // For A-B, carry-out means A >= B. Equality distinguishes > from >=.
    // Reuse the subtract result for equality instead of building a second
    // 24-bit equality comparator in parallel with the shared ALU.
    wire cmp_equal = (alu_y == 24'd0);
    wire cmp_bad = cmp_less ? !alu_ext[24] :
                   cmp_ge   ?  alu_ext[24] :
                               (alu_ext[24] && !cmp_equal);

    wire [23:0] heat_eff = heat_valid ? heat : 24'd0;
    wire [23:0] heat_cool_term = heat_eff >> COOL_SHIFT;

    always @* begin
        alu_a   = 24'd0;
        alu_b   = 24'd0;
        alu_sub = 1'b0;
        alu_cin = 1'b0;
        cmp_less = 1'b0;
        cmp_ge   = 1'b0;

        case (state)
            ST_ABS_V: begin
                alu_b   = {16'd0, va};
                alu_sub = va[7];
                alu_cin = va[7];
            end

            ST_ABS_I: begin
                alu_b   = {16'd0, ia};
                alu_sub = ia[7];
                alu_cin = ia[7];
            end

            ST_PEAK: begin
                alu_a   = {16'd0, ia};
                alu_b   = {16'd0, peak_lim};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            ST_MUL: begin
                alu_a = {16'd0, prod[15:8]};
                alu_b = prod[0] ? {16'd0, mcand} : 24'd0;
            end

            ST_ACC: begin
                alu_a   = (op == 2'd2) ? {{2{acc_p[21]}}, acc_p} : {2'd0, acc_base};
                alu_b   = {8'd0, prod};
                alu_sub = (op == 2'd2) && p_neg;
                alu_cin = alu_sub;
            end

            ST_OV: begin
                alu_a   = {8'd0, w_v};
                alu_b   = {8'd0, ov2};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            ST_UV: begin
                alu_a    = {8'd0, w_v};
                alu_b    = {8'd0, uv2};
                alu_sub  = 1'b1;
                alu_cin  = 1'b1;
                cmp_less = 1'b1;
            end

            ST_OC: begin
                alu_a   = {8'd0, w_i};
                alu_b   = {8'd0, oc2};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            ST_OP: begin
                alu_a   = {8'd0, p_cmp};
                alu_b   = {8'd0, op_lim};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
                cmp_ge  = p_word[15];
            end

            ST_PICKUP: begin
                alu_a   = {8'd0, w_i};
                alu_b   = {8'd0, pick2};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            ST_HEAT_DELTA: begin
                alu_a   = {8'd0, w_i};
                alu_b   = {8'd0, pick2};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            ST_HEAT_ADD: begin
                alu_a = heat_eff;
                alu_b = {8'd0, prod};
            end

            ST_HEAT_CMP: begin
                alu_a   = heat;
                alu_b   = {heat_lim, 8'd0};
                alu_sub = 1'b1;
                alu_cin = 1'b1;
                cmp_ge  = 1'b1;
            end

            ST_HEAT_COOL: begin
                alu_a   = heat_eff;
                alu_b   = heat_cool_term;
                alu_sub = 1'b1;
                alu_cin = 1'b1;
            end

            default: ;
        endcase
    end

    //---------------- evaluation/control --------------------------------------
    reg [4:0] flags;
    reg [3:0] dbc [0:3];
    reg       trip_th;
    reg       beat;
    integer k;

    wire eval_state = (state >= ST_OV) && (state <= ST_HEAT_COOL);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            scnt      <= 6'd0;
            op        <= 2'd0;
            bitn      <= 3'd0;
            acc_valid <= 1'b0;
            out_valid <= 1'b0;
            beat      <= 1'b0;
        end else begin
            if ((state == ST_IDLE) && new_sample) begin
                state     <= ST_ABS_V;
                acc_valid <= 1'b1;
            end else if (clear && eval_state) begin
                state <= ST_IDLE;
            end else begin
                case (state)
                    ST_IDLE: ;

                    ST_ABS_V:
                        state <= ST_ABS_I;

                    ST_ABS_I: begin
                        state <= ST_PEAK;
                    end

                    ST_PEAK: begin
                        op   <= 2'd0;
                        bitn <= 3'd0;
                        state <= ST_MUL;
                    end

                    ST_MUL: begin
                        if (bitn == 3'd7)
                            state <= ST_ACC;
                        else
                            bitn <= bitn + 1'b1;
                    end

                    ST_ACC: begin
                        if (op == 2'd0) begin
                            op    <= 2'd1;
                            bitn  <= 3'd0;
                            state <= ST_MUL;
                        end else if (op == 2'd1) begin
                            op    <= 2'd2;
                            bitn  <= 3'd0;
                            state <= ST_MUL;
                        end else begin
                            if (scnt == 6'd63) begin
                                scnt      <= 6'd0;
                                out_valid <= 1'b1;
                                beat      <= ~beat;
                                state     <= ST_OV;
                            end else begin
                                scnt <= scnt + 1'b1;
                                state <= ST_IDLE;
                            end
                        end
                    end

                    ST_OV:     state <= ST_UV;
                    ST_UV:     state <= ST_OC;
                    ST_OC:     state <= ST_OP;
                    ST_OP:     state <= ST_PICKUP;

                    ST_PICKUP: begin
                        if (!trip_th && cmp_bad)
                            state <= ST_HEAT_DELTA;
                        else if (!trip_th && heat_valid)
                            state <= ST_HEAT_COOL;
                        else
                            state <= ST_IDLE;
                    end

                    ST_HEAT_DELTA:
                        state <= ST_HEAT_ADD;

                    ST_HEAT_ADD: begin
                        if (heat_lim == 16'hFFFF)
                            state <= ST_IDLE;
                        else
                            state <= ST_HEAT_CMP;
                    end

                    ST_HEAT_CMP:
                        state <= ST_IDLE;

                    ST_HEAT_COOL:
                        state <= ST_IDLE;

                    default:
                        state <= ST_IDLE;
                endcase
            end
        end
    end

    //---------------- sample and multiplier datapath -------------------------
    always @(posedge clk) begin
        if ((state == ST_IDLE) && new_sample) begin
            va <= data[15:8];
            ia <= data[7:0];
            p_neg    <= data[15] ^ data[7];
        end

        if (state == ST_ABS_V)
            va <= alu_y[7:0];

        if (state == ST_ABS_I)
            ia <= alu_y[7:0];

        if (state == ST_PEAK)
            prod <= {8'd0, va};

        if (state == ST_MUL)
            prod <= nxt_prod;

        if (state == ST_ACC) begin
            if (op == 2'd0 || op == 2'd1)
                prod <= {8'd0, ia};
        end

        if (state == ST_HEAT_DELTA)
            prod <= alu_y[15:0];
    end

    //---------------- accumulator datapath -----------------------------------
    wire acc_clear_now =
        ((state == ST_IDLE) && new_sample && !acc_valid) ||
        (clear && eval_state) ||
        (state == ST_PICKUP && (trip_th || (!cmp_bad && !heat_valid))) ||
        (state == ST_HEAT_ADD && (heat_lim == 16'hFFFF)) ||
        (state == ST_HEAT_CMP) ||
        (state == ST_HEAT_COOL);

    always @(posedge clk) begin
        if (acc_clear_now) begin
            acc_v2 <= 21'd0;
            acc_i2 <= 21'd0;
            acc_p  <= 22'sd0;
        end else if (state == ST_ACC) begin
            if (op == 2'd0)
                acc_v2 <= alu_y[20:0];
            else if (op == 2'd1)
                acc_i2 <= alu_y[20:0];
            else
                acc_p <= alu_y[21:0];
        end
    end

    //---------------- result readback registers -------------------------------
    always @(posedge clk) begin
        if ((state == ST_ACC) && (op == 2'd2) && (scnt == 6'd63)) begin
            ms_v   <= w_v;
            ms_i   <= w_i;
            p_mean <= alu_y[21:6];
        end
    end

    //---------------- thermal datapath ---------------------------------------
    always @(posedge clk) begin
        if (!clear) begin
            if (state == ST_HEAT_ADD)
                heat <= alu_ext[24] ? 24'hFFFFFF : alu_y;
            else if (state == ST_HEAT_COOL)
                heat <= alu_y;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            heat_valid <= 1'b0;
        else if (clear)
            heat_valid <= 1'b0;
        else if (state == ST_HEAT_ADD || state == ST_HEAT_COOL)
            heat_valid <= 1'b1;
    end

    //---------------- shared debounce arithmetic -----------------------------
    // The four protection channels retain independent history counters, but
    // only one channel is evaluated in any cycle. Select its counter and use
    // one incrementer/comparator instead of synthesizing four copies.
    wire [3:0] dbc_current =
        (state == ST_OV) ? dbc[0] :
        (state == ST_UV) ? dbc[1] :
        (state == ST_OC) ? dbc[2] : dbc[3];
    wire [4:0] dbc_incremented = {1'b0, dbc_current} + 5'd1;
    wire       dbc_reached = (dbc_incremented >= {1'b0, trip_win});

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            flags   <= 5'd0;
            trip_th <= 1'b0;
            for (k = 0; k < 4; k = k + 1)
                dbc[k] <= 4'd0;
        end else if (clear) begin
            flags   <= 5'd0;
            trip_th <= 1'b0;
            for (k = 0; k < 4; k = k + 1)
                dbc[k] <= 4'd0;
        end else begin
            if ((state == ST_PEAK) && cmp_bad)
                flags[4] <= 1'b1;

            if (state == ST_OV || state == ST_UV ||
                state == ST_OC || state == ST_OP) begin
                case (state)
                    ST_OV: begin
                        if (!cmp_bad) dbc[0] <= 4'd0;
                        else begin
                            if (dbc_reached) flags[0] <= 1'b1;
                            if (!(&dbc[0])) dbc[0] <= dbc_incremented[3:0];
                        end
                    end
                    ST_UV: begin
                        if (!cmp_bad) dbc[1] <= 4'd0;
                        else begin
                            if (dbc_reached) flags[1] <= 1'b1;
                            if (!(&dbc[1])) dbc[1] <= dbc_incremented[3:0];
                        end
                    end
                    ST_OC: begin
                        if (!cmp_bad) dbc[2] <= 4'd0;
                        else begin
                            if (dbc_reached) flags[2] <= 1'b1;
                            if (!(&dbc[2])) dbc[2] <= dbc_incremented[3:0];
                        end
                    end
                    default: begin
                        if (!cmp_bad) dbc[3] <= 4'd0;
                        else begin
                            if (dbc_reached) flags[3] <= 1'b1;
                            if (!(&dbc[3])) dbc[3] <= dbc_incremented[3:0];
                        end
                    end
                endcase
            end

            if ((state == ST_HEAT_CMP) &&
                (heat_lim != 16'hFFFF) && cmp_bad)
                trip_th <= 1'b1;
        end
    end

    assign uo_out  = {beat, (|flags) | trip_th, trip_th, flags};
    assign uio_out = {7'd0, sr[23]};
    assign uio_oe  = 8'h01;

    wire _unused = &{ena, uio_in, ui_in[7:6], 1'b0};
endmodule
