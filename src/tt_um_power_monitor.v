//==============================================================================
// tt_um_power_monitor : area-reduced power monitor / protection for Tiny Tapeout
//
// Changes from the FPGA version:
//   * 8-bit signed samples (was 16), 64-sample window = 1 cycle at 3.2 kS/s
//   * one shift-add multiplier shared by v*v, i*i and v*i
//   * no square root: limits are loaded as SQUARED values and compared
//     directly with the mean square
//   * samples, limits and readback all go through one serial (SPI mode 0) port
//
// Pins
//   ui_in[0] sck   ui_in[1] cs_n   ui_in[2] mosi   ui_in[3] fault_clear
//   ui_in[5:4] readback select: 0 ms_v, 1 ms_i, 2 p_mean, 3 heat[23:8]
//   uo_out[4:0] {PK,OP,OC,UV,OV}  uo_out[5] thermal  uo_out[6] any trip
//   uo_out[7]   toggles once per window
//   uio[0]      miso
//
// Serial frame: 24 bits, MSB first = {cmd[7:0], data[15:0]}
//   sck must be no faster than clk/8. Hold cs_n low for at least 4 clk
//   before the first sck edge and after the last one.
//   01 sample {v[15:8], i[7:0]}     02 ov_limit^2      03 uv_limit^2
//   04 oc_limit^2                   05 op_limit |P|    06 peak |i|
//   07 debounce windows             08 pickup_current^2
//   09 heat_limit / 256
//
// Disable a check: ov/oc/op = FFFF, uv = 0, peak = FF, heat_limit = FFFF.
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
    localparam COOL_SHIFT = 10;            // cooling = heat/1024 per window

    //---------------- input synchronisers -------------------------------------
    reg [2:0] sck_s, cs_s;                 // [2] is the delayed copy for edges
    reg [1:0] mosi_s, clr_s;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            sck_s <= 3'b000; cs_s <= 3'b111; mosi_s <= 0; clr_s <= 0;
        end else begin
            sck_s  <= {sck_s[1:0], ui_in[0]};
            cs_s   <= {cs_s[1:0],  ui_in[1]};
            mosi_s <= {mosi_s[0],  ui_in[2]};
            clr_s  <= {clr_s[0],   ui_in[3]};
        end

    wire clear    = clr_s[1];
    wire sck_rise = ~cs_s[1] & (sck_s[2:1] == 2'b01);
    wire cs_fall  = (cs_s[2:1] == 2'b10);
    wire cs_rise  = (cs_s[2:1] == 2'b01);

    //---------------- serial shift register (shared by RX and TX) -------------
    reg [23:0] sr;
    reg [4:0]  nbits;
    reg [15:0] ms_v, ms_i;                 // latest mean squares
    reg signed [15:0] p_mean;              // latest real power
    reg [23:0] heat;                       // thermal state

    wire [15:0] rd = (ui_in[5:4] == 2'd0) ? ms_v :
                     (ui_in[5:4] == 2'd1) ? ms_i :
                     (ui_in[5:4] == 2'd2) ? p_mean : heat[23:8];

    // The shift register is loaded at every chip-select falling edge;
    // it does not need a reset. Keep only the frame counter on reset.
    always @(posedge clk)
        if (cs_fall)       sr <= {rd, 8'h00};
        else if (sck_rise) sr <= {sr[22:0], mosi_s[1]};

    always @(posedge clk or negedge rst_n)
        if (!rst_n)        nbits <= 0;
        else if (cs_fall)  nbits <= 0;
        else if (sck_rise && nbits != 5'd31)
                           nbits <= nbits + 1'b1;

    wire        frame_ok = cs_rise & (nbits == 5'd24);   // bad lengths ignored
    wire [7:0]  cmd      = sr[23:16];
    wire [15:0] data     = sr[15:0];

    //---------------- programmable limits -------------------------------------
    reg [15:0] ov2, uv2, oc2, op_lim, pick2, heat_lim;
    reg [7:0]  peak_lim;
    reg [3:0]  trip_win;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin                  // reset = all checks disabled
            ov2 <= 16'hFFFF; uv2 <= 0; oc2 <= 16'hFFFF; op_lim <= 16'hFFFF;
            peak_lim <= 8'hFF; trip_win <= 4'd1;
            pick2 <= 16'hFFFF; heat_lim <= 16'hFFFF;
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

    //---------------- shared shift-add multiplier -----------------------------
    // Works on magnitudes; the sign of v*i is applied when accumulating.
    wire       new_sample = frame_ok & (cmd == 8'h01);
    wire [7:0] v_mag = data[15] ? (~data[15:8] + 8'd1) : data[15:8];  // 0..128
    wire [7:0] i_mag = data[7]  ? (~data[7:0]  + 8'd1) : data[7:0];

    reg [7:0]  va, ia;                     // held operands
    reg        p_neg;
    reg [1:0]  op;                         // 0 v*v, 1 i*i, 2 v*i
    reg        busy;
    reg [2:0]  bitn;
    reg [15:0] prod;                       // {partial sum, multiplier bits}

    wire [7:0] mcand = (op == 2'd1) ? ia : va;
    wire [8:0] psum  = {1'b0, prod[15:8]} + (prod[0] ? {1'b0, mcand} : 9'd0);
    wire [15:0] nxt_prod = {psum, prod[7:1]};
    wire       op_done = busy & (bitn == 3'd7);

    // Only busy needs reset. The datapath registers are always initialized
    // by new_sample before busy can enable the multiplier.
    always @(posedge clk or negedge rst_n)
        if (!rst_n) busy <= 1'b0;
        else if (new_sample) busy <= 1'b1;
        else if (op_done && op == 2'd2) busy <= 1'b0;

    always @(posedge clk) begin
        if (new_sample) begin
            va <= v_mag; ia <= i_mag; p_neg <= data[15] ^ data[7];
            op <= 0; bitn <= 0; prod <= {8'd0, v_mag};
        end else if (busy) begin
            bitn <= bitn + 1'b1;
            prod <= nxt_prod;
            if (op_done) begin
                op <= op + 1'b1;
                if (op != 2'd2) prod <= {8'd0, ia};   // multiplier for op 1, 2
            end
        end
    end

    //---------------- accumulators (21 bits; signed range includes -128*128*64) ------------------
    reg [20:0] acc_v2, acc_i2;
    reg signed [21:0] acc_p;
    reg [5:0]  scnt;
    reg        win_end;                    // 1-cycle: sums are complete

    // The three products complete in separate time slots, so one
    // accumulator adder is sufficient for all three running sums.
    wire signed [21:0] term = {6'd0, nxt_prod};
    wire [21:0] acc_base = (op == 2'd0) ? {1'b0, acc_v2} :
                           (op == 2'd1) ? {1'b0, acc_i2} : acc_p;
    wire        acc_sub  = (op == 2'd2) && p_neg;
    wire [21:0] acc_operand = term ^ {22{acc_sub}};
    wire [21:0] acc_sum = acc_base + acc_operand + acc_sub;

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            acc_v2 <= 0; acc_i2 <= 0; acc_p <= 0; scnt <= 0; win_end <= 0;
        end else begin
            win_end <= 1'b0;
            if (win_end) begin
                acc_v2 <= 0; acc_i2 <= 0; acc_p <= 0;
            end else if (op_done) begin
                case (op)
                    2'd0: acc_v2 <= acc_sum[20:0];
                    2'd1: acc_i2 <= acc_sum[20:0];
                    default: begin
                        acc_p   <= acc_sum;
                        scnt    <= scnt + 1'b1;
                        win_end <= &scnt;
                    end
                endcase
            end
        end

    //---------------- window results and protection ---------------------------
    wire [15:0] w_v = {1'b0, acc_v2[20:6]};
    wire [15:0] w_i = {1'b0, acc_i2[20:6]};
    wire signed [15:0] w_p = acc_p[21:6];
    wire [15:0] p_abs = w_p[15] ? (~w_p + 16'd1) : w_p;

    reg [3:0] dbc [0:3];                   // consecutive-violation counters
    reg [4:0] flags;
    reg       trip_th, beat;
    integer k;

    // Reuse one wide comparator for all five protection decisions and the
    // per-sample peak check. These events are naturally separated in time:
    // peak is checked just after a sample; window checks run after win_end.
    reg       peak_pending;
    reg [7:0] peak_value;
    reg       eval_active;
    reg [2:0] eval_step;                   // OV, UV, OC, OP, thermal
    reg       thermal_check_pending;
    // Window accumulators are cleared on win_end; snapshot their completed
    // values before serially evaluating the four electrical protections.
    reg [15:0] eval_v, eval_i, eval_p;

    wire [23:0] cmp_lhs =
        peak_pending ? {16'd0, peak_value} :
        (eval_step == 3'd0) ? {8'd0, eval_v} :
        (eval_step == 3'd1) ? {8'd0, eval_v} :
        (eval_step == 3'd2) ? {8'd0, eval_i} :
        (eval_step == 3'd3) ? {8'd0, eval_p} : heat;
    wire [23:0] cmp_rhs =
        peak_pending ? {16'd0, peak_lim} :
        (eval_step == 3'd0) ? {8'd0, ov2} :
        (eval_step == 3'd1) ? {8'd0, uv2} :
        (eval_step == 3'd2) ? {8'd0, oc2} :
        (eval_step == 3'd3) ? {8'd0, op_lim} : {heat_lim, 8'd0};
    wire cmp_less = !peak_pending && (eval_step == 3'd1);
    wire cmp_ge   = !peak_pending && (eval_step == 3'd4);
    wire cmp_bad  = cmp_less ? (cmp_lhs < cmp_rhs) :
                    cmp_ge   ? (cmp_lhs >= cmp_rhs) :
                               (cmp_lhs > cmp_rhs);

    // Share one 24-bit add/subtract datapath between thermal heating and
    // cooling. The overload delta is deliberately kept at 16 bits.
    wire        heat_rise = (w_i > pick2);
    wire [15:0] heat_delta = w_i - pick2;
    wire [23:0] heat_cool = heat >> COOL_SHIFT;
    wire [23:0] heat_operand = heat_rise ? {8'd0, heat_delta} : ~heat_cool;
    wire [24:0] heat_next = {1'b0, heat} + {1'b0, heat_operand}
                           + (heat_rise ? 25'd0 : 25'd1);

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            ms_v <= 0; ms_i <= 0; p_mean <= 0; beat <= 0;
            flags <= 0; heat <= 0; trip_th <= 0;
            peak_pending <= 0; peak_value <= 0;
            eval_active <= 0; eval_step <= 0; thermal_check_pending <= 0;
            eval_v <= 0; eval_i <= 0; eval_p <= 0;
            for (k = 0; k < 4; k = k + 1) dbc[k] <= 0;
        end else begin
            if (win_end) begin
                ms_v <= w_v; ms_i <= w_i; p_mean <= w_p; beat <= ~beat;
            end
            if (clear) begin
                flags <= 0; heat <= 0; trip_th <= 0;
                peak_pending <= 0; eval_active <= 0;
                thermal_check_pending <= 0;
                for (k = 0; k < 4; k = k + 1) dbc[k] <= 0;
            end else begin
                // Peak-current check uses the same comparator one cycle later.
                if (new_sample) begin
                    peak_pending <= 1'b1;
                    peak_value <= i_mag;
                end else if (peak_pending) begin
                    if (cmp_bad) flags[4] <= 1'b1;
                    peak_pending <= 1'b0;
                end

                // Four electrical protections and the thermal threshold are
                // evaluated serially over five clocks using the shared comparator.
                if (win_end) begin
                    eval_active <= 1'b1;
                    eval_step <= 0;
                    eval_v <= w_v;
                    eval_i <= w_i;
                    eval_p <= p_abs;
                    thermal_check_pending <= heat_rise;
                    // inverse-time thermal element
                    if (!trip_th) begin
                        if (heat_rise)
                            heat <= heat_next[24] ? 24'hFFFFFF : heat_next[23:0];
                        else
                            heat <= heat_next[23:0];
                    end
                end else if (eval_active) begin
                    if (eval_step < 3'd4) begin
                        if (!cmp_bad)
                            dbc[eval_step] <= 0;
                        else begin
                            if ({1'b0, dbc[eval_step]} + 5'd1 >= {1'b0, trip_win})
                                flags[eval_step] <= 1'b1;
                            if (dbc[eval_step] != 4'hF)
                                dbc[eval_step] <= dbc[eval_step] + 1'b1;
                        end
                        eval_step <= eval_step + 1'b1;
                    end else begin
                        if (!trip_th && thermal_check_pending &&
                            heat_lim != 16'hFFFF && cmp_bad)
                            trip_th <= 1'b1;
                        eval_active <= 1'b0;
                        thermal_check_pending <= 1'b0;
                    end
                end
            end
        end

    assign uo_out  = {beat, (|flags) | trip_th, trip_th, flags};
    assign uio_out = {7'd0, sr[23]};
    assign uio_oe  = 8'h01;

    wire _unused = &{ena, uio_in, ui_in[7:6], 1'b0};
endmodule
