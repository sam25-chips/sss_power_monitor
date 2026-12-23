`timescale 1ns/1ps
// Self-checking testbench: drives sine-wave samples over the serial port.
module tb_tt;
    reg clk = 0, rst_n = 0, sck = 0, cs_n = 1, mosi = 0, clr = 0;
    reg [1:0] sel = 0;
    wire [7:0] uo, uio_o, uio_oe;
    integer errors = 0, n = 0, k, w_heavy, w_mod;
    reg [23:0] rx;

    always #10 clk = ~clk;                          // 50 MHz

    tt_um_sam25_power_monitor dut (
        .ui_in({2'b00, sel, clr, mosi, cs_n, sck}), .uo_out(uo),
        .uio_in(8'h00), .uio_out(uio_o), .uio_oe(uio_oe),
        .ena(1'b1), .clk(clk), .rst_n(rst_n));

    task frame(input [7:0] cmd, input [15:0] data);
        reg [23:0] f; integer b;
        begin
            f = {cmd, data}; cs_n = 0; repeat (6) @(negedge clk);
            for (b = 23; b >= 0; b = b - 1) begin
                mosi = f[b]; repeat (4) @(negedge clk);
                rx[b] = uio_o[0]; sck = 1; repeat (4) @(negedge clk);
                sck = 0;
            end
            repeat (6) @(negedge clk); cs_n = 1; repeat (40) @(negedge clk);
        end
    endtask

    // one 64-sample window: current lags voltage by 6 samples
    task window(input integer av, input integer ai);
        integer s, v, i;
        begin
            for (s = 0; s < 64; s = s + 1) begin
                v = $rtoi(av * $sin(6.2831853 * n / 64.0));
                i = $rtoi(ai * $sin(6.2831853 * (n - 6) / 64.0));
                frame(8'h01, {v[7:0], i[7:0]});
                n = n + 1;
            end
        end
    endtask

    task check(input [255:0] name, input cond);
        begin
            if (cond) $display("  PASS: %0s", name);
            else begin $display("  FAIL: %0s", name); errors = errors + 1; end
        end
    endtask

    task clear_all; begin
        clr = 1; repeat (6) @(negedge clk); clr = 0; repeat (6) @(negedge clk);
    end endtask

    task overload(input integer ai, output integer w);
        begin
            w = 0;
            while (!uo[5] && w < 600) begin window(78, ai); w = w + 1; end
        end
    endtask

    initial begin
        repeat (5) @(negedge clk); rst_n = 1;
        frame(8'h02, 16'd3433);  frame(8'h03, 16'd1526);
        frame(8'h05, 16'd3815);  frame(8'h06, 16'd78);
        frame(8'h07, 16'd8);     frame(8'h08, 16'd858);
        frame(8'h09, 16'd668);

        repeat (10) window(78, 39);
        $display("[1] nominal ms_v=%0d ms_i=%0d P=%0d", dut.ms_v, dut.ms_i, dut.p_mean);
        check("ms_v", dut.ms_v > 2900 && dut.ms_v < 3100);
        check("ms_i", dut.ms_i > 700  && dut.ms_i < 790);
        check("power", dut.p_mean > 1200 && dut.p_mean < 1320);
        check("no trip", !uo[6]);

        sel = 0; frame(8'h00, 16'd0);
        check("readback ms_v", rx[23:8] == dut.ms_v);

        window(78, 94);
        check("peak trip", uo[4]);
        window(78, 39); clear_all;
        check("cleared", !uo[6]);

        overload(63, w_heavy); $display("  heavy: %0d windows", w_heavy);
        check("thermal heavy", uo[5]);
        clear_all;
        overload(51, w_mod);   $display("  moderate: %0d windows", w_mod);
        check("inverse time", uo[5] && w_mod > w_heavy);
        clear_all;

        repeat (10) window(47, 39);
        check("under-voltage", uo[1]);

        $display("%s (%0d errors)", errors == 0 ? "ALL TESTS PASSED" : "FAILED", errors);
        $finish;
    end
endmodule
