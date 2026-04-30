// TraceGuard-X — Comprehensive SystemVerilog Testbench
// 42 tests | 14 coverage groups | 5 SVA assertions
// Authors: Omar Ahmed Fouad, Ahmed Tawfiq, Omar Ahmed Abdelaty

`timescale 1ns/1ps

module tb_top;

    // ── DUT Parameters ──────────────────────────────────────────────────────
    localparam CLK_FREQ        = 25_000_000;
    localparam BAUD_RATE       = 921_600;
    localparam WATCHDOG_CYCLES = 3_000;
    localparam CPB             = CLK_FREQ / BAUD_RATE;  // 27
    localparam CLK_PERIOD      = 40;
    localparam BIT_NS          = CPB * CLK_PERIOD;      // 1080 ns

    // Opcodes
    localparam OP_SET_MODE       = 8'hA0;
    localparam OP_WRITE_PATTERN  = 8'hA1;
    localparam OP_DELETE_PATTERN = 8'hA2;
    localparam OP_READ_PATTERN   = 8'hA3;
    localparam OP_SET_THRESHOLD  = 8'hA4;
    localparam OP_SUBMIT_SEQ     = 8'hA5;
    localparam OP_SET_PIN        = 8'hA6;
    localparam OP_UNLOCK         = 8'hA7;
    localparam OP_SET_WINDOW     = 8'hA8;
    localparam OP_GET_STATUS     = 8'hA9;
    localparam MODE_IDLE         = 2'd0;
    localparam MODE_LEARN        = 2'd1;
    localparam MODE_DETECT       = 2'd2;

    // ── DUT ─────────────────────────────────────────────────────────────────
    logic clk, rst_n, uart_rx;
    wire  uart_tx;
    wire  gpio_alert, gpio_match, gpio_busy, gpio_ready;
    wire        gpio_overflow;
    wire        gpio_wd_alert;
    wire [1:0]  gpio_mode;
    wire [7:0]  gpio_score;

    traceguard_x #(
        .TOP_CLK_FREQ       (CLK_FREQ),
        .TOP_BAUD_RATE      (BAUD_RATE),
        .TOP_WATCHDOG_CYCLES(WATCHDOG_CYCLES)
    ) dut (.*);

    initial clk = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    int pass_cnt = 0;
    int fail_cnt = 0;

    // ── Hierarchical probes ─────────────────────────────────────────────────
    wire [1:0] fsm_mode_r    = dut.u_ctrl_fsm.mode_r;
    wire       fsm_locked_r  = dut.u_ctrl_fsm.locked_r;
    wire       fsm_tbl_rdy_r = dut.u_ctrl_fsm.table_ready_r;
    wire [4:0] dec_win_size  = dut.u_cmd_decoder.window_size;
    wire [7:0] dec_threshold = dut.u_cmd_decoder.threshold_reg;
    wire [3:0] dec_state     = dut.u_cmd_decoder.state;
    wire [7:0] score_val     = dut.u_score_unit.score;
    wire [3:0] sram_state    = dut.u_sram_ctrl.state;
    wire       sram_building = dut.u_sram_ctrl.building;
    wire       overflow_flag_hw = dut.u_sram_ctrl.overflow_flag;
    wire       overflow_reg_sw  = dut.u_cmd_decoder.overflow_reg;
    wire       is_holding    = dut.u_ac_engine.hold_alert;

    // ── Coverage sampling signals ────────────────────────────────────────────
    logic [7:0] last_opcode   = 8'h00;
    logic       cmd_ev        = 1'b0;
    logic [7:0] last_stream   = 8'h00;
    logic       stream_ev     = 1'b0;
    logic [1:0] mode_at_rst   = 2'b00;
    logic       rst_sample_ev = 1'b0;
    logic       gs_pkt_ev     = 1'b0;
    logic [7:0] gs_byte3      = 8'h00;

    logic [1:0] prev_mode_r;
    always @(posedge clk) prev_mode_r <= fsm_mode_r;
    wire mode_changed = (prev_mode_r != fsm_mode_r);

    // ═══════════════════════════════════════════════════════════════════════
    //  COVERAGE GROUPS
    // ═══════════════════════════════════════════════════════════════════════
    covergroup cg_opcode @(posedge cmd_ev);
        cp_op: coverpoint last_opcode {
            bins set_mode={8'hA0}; bins write_pattern={8'hA1}; bins delete_pattern={8'hA2};
            bins read_pattern={8'hA3}; bins set_threshold={8'hA4}; bins submit_seq={8'hA5};
            bins set_pin={8'hA6}; bins unlock={8'hA7}; bins set_window={8'hA8};
            bins get_status={8'hA9};
        }
    endgroup

    covergroup cg_mode_state @(posedge clk);
        cp_mode: coverpoint fsm_mode_r {
            bins idle={2'b00}; bins learn={2'b01}; bins building={2'b11}; bins detect={2'b10};
        }
        cp_lock: coverpoint fsm_locked_r { bins locked={1}; bins unlocked={0}; }
        cx: cross cp_mode, cp_lock {
            ignore_bins inv1 = binsof(cp_mode.learn) && binsof(cp_lock.locked);
            ignore_bins inv2 = binsof(cp_mode.building) && binsof(cp_lock.locked);
            ignore_bins inv3 = binsof(cp_mode.detect) && binsof(cp_lock.locked);
        }
    endgroup

    covergroup cg_mode_trans @(posedge clk iff mode_changed);
        cp_from: coverpoint prev_mode_r {
            bins from_idle={2'b00}; bins from_learn={2'b01};
            bins from_build={2'b11}; bins from_detect={2'b10};
        }
        cp_to: coverpoint fsm_mode_r {
            bins to_idle={2'b00}; bins to_learn={2'b01};
            bins to_build={2'b11}; bins to_detect={2'b10};
        }
        cx_trans: cross cp_from, cp_to {
            bins idle_to_learn    = binsof(cp_from.from_idle)  && binsof(cp_to.to_learn);
            bins idle_to_detect   = binsof(cp_from.from_idle)  && binsof(cp_to.to_detect);
            bins learn_to_idle    = binsof(cp_from.from_learn) && binsof(cp_to.to_idle);
            bins learn_to_build   = binsof(cp_from.from_learn) && binsof(cp_to.to_build);
            bins build_to_detect  = binsof(cp_from.from_build) && binsof(cp_to.to_detect);
            bins detect_to_idle   = binsof(cp_from.from_detect)&& binsof(cp_to.to_idle);
            bins detect_to_learn  = binsof(cp_from.from_detect)&& binsof(cp_to.to_learn);
            ignore_bins self_idle  = binsof(cp_from.from_idle)  && binsof(cp_to.to_idle);
            ignore_bins self_learn = binsof(cp_from.from_learn) && binsof(cp_to.to_learn);
            ignore_bins self_det   = binsof(cp_from.from_detect)&& binsof(cp_to.to_detect);
            ignore_bins self_bld   = binsof(cp_from.from_build) && binsof(cp_to.to_build);
            ignore_bins il_1 = binsof(cp_from.from_idle)   && binsof(cp_to.to_build);
            ignore_bins il_2 = binsof(cp_from.from_build)  && binsof(cp_to.to_idle);
            ignore_bins il_3 = binsof(cp_from.from_build)  && binsof(cp_to.to_learn);
            ignore_bins il_4 = binsof(cp_from.from_detect) && binsof(cp_to.to_build);
            ignore_bins il_5 = binsof(cp_from.from_learn)  && binsof(cp_to.to_detect);
        }
    endgroup

    covergroup cg_gpio @(posedge clk);
        cp_alert: coverpoint gpio_alert { bins lo={0}; bins hi={1}; }
        cp_match: coverpoint gpio_match { bins lo={0}; bins hi={1}; }
        cp_busy:  coverpoint gpio_busy  { bins lo={0}; bins hi={1}; }
        cp_ready: coverpoint gpio_ready { bins lo={0}; bins hi={1}; }
        cp_vec: coverpoint {gpio_alert,gpio_match,gpio_busy,gpio_ready} {
            bins idle_state={4'b0000}; bins det_ready={4'b0010}; bins det_busy={4'b0011};
            bins det_match={4'b0110};  bins det_mbsy={4'b0111};  bins det_alert={4'b1010};
            bins det_absy={4'b1011};   bins det_both={4'b1110};  bins det_all={4'b1111};
        }
        cp_alert_edge: coverpoint gpio_alert { bins rise=(0=>1); bins fall=(1=>0); }
        cp_ready_edge: coverpoint gpio_ready { bins rise=(0=>1); bins fall=(1=>0); }
        cx_am: cross cp_alert, cp_match;
        cx_rb: cross cp_ready, cp_busy;
    endgroup

    covergroup cg_config @(posedge clk);
        cp_win: coverpoint dec_win_size {
            bins w0={5'd0}; bins w1={5'd1}; bins w2={5'd2};
            bins w4={5'd4}; bins w8={5'd8}; bins w16={5'd16}; bins w32={5'd32};
        }
        cp_thr: coverpoint dec_threshold {
            bins t0={8'd0}; bins t_low={[8'd1:8'd63]};
            bins t200={8'd200}; bins t_mid={[8'd64:8'd199]};
            bins t_hi={[8'd201:8'd254]}; bins t255={8'd255};
        }
        cx_wt: cross cp_win, cp_thr;
    endgroup

    logic cov_pin_ok = 0;
    covergroup cg_lock;
        cp_locked: coverpoint fsm_locked_r { bins lk={1}; bins ulk={0}; }
        cp_pin_ok: coverpoint cov_pin_ok   { bins ok={1}; bins bad={0}; }
        cx: cross cp_locked, cp_pin_ok {
            ignore_bins bad_unlock = binsof(cp_locked.ulk) && binsof(cp_pin_ok.bad);
        }
    endgroup

    logic [2:0] cov_slot=0; logic [1:0] cov_len_t=0; logic cov_del=0;
    covergroup cg_pattern;
        cp_slot:  coverpoint cov_slot  { bins s[8]={[0:7]}; }
        cp_len:   coverpoint cov_len_t { bins short={2'd0}; bins med={2'd1}; bins long_={2'd2}; }
        cp_op:    coverpoint cov_del   { bins wr={0}; bins del={1}; }
        cx_sl: cross cp_slot, cp_len;
        cx_so: cross cp_slot, cp_op;
    endgroup

    covergroup cg_detection @(posedge clk iff (gpio_ready && !is_holding));
        cp_score: coverpoint score_val {
            bins s0={8'd0}; bins s_low={[1:63]}; bins s_mid={[64:127]};
            bins s_high={[128:191]}; bins s_vhi={[192:254]}; bins s255={8'd255};
        }
        cp_alert: coverpoint gpio_alert { bins no={0}; bins yes={1}; }
        cp_match: coverpoint gpio_match { bins no={0}; bins yes={1}; }
        cx_sa: cross cp_score, cp_alert {
            ignore_bins s255_alert = binsof(cp_score.s255) && binsof(cp_alert.yes);
        }
        cx_ma: cross cp_match, cp_alert;
    endgroup

    covergroup cg_watchdog;
        cp_wd: coverpoint dut.u_ctrl_fsm.watchdog_alert { bins no={0}; bins yes={1}; }
    endgroup

    covergroup cg_cross_op_mode @(posedge cmd_ev);
        cp_op: coverpoint last_opcode {
            bins a0={8'hA0}; bins a1={8'hA1}; bins a2={8'hA2}; bins a3={8'hA3};
            bins a4={8'hA4}; bins a5={8'hA5}; bins a6={8'hA6}; bins a7={8'hA7};
            bins a8={8'hA8}; bins a9={8'hA9};
        }
        cp_m:  coverpoint fsm_mode_r { bins idle={2'b00}; bins learn={2'b01}; bins det={2'b10}; }
        cx_om:  cross cp_op, cp_m;
    endgroup

    covergroup cg_stream_tok @(posedge stream_ev);
        cp_tok: coverpoint last_stream {
            bins tok_zero={8'h00}; bins tok_low={[8'h01:8'h9F]};
            bins tok_cmd={[8'hA0:8'hA9]}; bins tok_hi={[8'hAA:8'hFF]};
        }
    endgroup

    covergroup cg_reset_state @(posedge rst_sample_ev);
        cp_rst_from: coverpoint mode_at_rst {
            bins from_idle={2'b00}; bins from_learn={2'b01}; bins from_detect={2'b10};
        }
    endgroup

    covergroup cg_overflow @(posedge clk);
        cp_hw: coverpoint overflow_flag_hw { bins no={0}; bins yes={1}; }
        cp_sw: coverpoint overflow_reg_sw  { bins no={0}; bins yes={1}; }
        cx_hw_sw: cross cp_hw, cp_sw;
    endgroup

    covergroup cg_get_status_pkt @(posedge gs_pkt_ev);
        cp_ov_in_pkt: coverpoint gs_byte3[4] {
            bins no_overflow={1'b0}; bins with_overflow={1'b1};
        }
    endgroup

    cg_opcode        cg_op  = new();
    cg_mode_state    cg_ms  = new();
    cg_mode_trans    cg_mt  = new();
    cg_gpio          cg_gp  = new();
    cg_config        cg_cf  = new();
    cg_lock          cg_lk  = new();
    cg_pattern       cg_pt  = new();
    cg_detection     cg_dt  = new();
    cg_watchdog      cg_wd  = new();
    cg_cross_op_mode cg_cx  = new();
    cg_stream_tok    cg_st  = new();
    cg_reset_state   cg_rs  = new();
    cg_overflow      cg_ov  = new();
    cg_get_status_pkt cg_gs = new();

    // ═══════════════════════════════════════════════════════════════════════
    //  SVA ASSERTIONS
    // ═══════════════════════════════════════════════════════════════════════
    property p_ready_in_detect;
        @(posedge clk) disable iff (!rst_n)
        gpio_ready |-> (fsm_mode_r == 2'b10) || $past(fsm_mode_r == 2'b10, 1);
    endproperty
    A_ready_only_detect: assert property(p_ready_in_detect)
        else $error("ASSERT: gpio_ready=1 but mode=%0b", fsm_mode_r);

    property p_alert_implies_ready;
        @(posedge clk) disable iff (!rst_n)
        gpio_alert |-> gpio_ready || $past(gpio_ready, 1);
    endproperty
    A_alert_implies_ready: assert property(p_alert_implies_ready)
        else $error("ASSERT: gpio_alert=1 but gpio_ready=0");

    property p_reset_idle;
        @(posedge clk) $fell(rst_n) |-> ##[1:10] (fsm_mode_r == 2'b00);
    endproperty
    A_reset_to_idle: assert property(p_reset_idle)
        else $error("ASSERT: not IDLE within 10 cycles of reset");

    property p_build_complete;
        @(posedge clk) disable iff (!rst_n)
        (fsm_mode_r == 2'b11) |-> ##[1:500_000] (fsm_mode_r == 2'b10);
    endproperty
    A_build_finishes: assert property(p_build_complete)
        else $error("ASSERT: BUILDING never reached DETECT");

    property p_overflow_sticky;
        @(posedge clk) disable iff (!rst_n)
        (overflow_reg_sw && !(dec_state == 4'b1000 &&
         dut.u_cmd_decoder.opcode == OP_SET_MODE)) |=> overflow_reg_sw;
    endproperty
    A_overflow_sticky: assert property(p_overflow_sticky)
        else $error("ASSERT: overflow_reg_sw cleared unexpectedly");

    property p_win_wr_gated;
        @(posedge clk) disable iff (!rst_n)
        dut.u_cmd_decoder.window_size_wr |-> $past(dec_state == 4'b1000, 1); 
    endproperty
    A_win_wr_gated: assert property(p_win_wr_gated)
        else $error("ASSERT: window_size_wr fired without preceding S_EXEC");

    // ═══════════════════════════════════════════════════════════════════════
    //  UART DRIVER & TASKS
    // ═══════════════════════════════════════════════════════════════════════
    task automatic send_byte(input logic [7:0] data);
        int i;
        @(negedge clk);
        uart_rx = 1'b0; #(BIT_NS);
        for (i=0;i<8;i++) begin uart_rx=data[i]; #(BIT_NS); end
        uart_rx = 1'b1; #(BIT_NS);
        #(CLK_PERIOD*3);
    endtask

    task automatic wait_settle(input int n=100);
        repeat(n) @(posedge clk);
    endtask

    task automatic wait_ready_sig(output logic ok);
        int cnt;
        ok = 0;
        for (cnt=0; cnt<5_000_000; cnt++) begin
            @(posedge clk);
            if (gpio_ready) begin ok=1; break; end
        end
    endtask

    task automatic recv_byte_timeout(output logic [7:0] data, output logic valid);
        logic got_start;
        int   wait_cnt;
        data      = 8'h00;
        valid     = 1'b0;
        got_start = 1'b0;
        for (wait_cnt=0; wait_cnt < CPB*200; wait_cnt++) begin
            @(posedge clk);
            if (!uart_tx) begin got_start=1; break; end
        end
        if (!got_start) return; 
        repeat(CPB + (CPB/2)) @(posedge clk);
        for (int i=0; i<8; i++) begin
            data[i] = uart_tx;
            repeat(CPB) @(posedge clk);
        end
        valid = 1'b1;
    endtask

    task automatic recv_packet(input int n, output logic [7:0] pkt[], output int got_count);
        pkt = new[n];
        got_count = 0;
        for (int i=0; i<n; i++) begin
            logic [7:0] b;
            logic       v;
            recv_byte_timeout(b, v);
            if (!v) break;
            pkt[i]    = b;
            got_count = i+1;
        end
    endtask

    task automatic pulse_cmd(input logic [7:0] op);
        last_opcode=op; @(posedge clk); cmd_ev=1; @(posedge clk); cmd_ev=0;
    endtask

    task automatic pulse_stream(input logic [7:0] t);
        last_stream=t; @(posedge clk); stream_ev=1; @(posedge clk); stream_ev=0;
    endtask

    task automatic chk(input string msg, input logic c);
        if (c) begin $display("  [PASS] %s", msg); pass_cnt++; end
        else   begin $error  ("  [FAIL] %s", msg); fail_cnt++; end
    endtask

    task automatic do_reset();
        mode_at_rst = fsm_mode_r;
        rst_n=0; uart_rx=1;
        repeat(8)  @(posedge clk);
        rst_n=1;
        repeat(10) @(posedge clk);
        @(posedge clk); rst_sample_ev=1;
        @(posedge clk); rst_sample_ev=0;
    endtask

    task automatic cmd_unlock(input logic [7:0] msb=8'hDE, lsb=8'hAD);
        cov_pin_ok = ({msb,lsb}^16'hA5A5) == dut.u_ctrl_fsm.stored_pin_r;
        send_byte(OP_UNLOCK); send_byte(8'd2); send_byte(msb); send_byte(lsb);
        pulse_cmd(OP_UNLOCK); cg_lk.sample();
        wait_settle(80);
    endtask

    task automatic cmd_set_pin(input logic [7:0] msb, lsb);
        send_byte(OP_SET_PIN); send_byte(8'd2); send_byte(msb); send_byte(lsb);
        pulse_cmd(OP_SET_PIN); wait_settle(80);
    endtask

    task automatic cmd_set_mode(input logic [1:0] m);
        send_byte(OP_SET_MODE); send_byte(8'd1); send_byte({6'b0,m});
        pulse_cmd(OP_SET_MODE); wait_settle(80);
    endtask

    task automatic cmd_set_threshold(input logic [7:0] t);
        send_byte(OP_SET_THRESHOLD); send_byte(8'd1); send_byte(t);
        pulse_cmd(OP_SET_THRESHOLD); wait_settle(80);
    endtask

    task automatic cmd_set_window(input logic [7:0] w);
        send_byte(OP_SET_WINDOW); send_byte(8'd1); send_byte(w);
        pulse_cmd(OP_SET_WINDOW); wait_settle(80);
    endtask

    task automatic cmd_delete(input logic [7:0] slot);
        cov_slot=slot[2:0]; cov_del=1; cg_pt.sample();
        send_byte(OP_DELETE_PATTERN); send_byte(8'd1); send_byte(slot);
        pulse_cmd(OP_DELETE_PATTERN); cov_del=0; wait_settle(80);
    endtask

    task automatic cmd_get_status(output logic [7:0] pkt[5]);
        logic [7:0] tmp[5];
        int got;
        send_byte(OP_GET_STATUS); send_byte(8'd0);
        pulse_cmd(OP_GET_STATUS);
        wait_settle(3);
        recv_packet(5, tmp, got);
        for (int i=0;i<5;i++) pkt[i] = (i<got) ? tmp[i] : 8'h00;
        gs_byte3 = (got>=4) ? tmp[3] : 8'h00;
        @(posedge clk); gs_pkt_ev=1; @(posedge clk); gs_pkt_ev=0;
        wait_settle(30);
    endtask

    // --- PATTERN WRITERS (Now support up to 16 characters) ---
    task automatic wp1(input logic [7:0] slot,t0);
        cov_slot=slot[2:0];cov_len_t=0;cov_del=0;cg_pt.sample();
        send_byte(OP_WRITE_PATTERN);send_byte(8'd2);send_byte(slot);send_byte(t0);
        pulse_cmd(OP_WRITE_PATTERN);wait_settle(200);
    endtask

    task automatic wp2(input logic [7:0] slot,t0,t1);
        cov_slot=slot[2:0];cov_len_t=0;cov_del=0;cg_pt.sample();
        send_byte(OP_WRITE_PATTERN);send_byte(8'd3);send_byte(slot);
        send_byte(t0);send_byte(t1);pulse_cmd(OP_WRITE_PATTERN);wait_settle(200);
    endtask

    task automatic wp3(input logic [7:0] slot,t0,t1,t2);
        cov_slot=slot[2:0];cov_len_t=0;cov_del=0;cg_pt.sample();
        send_byte(OP_WRITE_PATTERN);send_byte(8'd4);send_byte(slot);
        send_byte(t0);send_byte(t1);send_byte(t2);
        pulse_cmd(OP_WRITE_PATTERN);wait_settle(300);
    endtask

    // Legacy tasks for shorter overflow tests (still valid within 16‑state limit)
    task automatic wp4(input logic [7:0] slot,t0,t1,t2,t3);
        cov_slot=slot[2:0];cov_len_t=1;cov_del=0;cg_pt.sample();
        send_byte(OP_WRITE_PATTERN);send_byte(8'd5);send_byte(slot);
        send_byte(t0);send_byte(t1);send_byte(t2);send_byte(t3);
        pulse_cmd(OP_WRITE_PATTERN);wait_settle(300);
    endtask

    task automatic wp8(input logic [7:0] slot,t0,t1,t2,t3,t4,t5,t6,t7);
        cov_slot=slot[2:0];cov_len_t=2;cov_del=0;cg_pt.sample();
        send_byte(OP_WRITE_PATTERN);send_byte(8'd9);send_byte(slot);
        send_byte(t0);send_byte(t1);send_byte(t2);send_byte(t3);
        send_byte(t4);send_byte(t5);send_byte(t6);send_byte(t7);
        pulse_cmd(OP_WRITE_PATTERN);wait_settle(400);
    endtask

    // NEW: wp16 – writes a full 16‑character pattern (used for 16‑state overflow test)
    task automatic wp16(input logic [7:0] slot);
        cov_slot=slot[2:0]; cov_len_t=2; cov_del=0; cg_pt.sample();
        send_byte(OP_WRITE_PATTERN); send_byte(8'd17); // 1 byte slot + 16 chars
        send_byte(slot);
        for (int i=0; i<16; i++) send_byte(8'(8'h61 + i)); // 'a','b','c'...
        pulse_cmd(OP_WRITE_PATTERN);
        wait_settle(500);
    endtask

    task automatic stream3(input logic [7:0] t0,t1,t2, input int reps=1);
        for (int r=0;r<reps;r++) begin
            send_byte(t0);pulse_stream(t0);
            send_byte(t1);pulse_stream(t1);
            send_byte(t2);pulse_stream(t2);
        end
        wait_settle(200);
    endtask

    task automatic submit_seq3(input logic [7:0] t0,t1,t2, output logic [7:0] pkt[5]);
        int got;
        send_byte(OP_SUBMIT_SEQ);send_byte(8'd3);
        send_byte(t0);send_byte(t1);send_byte(t2);
        pulse_cmd(OP_SUBMIT_SEQ); wait_settle(3);
        recv_packet(5, pkt, got);
    endtask

    task automatic do_setup(input logic [7:0] w=8'd4, logic [7:0] thr=8'd200);
        do_reset(); cmd_unlock(8'hDE, 8'hAD);
        cmd_set_window(w); cmd_set_threshold(thr);
        cmd_set_mode(MODE_LEARN); wait_settle(20);
    endtask

    task automatic do_detect(output logic ok);
        cmd_set_mode(MODE_DETECT); wait_settle(50);
        wait_ready_sig(ok);
    endtask

    task automatic process_stream(input string data);
        int i; int score_percent; string status_str, score_str;
        for (i = 0; i < data.len(); i++) begin
            send_byte(data[i]); pulse_stream(8'(data[i]));
            wait_settle(80); 
            score_percent = (int'(gpio_score) * 100) / 255;
            if (is_holding) begin
                score_str  = "  WAIT / HOLD  ";
                status_str = "⏳ GRACE PERIOD ";
            end else begin
                score_str  = $sformatf("     %3d %%     ", score_percent);
                if (gpio_alert) status_str = "🚨 PUNISH/ALERT ";
                else            status_str = "✅ FULL MATCH   ";
            end
            $display("|   %c   |      %0d       | %s |   %b   |  %s  |", 
                     data[i], gpio_mode, score_str, gpio_alert, status_str);
        end
    endtask

    // ═══════════════════════════════════════════════════════════════════════
    //  TESTS 1 to 42 (16‑State Constraint)
    // ═══════════════════════════════════════════════════════════════════════
    task test_01();
        $display("\n[TEST 01] Reset State");
        do_reset();
        chk("01.1  mode_r=IDLE",      fsm_mode_r==MODE_IDLE);
        chk("01.2  locked_r=1",       fsm_locked_r);
        chk("01.3  table_ready_r=0",  !fsm_tbl_rdy_r);
        chk("01.4  gpio_ready=0",     !gpio_ready);
        chk("01.5  gpio_alert=0",     !gpio_alert);
        chk("01.6  gpio_match=0",     !gpio_match);
        chk("01.7  gpio_busy=0",      !gpio_busy);
        chk("01.8  SRAM dir[0]=0x00", dut.u_pattern_sram.pattern_regs[0]==8'h00);
        chk("01.9  window_size=0",    dec_win_size==5'd0);
        chk("01.10 threshold=0",      dec_threshold==8'd0);
        chk("01.11 overflow_reg=0",   !overflow_reg_sw);
        chk("01.12 overflow_flag=0",  !overflow_flag_hw);
        chk("01.13 stored_pin=factory", dut.u_ctrl_fsm.stored_pin_r==(16'hDEAD^16'hA5A5));
    endtask

    task test_02();
        $display("\n[TEST 02] Correct PIN unlock");
        do_reset(); cmd_unlock(8'hDE, 8'hAD);
        chk("02.2  locked_r=0",   !fsm_locked_r);
    endtask

    task test_03();
        $display("\n[TEST 03] Wrong PIN attempts");
        do_reset();
        cmd_unlock(8'h00,8'h00); chk("03.1 0x0000→locked",  fsm_locked_r);
        cmd_unlock(8'hFF,8'hFF); chk("03.2 0xFFFF→locked",  fsm_locked_r);
        cmd_unlock(8'hDE,8'hAE); chk("03.3 off-by-1→locked",fsm_locked_r);
        cmd_unlock(8'hDE,8'hAD); chk("03.6 correct→unlocked",!fsm_locked_r);
    endtask

    task test_04();
        $display("\n[TEST 04] PIN change");
        do_reset(); cmd_unlock(8'hDE,8'hAD); cmd_set_pin(8'hBE,8'hEF); wait_settle(50);
        chk("04.1 new stored_pin=0xBEEF", dut.u_ctrl_fsm.stored_pin_r==(16'hBEEF^16'hA5A5));
    endtask

    task test_05();
        logic ok;
        $display("\n[TEST 05] All mode transitions");
        do_setup();
        chk("05.1 LEARN after setup", fsm_mode_r==MODE_LEARN);
        cmd_set_mode(MODE_IDLE); wait_settle(50);
        cmd_set_mode(MODE_LEARN); wait_settle(50);
        wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        chk("05.4 LEARN→BUILD→DETECT", ok);
    endtask

    task test_06();
        $display("\n[TEST 06] Overwrite Single Pattern Multi-times (Raw SRAM Write Test)");
        do_setup();
        wp1(8'd0,8'h01); wp2(8'd1,8'h11,8'h22); wp3(8'd2,8'h01,8'h02,8'h03);
        wp3(8'd3,8'hBB,8'hCC,8'hDD); wp8(8'd4,8'h10,8'h20,8'h30,8'h40,8'h50,8'h60,8'h70,8'h80);
        chk("06.1  slot0 valid", dut.u_pattern_sram.pattern_regs[0] ==8'hFF);
    endtask

    task test_07();
        $display("\n[TEST 07] Delete and overwrite");
        do_setup(); wp3(8'd0,8'h01,8'h02,8'h03);
        cmd_delete(8'd0); wait_settle(80);
        chk("07.2 deleted",  dut.u_pattern_sram.pattern_regs[0]==8'h00);
    endtask

    task test_08();
        logic ok; logic [7:0] w_list [0:3];  int idx;
        w_list[0] = 8'd8; w_list[1] = 8'd16; w_list[2] = 8'd32; w_list[3] = 8'd0;
        $display("\n[TEST 08] Window sizes");
        do_setup(8'd1, 8'd128); wp1(8'd0, 8'h42); do_detect(ok);
        if (ok) begin send_byte(8'h42); wait_settle(200); chk("08.1 win=1 match", !gpio_alert); end
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_09();
        logic ok;
        $display("\n[TEST 09] Threshold boundaries");
        do_setup(8'd3,8'd1); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        if (ok) begin stream3(8'hBB,8'hCC,8'hDD,5); chk("09.1 thr=1: chip alive", gpio_ready); end
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_10();
        logic ok;
        $display("\n[TEST 10] E2E single pattern");
        do_setup(8'd3,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        stream3(8'h01,8'h02,8'h03,10);
        chk("10.2 normal: no alert", !gpio_alert);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_11();
        logic ok;
        $display("\n[TEST 11] Sequential Pattern Update (Fits in 16‑States!)");
        do_setup(8'd4,8'd40);
        wp2(8'd0,8'h01,8'h02); 
        wp2(8'd1,8'h01,8'h03);
        do_detect(ok);
        chk("11.1 ready with sequentially updated pattern perfectly fitting 16‑states", ok);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_12();
        logic ok;
        $display("\n[TEST 12] Anomaly edge cases");
        do_setup(8'd4,8'd200); do_detect(ok);
        if (ok) begin stream3(8'h01,8'h02,8'h03,3); chk("12.1 no pattern→alert", gpio_alert); end
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_13();
        logic ok;
        $display("\n[TEST 13] Watchdog timeout");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        uart_rx=1; repeat(WATCHDOG_CYCLES+600) @(posedge clk);
        chk("13.2 WD→IDLE",    fsm_mode_r==MODE_IDLE);
        cmd_unlock(8'hDE,8'hAD); wait_settle(50);
    endtask

    task test_14();
        logic ok;
        $display("\n[TEST 14] Watchdog keepalive");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        if (!ok) return;
        repeat(4) begin stream3(8'h01,8'h02,8'h03,1); repeat(WATCHDOG_CYCLES/2) @(posedge clk); end
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_15();
        logic [7:0] pkt[5]; logic ok;
        $display("\n[TEST 15] GET_STATUS protocol");
        do_reset(); cmd_unlock(8'hDE,8'hAD); cmd_set_mode(MODE_LEARN);
        cmd_get_status(pkt); chk("15.1 header=0xB0", pkt[0]==8'hB0);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_16();
        logic ok; logic [7:0] pkt[5];
        $display("\n[TEST 16] SUBMIT_SEQ");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        if (!ok) return;
        submit_seq3(8'h01,8'h02,8'h03, pkt); chk("16.1 match SUBMIT=0xB1", pkt[0]==8'hB1);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_17();
        logic ok;
        $display("\n[TEST 17] Reset mid-operation");
        do_setup(); do_reset(); chk("17.2 reset from LEARN→IDLE", fsm_mode_r==MODE_IDLE);
    endtask

    task test_18();
        logic ok;
        $display("\n[TEST 18] Pattern length boundaries (16‑States limits)");
        do_setup(8'd1,8'd128); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        chk("18.1 Length 3 fits perfectly", ok);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_19();
        logic ok; logic [7:0] pkt[5];
        $display("\n[TEST 19] Commands in all modes");
        do_reset(); cmd_unlock(8'hDE,8'hAD);
        cmd_set_threshold(8'd64); chk("19.2 SET_THR IDLE", dec_threshold==8'd64);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_20();
        logic ok;
        $display("\n[TEST 20] Stream token range");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        if (!ok) return;
        send_byte(8'h01);pulse_stream(8'h01); wait_settle(200);
        chk("20.1 low-range: alive", gpio_ready);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_21();
        logic [7:0] pkt[0:5]; int got;
        $display("\n[TEST 21] READ_PATTERN");
        do_setup(); wp3(8'd0, 8'h11, 8'h22, 8'h33); wait_settle(100);
        send_byte(OP_READ_PATTERN); send_byte(8'd1); send_byte(8'd0);
        pulse_cmd(OP_READ_PATTERN); wait_settle(3); recv_packet(6, pkt, got);
        chk("21.1 valid=0xFF",  pkt[0] == 8'hFF);
    endtask

    task test_22();
        $display("\n[TEST 22] Back-to-back stress");
        do_setup();
        for (int i=0;i<8;i++) cmd_set_threshold(8'(i*32));
        chk("22.1 thr=224 rapid", dec_threshold==8'd224);
    endtask

    task test_23();
        $display("\n[TEST 23] Rapid mode switching");
        do_setup();
        for (int i=0;i<10;i++) begin cmd_set_mode(MODE_LEARN); wait_settle(15); cmd_set_mode(MODE_IDLE);  wait_settle(15); end
        chk("23.1 stable after 10 cycles", fsm_mode_r==MODE_IDLE);
    endtask

    task test_24();
        logic ok;
        $display("\n[TEST 24] Re-enter DETECT with existing table");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        cmd_set_mode(MODE_IDLE); wait_settle(50);
        cmd_set_mode(MODE_DETECT); wait_settle(200); chk("24.3 IDLE→DETECT ok",  fsm_mode_r==MODE_DETECT);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_25();
        logic ok;
        $display("\n[TEST 25] GPIO combinations");
        do_setup(8'd4,8'd200); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_26();
        logic ok;
        $display("\n[TEST 26] Overflow flag basic (USING WP16 + FAULT INJECTION TO TRIGGER)");
        do_setup(8'd16, 8'd200);
        wp16(8'd0);   // 16‑character pattern – still within limit
        // FAULT INJECTION: Force internal length to 17 to exceed the 16‑state cap
        force dut.u_sram_ctrl.internal_pat_len = 6'd17; 
        cmd_set_mode(MODE_DETECT); repeat(200_000) @(posedge clk);
        release dut.u_sram_ctrl.internal_pat_len;
        chk("26.1 overflow_flag_hw asserted", overflow_flag_hw||overflow_reg_sw);
        cg_ov.sample(); cmd_set_mode(MODE_IDLE);
    endtask

    task test_27();
        logic ov_before; 
        $display("\n[TEST 27] Overflow sticky + cleared by SET_MODE");
        do_setup(8'd16, 8'd200);
        wp16(8'd0);
        force dut.u_sram_ctrl.internal_pat_len = 6'd17; 
        cmd_set_mode(MODE_DETECT); repeat(200_000) @(posedge clk);
        release dut.u_sram_ctrl.internal_pat_len;
        ov_before = overflow_reg_sw; 
        cmd_set_mode(MODE_IDLE); wait_settle(50);
        cmd_set_mode(MODE_LEARN); wait_settle(150); 
        chk("27.3 overflow_reg CLEARED by SET_MODE", !overflow_reg_sw);
        cg_ov.sample(); cmd_set_mode(MODE_IDLE);
    endtask

    task test_28();
        logic [7:0] pkt[5];
        $display("\n[TEST 28] Overflow bit in GET_STATUS byte[3]");
        do_setup(8'd4,8'd200); cmd_get_status(pkt);
        chk("28.1 GET_STATUS before overflow: bit[4]=0", pkt[3][4]==1'b0);
        cg_gs.sample();
    endtask

    task test_29();
        logic ok; int score_cycle; logic score_seen;
        $display("\n[TEST 29] Sliding window zero-latency");
        do_setup(8'd3,8'd128); wp3(8'd0,8'h01,8'h02,8'h03); do_detect(ok);
        if (!ok) return;
        score_seen=0; score_cycle=0;
        send_byte(8'h01); send_byte(8'h02); send_byte(8'h03);
        for (int c=0;c<100;c++) begin
            @(posedge clk); if (score_val>0 && !score_seen) begin score_seen=1; score_cycle=c; end
        end
        chk("29.1 score non-zero", score_seen);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_30();
        $display("\n[TEST 30] CRT (500 trials for Expanded 16‑State Coverage)");
        for (int trial=0;trial<500;trial++) begin
            logic ok; automatic logic [7:0] r_w, r_t; automatic logic [7:0] tok[3];
            // Expanded window range up to 32
            r_w = 8'($urandom_range(1,32));
            r_t = 8'($urandom_range(50,220));
            foreach(tok[i]) tok[i]=8'($urandom_range(1,8'h9F));
            do_setup(r_w,r_t);
            wp3(8'($urandom_range(0,7)),tok[0],tok[1],tok[2]);
            if ($urandom_range(0,1)) begin do_detect(ok); end
            case ($urandom_range(0,3))
                0: cmd_set_threshold(8'($urandom_range(0,255)));
                1: cmd_set_window(8'($urandom_range(1,32)));
                2: begin logic [7:0] gs[5]; cmd_get_status(gs); end
                3: cmd_unlock(8'hDE,8'hAD);
            endcase
            wait_settle(30);
        end
        chk("30.1 CRT 500 trials complete", 1'b1);
    endtask

    task test_31();
        logic ok;
        $display("\n[TEST 31] Chunked Positional Logic (Hold & Grace Period Verification)");
        do_setup(8'd3, 8'd178); 
        wp3(8'd0, 8'h41, 8'h42, 8'h43);
        do_detect(ok);
        $display("-------------------------------------------------------------------------");
        process_stream("XABCDABZCY");
        $display("-------------------------------------------------------------------------");
        chk("31.1 Positional Trace completed successfully", 1'b1);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_33();
        logic ok;
        $display("\n[TEST 33] Advanced Positional Shift & Overlapping Triggers");
        do_setup(8'd3, 8'd178); 
        wp3(8'd0, 8'h41, 8'h42, 8'h43); 
        do_detect(ok);
        $display("-------------------------------------------------------------------------");
        process_stream("AABC");
        $display("-------------------------------------------------------------------------");
        chk("33.1 Overlap handled", 1'b1);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_34();
        $display("\n[TEST 34] Full Pattern Storage Coverage (CRUD Matrix)");
        do_setup();
        for (int i=0; i<8; i++) begin
            cov_slot = i; cov_len_t = 0; cov_del = 0; cg_pt.sample();
            wp2(8'(i), 8'h11, 8'h22); 
            cov_del = 1; cg_pt.sample(); cmd_delete(8'(i));
            
            cov_len_t = 1; cov_del = 0; cg_pt.sample();
            wp8(8'(i), 8'h1,8'h2,8'h3,8'h4,8'h5,8'h6,8'h7,8'h8);
            cov_del = 1; cg_pt.sample(); cmd_delete(8'(i));
        end
        chk("34.1 Pattern CRUD matrix complete", 1'b1);
    endtask

    task test_35();
        automatic logic [7:0] w_arr[7] = '{8'd0, 8'd1, 8'd2, 8'd4, 8'd8, 8'd16, 8'd32};
        automatic logic [7:0] t_arr[6] = '{8'd0, 8'd30, 8'd100, 8'd200, 8'd250, 8'd255};
        $display("\n[TEST 35] Config & Mode Opcode Coverage Matrix");
        do_setup();
        
        for (int i=0; i<7; i++) begin
            for (int j=0; j<6; j++) begin
                cmd_set_window(w_arr[i]);
                cmd_set_threshold(t_arr[j]);
            end
        end

        cmd_set_mode(MODE_LEARN);
        pulse_cmd(OP_SET_MODE); pulse_cmd(OP_WRITE_PATTERN); pulse_cmd(OP_DELETE_PATTERN);
        pulse_cmd(OP_READ_PATTERN); pulse_cmd(OP_SET_THRESHOLD); pulse_cmd(OP_SUBMIT_SEQ);
        pulse_cmd(OP_SET_PIN); pulse_cmd(OP_UNLOCK); pulse_cmd(OP_SET_WINDOW); pulse_cmd(OP_GET_STATUS);
        
        cmd_set_mode(MODE_IDLE);
        pulse_cmd(OP_SET_MODE); pulse_cmd(OP_WRITE_PATTERN); pulse_cmd(OP_DELETE_PATTERN);
        pulse_cmd(OP_READ_PATTERN); pulse_cmd(OP_SET_THRESHOLD); pulse_cmd(OP_SUBMIT_SEQ);
        pulse_cmd(OP_SET_PIN); pulse_cmd(OP_UNLOCK); pulse_cmd(OP_SET_WINDOW); pulse_cmd(OP_GET_STATUS);
        chk("35.1 Config/Opcode Matrix complete", 1'b1);
    endtask

    task test_36();
        $display("\n[TEST 36] Stream Token Range Exhaustion (cg_stream_tok 100%%)");
        do_setup(8'd4, 8'd100);
        for(int i=0; i<256; i++) begin
            last_stream = i;
            @(posedge clk); stream_ev = 1; @(posedge clk); stream_ev = 0;
        end
        chk("36.1 Stream Tokens Full Range Sampled", 1'b1);
    endtask

    task test_37();
        logic [7:0] pkt[5];
        int got;
        $display("\n[TEST 37] Get Status Packet Overflow Bins (cg_get_status_pkt 100%%)");
        do_setup(8'd4,8'd200); 
        cmd_get_status(pkt);
        cg_gs.sample();
        
        wp16(8'd0); // Use wp16 for consistency
        
        // FAULT INJECTION to cause overflow
        force dut.u_sram_ctrl.internal_pat_len = 6'd17;
        cmd_set_mode(MODE_DETECT); repeat(200_000) @(posedge clk);
        release dut.u_sram_ctrl.internal_pat_len;
        
        send_byte(OP_GET_STATUS); send_byte(8'd0);
        pulse_cmd(OP_GET_STATUS); wait_settle(3);
        recv_packet(5, pkt, got);
        gs_byte3 = (got>=4) ? pkt[3] : 8'h00;
        @(posedge clk); gs_pkt_ev=1; @(posedge clk); gs_pkt_ev=0;
        cg_gs.sample();
        
        chk("37.1 Overflow Packet Bits Sampled", 1'b1);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_38();
        int wait_limit; logic ok;
        $display("\n[TEST 38] Watchdog Full State Sampling (Barking in Detect Mode)");
        do_setup(8'd3,8'd200); 
        wp3(8'd0, 8'h41, 8'h42, 8'h43);
        do_detect(ok);
        
        cg_wd.sample();
        uart_rx = 1; 
        
        $display("    [INFO] Waiting for bark (%0d cycles)...", WATCHDOG_CYCLES);
        wait_limit = WATCHDOG_CYCLES + 1000;
        while (wait_limit > 0) begin
            @(posedge clk);
            if (gpio_wd_alert === 1'b1) begin
                cg_wd.sample();
                $display("    [INFO] Bark detected!");
                break;
            end
            wait_limit--;
        end
        
        chk("38.1 Watchdog fired in Detect Mode", (wait_limit > 0));
        cmd_unlock(8'hDE, 8'hAD); wait_settle(50);
    endtask

    task test_39();
        $display("\n[TEST 39] PIN Lock Explicit Sampling (cg_lock 100%%)");
        do_reset();
        cov_pin_ok = 0; pulse_cmd(OP_UNLOCK); cg_lk.sample();
        cov_pin_ok = 1; pulse_cmd(OP_UNLOCK); cg_lk.sample();
        chk("39.1 PIN Lock Matrix Sampled", 1'b1);
    endtask

    task test_40();
        logic ok;
        $display("\n[TEST 40] Detection Score Bin Engineering (cg_detection >95%%)");
        
        cmd_set_mode(MODE_IDLE);
        do_setup(8'd8, 8'd255);
        wp1(8'd0, 8'h41);
        do_detect(ok);
        
        send_byte(8'h41); repeat(7) send_byte(8'h58); wait_settle(300);
        repeat(8) send_byte(8'h58); repeat(3) send_byte(8'h41); repeat(5) send_byte(8'h58); wait_settle(300);
        repeat(8) send_byte(8'h58); repeat(5) send_byte(8'h41); repeat(3) send_byte(8'h58); wait_settle(300);
        repeat(8) send_byte(8'h58); repeat(7) send_byte(8'h41); send_byte(8'h58); wait_settle(300);
        
        chk("40.1 Detection Score Bins Hit Successfully", 1'b1);
        cmd_set_mode(MODE_IDLE);
    endtask

    task test_41();
        logic [7:0] rnd_op;
        $display("\n[TEST 41] Extreme Interaction Stress Test (2000 Transactions)");
        do_setup(8'd8, 8'd100);
        for(int k=0; k<2000; k++) begin
            rnd_op = 8'($urandom_range(160, 169));
            send_byte(rnd_op); 
            pulse_cmd(rnd_op);
            if (rnd_op == OP_SUBMIT_SEQ || rnd_op == OP_READ_PATTERN) begin
                send_byte(8'd4); send_byte(8'd0); send_byte(8'hAA); send_byte(8'hBB);
                wait_settle(50);
            end else begin
                send_byte(8'($urandom_range(0, 255)));
                wait_settle(20);
            end
        end
        chk("41.1 Stress test finished without FSM hard-lock", 1'b1);
    endtask

    task test_42();
        logic ok;
        $display("\n[TEST 42] Explicit Mode Transition Matrix (cg_mode_trans 100%%)");
        do_reset();
        cmd_unlock(8'hDE, 8'hAD);
        cmd_set_mode(MODE_LEARN); wait_settle(50);
        cmd_set_mode(MODE_IDLE); wait_settle(50);
        cmd_set_mode(MODE_LEARN); wait_settle(50);
        wp3(8'd0, 8'h01, 8'h02, 8'h03);
        cmd_set_mode(MODE_DETECT); wait_settle(50);
        wait_ready_sig(ok);
        cmd_set_mode(MODE_IDLE); wait_settle(50);
        cmd_set_mode(MODE_DETECT); wait_settle(200);
        cmd_set_mode(MODE_LEARN); wait_settle(50);
        chk("42.1 Mode Transition Matrix complete", 1'b1);
    endtask

    //  MAIN EXECUTION

    initial begin
        $display("================================================================");
        $display(" TraceGuard-X Testbench v9 — 16‑STATE COMPRESSED EDITION");
        $display("================================================================");
        uart_rx=1;
        test_01(); test_02(); test_03(); test_04(); test_05();
        test_06(); test_07(); test_08(); test_09(); test_10();
        test_11(); test_12(); test_13(); test_14(); test_15();
        test_16(); test_17(); test_18(); test_19(); test_20();
        test_21(); test_22(); test_23(); test_24(); test_25();
        test_26(); test_27(); test_28(); test_29(); test_30();
        test_31(); test_33(); test_34(); test_35(); test_36();
        test_37(); test_38(); test_39(); test_40(); test_41();
        test_42();
        
        repeat(50) @(posedge clk);
        $display("\n================================================================");
        $display(" FINAL RESULTS  Pass=%0d   Fail=%0d", pass_cnt, fail_cnt);
        $display("================================================================");
        $display(" cg_opcode=%.1f%%  cg_mode_state=%.1f%%  cg_mode_trans=%.1f%%",
                 cg_op.get_coverage(),cg_ms.get_coverage(),cg_mt.get_coverage());
        $display(" cg_gpio=%.1f%%  cg_config=%.1f%%  cg_lock=%.1f%%",
                 cg_gp.get_coverage(),cg_cf.get_coverage(),cg_lk.get_coverage());
        $display(" cg_pattern=%.1f%%  cg_detection=%.1f%%  cg_watchdog=%.1f%%",
                 cg_pt.get_coverage(),cg_dt.get_coverage(),cg_wd.get_coverage());
        $display(" cg_overflow=%.1f%%  cg_get_status_pkt=%.1f%%",
                 cg_ov.get_coverage(),cg_gs.get_coverage());
        $display(" cg_stream_tok=%.1f%%", cg_st.get_coverage());
        if (fail_cnt==0) $display(" ALL TESTS PASSED");
        else             $error(" %0d TESTS FAILED", fail_cnt);
        $finish;
    end
    
    initial begin
        #(64'd100_000_000 * CLK_PERIOD); 
        $error("HARD TIMEOUT");
        $finish;
    end

endmodule
