# TraceGuard-X — QuestaSim simulation do-file

vlib work

vlog AC_match_engine.v
vlog Command_decoder.v
vlog Control_FSM.v
vlog decoder.v
vlog dffram_rtl.v
vlog MEM_WRAP.v
vlog Output_register.v
vlog Score_threshold.v
vlog Sliding_window.v
vlog SRAM.v
vlog SRAM_controller.v
vlog Top.v
vlog UART_transceiver.v

vsim -voptargs=+acc work.tb_top

run -all
#quit -sim