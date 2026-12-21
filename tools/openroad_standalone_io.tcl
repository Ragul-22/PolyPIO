# Standalone OpenROAD IO Placement & GUI Helper (inputs WEST, outputs EAST, bidir SOUTH, ctrl NORTH)
# NOTE: For the actual Tiny Tapeout shuttle submission, the fixed tt_block_8x4_pgvdd.def pinout
#       MUST be used so the macro connects to the shuttle mux. Use this script for standalone
#       floorplan visualization / custom tapeouts.

proc env_or {name default} {
    if {[info exists ::env($name)] && $::env($name) ne ""} { return $::env($name) }
    return $default
}

set odb_path [env_or ODB_PATH "/scratch_tt/runs/polypio_run2/39-openroad-globalrouting/tt_um_protocol_emulator.odb"]
set h_layer  [env_or IO_HOR_LAYER "Metal3"]
set v_layer  [env_or IO_VER_LAYER "Metal2"]
set do_place [env_or DO_PLACE_PINS "1"]

read_db $odb_path

if {$do_place eq "1"} {
    # Group pins symmetrically for clean layout & easy post-silicon probing:
    #   LEFT  (west):  Dedicated inputs  ui_in[0..7]   (HOST_SCK/MOSI/CS_N + PROTO_IN[3..7])
    #   RIGHT (east):  Dedicated outputs uo_out[0..7]  (PROTO_OUT[0..5] + HOST_IRQ + HOST_MISO)
    #   BOTTOM(south): Bidirectional     uio_in/out/oe[0..7]
    #   TOP   (north): Control / Clock   clk, rst_n, ena
    place_pins -hor_layers $h_layer -ver_layers $v_layer -random_seed 42
    set_io_pin_constraint -region left:*   -pin_names {ui_in[0] ui_in[1] ui_in[2] ui_in[3] ui_in[4] ui_in[5] ui_in[6] ui_in[7]}
    set_io_pin_constraint -region right:*  -pin_names {uo_out[0] uo_out[1] uo_out[2] uo_out[3] uo_out[4] uo_out[5] uo_out[6] uo_out[7]}
    set_io_pin_constraint -region bottom:* -pin_names {uio_in[0] uio_out[0] uio_oe[0] uio_in[1] uio_out[1] uio_oe[1] uio_in[2] uio_out[2] uio_oe[2] uio_in[3] uio_out[3] uio_oe[3] uio_in[4] uio_out[4] uio_oe[4] uio_in[5] uio_out[5] uio_oe[5] uio_in[6] uio_out[6] uio_oe[6] uio_in[7] uio_out[7] uio_oe[7]}
    set_io_pin_constraint -region top:*    -pin_names {clk rst_n ena}
    place_pins -hor_layers $h_layer -ver_layers $v_layer -group_pins {
        ui_in[0] ui_in[1] ui_in[2] ui_in[3] ui_in[4] ui_in[5] ui_in[6] ui_in[7]
    } -group_pins {
        uo_out[0] uo_out[1] uo_out[2] uo_out[3] uo_out[4] uo_out[5] uo_out[6] uo_out[7]
    } -group_pins {
        clk rst_n ena
    }
}

set out_odb [env_or OUT_ODB ""]
if {$out_odb ne ""} {
    write_db $out_odb
}

if {[env_or OPEN_GUI "1"] eq "1"} {
    gui::fit
}
