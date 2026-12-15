source /foss/designs/asmit/weave/sizing/size.sh --defs-only
SRC="$SRC ../src/sram_bb.v size_lane.v size_pool.v"
run size_lane
run size_pool "-set WITH_LUT 1"
run size_pool "-set WITH_LUT 0"
run blk_lut
