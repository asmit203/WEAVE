#!/bin/bash
# usage: size.sh  -> prints module, cells, flops, area(um2) using sg13cmos5l typ lib
LIB=$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
cd /foss/designs/asmit/weave/sizing
SRC="../src/blk_*.v ../src/host_bridge.v ../src/lane.v seq_proxy.v size_misc.v size_alt.v"
run() { # top [chparam args]
  local top=$1; shift
  yosys -q -p "read_liberty -lib $LIB; read_verilog $SRC ../src/cfg_store.v; ${1:+chparam $1 $top;} synth -top $top -flatten; dfflibmap -liberty $LIB; abc -liberty $LIB; opt_clean; tee -o /tmp/st_$top.txt stat -liberty $LIB" >/dev/null 2>/tmp/err_$top.txt || { echo "$top FAIL"; tail -5 /tmp/err_$top.txt; return; }
  local area=$(grep -i "chip area" /tmp/st_$top.txt | tail -1 | grep -oE '[0-9]+\.[0-9]+' | tail -1)
  local cells=$(grep -E '^\s+[0-9]+ +[0-9.]+ +cells$|Number of cells' /tmp/st_$top.txt | tail -1 | grep -oE '[0-9]+' | head -1)
  local ff=$(grep -oE '[0-9]+ +[0-9.]+ +sg13cmos5l_df[a-z0-9_]+' /tmp/st_$top.txt | awk '{s+=$1} END{print s+0}')
  printf "%-22s %-14s cells=%-6s ff=%-5s area=%s\n" "$top" "$1" "$cells" "$ff" "$area"
}
[ "$1" = "--defs-only" ] && return 0 2>/dev/null
for m in blk_baud blk_edge blk_sampler blk_bitcnt blk_shift blk_fifo blk_pattern \
         blk_crc blk_nrzi blk_stuff blk_biphase blk_pulse blk_lut blk_fault \
         seq_proxy host_bridge lane; do run $m; done
run cfg_bank_proxy "-set NB 256"
run cfg_bank1_proxy "-set NB 256"
run srcmux_proxy "-set M 32"
run router_proxy "-set L 4"
