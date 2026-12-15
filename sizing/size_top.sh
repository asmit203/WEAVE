#!/bin/bash
LIB=$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib
cd /foss/designs/asmit/weave/sizing
for t in top3 top4; do
  yosys -q -p "read_liberty -lib $LIB; read_verilog ../src/sram_bb.v ../src/cfg_store.v ../src/blk_*.v ../src/host_bridge.v seq_proxy.v size_misc.v size_alt.v size_lane.v size_pool.v $t.v; synth -top tt_um_asmit203_weave; tee -q -o /tmp/hier_$t.txt stat -liberty $LIB; flatten; dfflibmap -liberty $LIB; abc -liberty $LIB; opt_clean; tee -o /tmp/st_$t.txt stat -liberty $LIB" > /tmp/log_$t.txt 2>&1 || { echo "$t FAIL"; grep -iE 'error' /tmp/log_$t.txt | head; continue; }
  echo "$t: $(grep -i 'chip area' /tmp/st_$t.txt | tail -1)"
  grep -E "sg13cmos5l_(df|lgcp)" /tmp/st_$t.txt
done
