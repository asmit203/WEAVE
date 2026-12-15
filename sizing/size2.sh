source /foss/designs/asmit/weave/sizing/size.sh --defs-only
run cfg_nr_proxy "-set NB 256"
run cfg_wo_proxy "-set NB 256"
run shift_nb_proxy
run blk_fifo "-set AW 2"
run blk_fifo "-set AW 1"
