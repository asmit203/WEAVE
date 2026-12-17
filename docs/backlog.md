# WEAVE backup ideas (check before the hardware freeze)

Options we chose not to do yet. Before freezing the RTL, go through this list and
pick what the requirements call for. Each entry: what, why, cost, risk, when.

## Physical / timing

### B1. Register config-store write data (hold-buffer cleanup)
- **What:** register the host write data, address and enable once, and feed every
  `cfg_store` from those registers, so the config flops' D inputs only change between
  writes. Add a narrow SDC hold exception on the config-store data pins.
- **Why:** config flops sit behind per-byte clock gates (late clock), so host
  write paths are short-vs-late-clock hold paths. LibreLane fixes them with
  delay buffers (~1865 reported in stage 2).
- **Gain:** frees an estimated 1-3% of the die; less routing congestion; likely
  fewer max-slew / max-cap warnings; fewer flaky hold failures between hardens.
- **Cost:** ~1 h RTL + 25 min harden + test rerun; ~20-30 flops (shared at top).
- **Risk:** an SDC exception scoped too broadly hides a real hold bug. Scope it
  to config-store data pins only and confirm with gate-level simulation.
- **When:** just before the hardware freeze, with B2.

### B2. Max-slew / max-cap cleanup (and the pool -> kit timing path)
- **What:** fix the max-slew / max-cap warnings (stage 2: 86 / 34; 37ce3e2: 109 / 60,
  slow corner 198 slew pins, worst 4.3 ns vs 2.5 ns limit).
- **Cause (37ce3e2 harden):** size-1 cells (61 of them `buf_1`, plus a221oi_1 / nand4_1)
  left driving long routed wires: design repair runs only after placement, before
  routing. The same weak drivers cost ~2.5 ns on the worst setup path, pool0 config /
  CRC -> line-coder chain -> pool_line -> kit 3 `smx[12]` across the die: +2.39 ns
  (was +6.1 ns on that path at 60c53c7; placement variance, edge_frame is not on it).
  Decision 2026-12-16: left as is (+2.39 ns meets 60 MHz; precheck, gate-level pass).
- **Options when we do it:**
  1. Config: `RUN_POST_GRT_DESIGN_REPAIR` + `RUN_POST_GRT_RESIZER_TIMING` (LibreLane
     3.1.0rc1, both off by default, marked experimental): repair with routed wire loads.
     No RTL change; one harden (~35 min) to try.
  2. RTL: register the pool outputs (pool_line etc.) before the 4-kit fan-out: about
     halves the path, but +1 cycle pool -> kit (models, lockstep, protocol timing).
- **Why:** sign-off quality; precheck may flag them; timing margin.
- **Cost:** option 1 ~1 h; option 2 ~2-3 h + harden.
- **When:** final GDS step, or earlier if a harden drops below ~+1 ns.

### B3. Hold slack margin
- **What:** `PL_RESIZER_HOLD_SLACK_MARGIN` raised 0.1 -> 0.15 in stage 2 to clear
  6 fast-corner hold violations (pool cfg -> CRC register, -28 ps).
- **Revisit:** if B1 lands, try going back to 0.1 to save buffers.

## Line-coder pool

### B4. Stuffer + biphase in one chain
- **What:** let biphase request its next bit one cycle early so a stuffer can sit
  in front of it.
- **Why not now:** no target protocol uses both (biphase already guarantees edges).
  Documented as unsupported in D21 / `src/pool.v`.
- **Do it only if** a protocol on the list needs stuffing over a biphase line.

## Verification

### B5. RX chain test
- **What:** cocotb test that drives a stuffed + CRC'd frame on a pin into a kit's
  RX chain (destuffer -> CRC check) and checks the RX FIFO and the crc_ok,
  crc_bad and stuff_err flags.
- **Why:** only the TX chain is tested (`test_can_chain_tx`).
- **Cost:** ~1 h. **When:** before the hardware freeze (not optional).

## Kit (found by weavec protocols, 2026-12-16)

### B6. Option to stop bdone from pushing the RX FIFO
- **What:** a kit misc bit that gates `push <= bdone` (kit.v `rx_push`), so the bit
  counter can pace or count without writing the RX FIFO.
- **Why:** bdone always pushes the aligned shift register. SPI (`protocols/spi.yaml`)
  and I2C (`protocols/i2c.yaml`) push their own words (rx_commit / MOV rx_push), so
  they must keep the counter from ever reaching N: SPI counts SCK periods in the
  thread, I2C clears the counter on every timer restart. Both lost words to a stray
  bdone push before that was found.
- **Cost:** 1 config bit, 1 AND gate per kit; weavec + map entry. Misc bit 7 is being taken by
  `edge_frame` (hardware start-edge timer restart, in progress in another session), so this needs
  a new bit (kit config bits 61-80 are unused).
- **When:** before the RTL freeze, if more protocols hit it.

### B7. Fast SPI / sync serial: sample strobe at the end of a pulse symbol
- **What:** a pool "symbol end" strobe the kit can shift on (or a sampler strobe on
  the rising SCK segment), so MISO is shifted in by hardware for every bit.
- **Why:** SPI today shifts the last MISO bit with a thread `sh_step` after the last
  SCK edge, so the timer must not tick again before the thread reacts: SCK half
  period >= 16 cycles (measured; 12 fails), i.e. <= ~1.9 MHz. The catalogue target
  is 15 MHz.
- **Cost:** small (one more take source in the pool, one kit mux candidate).
- **When:** before the freeze if SPI / QSPI / JTAG speed counts in the write-up.

### B8. UART test assumptions to undo (edge_frame fix)
The edge_frame fix (D22) is real hardware, but two test shortcuts came with it. Each one
weakens what "UART passes" proves until it is undone.
- **B8a. DONE 2026-12-16 (7ec2db6): loopback delay is redrawn only after `loopback_idle`
  cycles at one level; uart.yaml is back to jitter 8, idle 10 * period; periods 8 / 12 / 20
  pass on seeds 1-3, 521 passes.** Original note: loopback jitter was off (`loopback_jitter: 1`).
  - Why it was turned off: `test/test_proto.py` redraws the random delay whenever the
    last 32 samples are equal. At short periods that happens inside a frame, which
    stretches or shrinks a data bit by up to 7 cycles. Real lines don't do that.
  - Cost of leaving it off: there is no check that frames at random arrival phases
    decode. Period 8 (7.5 Mbaud) is proven only with no timing variation.
  - Fix: redraw the delay only between frames (for example, after the stop bit has been
    high for half a period and before the next falling edge, or driven by the oracle's
    frame boundaries). Then set `loopback_jitter: 8` again and re-run periods 8, 16, 20
    and 521 with several seeds. Owner: whoever owns `test/test_proto.py`.
- **B8b. One invalid startup frame allowed (`receive: max_invalid: 1`).**
  - The armed receiver reads the low loopback line before outputs are enabled as one
    frame with stop bit 0. A real UART flags that as a framing error, and the test
    checks it.
  - Fix options: have the bench hold the line high until gctl, or allow invalid words
    only before the first send. Then set `max_invalid: 0`.
- **B8c. No baud mismatch test.** TX and RX share the same `period`. Real devices are off
  by up to about 2-3 %, which matters most at period 8 (1 cycle = 12.5 %).
  - Fix: a bench option to run the TX lane at period +-N % (separate tx/rx timer div),
    then find the real floor with a mismatch.
- **When:** B8c before UART counts at speeds below period 20 in the write-up. B8b any time.

### B9. Async family RTL fixes (2026-12-17, not yet hardened)

Two RTL fixes came out of the async NRZ family (PROTOCOLS.md rows 2-13). Both pass
lockstep (3/3) and the family RTL runs. They still need a re-harden and gate-level runs
(`tools/ci_local.sh`) before the next milestone tag.
- **B9a. Router warm-up** (`src/router.v`). `lane_in` updates only after 4 clocks out of
  reset. An inverted input (SBUS) no longer shows a false falling edge at reset release,
  which framed a junk 0x3FF word.
- **B9b. Pulse codec symbol mask** (`src/blk_pulse.v`). With `symw` = 0 the codec kept
  symbol bit 1 and dropped bit 0. The kit hands it the TX bit in bit 0, so every 1-bit
  symbol read as 0 (IrDA SIR pulsed on every bit). The mask is now `{cfg_symw, 1'b1}`,
  as documented. The model (`pool_model.py`) matches.

### B10. Async family gaps

- **IrDA SIR RX.** Decoding 3/16 pulses back into bits needs a pulse-to-bit timer the
  kit does not have. Only TX is covered.
- **ISO 7816-3 T=0** (row 7). Not started: error signal, retransmit, card clock.
