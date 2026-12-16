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

### B2. Max-slew / max-cap cleanup
- **What:** fix the 86 max-slew and 34 max-cap warnings (stage 2 harden).
- **Why:** sign-off quality; precheck may flag them.
- **Cost:** ~0.5-1 day (buffering / fanout limits / placement density).
- **When:** final GDS step.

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
