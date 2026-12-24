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
- The hardened SPI family uses post-global-route design
  repair with 25% slew and capacitance margins. The selected route has 34 slew
  and 25 capacitance violations, down from 191 and 74 in the 15 MHz controller
  build. The fourth detailed-route antenna pass cleared the last violating
  net. The config allows up to five passes.
- A sequencer trial decoded the ALU in the instruction capture stage and
  shared the add and subtract hardware. The version with a separate host
  bridge synthesis boundary had +2.410 ns setup slack, compared with +1.855 ns
  in the SPI family build. It also had 136 slew and 81 capacitance violations.
  The routed gate tests failed on SPI alongside I2C and on CAN receive. The
  selected hardware baseline is the SPI family build.
- **What:** fix the max-slew / max-cap warnings (stage 2: 86 / 34; 37ce3e2: 109 / 60,
  slow corner 198 slew pins, worst 4.3 ns vs 2.5 ns limit).
- **Cause (37ce3e2 harden):** size-1 cells (61 of them `buf_1`, plus a221oi_1 / nand4_1)
  left driving long routed wires: design repair runs only after placement, before
  routing. The same weak drivers cost ~2.5 ns on the worst setup path, pool0 config /
  CRC -> line-coder chain -> pool_line -> kit 3 `smx[12]` across the die: +2.39 ns
  (was +6.1 ns on that path at 60c53c7; placement variance, edge_frame is not on it).
  Decision 2026-12-16: left as is (+2.39 ns meets 60 MHz; precheck, gate-level pass).
- **Options when we do it:**
  1. Tune the repair using the remaining extracted violations. In the SPI
     family build the worst slew is on a kit control net, and the largest
     capacitance is on a kit configuration write-data net. Check B1 for the
     configuration path and retest the kit control path after placement.
  2. RTL: register the pool outputs (pool_line etc.) before the 4-kit fan-out: about
     halves the path, but +1 cycle pool -> kit (models, lockstep, protocol timing).
- **Why:** sign-off quality; precheck may flag them; timing margin.
- **Cost:** option 1 ~1 h; option 2 ~2-3 h + harden.
- **When:** final GDS step, or earlier if a harden drops below ~+1 ns.

#### Freeze trial results

Post-global-route design repair ran in each trial. All four routed
baselines had zero setup, hold, DRC, LVS, and antenna violations.

| Baseline recipe | Setup WS (ns) | Hold WS (ns) | Max slew | Max cap |
|---|---:|---:|---:|---:|
| 25% slew and cap with timing repair (97c3d98) | +4.272 | +0.133 | 46 | 27 |
| 50% slew and cap with timing repair | +4.620 | +0.132 | 53 | 31 |
| 75% slew and cap with timing repair | +4.496 | +0.136 | 59 | 30 |
| 50% slew and cap with timing repair disabled | +5.030 | +0.160 | 62 | 35 |

The 25% recipe gave the lowest extracted slew and capacitance counts on
the baseline RTL. The fault-wired signoff kept both post-global-route
repair steps and the 25% design repair margins. Run `asmit/w24_final` at `72b84c9` measured
+3.516 ns setup and +0.038 ns hold with 50 max-slew and 45 max-cap
violations. DRC, LVS, and antenna were clean. The requested +0.13 ns hold
margin and zero slew and capacitance targets remain open.

The signoff evidence includes `final_violations.csv` with the measured pin,
routed net, corner, limit, actual value, and driver type for each check.
It contains 180 failing pin checks across three corners. SRAM pins drive
48 of the capacitance failures, and core logic drives the other failing nets.

The first fault-wired route had 19 distinct slew-failing nets and 45
capacitance-failing nets. Thirteen of the slew-failing nets were driven by
`sg13cmos5l_nor2_1`. Twenty-nine of the cap-failing nets were driven by
`sg13cmos5l_buf_1` and the other 16 by SRAM outputs. The median routed lengths
were 1,269 µm and 1,519 µm respectively. Across these nets, the nominal
extracted wire capacitance was higher than the estimate used before
post-global-route repair. The median ratios were 1.88× for slew-failing nets
and 2.00× for cap-failing nets. The route measurements and the two SPEF values
are in `b2_violation_groups.csv`.

The full nominal SPEF comparison matched 36,799 nets between the pre-repair
global route and detailed-route extraction. Extracted capacitance was 1.18
times the estimate at the median and 1.64 times the estimate in aggregate.
A nonnegative fit used global-route length by layer across the matched nets.
On 7,294 held-out nets, the original estimate accounted for 61.1% of extracted
capacitance in aggregate. The fitted model accounted for 96.7% and reduced
RMSE from 12.3 fF to 3.73 fF. The full fit gave 0.15548, 0.19667, and
0.12136 fF/um for Metal2, Metal3, and Metal4. The saved routes provided no
Metal1 wire lengths for the fit. The calibrated trial uses those three
coefficients during placement and routing, with the existing Metal1 cap,
layer resistance, and via resistance. OpenRCX and the signoff SDC retain
their original inputs.

The reviewed fault RTL was routed with three first-round recipes.
`weave.sdc` supplied the signoff constraints for each. The agreed selection
floor is at most 46 slew and 27 cap violations, at least +1.00 ns setup and
+0.10 ns hold, and zero DRC, LVS, and antenna errors.

| First-round layout | Util. | Setup WS (ns) | Hold WS (ns) | Max slew | Max cap | DRC / LVS / antenna |
|---|---:|---:|---:|---:|---:|---:|
| PNR-only cap 0.24 pF and transition 2.0 ns | 70.70% | +2.580 | +0.235 | 74 | 33 | 0 / 0 / 0 |
| Earlier design repair, fanout 8, exclude `buf_1` from PNR | 71.12% | +4.161 | +0.253 | 13 | 3 | 0 / 0 / 0 |
| Targeted post-route-estimate driver ECO | 70.09% | +3.230 | +0.213 | 10 | 15 | 0 / 0 / 0 |

The earlier-repair run set both placement design-repair margins to 65% and
the placement and global-route hold targets to +0.30 and +0.26 ns. Its
remaining checks cover nine core-logic nets. The last round combines that
recipe with calibrated RC in one trial and edits those nine drivers before
detailed routing in a separate trial. OpenSTA rejected a pin-scoped
`set_max_transition` in the PNR-only trial, which used design-wide limits.

| Final-round layout | Util. | Setup WS (ns) | Hold WS (ns) | Max slew | Max cap | DRC / LVS / antenna |
|---|---:|---:|---:|---:|---:|---:|
| Nine-net driver ECO on the earlier-repair layout | 71.14% | +4.465 | +0.234 | 12 | 3 | 0 / 0 / 0 |
| **Selected: calibrated RC with earlier repair** | **71.24%** | **+4.241** | **+0.244** | **5** | **1** | **0 / 0 / 0** |

The selected route was the closest to the zero-violation goal after two
rounds. It meets the agreed timing and physical floor. The original OpenRCX
rules and signoff SDC produced the extracted checks below. The six
worst-corner violations correspond to eight failing checks across three
logic-driven nets, with no SRAM or Tiny Tapeout wrapper involvement.

| Net | Corner | Pin | Check | Limit | Actual |
|---|---|---|---|---:|---:|
| `_27024_` | Fast | `_39199_/X` | Capacitance | 0.300000 pF | 0.346387 pF |
| `_27024_` | Typical | `_39199_/X` | Capacitance | 0.300000 pF | 0.345198 pF |
| `_27024_` | Slow | `_39199_/X` | Capacitance | 0.300000 pF | 0.344128 pF |
| `_03346_` | Slow | `_52560_/A2` | Slew | 2.507400 ns | 2.897101 ns |
| `_03346_` | Slow | `_52559_/Y` | Slew | 2.507400 ns | 2.895079 ns |
| `_13794_` | Slow | `_36985_/A` | Slew | 2.507400 ns | 2.612786 ns |
| `_13794_` | Slow | `ANTENNA_50/A` | Slew | 2.507400 ns | 2.612785 ns |
| `_13794_` | Slow | `_36984_/Y` | Slew | 2.507400 ns | 2.606004 ns |

#### Reroute with the unconditional-jump selector

The `a64c377` design used the calibrated recipe in `asmit/w24_seq_signoff`.
Utilization was 71.78%, extracted setup was +3.796 ns, and extracted
hold was +0.238 ns. Routed DRC, LVS, antenna, and capacitance violations
were all zero. One pin exceeded its slew limit in two corners. The
driver is `u_pbdly.g[31].u/X` and the sink is the packet SRAM. The
configured fanout limit of eight also had 48 reported violations.

The submitted LibreLane 3.1.0 build has the same RTL. Its remaining electrical
violations are listed in [Signoff](verification.md#signoff).

| Net | Corner | Pin | Limit | Actual |
|---|---|---|---:|---:|
| `pb_d[31]` | Typical | `pbuf/A_DIN[31]` | 0.476000 ns | 0.487115 ns |
| `pb_d[31]` | Slow | `pbuf/A_DIN[31]` | 0.595200 ns | 0.752297 ns |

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

### B6. Decouple counter completion from RX commit

`manual_rx_commit` leaves the receive shifter intact on `bdone` and lets the
sequencer decide when to push the word to the RX FIFO. The flash reader uses it
to keep just the returned data after the command and dummy clocks.

### B7. Fast SPI and the synchronous serial family

The SPI controller uses two kits and one sequencer thread. The TX kit generates
SCK, launches MOSI and drives CS. It passes an internal sample strobe to the RX
kit, which delays it to align with synchronized MISO. `protocols/spi.yaml`
selects modes 0-3, either bit order, 4-32 bits per word, and a 15 MHz SCK at
60 MHz core (`half=2`). Use `half=4` for 7.5 MHz. The existing slot table can
schedule other threads while either kit is shifting.

Queue words in the TX kit and read results from the paired RX FIFO. Queued
words can share one CS assertion and run without an SCK gap when receive space
is reserved. An empty TX queue or insufficient RX space ends the burst at a
word boundary. Free RX space to resume a pending transfer under a new CS
assertion. The sequencer can also stop a burst, which discards pending samples
from its partial word. The RX sample delay is configurable for the device's
valid-data window. The default of nine core clocks is counted from the
internal sample edge and includes the I/O pipeline.

Run `make spi-check` from `test/` for modes 0-3 with concurrent UART and I2C,
two uninterrupted 32-bit words per CS, FIFO backpressure, abort, and reset
during a burst. The RTL matrix checks an edge on the companion bus during SPI
CS. The model passes all four modes with zero through three added core clocks
of target response delay. The delay sweep uses modeled pin timing.
`make proto P=spi D="mode=3 half=4"` tests the lower speed.

`spi_target.yaml` supports modes 0-3, both bit orders and 4-32 bits per word at
5 MHz on the 60 MHz core. It uses a single kit without a sequencer thread.
The shared shifter captures synchronized input on the sample edge, and the
sampler holds the transmit bit until the next launch edge. Queue TX replies before
asserting CS. A select pulse with no clocks does not consume a word. When TX
runs empty, the target returns zero. Drain RX before both entries fill because
the external controller can keep clocking. The bench checks both extremes of
the external-clock phase, with one tested half-period for CS setup and bus
release. It also checks replies and MISO output enable. A short-word model
sweep passed at 6 MHz and failed the MISO drive checks at 7.5 MHz and 15 MHz.
The 5 MHz preset leaves an extra core cycle per half-period. A 15 MHz target
requires a shorter path or a separately constrained SCK-clocked datapath.

`spi_flash_read.yaml` supports mode-0 1-1-2 and 1-1-4 output reads at 15 MHz.
The controller sends the opcode and 24-bit address on IO0 and releases IO0
before eight dummy clocks. The paired RX kit then captures eight dual/quad
symbols. CS stays asserted across the two phases. Queue one request at a time.
The sequencer's `WAIT bdone` clears the completion flag for the next burst.
Removing the separate clears reduced the verified read from 344 to 320 core
clocks under CS at 60 MHz. The gap from the command's last rising edge to
the first dummy rising edge fell from 84 to 68 core clocks.
Real quad peripherals need QE configured in advance. See the Fast Read Dual
Output and Fast Read Quad Output figures in the [W25Q128JV datasheet](https://www.winbond-electronics.com/pdf-7d/w25q128jvsjq.pdf#page=31).

`make spi-family-check` from `test/` exercises target modes and input phases,
both flash widths, and quad flash with UART in a shared slot schedule.
Gate-level tests model the existing SRAM input delay cells with one simulation
tick so the SRAM sees the pre-edge address and data. Extracted STA checks the
actual SRAM setup and hold times.

1. **Remaining flash path.** 1-4-4 needs parallel address output before the
   direction changes to parallel receive.
2. **Design-set users.** I2S uses the linked kits for continuous BCLK and
   word-select timing. JTAG and SWD exercise pin launch, capture and direction
   with the kit timer and sequencer. See [B12](#b12-synchronous-family-profile-limits)
   for verified profiles and the remaining high-rate work.

Require pin-oracle and RX word checks in the model and RTL, then run final
netlist simulation and check the 60 MHz implementation after shared RTL
changes. Measure the external I/O and peripheral timing on hardware before
claiming a board rate. Measure shared-pool reuse if a composition needs more
than the two remaining kits. The current full-duplex UART uses both of them.

### B8. UART loopback verification

- **B8a. Per-frame delay.** Since `7ec2db6`, the bench redraws the 0–7 cycle loopback
  delay only after a long constant level. The threshold is `data_bits + 4` nominal bit
  periods, which keeps the delay constant within every supported frame.
- **B8b. Startup framing.** The model and RTL benches hold RX idle high during setup
  and connect the loopback after TX reaches idle high. The test requires zero invalid
  RX words.
- **B8c. Clock mismatch.** `rx_period_offset_pct` sets the RX bit period independently
  of TX. The RX phase accounts for the two clocks from edge detection through timer
  restart relative to the sampler input, with one clock of margin to rearm before
  a back-to-back start bit. `make uart-check` passes every integer RX period offset
  from −3% through +3% for each of these 8N1 TX periods at a nominal 60 MHz.

  | TX clocks/bit | Nominal TX rate | Passing RX period offset |
  | ---: | ---: | ---: |
  | 8 | 7.5 Mbaud | −3% to +3% |
  | 12 | 5 Mbaud | −3% to +3% |
  | 20 | 3 Mbaud | −3% to +3% |
  | 521 | 115.2 kbaud | −3% to +3% |

  The suite also checks both endpoints with back-to-back 8N1 at 7.5 Mbaud and
  9O1.5 bursts at 3 Mbaud. The separate `make uart-slow-check` runs full-duplex
  5E1.5 at 300 baud with Verilator and completes in about 54 seconds of simulation
  wall time after build.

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
- **ISO 7816-3 T=0** (row 7). `iso7816_t0.yaml` implements the interface-device
  character link at 372 card clocks per ETU. The recipe checks 12, 16 and 24 core
  clocks per card clock (5, 3.75 and 2.5 MHz at a nominal 60 MHz). A timer and
  clocked-shift output generate CLK, and a separate thread holds RST low for at
  least 400 card clocks. The host parses the direct-convention ATR and schedules
  the command and procedure bytes. The fixture supplies VCC, voltage translation
  and the I/O pull-up.
  The I/O thread checks parity locally so it can pull the line low at 10.5 ETU
  and release it 1.5 ETU later. On TX it samples I/O at 11 ETU and repeats the
  cached FIFO word if the card signalled an error. The bench exercises both paths
  through a two-byte ATR, five-byte command header and status reply. Its oracle
  checks the full bus against the timing rules, and sigrok checks the characters
  with valid parity. The recipe uses the default direct convention and guard
  time. Card activation power control, inverse convention, PPS and ETU changes
  are outside this profile. [ISO/IEC 7816-3:2006 §§6–8 and 10](https://www.freecalypso.org/pub/GSM/ISO7816/ISO_7816-3_2006.pdf#page=15)


### B11. I2C controller rate and target composition

- The bit-banged controller claims 100 kHz and 400 kHz at a 60 MHz core.
  The `half=244` and `half=19` presets have modal unstretched SCL periods
  of 600 and 152 core clocks, respectively.
  At the minimum `half=10`, the RTL capture has unstretched SCL periods
  of 128, 136 and 144 core clocks. Those correspond to 469, 441 and 417 kHz.
  Fast-mode Plus requires a 60-cycle SCL bit period. Use an autonomous
  clock source such as the pulse codec, with an SCL input gate that freezes
  the high segment while the bus is held low. A separate edge-paced path
  would launch SDA, sample SDA and handle the ninth clock's direction change.
  Recheck START/STOP timing and rise time with the intended pull-ups.
- The target's edge detector starts one sampler tick on each SCL rise.
  The sequencer compares the address and drives the ACK; a second kit
  times the stretch after the eighth falling edge. RX FIFO backpressure
  extends that stretch. Queue read replies before the transfer or the target
  sends `0xFF`. Coverage is one unreserved 7-bit address per image. The
  compiler does not expose XPOOL pattern setup in protocol YAML. A future
  compiler extension could pack `pval`, `pmask`, `pfill`, and `owner` from
  the generated config table to offload the address compare. The response
  already meets the tested ninth-clock timing through the sequencer.
- **Shared redirect corner.** In `src/seq.v`, slot 6 (HOST) gives
  `tf == 0` with six threads. A thread-0 redirect on that cycle skips both
  the S0 `fpc[tf]` update (no thread fetch) and the S3 `fpc[te]` update
  (`te == tf`). I2C target avoids this by binding threads 2 and 3. Qualify
  the S3 exclusion with `s0_thr`, mirror it in `sw/model/seq_model.py`,
  and lockstep repeated redirects across HOST/IDLE slots before changing
  the shared sequencer.

### B12. Synchronous family profile limits

- **Microwire.** The x8 READ profile clocks two bytes, including address
  rollover, with 7- or 9-bit address fields. Wait for the reply before queuing
  another command so the SPI kit ends CS at the transaction boundary.
  x16 organization, write enable, programming and busy polling remain open.
  The 2 MHz run uses a fast digital fixture. The cited part specifies 2 MHz
  only at 4.5 V or above and its worst-case DO delay exceeds the current
  receive delay tap. A hardware fixture needs a qualified part and level
  translation as appropriate.
  [Microchip 93LC46/56/66 datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/21712C.pdf)
- **NES/SNES.** Queue one poll at a time so every report has its own latch
  pulse. The upstream NES decoder interprets eight NES buttons only.
  The 16-bit SNES case checks the raw wire word with sigrok SPI and uses the
  pad model to verify latch and clock behavior.
  [NES controller](https://www.nesdev.org/wiki/Standard_controller),
  [SNES controller](https://snes.nesdev.org/wiki/Standard_controller)
- **SGPIO.** Four or five drive slots, fixed zero vendor bits, abstract
  pull-ups and host-paced frames. The controller changes SLoad and SDataOut
  with SClock in one pin write. Electrical skew, reset timing and
  uninterrupted backplane streaming still need board measurements.
  [SFF-8485](https://members.snia.org/document/dl/25923)
- **PSX.** Five-byte digital poll with a 100 us ACK timeout. The fixture
  drives DATA and ACK and simulates a disconnected pad. Analog IDs, actuator
  configuration and memory cards remain open.
  [PSX-SPX controller port](https://psx-spx.consoledev.net/controllersandmemorycards/)
- **I2S.** Both roles exercise 32-bit stereo at 32 and 48 kHz. The
  controller starts with two queued words and sustains 48 kHz when the host
  refills TX by the next word boundary. The target aligns to the initial WS
  transition. Its 32 kHz stream supports host reads and pops at 7.5 MHz host
  SPI. At 48 kHz, 32 BCLK cycles give 625 core clocks per word, fewer than the
  800 core clocks for one host read and pop. The two-word fast target proof
  passes. Longer capture through packet SRAM remains open. A four-word RTL
  diagnostic found an unknown first SRAM word and three copies of the RX
  FIFO head. The first read strobe latched the previous SRAM output and the
  second latched the addressed word. The packet buffer needs the incoming
  kit word at auto-commit and a latch after the SRAM output update.
  Run the 40-word proofs from `test/` with
  `make COCOTB_TEST_MODULES=test_i2s_stream`.
  [NXP UM11732](https://www.nxp.com/docs/en/user-manual/UM11732.pdf)
- **TDM.** DSP mode A with four or eight 32-bit slots at 1.875 MHz BCLK.
  The frame marker lasts one sample edge and precedes the first MSB by one
  clock. The 12.288 MHz target remains open. Host SPI cannot supply one
  32-bit slot every 156 core clocks at that rate, and frame-marker
  generation needs a separate timing proof.
  [TI PCM3168A, section 9.4.4](https://www.ti.com/lit/ds/symlink/pcm3168a.pdf#page=34)
- **PDM.** Single-phase clock controller with transmit and receive data on
  separate lines. The bench checks a gapless 64-bit capture at both clock
  rates. Longer 3.072 MHz capture has the I2S host service limit. Stereo
  shared DATA, real microphone timing and decimation remain open.
  [TI PCMD3140, Figure 7-15](https://www.ti.com/lit/ds/symlink/pcmd3140.pdf#page=26)
- **JTAG.** Eight clocks per host word. TCK can park high between words.
  The test bounds in-burst half-period variation to three core clocks.
  The TAP fixture covers five-clock reset, IDCODE, IR capture/update and
  BYPASS pipeline delay. The JTAG 15 MHz goal needs launch of both TMS and
  TDI from a hardware clock edge and hardware TDO capture.
  [IEEE 1149.1, Figure 6-1](https://fiona.dmcs.pl/~cmaj/JTAG/JTAG_IEEE-Std-1149.1-2001.pdf#page=27)
- **SWD.** One-cycle turnaround with push-pull ownership changes. The
  fixture exercises a DPIDR OK response with 32-bit data and parity, and
  AP reads returning WAIT and FAULT. SWDIO is driven low for eight idle
  clocks after a transfer. Firmware supplies request parity and validates
  reported read parity. Writes, overrun data phases, multidrop and 15 MHz
  operation remain open.
  [Arm IHI 0031G, chapters B4 and B5](https://documentation-service.arm.com/static/622222b2e6f58973271ebc21#page=106)

The rates below use a 60 MHz core. The model and RTL benches check decoded
wire values, peer transactions and host RX values for profiles that receive.

| Profile | Swept parameter sets |
|---|---|
| Microwire | 7- and 9-bit address fields at 2 MHz. 7-bit at 1 MHz. |
| NES/SNES | 8- and 16-bit reports at 100 kHz. 16-bit at 50 kHz. |
| SGPIO | Four slots at nominal 100 kHz and five slots at nominal 50 kHz. |
| PSX | Five-byte digital poll at 250 kHz and 125 kHz. |
| I2S | Controller TX and target RX at 32 and 48 kHz stereo. RTL FIFO service across 40 words at 48 kHz TX and 32 kHz RX. |
| TDM | Four and eight 32-bit slots at 1.875 MHz BCLK. |
| PDM | 2.048 and 3.072 MHz, two consecutive TX and RX words. |
| JTAG | `half=32` and `half=64`, nominal 937.5 and 468.75 kHz TCK in each burst. |
| SWD | `half=32` and `half=64`, nominal 937.5 and 468.75 kHz SWCLK in each packet. |

### B13. CAN and HDLC profile limits

- **CAN:** The receiver publishes a validated identifier and up to two data
  octets. Longer receives need provisional FIFO words with a final CRC verdict,
  or frame buffering. The profile uses a fixed receive bit grid after SOF and
  a short local arbitration comparison delay. Add segment resynchronization,
  retransmission, error frames and counters, ACK-error reporting, and remote
  frames before exercising mixed traffic on a physical transceiver.
- **HDLC:** The bit-oriented profile carries a fixed two-octet body and FCS-16.
  It emits NRZ and NRZI and receives NRZI. The receiver uses a fixed sampling
  grid acquired on the first flag edge. Add variable payload lengths, a
  receive clock or clock recovery, NRZ receive, and FCS-32 for broader use.
- Both design-set profiles need the gate-level netlist for L3.


### B14. Biphase and bipolar follow-ups (USB PD, S/PDIF, ARINC 429)

- **USB PD PHY and GoodCRC.** The TX microprogram uses the LUT for 4b5b and
  streams SOP packets with a host-generated CRC-32. RX samples nominal-clock
  BMC and delivers raw 5-bit symbols to the host. Autonomous response needs
  preamble clock recovery, ordered-set and EOP validation, inverse lookup,
  CRC rejection and message-ID handling before turnaround. The current
  CRC chain processes the shift stream before BMC and does not see the
  decoded 4b5b payload. A generic symbol-to-CRC path or a sequencer-fed
  CRC input would let receive validate the decoded bits. The CC fixture
  must provide the analog threshold, drive and high-impedance behavior
  and be measured separately.
  [USB PD 3.2, sections 5.6 to 5.8](https://studylib.net/doc/27586979/usb-pd-r3.2-v1.0-2023-10)
- **S/PDIF receive.** The TX violation sequencer emits all three preambles.
  In `src/pool.v`, `bp_hc` and `bp_hv` are discarded and the extras pattern
  matcher only sees the kit sampler. Route the raw biphase half-cell stream
  to a generic pattern input and provide a way to rephase the RX decoder
  after a match without resetting its timer. Verify B/M/W and both line
  polarities in lockstep. At 48 kHz the host must sustain one subframe
  every 625 core clocks. The generic status read and FIFO write take
  736 core clocks per word, so this rate needs a paced streaming bench.
  [IEC 60958-1 framing](https://onlinedocs.microchip.com/oxy/GUID-999BFD8D-CFE5-4F54-AF70-76475125B7FB-en-US-2/GUID-458A8FA1-2365-4F1A-B51F-0F86BBC24273.html)
- **ARINC receive qualification.** RX edge-aligns to either polarity and
  rejects even parity. The TX capture oracle checks pulse widths, mutually
  exclusive controls and the inter-word gap. The receive microprogram
  still needs to qualify the NULL gap and reject missing or overlapping
  pulses on the pair independently of parity, plus line-driver and
  comparator verification on a board.
  [Core429 word format and timing](https://ww1.microchip.com/downloads/aemDocuments/documents/FPGA/ProductDocuments/UserGuides/ip_cores/directcores/CORE429_HB.pdf)
- **Sequencer redirect.** The existing slot-6 HOST redirect hazard in
  `src/seq.v` also applies to slot 7 and thread 1. When the redirect
  thread equals `s0 % T` and `s0_thr` is false, neither fetch-PC write
  occurs. Use a halted in-range thread for idle slots in these profiles.
  A generic fix should retain the redirect whenever it was not consumed
  by an active same-thread fetch. Test HOST and IDLE aliases with
  WAIT and taken branches before freezing the sequencer.
- **Factory configuration.** `weavec` writes zeros to the LUT register
  window and the assembler has no generated config-byte symbols.
  A validated `pool.lt.table` and symbolic byte addresses would move
  static table initialization out of USB PD's sequencer program and
  remove numeric CFG register addresses from the biphase profiles.


### B15. Pulse-time family gaps (1-Wire, WS2812, NEC IR, SENT, RC PPM, DShot)

- **1-Wire.** The controller covers standard-speed Read ROM with a single
  target. The separate overdrive profile starts with the device already in
  overdrive. Overdrive entry from standard speed and an exact 8 us slot
  remain open. CRC-8 is checked in the host bench.
- **WS2812 / SK6812.** The transmitter latches after every FIFO word. A
  cascaded chain needs a continuous multiword burst before the reset gap.
  A 5 V strip may require a level shifter in the physical fixture.
- **NEC IR.** The output is an active-high envelope and the input expects
  a demodulated envelope. The 38 kHz carrier and optical fixture remain
  open. Receiver timing uses edge flags and a restarted timer, so it
  avoids the IrDA missing-symbol problem described in B10.
- **SENT.** The Fast Channel sensor profile exercises six data nibbles and
  host-generated CRC. Receiver, pause pulse and slow-channel messages
  remain open. Pulse-codec RX supplies one classified bit to the shifter.
  A SENT receiver can instead measure falling-edge intervals in microcode.
- **RC CPPM.** The transmitter expects a continuous supply of eight FIFO
  interval words per frame. Input capture and behavior under FIFO starvation
  remain open.
- **DShot.** The command waveform includes a telemetry request bit. The
  telemetry return path and bidirectional DShot remain open.
### B16. LCD, USB low-speed and Ethernet profile limits

- **8080-I LCD:** The controller uses two synchronized data nibbles and a
  strobe kit, with programmable 24- or 48-clock phases at 60 MHz. The phase
  timing excludes host SPI and inter-kit handshakes. Motorola 6800 E/R-W
  timing, HD44780 command timing and physical display tests remain open.
- **USB low-speed:** The profile compares a complete default-address endpoint
  zero IN token, including PID complement and CRC5, and returns a fixed NAK.
  SETUP/OUT, DATA0/1 with CRC16, ACK and the multi-packet device descriptor
  transfer remain open. USB 1.1 section 7.1.18.1 gives the transmitter one
  bit time to drive J after SE0 and requires at least two bit times from
  SE0-to-J to the responder's SOP.
  [USB 1.1 specification](https://doksi.net/en/get.php?lid=1971)
- **10BASE-T:** The digital experiment uses the 20 MHz half-cell clock at
  60 MHz core speed. The frame body comes from sequencer IMEM and the pool
  computes the FCS in flight. The independent MAC-frame oracle checks the FCS.
  The SRAM ports in `src/project.v` append RX words and read addressed words
  back to the host. The four-clock half-cell trial passed with the debug
  loader and lost framing with the normal host loader. The profile check
  restricts operation to three clocks per half cell.
  Add a host preload path and a kit TX refill engine with a word of lookahead
  and an underflow indication. It must deliver at least one 32-bit word every
  192 core clocks at 10 Mbit/s. Share the single SRAM port with the RX capture
  path and retain host readback behavior. A generic timed TX output override
  and idle gate would support positive TP_IDL, zero differential output and
  16 ms link-test pulses. RX and the electrical fixture remain open.
  [IEEE 802.3 clauses 3 and 14](https://www.my-wire.de/schnittstellenbeschreibung/ethernet.pdf#page=382)
- **Sequencer:** The fetch thread index is slot number modulo six in
  `src/seq.v`. In addition to HOST aliasing thread 0, IDLE aliases thread 1.
  A redirect into a nonfetching slot can then suppress the redirected PC
  write. Use a real enabled fetch match to decide whether to skip that write.
  The USB and Ethernet programs park spare slots on a halted, unbound thread.
- All three design-set rows still need L3. The reference models were written
  from the cited specifications in the implementation session.

### B17. Factory batch 2 limits (SSI, BiSS-C, EnDat, XY2-100, MDIO, PDI, ICSP, SPP, HUB75)

- **SSI.** The controller enforces a 30 µs clock pause for an encoder with a
  25 µs monoflop. The RX FIFO exposes the wire code for host conversion.
  Vendor-specific diagnostic fields, deliberate repeated reads before timeout
  and the RS-422 fixture remain open.
  [SICK SSI interface description, §§2.2 and 2.4](https://cdn.sick.com/media/docs/9/79/079/technical_information_ssi_interface_description_en_im0100079.pdf#page=5)
- **BiSS-C.** The single-encoder profile uses a fixed one-clock ACK,
  active-low status bits and 25 µs timeout. It captures CDS and parks MA
  high to send CDM zero. Variable ACK latency, CDM-one clock override,
  register access, CRC rejection on chip and RS-422 cable timing remain open.
  The 10 MHz result uses a ten-core-clock linked sample delay in simulation.
  [BiSS C rev D2, Frame and Timeout](https://e2e.ti.com/cfs-file/__key/communityserver-discussions-components-files/908/BiSS_5F00_C_5F00_protocol_5F00_D2en-_2800_1_2900_.pdf#page=6)
  [BiSS AN3, sensor-data polynomials](https://biss-interface.com/wp-content/uploads/2025/07/BiSS_AN3_appnote_E3en.pdf)
- **EnDat 2.2.** The position-only fixture has an eight-bit position and
  deterministic response latency. The sequencer generates the bidirectional
  mode-7 transfer at nominal 937.5 kHz and 1.875 MHz. The normal recovery
  interval exceeds 30 µs. The host checks CRC-5. Variable calculation latency,
  additional data, cable delay compensation and the 4 MHz target remain open.
  [TI TIDUAL5, §5.3](https://www.ti.com/lit/ug/tidual5/tidual5.pdf#page=18)
  [Analog Devices AN-2634, read encoder data](https://www.analog.com/en/resources/app-notes/an-2634.html)
- **XY2-100.** The host preloads two words for each pair of 16-bit axis
  positions, including parity. The sequencer parks CLK between frames, with
  up to two core clocks of period variation within a frame. Continuous galvo
  updates and the RS-422 fixture remain open. The installed sigrok package
  lacks `xy2-100`. The scoreboard requires that upstream oracle to count #25.
  [XY2-100 protocol description, p. 2](https://lasia.org/LIA202001/xy2_100_specification.pdf#page=2)
  [Upstream decoder list](https://sigrok.org/wiki/Protocol_decoders)
- **MDIO.** The station controller always sends 32 preamble bits and uses
  an open-drain data pin. At the nominal 2.5 MHz divider, sequencer jitter
  produced periods below the 400 ns minimum. The checked profiles use nominal
  1 and 2 MHz MDC. Preamble suppression, absent PHY and Clause 45 post-read
  increment need coverage.
  [IEEE 802.3 Section Two, §22.2.2.11](https://d2cpnw0u24fjm4.cloudfront.net/wp-content/uploads/802.3-2005_section2.pdf#page=21)
  [Altera Clause 45 frame format](https://docs.altera.com/r/docs/683130/25.3/embedded-peripherals-ip-user-guide/mdio-frame-format-clause-45)
- **Atmel PDI.** The profile enables the physical interface once and accesses
  the RESET register through STCS/LDCS with the default 128-clock guard time.
  Software must keep commands within the device inactivity window and reload
  the profile to re-enable after that window. NVM key entry, flash commands,
  parity recovery and other guard times remain open.
  [XMEGA AU manual, §§32.3–32.5](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-8331-8-and-16-bit-AVR-Microcontroller-XMEGA-AU_Manual.pdf#page=394)
- **PIC ICSP.** The digital profile exercises powered-entry LVP with MCLR,
  the 33-clock key sequence, program-latch loads and address increment.
  Program/verify exit, memory writes, read turnaround and other PIC entry
  variants remain open.
  [Microchip DS41390C, §§4.2–4.3 and Fig. 8-9](https://ww1.microchip.com/downloads/en/DeviceDoc/41390C.pdf#page=36)
- **IEEE 1284 SPP.** Eight outputs for data, an output for nStrobe and two
  inputs for BUSY and nAck use 11 pins. The host waits for printer readiness
  and has no timeout for a missing acknowledgment. The checked phase lengths
  exclude host service and peripheral latency. Sustained 150 kB/s, reverse
  mode and the 5 V fixture remain open. The sigrok adapter captures two data
  nibbles with the same strobe because each raw sample holds eight channels.
  [Epson Parallel Interface timing](https://support2.epson.net/manuals/english/page/aculaserc2000/ref_g/APSPE_3.HTM)
- **HUB75.** The profile shifts one blanked RGB row pair on a 16-row panel
  before latching and enabling OE for the programmed interval. The host owes
  one FIFO word per column. Continuous refresh at 10 MHz needs buffered
  pixel replay. All 12 kit outputs are in use. To drive D/E for taller panels
  at a fixed address, add independently configurable constant sources to
  `src/router.v` and expose them in the router configuration. Preserve the
  existing routing aliases, or version the configuration if those selectors
  change meaning. Dynamic row scanning needs writable row-address outputs.
  The 5 V fixture remains open.
  [HUB75 CLK, LAT, row address and OE timing](https://docs.rs/hub75-framebuffer/latest/src/hub75_framebuffer/lib.rs.html)
- **Host request pacing.** Queue one SSI or BiSS-C request at a time and
  drain the result before queuing the next. The SPI kit can join queued
  requests into one clock burst while its linked RX FIFO is empty.
- **Evidence.** The model-only oracles were written from the cited sources
  during the profile implementation session. The catalogue's separate-author
  or separate-session oracle requirement and L3 remain open.

### B18. Factory batch 1 limits (IRIG-B, Morse, Wiegand, DHT, HDQ, Joybus, SWIM, CEC, PS/2, SMBus)

- **IRIG-B.** Keep the FIFO supplied for continuous second boundaries. Straight binary seconds, control functions, modulation and receive remain open. The 60 MHz configuration compiles, and the pin proofs use 600 kHz and 1 MHz cores. [RCC 200-16, section 5.3](https://www.irig106.org/docs/rcc/200-16_IRIG_Serial_Time_Code_Formats.pdf#page=35)

- **Morse.** The host supplies mark and space lengths to the keyer. Adaptive receive speed, symbol decoding on chip and a keyed RF output remain open. The 60 MHz configuration compiles. [ITU-R M.1677-1, Annex 1](https://www.itu.int/rec/R-REC-M.1677-1-200910-I)

- **Wiegand.** The host supplies parity-framed pulse commands. The profile covers the H10301 and H10306 field layouts, with receive and physical rise-time characterization still open. [Hikvision Wiegand format guide](https://ftp.distriseg.uy/HIKVISION/2021-24/06%20%20Access%20Control/05%20%20FAQ/Hikvision%20Access%20Control%20Wiegand%20Format.pdf#page=3)

- **DHT11 / DHT22.** The host validates the checksum on the returned bytes and enforces the sensor's polling interval. Digital sweeps cover 22/78 us and 26/70 us zero/one high pulses. Timeout paths and physical pull-up behavior need separate proofs.

- **HDQ.** The profile covers HDQ8 with one fixture address. HDQ16, fastest slave turnaround and physical pull-ups remain open. The 60 MHz configuration compiles. The fixture answers 230 us after the command R/W falling edge. [TI SLUA408A, Figures 1–4 and Table 1](https://www.ti.com/lit/an/slua408a/slua408a.pdf)

- **Joybus.** The profile covers common three-byte probe replies. Controller state reports, accessory commands and the physical pull-up/turnaround budget remain open. [N64 Joybus transactions](https://sites.google.com/site/consoleprotocols/home/nintendo-joy-bus-documentation), [GameCube identification](https://docs.joypad.ai/protocols/GAMECUBE_JOYBUS/)

- **SWIM.** The digital profile reads one register with fixed nominal clock timing. WOTF, a physical reset fixture, oscillator calibration, NACK retry and high-speed mode remain open. The upstream decoder needs a native session capture so it sees sample-rate metadata at startup. [ST UM0470, sections 3.2–3.5](https://www.st.com/content/ccc/resource/technical/document/user_manual/ca/89/41/4e/72/31/49/f4/CD00173911.pdf/files/CD00173911.pdf/jcr%3Acontent/translations/en.CD00173911.pdf#page=7)

- **HDMI-CEC.** The bench covers a stuck bus at startup, one competing initiator and directed header-only polls with ACK. Multi-block messages, follower mode, NACK retry and stuck-low detection during a frame remain open. [HDMI 1.3, CEC arbitration](https://fpga.mit.edu/6205/_static/F24/default_files/CEC_HDMI_Specification.pdf#page=189)

- **PS/2.** The device clocks an outbound byte and then accepts a host command after request-to-send. Host-mode emulation, in-flight inhibit/retransmit and command semantics remain open. [PS/2 device and host communications](https://www-ug.eecg.toronto.edu/msl/nios_devices/datasheets/PS2%20Protocol.htm)

- **SMBus.** The host supplies PEC, checks returned data in software and polls one ARA responder. The 60 MHz configuration compiles. PEC NACK handling, SMBALERT# monitoring, competing responders and recovery with subsequent transactions remain open. [SMBus 3.3.1, sections 4.3, 6.4 and Appendix A.2](https://smbus.org/specs/SMBus_3_3_1_20241020.pdf)
### B19: factory batch 3 limits

- **RC-5.** The host sets the toggle bit and paces FIFO words. Use `sim_scale=1`
  for the physical divider. The 36 kHz carrier fixture, repeat cadence and RX
  remain open.
- **Sony SIRC.** The FIFO packs the payload and dark interval. Three-frame
  repeats exercise 12, 15 and 20 bits. Use `sim_scale=1` for the physical divider.
  IR carrier generation and RX remain open. The installed sigrok package lacks
  `ir_sirc`.
  [Ameba Sony Data timing](https://ameba-doc-arduino-sdk.readthedocs-hosted.com/en/latest/ameba_d/aw-cu488/Example_Guides/IR/IR%20-%20Transmit%20IR%20Sony%20Data.html)
  [Linux Sony width definitions](https://linux.googlesource.com/linux/kernel/git/tip/tip/%2B/refs/heads/perf/urgent/drivers/media/rc/img-ir/img-ir-sony.c)
- **DCF77.** The profile reports symbol bits and the missing-second marker.
  Firmware assembles the BCD fields and checks parity. The full minute uses
  24 or 32 clocks per simulated tick, with nominal timing restored for sigrok.
  Use `tick_clocks=240000` at 60 MHz. Leap seconds, noisy modules and real-time
  hardware operation remain open.
  [PTB About Time, DCF77 Time Code](https://www.ptb.de/cms/fileadmin/internet/publikationen/broschueren/About_Time_2019en.pdf#page=4)
- **SMPTE LTC.** The host supplies five words per non-drop-frame codeword.
  Use `sim_scale=1` for the physical divider. RX sync recovery, video alignment,
  drop-frame scheduling and sustained FIFO streaming remain open.
  [SMPTE ST 12-1, section 9](https://pub.smpte.org/pub/st12-1/st0012-1-2014.pdf#page=15)
- **DALI.** The controller emits one host-paced forward frame and reads one
  backward reply. The fixture waits 12 half cells after the forward stop cells.
  Use `sim_scale=1` for the physical divider. Command pacing, contention, timeout
  reporting and the DALI transceiver remain open.
- **MIL-STD-1553B.** One addressed BC-to-RT data word and one terminal status
  word are checked, along with the Transmit Status Word mode command. The first
  information bit is part of the configured sync pattern. The data sync relies
  on the prior command parity ending high. General word sequences, full RX
  Manchester validation, clock recovery and the differential transceiver remain
  open.
  [MIL-STD-1553B, sections 4.3.3.5 and 4.3.3.8](https://www.milstd1553.com/wp-content/uploads/2012/12/MIL-STD-1553B.pdf)
- **Arm SWO.** Both profiles expose unformatted ITM bytes. The NRZ receiver
  uses host-paced one-byte stimulus packets, and the Manchester bench covers
  one- and two-byte blocks at matched clock rates. NRZ delivered bytes at
  6 Mbit/s, where the installed ITM decoder split packets at host-paced gaps.
  Formatted TPIU, variable-rate acquisition, wider stimulus packets and
  sustained intake remain open.
  [Arm CoreSight physical pin protocol, table 11.11](https://support.arm.com/documentation/ddi0314/h/Serial-Wire-Output/SWO-trace-port/Physical-pin-protocol)
- **J1850 VPW.** The transmitter accepts a three-byte header, one application
  byte and host-generated CRC. Use `sim_scale=1` for the physical divider.
  Variable length, in-frame replies, arbitration, receive qualification and
  the transceiver remain open. The installed sigrok lacks `sae_j1850`.
  [NXP AN1731, figure 2, table 3 and Message Structure](https://www.nxp.com/docs/en/application-note/AN1731.pdf#page=6)
- **Kansas City.** The sequencer streams square-wave samples from the FIFO.
  The fixture uses two leader marks and one byte. Use `sim_scale=1` for the
  physical divider. Cassette filtering, recording leaders, block format and RX
  remain open.
  [Tarbell Cassette Interface, Kansas City format](https://www.bitsavers.org/pdf/tarbell/Tarbell_Cassette_Interface_Jan77.pdf#page=21)
- **Commodore IEC.** The controller addresses and sends one EOI-marked byte
  to a single listener in the fixture. The bench also checks the initial
  listener hold-off. Talk turnaround, multiple devices, timeout recovery and
  5 V electrical behavior remain open.
  [Commodore 64 Programmer's Reference Guide, figure 6-4](https://www.commodore.ca/manuals/c64_programmers_reference/c64_programmers_reference_guide-06-input_output_guide.pdf#page=30)
- **Apple Desktop Bus.** This controller exercises two-byte Listen and Talk
  data packets and a stop-bit service request from the fixture. Reset,
  collision detection, wider packets and the 5 V level shifter remain open.
  [Apple ADB Manager, chapter 5](https://developer.apple.com/library/archive/documentation/mac/pdf/Devices/ADB_Manager.pdf#page=7)
  [Microchip AN591 timing](https://ww1.microchip.com/downloads/en/AppNotes/00591b.pdf#page=2)
