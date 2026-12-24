# WEAVE architecture decisions (M2 sizing)

This file records what M2 measured and what it decided. `BUILD_INSTRUCTIONS.md` §4 is the
design intent; where they differ, this file wins and §4 gets a pointer here.

## 1. Decisions

| # | Question | Decision | Why (numbers in §3-§4) |
|---|---|---|---|
| D1 | Lane count | **Superseded by D14 (2026-12-15):** shared sequencer, 4 threads, 3 protocol kits | Was 2 lanes. Measured: 2 lanes 38.6%, 3 lanes 53.8% (-10 ps hold, 66.6 MHz), 3 kits + 4 threads 56.9% *including* the packet buffer (77 MHz). Protocol count does not depend on lanes |
| D2 | Pool | **2 copies** of CRC, pulse codec, fault injector, biphase, stuffer, NRZI; **1** symbol LUT | Two lanes can each run a CRC / pulse / attack protocol at once; USB LS uses both CRCs (CRC5 + CRC16) with no bank switch. A pool copy is ~60k µm², mostly config |
| D3 | IMEM | **One `RM_IHPSG13_1P_1024x16_c2_bm_bist`** shared by all threads (per-thread base, 16-word steps) | Was one 256x16 per lane. Clock-to-q is 7.7 ns in the slow corner, so the sequencer registers the instruction (IR stage) before decoding |
| D4 | Deep FIFO SRAM | **Yes: one `RM_IHPSG13_1P_512x32_c2_bm_bist` (2 KB) shared packet buffer**, movable TX/RX split per lane. Hard gate in M3: final utilization <= 45%, else drop it | Costs 79.7k µm² of macro area but only ~4k µm² of logic. Brings back 10BASE-T (a full 1518-byte frame fits), long USB / HUB75 frames, and gives sniffer mode a capture buffer. The 2-lane floorplan has the bottom-edge room (2 x 237 + 417 µm of 1724) |
| D5 | Lane FIFOs | 2 x 32 TX + 2 x 32 RX, flops | Depth 4 costs +10.6k µm² per lane and buys nothing: the host link (SPI <= clk/8, ~4.5 Mbit/s payload) is the bottleneck, not the FIFO |
| D6 | Config storage | Flops, **one clock-gate cell per byte** (`cfg_store.v`), no reset | 52 µm²/bit instead of 69 (write-enable mux) or 82 (with reset): -25% on ~2700 config bits |
| D7 | Config banks | Bank B only for the 80-bit **route word** per lane (source selects + coder enables), not all parameters | Doubling every parameter cost +40k µm² per lane. Mid-packet switches (USB SYNC -> data, CAN arbitration -> data) change wiring, not dividers or polynomials. The sequencer's `CFG` writes cover the rest |
| D8 | Source mux width | 8 candidates (3-bit select), 24 muxes per lane, registered | 24 x 3 = 72 select bits; 3.5k µm² per lane. 16 candidates would double select bits for little reach |
| D9 | Symbol LUT | Forward lookup only; decode = lookup in an inverse table (bit 7 = illegal code) | The reverse CAM search cost 28k µm²; the inverse table costs nothing and covers 4b5b, GCR, 4b/6b |
| D10 | Pulse codec | 16 segments x {last, level, 8-bit duration}; RX widths and thresholds 10-bit | 8-bit durations with the tick from a lane timer cover WS2812 (1 tick = 1 clk), NEC IR (1 tick = 562.5 µs unit), 1-Wire, SENT. -44 config bits per copy |
| D11 | Shift register | No per-register right-align barrel; one barrel per lane at the RX FIFO input | 7.8k -> 5.1k µm² per shift register |
| D12 | Hold fixing | **Custom SDC `src/weave.sdc`** (base.sdc with hold uncertainty 0.05 ns, setup keeps 0.25 ns) + hold repair margins 0.1 ns (placement and routing) | Jitter does not reach hold checks (same edge). 3-kit proxy: hold buffers 2,343 -> 347, utilization 56.9% -> 54.2%, slow-corner setup +3.55 -> +4.40 ns, 0 hold / 0 setup violations, DRC 0, LVS clean. With 0.05 / 0.02 margins 28 paths missed by up to 57 ps after routing (gated config clocks have short trees) |
| D13 | Floorplan | IMEM macros on the bottom edge, x = 3.36 + k x 44.96 µm (on the PDN stripe pitch), FS orientation, spread evenly; logic above | The die is 1724 x 711 µm; every macro is on the Metal4 stripe grid, so ExtendPowerStripes powers it with no new PDN code |
| D14 | Sequencer | **One barrel core, 4 thread contexts, 8-entry slot table** (thread / HOST / IDLE), shadow table committed at the table boundary | 3 protocols at once + 1 controller thread (bridge, fault campaign, watchdog). Per-session speed split (7.5 MIPS steps); HOST slots reload IMEM while other threads run. Pipeline: fetch -> SRAM -> IR -> execute; pc+1 prediction, redirect kills the thread's in-flight fetches |
| D15 | Protocol kits | **K and T stay parameters through M3; target 4 kits + 6 threads, fallback 3 kits + 4 threads.** Kit: 1 timer, 2 edge, sampler, bit counter, 1 shift + barrel, 2x32 TX/RX FIFO, 16 source muxes; sticky event flags live in the kit | With cuts 1-3: 4 kits + 6 threads = 60.9%, Metal3 67%, 66 MHz (critical path: thread id -> 24:1 register read -> ALU), fixed in M3 by the S2 thread window -> +5.33 ns (~103 MHz); 3 kits + 4 threads = 51.5%, 91 MHz. M3 features add ~4-6%: 4 kits lands near 65-67%; the earlier 66.6% / Metal3 80% proxy still routed. Decide on the final M3 harden. Extras pool (2 timers, 2 shift, bit counter, pattern matcher) gives a kit what UART full duplex or SPI needs |
| D16 | Register file | 4 threads x R0..R3 x 16, one clock-gate cell per register, no reset, 2 read / 1 write port | 105k -> 77k um2 on the 6-thread proxy (3 read / 4 write ports and per-thread flags before). Programs initialise registers before use |
| D17 | Config readback | **Config is write-only**; readback keeps status, FIFO, sequencer debug. A 16-bit running checksum of {address, data} (page 0, bytes 1-2) lets the host verify its SPI writes. Kit event mask dropped | The host keeps a shadow copy anyway. Each config store had a byte-wide read mux back to the host. Field-by-field audit found no other trim that keeps flexibility (32-bit CRC fields: CRC-24/OpenPGP, CRC-8/I.432; 24-bit timer: 300 baud; 16 pulse segments: NEC IR). 3-kit proxy: synthesis 432.6k -> 402.3k um2, utilization 54.2% -> 51.5% |
| D18 | Reset tree | One registered copy of the synchronized reset per block (sequencer, each kit, pools, router/buffer) | A single reset flop drove ~10k loads through a buf_1 chain (1.47 ns slew) and became the slow-corner critical path (+1.54 ns). Per-block copies: +5.66 ns (91 MHz). Reset takes one cycle longer |
| D19 | ISA | **Frozen v1 in `isa/weave_isa.yaml`** (generates `src/weave_isa.vh` and `isa/weave_isa.py`; CI runs `gen_isa.py --check`). 13 opcodes + 3 reserved (0xF halts, so erased IMEM stops a thread). ACT = group + 10-bit mask (any mix of up to 10 actions of a group on one edge, 30 actions). WAIT f, g = wait for either flag, so the timeout is a timer flag. JF/JNF flag + 7-bit relative jump; JMP on R (always/Z/NZ/DJNZ); JTAB 2/4/16/256 entries. 32 flags per thread: 16 sticky kit events (in the kit), 8 live kit levels, 4 shared signals, eq, lt, host doorbell, one. MOV ports 12 read / 6 write (32-bit writes use a register pair). No per-instruction delay field | Issue rate depends on the slot table, so bit timing comes from kit timers + WAIT, never instruction counts. The §4.5 draft (3 actions, delay field, timeout label) did not fit in 16 bits; the mask ACT and two-flag WAIT cover the same cases. Smoke test `sizing/tb_mt_seq.v` passes under default, alternating and single-thread slot tables |
| D20 | SRAM input hold | **One `dlygate4sd3_1` on every IMEM and packet-buffer input pin** (`sram_dly`, 73 cells, ~1.2k um2) | With the full ISA, 7 fast-corner hold violations (-61 ps) all ended on IMEM A_DIN / A_ADDR; hold repair does not fix paths that end on macro pins, and a higher GRT margin (0.15) made it worse. With the delay cells: 0 hold violations (+0.027 ns), setup unaffected (+4.22 ns slow corner). Resolves M2 risk 1 |
| D21 | Kit <-> line-coder pool interface | **Fixed-order coder chains per owner kit.** Each pool unit has {owner, enable} (CRC and NRZI/biphase also a direction); an enabled unit joins its owner's chain at a fixed position. TX: kit shift -> CRC -> stuffer -> NRZI / biphase / pulse -> FI -> FI2 -> pin. RX: pin -> sampler / biphase / pulse -> NRZI -> destuffer -> CRC -> kit shift. One "take" strobe per bit paces TX (timer tick, or the biphase/pulse coder's own take; the stuffer holds it while inserting). 32-bit buses each way (pool.v header); actions 10-19 act on the units their kit owns; events crc_ok/crc_bad/stuff_err/pulse_done/pulse_rx/fi_done/code_err map to flags 6-11, 15; MOV pool_in selects pulse symbol / LUT index / result view, MOV pool_lo/hi read CRC, pulse width or LUT | v0 XORed unit outputs onto 8 bits per kit, so a kit could use only one unit. CAN needs CRC + stuffer (+ FI) on one kit. Fixed order covers every family in the protocol list; stuffer + biphase in one chain is not supported. Tests: `test_can_chain_tx` (CRC-16 + 5-bit stuffing, two frames, bit-exact against a Python model), `test_can_chain_rx` (pin -> sampler -> destuffer -> CRC residue check -> RX FIFO; 3 frames, one corrupted -> crc_bad). The RX test found two kit bugs, now fixed: the sampler mux could not reach any lane input (lane_in moved to cand 6-9), and tmr_restart after tmr_stop lost the timer phase (timer now enabled in the restart cycle) |
| D22 | Kit start-bit framing | **Edge frame (kit misc bit 7 `edge_frame`).** While the kit timer is stopped, edge detector 0 restarts it; the registered bdone stops it again (reset leaves it stopped, i.e. armed). The RX word goes to the FIFO by the existing bdone push | A thread-driven start edge (WAIT edge0, ACT tmr_restart) had 16 cycles of latency with 8 cycles of slot jitter, so UART RX needed >= 20 cycles per bit (3 Mbaud). In hardware the latency is fixed (about 5 cycles: pin sync + edge detector), so UART RX works at 8 cycles per bit (7.5 Mbaud) and needs no thread. Also serves LIN, DMX512, MIDI and any start-bit framing. A few gates |
| D23 | Synchronous controller link | Two paired kits share an internal sample strobe and RX FIFO space. The clock/TX kit owns CS and bit timing. The RX kit samples synchronized inputs on a programmable delay and commits complete words. One thread starts each burst. | SPI controller modes 0-3 use a 15 MHz SCK at a 60 MHz core. Both kits advance independently of the sequencer slot table. See [B7](backlog.md#b7-fast-spi-and-the-synchronous-serial-family). |
| D24 | Synchronous target and flash turnaround | The target tracks synchronized SCK and CS, reuses the kit shifter, and gates MISO output enable with CS. A paired controller can change IO0 output enable between bursts and commit just the captured data word. | One kit and no thread for 5 MHz SPI target. Two kits and two threads for 15 MHz dual/quad flash output reads. See [B7](backlog.md#b7-fast-spi-and-the-synchronous-serial-family). |
| D25 | Packet SRAM receive capture | The owner register selects one kit and enables capture, which resets disabled. Each auto-commit from that kit appends its aligned shifter word to the 512-word SRAM, even when the RX FIFO is full. The write pointer starts at zero on reset and wraps at 512 words. | The registered SRAM port gives capture writes priority. A pending host read issues on the next free cycle, and the holding register latches the word one clock after the macro read. |
| D26 | Fault injector ownership | Both injectors route DUP to the owning kit and NOSTUFF to the stuffer when its owner matches. | DUP retains the FIFO head for one extra transfer. Each kit holds one pending inhibit. The pool-to-kit bus carries the request in bit 15. Keep the DUP pop gate as a synthesis boundary to preserve startup behavior in four-state gate simulation. |
| D27 | Placement and routing load repair | Keep both post-global-route repair steps at the existing 25% design repair margins. Use 65% placement repair margins, fanout 8, a placement and routing buffer exclusion, and layer capacitance calibrated against extracted routes. | With the original signoff SDC and OpenRCX rules, the selected route reduced 46 slew and 27 cap violations to 5 and 1. Extracted hold slack rose to +0.244 ns. See B2 in [the backlog](backlog.md) for the residual checks. |
| D28 | Unconditional jump selection | Select the programmed target from the opcode and condition in a dedicated synthesis hierarchy. Keep the general next-PC decode for all other instructions. | The original gate model propagated X from the unreset register window into an unconditional jump. A SAT proof found the same target for every binary assignment to the 64 window bits. Yosys proved binary equivalence of the sequencer change, and BiSS-C and SMPTE LTC passed on the synthesized netlist. |

To read a D25 capture, write `pbuf.raddr`, strobe `pbuf.rd` once, then read `pbuf.word` in little-endian order. Keep the read address stable until the request has been served. Software tracks burst length and reads data before capture wraps.

## 2. Platform facts used

| Fact | Value | Source |
|---|---|---|
| Die (8x4 tiles, ttihp27a) | 1724.16 x 710.64 µm, core 1,208,173 µm² | M0 floorplan log |
| Routing layers | Metal1-Metal4 (0.48/0.42 µm pitch) + TopMetal1 (3.28 µm, PDN) | `sg13cmos5l_tech.lef` |
| Flop | `dfrbpq_1` 49.0 µm² (all flops have async reset) | typ 1.20 V lib |
| Clock gate | `lgcp_1` 27.2 µm² | typ lib |
| Latch | `dlhq_1` 30.8 µm² (not used: STA/hold risk) | typ lib |
| SRAM 256x16 / 512x32 / 1024x16 | 28.1k / 79.7k / 79.7k µm² | PDK LEFs |
| Utilization ceiling (planning) | 40% of the core outside macros | 4 routing layers only; M0/M1 ran at 2.6% / 8.8% |

## 3. Measured block areas

Yosys 0.65 + ABC, `sg13cmos5l_stdcell_typ_1p20V_25C`, each block alone with its config as ports
(`sizing/size.sh`). Logic only: config storage is counted in §4.

| Block | Area µm² | Notes |
|---|---|---|
| Baud/timer (16.8 frac, 24-bit) | 3,806 | |
| Edge detector | 147 | |
| Sampler | 287 | |
| Bit counter | 751 | |
| Shift register (with barrel) | 7,766 | 5,074 without (D11) |
| FIFO 8 x 32 / 4 x 32 / 2 x 32 | 21,292 / 10,598 / 5,387 | |
| Pattern matcher (32-bit) | 3,112 | |
| CRC (any poly <= 32) | 9,741 | |
| NRZI | 367 | |
| Bit stuffer | 996 | |
| Biphase family (4 modes, violations) | 2,362 | |
| Pulse codec (12-bit version) | 8,976 | |
| Symbol LUT with reverse CAM | 28,084 | 18,149 forward-only with gated config (D9) |
| Fault injector | 6,161 | |
| Sequencer proxy (§4.5 parts at real widths) | 23,427 | M3 target ~15k |
| Host SPI bridge | 8,031 | |
| Config, 256 bits: 2 banks / 1 bank / no reset / write-only | 62,233 / 22,473 / 21,098 / 17,618 | gated: 52/bit (D6) |
| 32 source muxes (8:1, registered) | 4,587 | |
| Pin router (4 lanes, 19 pins, sync + filter) | 15,028 | |

## 4. Whole-chip proxy

`sizing/size_top.v` wires L proxy lanes (`size_lane.v`: every per-lane block, sequencer proxy,
config table, source muxes, IMEM macro) + 2 pool copies (`size_pool.v`) + router + the real host
bridge. All of it is observable from the host, so nothing is trimmed. It is not functional RTL.

| | 3 lanes | 4 lanes |
|---|---|---|
| Std-cell area after synthesis (gated config, D5-D11) | 440,213 µm² | 534,353 µm² |
| Flops / clock gates | 4,731 / 303 | 5,665 / 347 |
| Core outside IMEM macros | 1,123,800 µm² | 1,095,700 µm² |
| Synthesis utilization | 39% | 49% |

| **Hardened (LibreLane 3.1.0rc1, CI-exact)** | **3 lanes** | **2 lanes** |
| LibreLane synthesis area | 471,082 µm² | 335,876 µm² |
| Utilization placed / final (with hold buffers) | 47.1% / 53.8% | 33.3% / 38.6% |
| Hold buffers | 2,369 | 1,909 |
| Routing use Metal2 / Metal3 / Metal4 | 51% / 64% / 6% | 33% / 38% / 5% |
| Detailed-route DRC, LVS, antenna | 0, clean, 0 | 0, clean, 0 |
| Hold / setup worst slack | **-0.010 ns** (1 path) / 1.59 ns | +0.026 ns / 5.14 ns |
| Worst-corner Fmax (needed: 60 MHz) | 66.6 MHz | 87.3 MHz |
| Worst IR drop | 0.06% | 0.05% |

These two rows use the slimmer proxies (1 pool + 2nd fault injector, no bank B, depth-2 FIFOs,
lean sequencer; synthesis 361k / 276k µm² in `size.sh`). A first CI run of the fatter 3-lane +
2-pool proxy (572k µm² LibreLane synthesis, 64% after 2,992 hold buffers) failed in detailed
routing (Metal3 at 95%).

Per lane ~95k µm² (sequencer 23k, glue 21k, config 19k, FIFOs 11k, shift 10k, timers 7k);
per pool copy ~60k µm² (+18k with the LUT), about half of it config.

### 4b. Shared-sequencer proxies (local, CI-exact flow, 2026-12-15)

| Design | Std-cell area after P&R (um2) | Macros | Utilization | Metal3 (global route) | Slow-corner setup WS | Fast-corner hold WS | DRC / LVS |
|---|---|---|---|---|---|---|---|
| 2 lanes (m2l2) | 411k | 2 x 256x16 | 38.7% | 38% | +5.14 ns | +0.026 ns | 0 / clean |
| 3 lanes (m2l3) | 567k | 3 x 256x16 | 53.9% | 64% | +1.59 ns | -0.010 ns (1) | 0 / clean |
| 3 kits + 4 threads + weave.sdc (M3 cut 1) | 495k | 1024x16 + 512x32 buffer | **54.2%** | 57% | +4.40 ns (81 MHz) | +0.011 ns | 0 / clean |
| 3 kits + 4 threads + cuts 1-3 + reset tree (D12, D17, D18) | 463k | 1024x16 + 512x32 buffer | **51.5%** | 50% | +5.66 ns (91 MHz) | +0.024 ns | 0 / clean |
| 4 kits + 6 threads + cuts 1-3 + reset tree (m2mt) | 577k | 1024x16 + 512x32 buffer | **60.9%** | 67% | +1.42 ns (66 MHz) | +0.058 ns | 0 / clean |
| + M3 thread window (S2 picks the thread's R0..R3, kit, flags) | 577k | 1024x16 + 512x32 buffer | **60.8%** | - | +5.33 ns (~103 MHz) | +0.000 ns (335 bufs) | 0 / clean; 19 max-slew on xpool config ICG enables |
| + full v1 ISA decode (D19), route bank B, seq pins, timestamp, IO pads excluded | 558k | 1024x16 + 512x32 buffer | **64.8%** | - | +3.72 ns (~79 MHz) | -0.006 ns (4, fast corner) | 0 / clean; 3 antenna, 70 max-slew |
| + M3 trims: shared ALU rotator, register debug read through the S2 window, delay cell on every SRAM input (D20) | 547k | 1024x16 + 512x32 buffer | **63.9%** | - | +4.22 ns (~80 MHz) | +0.027 ns (0) | 0 / clean; 0 antenna, 46 max-slew |
| **src/ (M3 RTL, stage 1)**: proxies promoted, real blk_shift in kits/extras, reset-0 global control (pin outputs + IRQ enables) | 549k | 1024x16 + 512x32 buffer | **64.0%** | - | +3.19 ns (~74 MHz) | +0.013 ns (0) | 0 / clean; 0 antenna, 32 max-slew |
| **src/ stage 2 (D21)**: coder chains per kit, 32-bit kit<->pool buses, actions 10-19 + MOV pool_in wired; PL hold margin 0.15 (0.1 left 6 config->CRC hold paths at -28 ps) | 562k | 1024x16 + 512x32 buffer | **65.5%** | - | +3.46 ns (~76 MHz) | +0.109 ns (0) | 0 / clean; 2 antenna, 70 max-slew |
| **src/ stage 2 + RX fixes**: sampler reaches lane_in, timer phase kept on restart; hold margins PL 0.2 / GRT 0.15 (PL 0.15 left 4 config->datapath hold paths at -27 ps) | 563k | 1024x16 + 512x32 buffer | **67.4%** | - | +2.18 ns (~69 MHz) | +0.024 ns (0) | 0 / clean; 1 antenna, 74 max-slew. 1865 hold buffers (429 before): late gated-clock config flops -> datapath. Candidate fix: hold-relax quasi-static config paths in the SDC |
| *Rejected: SDC hold relaxation for config* (generated clock `cfg_gclk` on all 252 `*u_icg/GCLK`, `set_false_path -hold` cfg_gclk -> clk, margins back to 0.1) | 563k | same | 65.9% | - | **-2.13 ns (124 setup violations)** | +0.013 ns (0) | Config->datapath hold disappeared, but hold repair then put 789 delay gates on the write side (cfg write data is shared with sequencer ALU / CFG nets), about 3 ns on the seq ALU -> write-back path. Write-side hold cannot be relaxed (a late gated clock would capture the next write data). Kept PL 0.2 / GRT 0.15. A real fix needs an RTL write pipeline: wdata/we registered at each cfg_store and held stable between writes |
| **src/ at 60c53c7 (config map + Model Kit models; logic unchanged since stage 2 + RX fixes)**: field slices / addresses from `isa/weave_cfg.yaml`, kit timer phase + candidate fixes; same margins PL 0.2 / GRT 0.15. Local CI full flow (CI-exact LibreLane 3.1.0rc1): tests, lockstep, protocols, harden, precheck, gate-level all pass | 557k | 1024x16 + 512x32 buffer | **66.9%** | - | **+4.51 ns (~87 MHz)** | +0.063 ns (0), 1892 hold buffers | 0 / clean; **0 antenna**, 63 max-slew, 55 max-cap |
| **src/ at 37ce3e2 (D22 edge frame)**: kit misc bit 7 `edge_frame` (start edge restarts the stopped timer, bdone stops it); same margins PL 0.2 / GRT 0.15. Local CI full flow: tests, lockstep, protocols, harden, precheck, gate-level all pass | 562k (+4.7k std-cell vs 60c53c7) | 1024x16 + 512x32 buffer | **67.3%** | - | **+2.39 ns (~73 MHz)** | +0.080 ns (0), 1843 hold buffers | 0 / clean; **0 antenna**, 109 max-slew, 60 max-cap |
| **SPI clocked shift** ([B7](backlog.md#b7-fast-spi-and-the-synchronous-serial-family)), first routed trial `asmit/m3_codex_spi_r2`; gate-level config load exposed an idle sequencer payload issue. Same margins PL 0.2 / GRT 0.15. | 568k | 1024x16 + 512x32 buffer | **67.9%** | - | **+4.19 ns** | +0.167 ns (0), 1888 hold buffers | 0 / clean; **2 antenna**, 120 max-slew, 66 max-cap |
| **SPI clocked shift with defined idle sequencer config payload**, local run `asmit/m3_codex_spi_r3`; same margins PL 0.2 / GRT 0.15. Tiny Tapeout precheck and SPI, UART, and I2C gate-level tests pass. | 568k | 1024x16 + 512x32 buffer | **67.8%** | - | **+4.36 ns** | +0.130 ns (0), 1820 hold buffers | 0 / clean; **0 antenna**, 28 max-slew, 32 max-cap |
| **15 MHz SPI controller with paired kits (D23)**, local run `asmit/m4_codex_spi_sync15`. All 11 SPI tests pass on the routed netlist, including modes 0-3 with concurrent UART and I2C. Tiny Tapeout precheck passes. | 574k (+1.0% vs. the prior run) | 1024x16 + 512x32 buffer | **68.6%** | - | **+3.363 ns** | +0.051 ns (0) | 0 / clean; 0 antenna, 191 max-slew, 74 max-cap |
| **SPI target and dual/quad flash output reads (D24)**, local run `asmit/m4_codex_sync_family_b/runs/wokwi_antfix`. At a 60 MHz core, all four target modes pass at 5 MHz and both flash widths pass at 15 MHz. The routed netlist passes 37 gate tests and the final GDS passes Tiny Tapeout precheck. | 577k (+0.6% vs. D23) | 1024x16 + 512x32 buffer | **68.8%** | - | **+1.855 ns** (0) | **+0.076 ns** (0) | 0 / clean. 0 antenna, 34 max-slew, 25 max-cap. |
| **Extended UART + one-hot kit readback select**, local run `asmit/m4_uartfix`. The prior extended-UART build missed setup by 0.799 ns (27 paths from the sequencer kit binding `kb3` through the kit readback mux to the register file). `seq.v` now registers a one-hot binding `ks3` and uses an AND-OR readback mux; config adds `RUN_POST_GRT_RESIZER_TIMING`. Precheck passes; routed netlist passes all gate tests: top-level 5, protocols 5, UART 16, SPI 11, SPI family 11. | 675k std-cell incl. buffers | 1024x16 + 512x32 buffer | **69.1%** | - | **+2.618 ns** (0) | **+0.065 ns** (0) | 0 / clean. 0 antenna, 125 max-slew, 51 max-cap. |
| **First fault-wired layout (D26, D27)**, local run `asmit/w24_final` at `72b84c9`. | 674.2k std-cell incl. buffers | 1024x16 + 512x32 buffer | **69.00%** | - | **+3.516 ns** (0) | **+0.038 ns** (0) | 0 / clean. 0 antenna, 50 max-slew, 45 max-cap. |
| **Fault-wiring fallback (D26, D27)**, local run `asmit/w24_final_fix` with the preserved FIFO pop gate. | 675.0k std-cell incl. buffers | 1024x16 + 512x32 buffer | **69.06%** | - | **+1.534 ns** (0) | **+0.094 ns** (0) | 0 / clean. 0 antenna, 132 max-slew, 34 max-cap. |
| **Unconditional-jump reroute (D26-D28)**, local run `asmit/w24_seq_signoff`, design at `a64c377`. | 707.9k std-cell incl. buffers | 1024x16 + 512x32 buffer | **71.78%** | - | **+3.796 ns** (0) | **+0.238 ns** (0) | 0 / clean. 0 antenna, 1 max-slew, 0 max-cap. |
| **Submitted build (LibreLane 3.1.0)**, GitHub Actions build of `a6c06bc`. Same RTL with the Metal4 signature. | 707.4k std-cell incl. buffers | 1024x16 + 512x32 buffer | **71.74%** | - | **+4.198 ns** (0) | **+0.263 ns** (0) | 0 / clean. 0 antenna, 1 max-slew, 1 max-cap. |
| **Fault wiring with calibrated PNR loads (D26, D27)**, local run `asmit/w24_b2r2_rc`, physical config at `cf3b10e`. | 701.3k std-cell incl. buffers | 1024x16 + 512x32 buffer | **71.24%** | - | **+4.241 ns** (0) | **+0.244 ns** (0) | 0 / clean. 0 antenna, 5 max-slew, 1 max-cap. |
| **3 kits + 4 threads (m2mt3)** | **528k** | 1024x16 + 512x32 buffer | **56.9%** | **57%** | **+3.55 ns (77 MHz)** | -0.058 ns (2) | 0 / clean |
| 4 kits + 6 threads (m2mt, no IR stage) | - | 1024x16 + 512x32 | 66.6% | 80% | -1.86 ns (152) | -0.061 ns (16) | 0 / clean |

Proxies: `sizing/mt_seq.v`, `sizing/size_kit.v`, `sizing/size_xpool.v`, `sizing/size_mt_top.v` (K, T localparams). The 4-kit rerun with the IR stage was stopped: the area alone rules it out.
M3 starts with area cuts that keep speed and flexibility (hold-buffer SDC, config field trims), then re-hardens with the M3 features.

The floating Metal4 signature contains the author's name in English, Bengali and Hindi. After stream-out and LEF generation, LibreLane adds the fixed geometry from [metal4_signature.txt](../metal4_signature.txt) to the GDS views and adds matching Metal4 obstructions to the LEF. The step checks die containment, SRAM clearance and 0.5 micrometres of separation from existing Metal4. Tiny Tapeout derives the submission OAS from the decorated GDS. The routed database used for parasitic extraction precedes the signature step.

## 5. Protocol recount after the cuts

Every M2 cut checked against `PROTOCOLS.md` (70 core):

| Cut | Protocols that use it | Effect | Lost |
|---|---|---|---|
| One pool copy (1 CRC, 1 pulse codec, 1 biphase, 1 stuffer, 1 NRZI) | All CRC / pulse / line-code protocols | Each protocol needs at most one of each per lane. USB LS needs CRC5 and CRC16 but never in the same packet: the sequencer rewrites the CRC config (<= 9 `CFG` writes) between token and data packets. Only limits *simultaneous* protocols, which is not counted | 0 |
| No config bank B | CAN FD bit-rate switch (stretch S1), USB SYNC -> data | The sequencer writes the 1-3 changed bytes with `CFG` at a fixed point in the bit (deterministic, a few cycles). S1 stays a stretch item | 0 |
| No deep-FIFO SRAM, lane FIFOs 2 x 32 | 10BASE-T (#61) | 10 Mbit/s each way, frames >= 64 bytes, but the host link carries ~4.5 Mbit/s and the lane holds 3 words. Not reachable without a packet buffer | **1** (#61) |
| | HUB75 (#70), ARM SWO (#67), UART at 3 Mbaud (#1) | Sustained rate capped by the host link: HUB75 runs with a slower refresh, SWO target lowered to <= 4 Mbit/s, UART 3 Mbaud in bursts. Protocols still count (the speed column is a target, not a counting rule) | 0 |
| Pulse codec 8-bit durations | WS2812, DShot, NEC/SIRC, 1-Wire, SENT, ARINC 429, CEC, Joybus, J1850, IRIG-B, Wiegand, IrDA | All fit with the tick from a lane timer: e.g. 1-Wire 2 µs tick (reset 240), CEC 50 µs, IRIG-B 100 µs, NEC 562.5 µs unit, WS2812 / DShot 1 clk, J1850 VPW 1 µs (SOF 200) | 0 |
| LUT forward-only | USB PD 4b5b, DShot GCR | Decoding uses an inverse table (32 entries cover every 5-bit code) | 0 |
| Lane count (2) | Bridge demo (lane chaining), sniff-while-drive | Protocol count does not depend on lanes: every protocol runs in one lane | 0 |

**Result: 69 core protocols reachable without the packet buffer, 70 with it (D4). Target >= 60: met with 9-10 spare.**

## 6. Risks carried into M3

1. **Hold buffers.** 1,909 on the 2-lane proxy even with margins 0.05/0.02 ns (2,992 on the
   3-lane at 0.1/0.05), ~1 per 1.6 flops, from the SRAM pins (-0.8 ns) and the 0.25 ns hold
   uncertainty of the generic SDC. M3: custom SDC with a smaller hold uncertainty after CTS,
   and register the SRAM inputs on the falling edge or add a fixed delay cell.
2. **Synthesis factor.** LibreLane's synthesis is 1.22-1.30x the area of the plain Yosys+ABC
   flow in `sizing/size.sh`. Use `tools/harden_local.sh` (CI-exact) for real numbers.
3. **Sequencer area.** The proxy is 23k µm². The real one must land at or below it.
4. **Host link bandwidth** (~4.5 Mbit/s) is now the limit for fast streaming protocols; a burst
   push command (fixed-address stream into TXDATA) is worth adding to the bridge in M3.

## Credits

These competition entries published ideas that we adopted. We took ideas from their public descriptions and copied no code.

| Entry | Idea used in WEAVE |
|---|---|
| [ProtoSeq](https://github.com/jfabienke/jane-street-challenge) | Several actions in one instruction (`ACT`) |
| [Lyrebird](https://github.com/xiuruichen/Jane-Street-ASIC) | Table jump (`JTAB`), wait with timeout, switchable routing banks |
| [MatchWire](https://github.com/UlrikTJ/matchwire-asic) | Shadow table with one commit point, timestamp counter, watchdog |
| [TSE](https://github.com/Sameerakhatoon/Jane-Street-Protocol-Emulator-ASIC-Competition) | One ISA file that generates the RTL, assembler and model definitions |
| [openPIO](https://github.com/theotacconi/openPIO) | SRAM packet buffer with a movable TX/RX split |
| MIMIC, ProtoSeq, Lyrebird | Sigrok decoders as an independent check |

Code we reuse: `odb_stripes.py` and `librelane_plugin_sram_pdn.py` are based on Ken Pettit's [SRAM power scripts](https://github.com/kdp1965/ihp-um-janestreet-prism) (Apache-2.0). The project starts from the Tiny Tapeout IHP Verilog template and its SRAM example. The SRAM macros and behavioural model come from IHP.
