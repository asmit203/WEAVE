# Protocol Emulator ASIC: Build Instructions

Original plan for our entry to the Jane Street Protocol Emulator ASIC competition, written in December 2026 before the design was built.
The final chip differs in places. See `docs/architecture.md` for the design as built and `docs/verification.md` for the tests as run.
Follow this document when building. Section 12 lists the things still to check.

> **WEAVE: a protocol emulator that can also attack the bus.**
> - A configurable block datapath + a tiny sequencer per lane speaks **60+ protocols** (catalogue: `PROTOCOLS.md`).
> - A hardware fault injector can corrupt any of them on purpose: bit flips, stuffing and CRC violations, jitter, glitches.

- Source post: https://blog.janestreet.com/protocol-emulator-asic-competition/ (Sep 10, 2026)
- Questions: asic-competition@janestreet.com
- Sign-up form: already done. Ignore it.
- Local reference copies (cloned 2026-12-14, read-only, do not edit):
  - `reference/ttihp-verilog-template/`: the official starting template
  - `reference/ttihp-cmos5l-sram-example/`: the official CMOS5L SRAM integration example

---

## 0. Key facts

| Item | Value |
|---|---|
| **Deadline** | **18 Jan 2027, 11:59 pm AoE** (about 5 weeks from 14 Dec 2026) |
| Winners announced | Early Feb 2027. About 4 designs taped out on the March 2027 CMOS5L shuttle |
| Process | IHP 130 nm **SG13CMOS5L** via Tiny Tapeout (`PDK=ihp-sg13cmos5l`) |
| Template | `TinyTapeout/ttihp-verilog-template`, **main branch** (it targets CMOS5L; the old `cmos5l` branch is no longer needed) |
| GDS action tag | `TinyTapeout/tt-gds-action@ttihp27a` (gds, precheck, gl_test, viewer) |
| Tile size | **`tiles: "8x4"`** in `info.yaml`. That is the maximum and what we use. One tile is about 202 x 155 µm; 32 tiles are about 1.0 mm² nominal (Ken Pettit reports a die of 1724.16 x 710.64 µm) |
| Logic budget | Rule of thumb: about 1K cells per tile, so about 30K cells. Leave room for CTS buffers and routing. Default target density is 60% |
| Supply | 1.2 V core only. Demo board I/O is 3.3 V. No analog pads |
| Pins | 8 `ui_in`, 8 `uo_out`, 8 `uio` (bidir, with `uio_oe`), plus `clk` and `rst_n` (`ena` is always 1, ignore it) |
| I/O speed | About 10 ns round trip through pads and mux; max output toggle about 66 MHz (estimates, no silicon yet) |
| Clock | Our choice. The demo board's RP2350 supplies it; **60 MHz is confirmed OK** (120 MHz / 2, 50% duty, crystal accuracy, measured +92 ppm). Integer dividers only. For tight ppm needs (10BASE-T ±100 ppm), use an external oscillator on the clock pin |
| Reset | Flops power up random. **Everything must reset via `rst_n`.** No `initial` blocks. Deselecting the design powers it down, so the program must be reloaded after reselection |
| Open source | Required. The repo can be public from the start or private until submission |
| AI use | Allowed. **Must be described in the write-up** |
| **Our target** | **≥ 60 counted protocols** (70 core + 11 stretch in `PROTOCOLS.md`), all fault-injectable. Leaders: ProtoSeq 62, Lyrebird 61 (model only), Chameleon 45 |

### What the judges want (no fixed weights)
1. **Flexibility (main criterion):** can the chip be reprogrammed after fabrication for protocols it was *not designed for*?
2. Which protocols are demonstrated (UART, SPI, I2C baseline; low-speed USB and 10 Mbit Ethernet as stretch goals; JTAG, SWD, PS/2 and CAN are also suggested).
3. Anything unique the architecture enables. Novelty is the stated basis for selection.
4. **How it was designed and verified.** Novel methods count (formal, constrained random, AI-assisted).
5. **The write-up is weighted heavily**: readability, and clarity about new techniques or flows.
6. Use of area: every winner takes a full 8x4 slot, so an empty 8x4 design is a negative.
7. Bonus, not required: concurrent protocols; controller *and* target roles; for USB and Ethernet, line coding, CRC and clock recovery done on chip; standard speeds (common UART bauds, SPI modes 0-3, I2C at 100 and 400 kHz).

Fewer protocols with a strong architecture and verification can still win.

---

## 1. Hard rules (checklist, all must be true at submission)

- [ ] Repo created from `ttihp-verilog-template` (main), public at submission time.
- [ ] `info.yaml`: `tiles: "8x4"`, `top_module` starts with `tt_um_` and is unique (include the GitHub username), every source file listed separately under `source_files`, the pinout section filled in (do not add or delete pin keys), `yaml_version: 6` unchanged, `clock_hz` set.
- [ ] Every file in `source_files` is also in `PROJECT_SOURCES` in `test/Makefile`.
- [ ] Top module port list exactly as in the template (`ui_in, uo_out, uio_in, uio_out, uio_oe, ena, clk, rst_n`).
- [ ] All outputs driven (`uo_out`, `uio_out`, `uio_oe`). Unused inputs collected in a `wire _unused = &{..., 1'b0};`.
- [ ] Synchronous design on `clk`, fully reset by `rst_n` (active low). No `initial`, no latches, no combinational loops.
- [ ] GitHub Actions: `gds` + `precheck` + `gl_test` + `test` all green on the final commit, using `@ttihp27a`.
- [ ] If the flow exceeds the 6-hour Actions limit: harden locally and submit with TT's custom-GDS action (latest `ttihp27a` release; see `ttihp-analog-template` for the setup). Precheck must still pass.
- [ ] Gate-level simulation passes (strongly recommended by the organisers; the template CI does it).
- [ ] `docs/info.md` filled in (How it works / How to test / External hardware). Images < 512 KB each, < 1 MB total.
- [ ] Submission contents: RTL, tests, passing GDS/precheck, **architecture + ISA docs, assembler/toolchain, example programs per protocol, verification write-up (including AI usage)**, optional demo video.
- [ ] Submitted through the final submission form (to be posted on the blog page near the deadline). **Check the page in early January.**

---

## 2. Template anatomy (from `reference/ttihp-verilog-template`)

```
info.yaml                  project metadata, tiles, top_module, source_files, pinout
src/project.v              top module tt_um_*
src/config.json            LibreLane config (only edit the keys above the "DO NOT CHANGE" line)
test/Makefile              cocotb + icarus; GATES=yes runs GL sim against gate_level_netlist.v
test/tb.v                  wrapper that instantiates the top module (rename the instance type!)
test/test.py               cocotb tests
docs/info.md               datasheet text
.github/workflows/         gds.yaml (gds/precheck/gl_test/viewer), test.yaml, docs.yaml, fpga.yaml
```

Default `src/config.json` keys we may change: `PL_TARGET_DENSITY_PCT` (60; up to about 80 if GPL-0302),
`CLOCK_PERIOD` (20 ns), `PL_RESIZER_HOLD_SLACK_MARGIN`, `GRT_RESIZER_HOLD_SLACK_MARGIN`, `CLOCK_PORT`,
plus `PNR_SDC_FILE` / `SIGNOFF_SDC_FILE` for a custom SDC.

**Key naming conflict:** the template uses new LibreLane names (`PDN_VPITCH`, `PDN_VWIDTH`,
`PDN_MULTILAYER`, `IO_PIN_H_LENGTH`), but the SRAM example uses the old aliases (`FP_PDN_VPITCH`,
`FP_PDN_VWIDTH`, `FP_PDN_VSPACING`, `FP_PDN_VOFFSET`, `FP_PDN_MULTILAYER`, `FP_IO_HLENGTH`). When
merging, **keep a single name for each variable** (do not define both alias and new name). Prefer the new
names and confirm that LibreLane accepts them.

### Custom SDC (only if needed, e.g. a second clock on `ui_in[0]`)
- Add `"PNR_SDC_FILE": "dir::project.sdc"` and `"SIGNOFF_SDC_FILE": "dir::project.sdc"`; for two clocks, use `"CLOCK_PORT": ["clk", "ui_in[0]"]`.
- The SDC **replaces** the defaults completely. It must define all clocks, the I/O delays, `set_clock_groups -asynchronous`, uncertainty, transition, driving cell, load and derate. Start from the FAQ example: https://tinytapeout.com/faq/#how-can-i-map-an-additional-external-clock-to-one-of-the-gpios
- Synthesis only uses `CLOCK_PERIOD`, so set it to the faster clock.
- Constraints do not cover the pad/mux path.
- **Baseline plan: single clock, no custom SDC.**

---

## 3. SRAM macros (from `reference/ttihp-cmos5l-sram-example` + Ken Pettit's walkthrough)

SRAM is far denser than flops for instruction memory. Integration recipe (follow it exactly):

1. Copy `librelane_plugin_sram_pdn.py` + `odb_stripes.py` to the **repo root**. Copy `src/pdn_cfg.tcl` + a blackbox file (`src/sram_bb.v`, with ports matching the macro, wrapped in `` `ifndef SIM ``) into `src/`. Add the blackbox to `info.yaml` source_files and to `PROJECT_SOURCES`.
2. Copy the config block from `meta` to `ERROR_ON_ILLEGAL_OVERLAPS` into `src/config.json`:
   - `"meta": {"flow": "Classic", "substituting_steps": {"+OpenROAD.GeneratePDN": "Project.ExtendPowerStripes"}}`
   - `MACROS` → `<macro>` → `instances` (`{"<hier.path>": {"location": [x, y], "orientation": "N"|"FS"}}`), `gds`, `lef`, `lib` (`*_typ_*`, `*_fast_*` → the `fast_1p32V_m55C` file, `*_slow_*`), all `pdk_dir::libs.ref/sg13cmos5l_sram/...`
   - `PDN_MACRO_CONNECTIONS`: **two lines per instance**: `"<inst> VPWR VGND VDD! VSS!"` and `"<inst> VPWR VGND VDDARRAY! VSS!"`
   - `"PDN_CFG": "dir::pdn_cfg.tcl"`, `"EXTEND_STRIPES_SRAM_ARRAY_EVERY_OTHER": true`, `"ERROR_ON_PDN_VIOLATIONS": 0`, `"RUN_MAGIC_DRC": 0`, `"ERROR_ON_ILLEGAL_OVERLAPS": 0`
   - PDN stripes matched to the macro columns: `VPITCH 44.96`, `VWIDTH 2.1`, `VSPACING 3.52`, `VOFFSET 6.15`
3. Instantiate the macro with: **`A_DLY = 1'b1`**, all `A_BIST_*` = 0, `A_MEN` high only when accessing, and **every input driven from a flop**. The instance name or flattened hierarchical path (e.g. `core.pe0.imem`) must exactly match `MACROS`/`PDN_MACRO_CONNECTIONS`, so **keep the hierarchy stable** (no generate renaming between builds).
4. Placement: orientation `N` or `FS` only, with the pin edge facing the logic. Prefer `x = 3.36 + n*11.24` µm. Instances stacked vertically **must share the same x**. Each side-by-side instance needs its own x on that grid.
5. Simulation: copy `test/sram_model/` (the macro wrapper + `RM_IHPSG13_1P_core_behavioral_bm_bist.v`) and add `SRAM_MODEL` + `COMPILE_ARGS += -DFUNCTIONAL -DSIM` to `test/Makefile`. The GL netlist keeps the macro as a black box, so **GL sim also needs the model**.
6. After hardening, check all of: the `*-project-extendpowerstripes` log lists stripes on each macro; **LVS matches**; `runs/wokwi/*-openroad-irdropreport/irdrop.rpt` says all VPWR/VGND shapes are connected. **Never patch the LEF** to pass precheck: an unpowered macro can still pass DRC and LVS. Magic DRC markers inside the macro are fine, because sign-off uses KLayout DRC.

Macro behaviour: single port, every input sampled on the rising edge of `A_CLK`; `A_MEN` gates everything; `A_REN` = read, `A_WEN` = write, both = write-through; `A_BM` is a per-bit write mask (1 = write); **`A_DOUT` is valid one cycle after the read**. Datasheets are in `$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/doc/`.

Known sizes:
- `RM_IHPSG13_1P_256x16_c2_bm_bist`: 236.8 x 118.78 µm
- `RM_IHPSG13_1P_512x32_c2_bm_bist`: 416.64 x 191.34 µm

Single port goes from 64x16 to 8192x32; dual port (2P) goes up to 1024x32. **List the exact available names from the PDK `lef/` folder before choosing.**

---

## 4. Architecture: hybrid configurable datapath + sequencer

> **M2 sizing (2026-12-15) changed the counts below: 2 lanes, a pool of 1 (+ 2 fault injectors), no config bank B, 2-deep lane FIFOs, a 512x32 packet-buffer SRAM, gated config flops.** `docs/architecture.md` has the numbers and wins wherever it differs from this section.

Working name: **WEAVE**. A config table wires reusable bit-level blocks into a per-protocol datapath,
and a tiny sequencer program per lane decides *when* the blocks act.

Chip designers call this kind of design a "configurable datapath". It is deliberately **not** a PIO clone:
- the fast bit-level work is done by hardware blocks that the host wires together at runtime;
- the CPU part is only a small control sequencer.

### 4.1 Why the hybrid
| | Table only | Program only (PIO-style) | **Hybrid (ours)** |
|---|---|---|---|
| Fast bit work (CRC, NRZI, stuffing, clock recovery) | yes, in hardware | slow or impossible in software | **yes, in hardware** |
| Decisions ("send address, wait for ACK, if NACK then STOP") | no | yes | **yes, in the sequencer** |
| Protocols nobody planned for (main judging criterion) | weak | ok | **strong: new wiring + new program** |

### 4.2 Top-level picture

```
 host SPI --> Host bridge --> config table (flops, memory-mapped)  ---- wires everything below
 (RP2350)        |       \--> sequencer IMEMs (SRAM)             
                 |
                 v  FIFO access, status, debug
 +---------------------- LANE 0..3 (4 identical lanes) ---------------------------+
 |  Sequencer (tiny program)  --actions-->  per-lane blocks  --events-->  Sequencer |
 |  per-lane blocks: Baud/timer x2, Edge det x2, Sampler/DPLL, Bit counter,        |
 |                   Shift reg x2, TX FIFO, RX FIFO, Pattern matcher               |
 +--------------------------------------------------------------------------------+
        ^  shared pool, each unit allocated to one lane by the table
        |  CRC x2, NRZI x2, Biphase family x2, Bit (de)stuffer x2, Pulse codec x2, Symbol LUT x1,
        |  Fault injector x1-2  (counts are targets; M2 sizing decides)
        v
 Pin router (crossbar) + per-pin mode: push-pull | open-drain | diff pair | bipolar RZ pair |
        parallel bus group | invert | input sync + glitch filter
        |
   ui_in[4:0], uo_out[5:0], uio[7:0]   (unused pins stay free for another lane)
```

### 4.3 Block catalogue (all generic: nothing protocol-specific is hard-wired)

**Group A: timing**

| Block | Does | Config | Events out |
|---|---|---|---|
| Baud/timer gen | Bit-rate strobe or one-shot timeout; fractional divider (16.8) | divider, mode (free/one-shot/PWM), phase | `tick`, `timeout` |
| Edge detector | Rising/falling/both edge on any routed signal | source, polarity | `edge` |
| Sampler / DPLL | Samples mid-bit; resyncs phase on edges, which gives clock recovery | oversample ratio, resync on/off, sample point | `bit_valid` |
| Bit counter | Counts bits, fires at N | N, reload | `count_done` |

**Group B: data**

| Block | Does | Config | Events out |
|---|---|---|---|
| Shift register | Parallel ↔ serial, up to 32 bits, **1/2/4/8 bits per shift** (QSPI, 8080, HUB75, IEEE 1284) | width, bits-per-shift, LSB/MSB first, source, auto-load/auto-store to FIFO | `empty`, `full` |
| TX/RX FIFO | Buffers words to and from the host (4 to 8 x 32) | width, threshold | `tx_empty`, `rx_full`, `thresh` |
| Pattern matcher | Compares a sliding window against value + mask (start bit, SYNC, SFD, address) | value, mask, length | `match` |

**Group C: line coding (shared pool)**

| Block | Does | Config | Events out |
|---|---|---|---|
| CRC | LFSR CRC/parity, any polynomial up to 32 bits | poly, width, init, reflect in/out, xorout | `crc_ok` |
| NRZI | Encode/decode | polarity | |
| Biphase family | Encode/decode: Manchester (IEEE / Thomas), biphase-mark (BMC/FM1: S/PDIF, LTC, USB PD), biphase-space (FM0), Miller/MFM. Can emit deliberate code violations for preambles (S/PDIF B/M/W, 1553 sync) | mode, polarity, violation pattern | `code_violation`, `preamble` |
| Bit stuffer | Insert/remove a bit after N equal bits | N, stuffed value | `stuff_err` |
| **Pulse codec** | TX: each 1 to 4-bit symbol → a programmed list of (level, duration) segments. RX: measures pulse widths and classifies them into symbols with programmable thresholds. **Covers about 20 protocols** (WS2812, DShot, IR NEC/SIRC, 1-Wire, SENT, ARINC 429, CEC, Joybus, J1850, IRIG-B, Wiegand, IrDA...) | per-symbol segment table (up to 4 symbols x 4 segments), tick divider, RX thresholds, tolerance | `sym_valid`, `pulse_err`, `idle` |
| Symbol LUT | 32-entry programmable map, up to 5 → 8 bits, in either direction (4b5b for USB PD, GCR, small custom codes) | table contents, in/out width | `lut_miss` |

**Group E: fault injection (pool, the headline feature, §4.7)**

| Block | Does | Config | Events out |
|---|---|---|---|
| Fault injector | Sits between a lane and its pins/coder. Flips bit N, violates stuffing, corrupts the CRC, adds edge jitter/skew ±k cycles, inserts a glitch of w cycles, stretches/shortens a bit, drops/duplicates a frame. Fixed or LFSR-random | fault type, position/trigger source, magnitude, seed | `fault_done` |

**Group D: pins**
- Pin router: any lane signal ↔ any protocol pin. Each pin is used by at most one lane; the compiler checks this.
- Pin modes:
  - push-pull;
  - **open-drain** (drive 0 = `uio_oe=1, uio_out=0`; release = `uio_oe=0`): I2C, 1-Wire, PS/2;
  - **diff pair** (two pins as D+/D−, with SE0/J/K detect): USB;
  - **bipolar RZ pair** (HI/LO pins; both low = null): ARINC 429, 1553 transceiver drive;
  - **parallel bus group** (N consecutive pins from one multi-bit shift output): 8080/6800, IEEE 1284, HUB75, QSPI;
  - per-pin invert (SBUS, inverted UARTs);
  - input synchroniser (2 flops) + optional glitch filter on every input.
- The sequencer can change a pin's mode in one cycle (`ACT pinmode`), for I2C/MDIO/SWD turnaround and I3C-style OD ↔ PP switching.

**Uniform block interface** (keeps the config muxes small and the design easy to extend):
- data: `bit_in`, `bit_in_valid`, `bit_out`, `bit_out_valid`;
- control from the sequencer: `act_start`, `act_stop`, `act_clear`, `act_load`;
- events to the sequencer: up to 2 per block.

Each block input selects its source through a **bounded mux** (about 8 candidates: pins via the router,
the outputs of a few specific blocks, or the sequencer). That keeps area and timing predictable.

**All block outputs are registered.** So any connection the table can make is flop-to-flop: there are no
combinational loops, whatever the configuration.

### 4.4 Config table
- Per-lane and per-pool-unit registers: source selects, parameters, pin assignments and modes. Held in flops, because the blocks need parallel access; memory-mapped through the host bridge.
- **Runtime-writable by the sequencer too** (for example, change the divider after auto-baud detection, or the I2C address match value).
- **Two banks per lane (A/B) + `CFG bank` instruction.** This switches coder/CRC/wiring in the middle of a packet, for example USB SYNC → data, or CAN arbitration → data. *(Lyrebird: two CRC banks switchable mid-packet.)*
- **Shadow writes + atomic commit.** The host writes a shadow copy; one commit write applies it on a clean cycle. A lane that is running is write-locked unless its lane is halted. *(MatchWire: one-hot rule commit, run-mode write lock.)*
- **Live protocol switch without reset:** halt lane → load new program + table → resume. The other lanes keep running. This is a demo item. *(ProtoSeq: UART → SPI flash on the same pad without reset.)*
- Size estimate: about 150 to 250 config bits per lane per bank, plus the pool. Confirm in M2.

### 4.5 Sequencer (control only, one per lane)
- IMEM: one SRAM per lane (candidate 256x16). Pick the size after listing the PDK macros. Flops are the fallback if the SRAM integration fails.
- **Up to 4 program slots per IMEM** (for example 4 x 64). The host or the sequencer selects one, so a lane holds several protocols ready to go. *(openPIO.)*
- **Prefetch:** the next instruction is read one cycle ahead into an instruction register, so sequential code, `.wrap` and unconditional jumps cost no extra cycle; conditional jumps have a fixed, documented cost. *(Chameleon.)*
- Deterministic timing: each instruction takes 1 cycle plus an optional `[delay]` field.
- Registers: R0 to R3 (16-bit), flags from events.
- **ISA single source:** `isa/weave_isa.yaml` generates the RTL decode package, the assembler tables and the model decoder. CI fails on drift. *(TSE.)*
- ISA draft (16-bit words). **Frozen in M3 as `isa/weave_isa.yaml`, see architecture.md D19; where they differ, the YAML wins.**
  - `ACT a1[, a2[, a3]]`: **up to 3 block actions in one instruction** (start timer + load shifter + pop FIFO on the same edge). *(ProtoSeq's VLIW idea, kept narrow to fit in 16 bits.)*
  - `WAIT ev [, timeout=Rn -> label]`: block until an event/pin; if the timeout expires, branch to a handler. *(Lyrebird.)*
  - `JMP cond, addr`: cond = event flag / R==0 / R-- / pin / always
  - `JTAB Rn, base`: jump through a table indexed by a field (PID, opcode, address bits). *(Lyrebird.)*
  - `MOV dst, src`: FIFO ↔ shift reg ↔ R ↔ config field
  - `CFG bank|slot, n`: switch the config bank or the program slot
  - `SET pins|dirs, imm`, `LDI`, `ADD`, `CMP`
  - `SIG lane` / `WAIT lane`: cross-lane sync
  - `HALT` / `IRQ host`

### 4.6 Extra hardware borrowed from other entries
1. **Response rules (in hardware, no program in the loop):** "when pattern P / CRC verdict appears at bit offset k, drive bit b". This gives an in-bit ACK (I2C, CAN ACK slot, USB handshake timing) with a constant, provable reaction time. *(TSE.)*
2. **Global timestamp counter:** free-running, 32-bit, with a tear-free latch read. Any edge or event can be timestamped. *(MatchWire, ProtoSeq.)*
3. **Trigger output pin:** fires on a 3-stage event sequence (for example "address 0x50 → write → NACK"). It drives a scope trigger. *(TSE.)*
4. **Lane chaining:** a lane's RX FIFO feeds another lane's TX FIFO directly, which makes an on-chip protocol bridge (UART ↔ I2C, for example) with no host involved. *(Lyrebird.)*
5. **Pin safety interlocks:** the crossbar makes it impossible for two lanes to drive one pin; open-drain pins can never drive high (enforced in hardware, not in software); there is a per-lane watchdog that sends the lane to safe idle + raises an IRQ to the host. *(MatchWire.)*
6. **Host link:** SPI bursts (a whole program, the whole table, or a FIFO stream in one frame), a debug port (halt / step / breakpoint / read PC, R, events), and an **image CRC-32 check + SRAM self-test after every load**. *(Chameleon, TSE.)*
7. **Deep FIFOs in SRAM (M2 decision):** one extra SRAM macro as packet buffers with a movable TX/RX split. This allows full 10BASE-T and long USB frames, which Chameleon could not do. *(openPIO: 133-word FIFOs with a movable split.)*
8. **Extra line codes for the pool if area allows:** Miller and biphase-mark (S/PDIF, MFM), a collision detector (CAN/1-Wire bus watching). *(openPIO, Chameleon.)*

### 4.7 Novelty ranking (what we pitch; nobody else has #1 in their README)
1. **HEADLINE: Fault injection ("the chip that attacks the bus").** A Group E block in the pool sits between a lane and its pins. It can programmably:
   - flip bit N;
   - violate stuffing;
   - corrupt the CRC;
   - add jitter or skew of ±k cycles to edges;
   - insert a glitch of w cycles;
   - stretch or shorten one bit;
   - drop or duplicate a frame.

   Triggers come from events, the timestamp, or the response rules. Use cases: robustness-testing the device on the other end, and reverse engineering how a device reacts to malformed traffic. Area: about 1 block + a small LFSR for random mode.

   **Breadth × attack:** the injector sits at the pin edge, so it works on **every one of the 60+ protocols with no per-protocol hardware**. The pitch line: "70 protocols, 8 fault types, one chip". weavec generates the fault matrix (protocol × applicable fault type; for example, stuffing faults only on stuffed protocols).
2. **Hybrid configurable datapath + sequencer**, with the shared pool, two config banks and live switching.
3. **Fault campaigns from YAML:** weavec generates sweeps (for example "every bit position x every fault type"), and the host logs the reactions of the device under test.
4. Supporting features, not headlines:
   - weavec compiler + timing report;
   - sniffer mode;
   - auto-baud;
   - trigger pin;
   - lane chaining.

**Scope rule:** build order is:
1. Group A → B → D → sequencer
2. Group E (fault injector)
3. **Pulse codec** (about 20 protocols)
4. CRC
5. Stuffer + NRZI
6. Biphase family
7. Symbol LUT
8. The §4.6 extras

If M2 sizing says it doesn't fit, cut from the end of that list first. **Never cut the fault injector or the pulse codec.**
Every cut has to be checked against `PROTOCOLS.md`: recount which protocols are lost, and keep 60 or more reachable.

### 4.8 Protocol coverage (full list in `PROTOCOLS.md`)

| Family | Core count | Blocks that carry the family | Examples |
|---|---|---|---|
| Async NRZ | 13 | T S SR F (+CRC, idle timer, auto-baud) | UART, Modbus RTU, LIN, DMX512, ISO 7816, UPDI |
| Sync clocked serial | 19 | T BC SR(x1/x4) F (+CRC parity) | SPI ctrl/target, QSPI, I2S, TDM, JTAG, SWD, BiSS-C, MDIO |
| Open-drain multi-drop | 9 | OD pins, E S SR, RR, pulse codec | I2C, SMBus, PS/2, 1-Wire, CEC, ADB, SWIM |
| Pulse-time coded | 15 | **Pulse codec** | WS2812, DShot, IR NEC/SIRC, SENT, J1850, IRIG-B, Wiegand |
| Line-coded / framed | 11 | S/DPLL, CRC, NRZI, biphase, stuffer, LUT, RR | CAN, HDLC, USB LS, USB PD, 10BASE-T, 1553, ARINC 429, S/PDIF |
| Parallel / display | 3 | multi-bit SR, parallel pin group | 8080/6800 LCD, IEEE 1284, HUB75 |
| **Total core** | **70** | | + 11 stretch |

- The design set (20 protocols, `D` in `PROTOCOLS.md`) is built before the RTL freeze and uses every block at least once.
- The other 50 are firmware only.

### 4.9 Clock and pin plan (draft; update the `info.yaml` pinout to match)
- Clock target: **60 MHz** (matches the demo board). Set `CLOCK_PERIOD` to 16.6 ns; fall back to 50 MHz / 20 ns.
- Host bridge (4 pins): `ui_in[7]`=HOST_CS_N, `ui_in[6]`=HOST_SCK, `ui_in[5]`=HOST_MOSI, `uo_out[7]`=HOST_MISO. The host bridge oversamples SCK with clk through 2-flop synchronisers and changes MISO right after the detected rising edge, so host SCK ≤ clk/8 (7.5 MHz at 60 MHz; clk/4 leaves no MISO setup margin). SPI mode 0. Frame: cmd (0x02 write / 0x03 read with auto-increment, 0x0A / 0x0B fixed address), addr hi, addr lo, [read: 1 dummy byte], data. A read byte is popped only once the host starts clocking the next byte.
- Optional `uo_out[6]`=IRQ to host.
- Protocol pins for the router: `ui_in[4:0]` (in), `uo_out[5:0]` (out), `uio[7:0]` (bidir / open-drain / diff pair).
- Keep TT's recommended Pmod pinouts reachable through the router (https://tinytapeout.com/specs/pinouts/):
  - UART on the uio row: CTS=0, TXD=1, RXD=2, RTS=3
  - SPI: CS=0, MOSI=1, MISO=2, SCK=3
  - I2C: INT=0, RST=1, SCL=2, SDA=3
  - The same layouts also work on uio 4..7.

---

## 5. Software deliverables

- `sw/weavec/`: **protocol compiler**. Input: `protocols/<name>.yaml` (blocks used, wiring, parameters, pins, the sequencer program in assembly). Output:
  - a config table blob + the sequencer machine code;
  - a C/MicroPython header;
  - a generated cocotb test stub.

  It also runs the static checks (pin conflicts, illegal sources, pool over-allocation).
  **v1 done** (`sw/weavec/weavec.py`, YAML format in its docstring): lanes (kit config, misc bits, source-mux roles -> candidates, pins, assembly program), pool units, IRQs, slot table; image = every config block -> reset -> sequencer bindings/bases -> IMEM -> gctl -> run; JSON + C header out; checks: mux reachability (with candidate aliases), pin / lane-input conflicts, open drain on uo, kit/thread allocation, timer div >= 512 and phase < period, program vs thread window / IMEM, pool unit ownership and unsupported chains, unknown keys. `make proto P=<name> [D="param=value"]` (in `test/`) compiles and runs the generic RTL test `test/test_proto.py` from the YAML's `test:` section (loopback, send, oracle decode, receive). All field positions come from `isa/weave_cfg.yaml` (single source, `tools/gen_cfg.py --check` in CI).
- `sw/asm/`: sequencer assembler (`weave_asm.py`: labels, `.define`, `.org`, `.word`, `li` pseudo; encodings from the ISA YAML; syntax in its docstring), used by weavec, with unit tests (`pytest sw/asm`).
- `sw/model/`: **cycle-accurate Python model** of the blocks + sequencer + router. This is the golden reference. Done: sequencer + IMEM (`seq_model.py`), the protocol kit (`kit_model.py`), the line-coder pool (`pool_model.py`), the extras pool and pin router (`xpool_model.py`), all table-driven from `isa/weave_cfg.py` and held to the RTL every cycle by `test/test_lockstep.py` (random programs on all threads, random configs for every block, pin activity on ui and uio, host traffic; CI runs a random seed). Packet buffer: not modelled (host-side SRAM path).
- `sw/host/`: host library for the demo board (MicroPython on the RP2350): `load(lane, proto)`, `reconfig(field, val)`, `start/stop/step`, `fifo_put/get`, `sniff(lane)`, debug readback. The same API runs in cocotb for simulation.
- `protocols/<name>.yaml`: one per protocol in `PROTOCOLS.md`, holding wiring, parameters, program, roles, speeds, oracle and fault profile. Plus a host demo script.

### 5.1 Protocol factory (how we reach 60+)
After the RTL freeze, each new protocol must cost **1 to 3 hours**. Tooling that makes that true (build it before the freeze):
- `make proto P=<name>` runs, in order:
  1. weavec compile + static checks;
  2. Python model sim;
  3. RTL cocotb sim;
  4. the oracle decode (sigrok-cli or a reference model);
  5. the compare;
  6. optionally the fault matrix.
- `tools/new_proto.py <name> --family <f>`: scaffolds the YAML, the test and the oracle hook from the family template.
- **Family templates** (6, one per family in §4.8): most of a new protocol is copied from its family template.
- `docs/scoreboard.md`: **generated by CI** from YAML metadata + test results. It lists the evidence level (L1 to L5), roles, speeds, oracle and fault coverage. Its count is the official protocol count.
- Parallel work: protocols are independent files, so several can be developed at once (for example in separate Claude sessions, each owning `protocols/<name>.*` only). The oracle/reference model is written by a different session than the YAML.

---

## 6. Verification plan (doubles as the verification write-up)

1. **Per-block formal (SymbiYosys).** The blocks are small, so each gets a written spec + a proof:
   - CRC equals the reference LFSR;
   - NRZI/Manchester/stuffer: encode → decode is the identity;
   - FIFO invariants;
   - the divider period is exact;
   - open-drain never drives 1.
2. **cocotb unit tests per block**, including random parameters (random polynomials, widths, dividers).
3. **Model lockstep:** random *config tables* + random sequencer programs run on the RTL and the Python model together, comparing pins, FIFOs and events every cycle. Collect coverage over block × source-select × action.
4. **Protocol tests generated by weavec**, checked against independent bus models (cocotbext-uart/-spi/-i2c or our own BFMs); two-lane controller ↔ target loopbacks; sniffer-mode tests.
5. **Static config checker tests:** illegal tables must be rejected.
6. **Gate-level sim:** the same suite with `GATES=yes` (+ SRAM model); required in CI.
7. Verilator lint clean. Optional FPGA bring-up.
8. **sigrok-cli decoders as an independent oracle:** every protocol waveform (RTL and GL) is also decoded by upstream libsigrokdecode. These are decoders we didn't write. *(MIMIC, ProtoSeq, Lyrebird.)*
9. **Mutation testing:** inject bugs into the RTL and report the % caught by the test suite. *(Chameleon, Lyrebird.)*
10. **Hypothesis-driven lockstep:** random programs, random tables, **random power-up state**, and host writes in the middle of a run. *(Lyrebird.)*
11. **RTL ↔ GL equivalence check** (Yosys `equiv`/`dprove`) on top of GL simulation. *(ProtoSeq.)*
12. **Static program verifier** in weavec: deadlock/reachability over the sequencer program, pin-conflict checks, and an edge-timing report against each protocol's datasheet windows. *(MatchWire, TSE, lighter version.)*
13. **Post-freeze flexibility proof:** freeze `src/` at the `rtl-freeze` tag. Then pre-register the census list (`C` rows in `PROTOCOLS.md`, 12 protocols), and implement them with zero RTL change. `git diff <freeze-tag> -- src/` must be empty. *(ProtoSeq's post-freeze census. This is the strongest evidence for the main judging criterion.)*
14. **Fault-injection self-test:** WEAVE lane A attacks WEAVE lane B. Check that lane B detects every injected CRC/stuffing/framing error.
15. **Per-protocol evidence gate:** a protocol counts only at L2 (RTL sim vs oracle) or higher; definitions are in `PROTOCOLS.md`.
    - GL sim (L3) covers all 20 design-set protocols + at least 1 per family.
    - The fault matrix (L4) covers at least the design set.
    - CI fails if the scoreboard count drops.
16. Write-up: methods, coverage numbers, mutation score, bugs found per method, **how AI was used and checked**, plus an evidence table (claim → artifact → command to reproduce). *(ProtoSeq's evidence manifest.)*

---

## 7. Repo layout (target)

```
info.yaml, LICENSE (Apache-2.0), README.md
librelane_plugin_sram_pdn.py, odb_stripes.py      (from the SRAM example)
src/  project.v (tt_um_* top, thin), lane.v, seq.v, cfg_table.v, host_bridge.v, pin_router.v,
      blk_baud.v, blk_edge.v, blk_sampler.v, blk_bitcnt.v, blk_shift.v, blk_fifo.v, blk_match.v,
      blk_crc.v, blk_nrzi.v, blk_biphase.v, blk_stuff.v, blk_pulse.v, blk_lut.v, blk_fault.v, pool.v, sram_bb.v, config.json, pdn_cfg.tcl
test/ Makefile, tb.v, test.py (+ test_blk_*.py, test_proto_*.py), sram_model/, requirements.txt
sw/   weavec/, asm/, model/, host/
protocols/  <name>.yaml + demo script per protocol (see PROTOCOLS.md); _templates/ (6 family templates)
tools/  new_proto.py, scoreboard.py
formal/  *.sby
docs/ info.md (TT datasheet), scoreboard.md (CI-generated), architecture.md, isa.md, verification.md, programming_guide.md, img/
.github/workflows/  gds.yaml, test.yaml (+ sw unit tests, lint), docs.yaml
```

Style: Verilog-2005/SV subset that yosys + iverilog + verilator all accept, `` `default_nettype none ``, one module per file, synchronous active-low reset everywhere.

---

## 8. Toolchain / environment

- Local Windows machine with the **IIC-OSIC-TOOLS** containers (MCP `iic-osic-tools`). Container `/foss/designs` = host `D:\silicon\design\eda\designs`; the repo is copied to `/foss/designs/asmit/weave` for runs. Two containers share that mount: `iic-osic-tools_xvnc` (2026.05, LibreLane 3.0.3: too old for CMOS5L) and `iic-osic-tools_2612` (2026.12). Use the 2026.12 one for Python tooling.
- **Local hardening = CI, bit for bit** (M2, 2026-12-15: the 2-lane sizing proxy gave the same synthesis area to 0.01 µm² as CI). It copies what `tt-gds-action@ttihp27a` does:
  - LibreLane **3.1.0rc1 in its own Docker image** `ghcr.io/librelane/librelane:3.1.0rc1` (8.3 GB, pulled on the host). CI runs LibreLane `--dockerized`, so the tool versions come from that image, not from IIC-OSIC-TOOLS.
  - IHP PDK from **ciel at commit `e73adb4045731ddec21634146d536380057f6a26`** (the CI commit), in `/foss/designs/.ttlocal/pdk`.
  - tt-support-tools for `--create-user-config`, in a venv at `/foss/designs/.ttlocal/venv` (`unset PYTHONPATH` first, or the container's system pip breaks the venv).
  - One-time setup: `tools/setup_local_harden.sh` (in the 2026.12 container, ~8 min) + `docker pull ghcr.io/librelane/librelane:3.1.0rc1` (host).
  - Run: copy the project to `/foss/designs/<dir>` with tt-support-tools in `<dir>/tt`, then `tools/harden_local.sh <dir>` from Git Bash on the host. Results in `<dir>/runs/wokwi`.
  - Two hardens run in parallel fine on this machine (32 cores, 31 GB).
  - **Day-to-day CI is local:** `tools/ci_local.sh [--fast | --no-harden] [--committed]` runs the whole Actions flow (ISA check, unit tests, cocotb RTL, lockstep, block tests, CI-exact harden, tt submission, precheck, gate-level test; ~35 min, `--fast` ~3 min). GitHub Actions runs only on a `milestone-*` tag (or by hand): `git tag milestone-<name> && git push --tags`, after a green `tools/ci_local.sh --committed`.
  - Quicker but not CI-exact: `/foss/designs/asmit/ttsetup/harden_local.sh` inside the 2026.12 container (its own LibreLane 3.1.0.dev8 + `/foss/tools/openroad-librelane`, ~5 min). Use it to iterate; confirm results with the CI-exact path.
  GL test: copy `runs/wokwi/final/nl/$TOP.nl.v` to `test/gate_level_netlist.v`, then run `make -B GATES=yes`.
- Iterate locally; push to GitHub Actions for milestones and the submission (precheck and the official GDS still come from CI). Watch the gds/precheck run time (6-hour limit).

---

## 9. Build phases (quality first; the only fixed date is the deadline, 18 Jan 2027 AoE)

Effort is in focused working days. The phases add up to about 31 of the 35 days available from 14 Dec, so the
overlaps marked ⇄ are what make the plan fit.

| # | Phase | Work | Exit criterion | Effort |
|---|---|---|---|---|
| M0 | Setup | Repo from template, `tiles: 8x4`, 1 SRAM macro hooked up, CI wired | gds + precheck + GL green on GitHub; IR drop report clean | 1 d |
| M1 | Datapath proof | UART TX + RX built **from blocks** (baud, sampler, shift, bit counter, FIFO) + host bridge; table hard-wired, then configurable | cocotb passes RTL + GL | 2 d |
| M2 | Sizing | Synthesize 1 lane + one of every pool block (pulse codec, biphase, LUT, CRC, stuffer, NRZI, fault injector). Decide lane count, pool counts, IMEM macro, deep-FIFO SRAM, mux width, floorplan. Re-run the coverage count in `PROTOCOLS.md` for every cut | Decisions in `docs/architecture.md`; **≥ 60 core protocols still reachable** | 2 d |
| M3 | Full RTL + toolchain | All blocks, sequencer, config table (2 banks), router, fault injector, host bridge. ISA YAML single source; assembler; Python model; weavec v1; **factory tooling** (§5.1: `make proto`, 6 family templates, scoreboard) | Per-block formal + lockstep random tests pass; `make proto P=uart` works end to end | 8 d |
| ⇄ | Early factory on the model | As soon as the model + weavec run, write F-protocol YAMLs and take them to **L1** in parallel with M3/M4 RTL work | L1 for ≥ 20 F protocols before the freeze | overlaps M3/M4 |
| M4 | Design set | The 20 `D` protocols to L2, all of them to L3; first full 8x4 hardening; timing closure at 60 MHz. RTL bugs found here get fixed here, while the RTL is still open | 20 at L2 + L3; precheck green; no timing violations at any corner | 5 d |
| M5 | **RTL freeze** | Tag `rtl-freeze`; commit the census list (`C` rows) in the same commit; fault matrix on the design set (L4) | Tag pushed; design set at L4 | 1 d |
| M6 | Factory | Bring the 50 `F` protocols from L1 to L2 at **4 to 6 per day**, census rows first. Stretch protocols only once 60 are counted | **Scoreboard ≥ 60 counted**; `git diff rtl-freeze -- src/` empty | 9 d |
| M7 | Write-up + submit | Architecture, block reference, ISA, table format, weavec guide, verification + AI-usage write-up, evidence manifest, `docs/info.md`, demo video (fault injection live). ⇄ Docs start during M6 | Final green CI, release tag, form submitted **before 18 Jan 23:59 AoE** | 3 d |

### Gates (these protect the 60+ target)
- **Latest RTL freeze: 12 days before the deadline (6 Jan).** M6 needs about 9 days at 5 per day, plus 3 days of docs. If the freeze slips past this gate, the response is to cut stretch protocols and pool extras (§4.6), **not** to skip verification.
- **No hardware fixes after the freeze**, except real bugs. Each of those needs a new tag (`rtl-freeze-2`), a full re-run of the scoreboard, and an entry in the write-up. A bug fix after the freeze is reported honestly and not hidden.
- **After M4, every merge keeps gds + precheck + GL green.** Never be more than one day away from a submittable state.
- **Daily count check during M6:** if the rate is below 4 per day for 2 days in a row, look at the family templates and tooling first. Don't respond by lowering the evidence level.

---

## 10. Gotchas (collected)

- No `initial`, everything reset through `rst_n`; flops are expensive on an ASIC (prefer logic over flops); unused logic gets optimised away.
- Rename the module instance in `test/tb.v` when renaming the top module.
- `test.yaml`: `make` succeeds even when tests fail; CI checks `results.xml`. Keep that check.
- SRAM: `A_DLY=1`, BIST=0, registered inputs, 1-cycle read latency, stable hierarchical names, only `N`/`FS` orientation, stacked macros on the same x, GL sim needs the behavioural model, never edit the PDK LEF in place.
- SRAM + LibreLane 3.1.0rc1 (OpenROAD 26Q2): `OpenROAD.IRDropReport` fails with PSM-0043 "Shorted shape on net VPWR to instance sram" plus PSM-0069. Cause: the stripe plugin runs VPWR over the split VDD!/VDDARRAY! columns, and the abstract LEF puts a Metal4 OBS across the 6.6 µm gap between the two segments. The GDS has no Metal4 there (all 16 columns checked), so the short is not real. Fix: `MACROS.lef` points to `macros/*.lef`, generated by `tools/carve_sram_lef.py` from the PDK LEF. The GDS stays the PDK's. Regenerate for every new macro type or PDK bump, and re-check the GDS gap first.
- `PDN_*` vs `FP_PDN_*` alias clash when merging configs (section 2).
- Configurable wiring and combinational loops: every block output must be a flop. Otherwise the table can make a loop and STA reports loops through the muxes.
- Mux width drives area: keep each block input to about 8 candidate sources. If you add a source, re-check the area.
- Config fields written by the sequencer at runtime must be applied atomically. Either change them only while the block is stopped, or double-buffer them.
- External async inputs (host SPI, protocol pins): 2-flop synchronisers; optional glitch filter.
- The pad/mux path adds a few ns of jitter and about 10 ns of round-trip latency: SPI target / MISO turnaround at high SCK rates is limited by this. Document the maximum tested rates.
- The demo-board clock is integer-divided from 120 MHz; baud accuracy depends on our fractional divider plus the crystal ppm.
- The design loses state on deselect, so the host must reload.
- Precheck marker layers for SRAM (`SRAM.drawing` 25/0, `DigiBnd.drawing` 16/0) are reportedly whitelisted. If precheck complains, ask on the TT Discord, **do not hack around it**.

---

## 11. Links

- Template: https://github.com/TinyTapeout/ttihp-verilog-template
- SRAM example: https://github.com/TinyTapeout/ttihp-cmos5l-sram-example
- SRAM walkthrough (Ken Pettit): https://kdp1965.github.io/ihp-um-janestreet-prism/ihp_sram_macro.html
- Analog template (custom-GDS action setup): https://github.com/TinyTapeout/ttihp-analog-template
- Demo board + Pmods: https://tinytapeout.com/specs/pcb-etr/ · Pinouts: https://tinytapeout.com/specs/pinouts/
- Local hardening: https://tinytapeout.com/guides/local-hardening/ · FPGA vs ASIC: https://tinytapeout.com/hdl/fpga_vs_asic/
- Tiny Tapeout Discord (competitions channel): https://discord.gg/rMmn8kXJng

---

## 12. Still to check before or during M0/M2

1. Exact list of SRAM macros in `ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/lef/` (sizes and power-column pitch of each).
2. Exact 8x4 die size and usable core area: read it from `tt_tool --create-user-config` output.
3. LibreLane version in the IIC-OSIC-TOOLS container vs `ttihp27a`.
4. Whether the template's `PDN_*` names and the SRAM example's `FP_PDN_*` names both work in that version.
5. How the demo-board MicroPython SDK accesses the project pins and clock (for the host loader).
6. The final submission form URL (blog page, January).
7. ~~M2 area numbers~~ Done: `docs/architecture.md` §3-§4 (2 lanes, pool of 1 + 2 fault injectors).
8. ~~Pulse codec / biphase area~~ Done: 9.0k / 2.4k µm². NRZI is 0.4k µm² (kept). The LUT is kept forward-only (18k µm², the reverse CAM was cut).
9. Which sigrok decoders exist in the installed libsigrokdecode (`sigrok-cli -L`); fix the Oracle column in `PROTOCOLS.md`.
10. Pin counts for the parallel protocols (HUB75 needs 13 outputs) against the final pin plan in §4.9.

---

## 13. Ideas adopted from other entries (credit these in the write-up)

We take ideas, never code. This is the planned list. Ideas that reached the final design are credited in `docs/architecture.md`:
- **Chameleon:** prefetch with zero-cost jumps, SPI burst frames, mutation testing.
- **openPIO:** program slots, deep FIFOs with a movable split, extra line codes / collision watch.
- **MatchWire:** atomic commit + run-mode lock, pin safety interlocks + watchdog, timestamp counter, static verifier.
- **ProtoSeq:** multi-action instructions, live switch without reset, post-freeze protocol census, RTL↔GL equivalence, evidence manifest.
- **Lyrebird:** WAIT-with-timeout, JTAB, two config banks, lane chaining, Hypothesis lockstep with random power-up state.
- **TSE:** response rules, trigger pin, ISA single source YAML, load-time CRC + SRAM self-test, timing-window report.
- **MIMIC and others:** sigrok decoders as an independent oracle.

Target protocol count: **60 or more counted** (70 core in `PROTOCOLS.md`; leaders are at 45-62). After the freeze, each one is a YAML file + a test.
