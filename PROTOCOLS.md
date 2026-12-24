# WEAVE protocol catalogue (target: 60+ counted)

This is the single list of protocols. `BUILD_INSTRUCTIONS.md` §4 and §9 refer to it.
- Core: 70 protocols. Stretch: 11 more.
- Goal at submission: **≥ 60 counted**.
- The 10 spare core protocols are slack for the ones that turn out harder than expected.

## Counting rule (we publish this in the write-up, so the count can be trusted)

A protocol **counts** only if all of these hold:
1. It is a named standard or de-facto spec with its own framing, line coding or timing. A baud-rate change is not a new protocol, and UART-at-a-different-speed variants are merged into one row.
2. It is expressed as `protocols/<name>.yaml`, run through weavec, with **no protocol-specific RTL**.
3. **Evidence level L2 or higher** (see below), in CI.
4. The roles and speeds tested are listed in the auto-generated scoreboard (`docs/scoreboard.md`).

Signal interfaces (servo PWM, quadrature encoder, STEP/DIR, frequency counter) are listed under
"bonus" and **not counted**.

## Evidence levels

| Level | Meaning |
|---|---|
| L1 | Python model sim passes against the oracle |
| L2 | **RTL cocotb sim passes against the oracle** (minimum to count) |
| L3 | Gate-level sim passes (all design-set protocols + 1 per family) |
| L4 | Fault-injection profile run: the device-under-test model detects or reacts as specified |
| L5 | Real hardware: FPGA capture or a real device (optional, shown in the video) |

Oracle = upstream sigrok decoder when one exists (independent of us). Otherwise it is a reference model
written from the spec by a different author/session than the YAML, cited by spec section.

## Phases
- **D = design set** (20): built before the RTL freeze. Together they exercise every block and pin mode, so they shape the RTL.
- **F = factory** (50): added after the freeze, as YAML + test only. `git diff rtl-freeze -- src/` must stay empty.
- **C** (subset of F): marked early in the project as protocols the hardware was not designed around. They were added as YAML recipes with no protocol-specific RTL. All of them were finished before the `rtl-freeze` tag, so they show flexibility but are not a post-freeze trial.
- **S = stretch** (11): only after 60 are counted.

## Block key
- Timing and data: T = baud/timer · E = edge det · S = sampler/DPLL · BC = bit counter · SR = shift reg (`xN` = bits per shift) · F = FIFO · M = pattern match
- Line coding: CRC · NZ = NRZI · BP = biphase family (Manchester / biphase-mark / biphase-space / Miller) · ST = stuffer · PC = pulse codec · LUT = symbol LUT
- Other: RR = response rules · SEQ+ = heavy sequencer work
- Pin modes: PP push-pull · OD open-drain · DP diff pair · BRZ bipolar RZ pair · PAR parallel bus

---

## 1. Async NRZ family (UART core)

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 1 | [UART](docs/uart.md) (5-9 bits, parity, 1/1.5/2 stop) | D | T S BC SR F | 2 PP | – | 300 baud to 3 Mbaud | sigrok `uart` |
| 2 | Modbus RTU (RS-485, 3.5-char gap, CRC-16) | F | T S SR F CRC, idle timer, DE pin | 3 PP | RS-485 xcvr | 9.6k to 115k | sigrok `modbus` |
| 3 | LIN 2.x (break, sync, PID, checksum) | F | T S SR F M, auto-baud SEQ+ | 1 PP | LIN xcvr | 19.2k | sigrok `lin` |
| 4 | DMX512 (break, MAB, 513 slots) | F | T SR F, idle timer | 1-2 PP | RS-485 xcvr | 250k | sigrok `dmx512` |
| 5 | MIDI 1.0 (running status) | F | T S SR F | 2 PP | opto (RX) | 31.25k | sigrok `midi` |
| 6 | IrDA SIR (3/16 RZ pulses) | F | T PC SR F | 2 PP | IR xcvr | 9.6k to 115k | own model |
| 7 | ISO 7816-3 T=0 smart card (error signal + retransmit) | F | T S SR F RR OD | 3 (IO, CLK, RST) | card socket | 9.6k ETU | own model |
| 8 | Futaba SBUS (inverted 8E2, 25-byte frame) | F C | T S SR F | 1 PP | inverter optional (we invert in the pin router) | 100k | own model |
| 9 | PROFIBUS DP FDL telegrams (SD1-SD4, FCS) | F | T S SR F M | 3 PP | RS-485 xcvr | 9.6k to 1.5M | own model |
| 10 | IO-Link (COM2, wake-up pulse, M-sequence) | F | T S SR F CRC | 2 PP | IO-Link PHY | 38.4k | own model |
| 11 | AVR UPDI (half-duplex, break + 0x55 sync) | F | T S SR F, auto-baud | 1 OD | – | 225k | own model |
| 12 | AVR debugWIRE | F C | T S SR F, auto-baud | 1 OD | – | f/128 | own model |
| 13 | CRSF / ExpressLRS (CRC-8 DVB-S2) | F | T S SR F CRC | 1-2 PP | – | 420k | own model |

**Family status (2026-12-17).** Each row is `protocols/<name>.yaml`, run by
`sw/model/run_proto.py` (L1) and `test/test_proto.py` (L2). Frame builders, decoders and target
models are in `sw/weavec/frames.py`. The sigrok checks (`sw/weavec/sigrok.py`) run `sigrok-cli`
on the captured pins and compare against pinned annotations.

| # | YAML | L1 | L2 | Oracle checks |
|---|---|---|---|---|
| 1 | `uart` | ✓ | ✓ (L3 ✓ on earlier 16-case suite) | sigrok `uart` + wire timing, all width/parity/stop classes, 40 fast RTL cases plus 300-baud 5E1.5 |
| 2 | `modbus_rtu` | ✓ | ✓ | sigrok `uart`+`modbus` 20 annotations (CRC), 3.5-char gaps, DE timing |
| 3 | `lin` | ✓ | ✓ | sigrok `lin` (break, sync, PID, checksum) |
| 4 | `dmx512` | ✓ | ✓ | sigrok `dmx512` 526 annotations, break ≥ 88 µs, MAB ≥ 8 µs |
| 5 | `midi` | ✓ | ✓ | sigrok `midi` 10 messages (running status) |
| 6 | `irda_sir` (TX only) | ✓ | ✓ | own model: 3/16 pulse width, bit grid |
| 7 | `iso7816_t0` (terminal, direct convention) | ✓ | ✓ | ISO 7816-3 timing model + sigrok `uart`, cold reset/ATR and retries in both directions, 372 CLK/ETU at 2.5/3.75/5 MHz card CLK (L2), pin trace at 5 MHz |
| 8 | `sbus` | ✓ | ✓ | sigrok `uart` inverted 8E2, own frame model |
| 9 | `profibus_dp` | ✓ | ✓ | own FDL model (SD1-SD4, FCS), DE timing, sigrok `uart` 38 annotations |
| 10 | `iolink` | ✓ | ✓ | own model: WURQ 75-85 µs, CK6 checksum |
| 11 | `updi` | ✓ | ✓ | open-drain target model: 15 commands, 19 replies |
| 12 | `debugwire` | ✓ | ✓ | open-drain target model: break → 0x55, signature, PC; RX 10/10 |
| 13 | `crsf` | ✓ | ✓ | own model: CRC-8 DVB-S2, 11-bit channel packing; sigrok `uart` 52 annotations |

Gaps: IrDA RX needs a pulse-to-bit timer. The T=0 profile covers direct convention and the default ETU and guard time. See [B10](docs/backlog.md#b10-async-family-gaps). Row 7 needs a separately authored timing oracle for catalogue counting.

## 2. Synchronous clocked serial

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 14 | SPI controller, modes 0-3 | D | T BC SR x1 F | 4 PP | – | up to 15 MHz | sigrok `spi` |
| 15 | SPI target, modes 0-3 | D | E BC SR F | 4 PP | – | 5 MHz tested in simulation, clk/4 goal | sigrok `spi` |
| 16 | Dual/Quad SPI (1-1-2 and 1-1-4 flash reads, 1-4-4 goal) | D | T BC SR x4 F | 6 | – | 15 MHz tested in simulation | sigrok `spiflash` |
| 17 | Microwire (93Cxx EEPROM) | F | T BC SR F | 4 PP | – | 2 MHz | sigrok `microwire` |
| 18 | SSI absolute encoder | F | T BC SR F | 2 PP | RS-422 xcvr | 1 MHz | own model |
| 19 | BiSS-C (CRC-6) | F | T E BC SR F CRC | 2 PP | RS-422 xcvr | 10 MHz | own model |
| 20 | EnDat 2.2 (CRC-5) | F | T BC SR F CRC | 2 PP | RS-485 xcvr | 4 MHz | own model |
| 21 | I2S (controller + target) | D | T BC SR F | 3-4 PP | – | 48k x 32 x 2 | sigrok `i2s` |
| 22 | TDM / DSP-mode audio (up to 8 slots) | F | T BC SR F | 3-4 PP | – | 12.288 MHz BCLK | sigrok `tdm_audio` |
| 23 | PDM mic in / PDM out | F | T SR F | 2 PP | – | 3.072 MHz | own model |
| 24 | SGPIO (storage backplane) | F C | T BC SR F OD | 4 OD | pull-ups | 100 kHz | SFF-8485 pin model |
| 25 | XY2-100 galvo (20-bit, parity) | F C | T BC SR F CRC(parity) | 4 PP | RS-422 xcvr | 2 MHz | sigrok `xy2-100` |
| 26 | PlayStation (PSX) controller | F | T BC SR F, ACK edge | 5 | – | 250 kHz | own model |
| 27 | NES / SNES controller | F | T BC SR | 3 PP | – | 100 kHz | sigrok `nes_gamepad` |
| 28 | MDIO (Clause 22 + 45) | F | T BC SR F, turnaround OD | 2 | – | 2.5 MHz | sigrok `mdio` |
| 29 | JTAG (TAP walk, IR/DR scan) | D | T BC SR x2 F SEQ+ | 4-5 PP | – | 15 MHz | sigrok `jtag` |
| 30 | ARM SWD | D | T BC SR F CRC(parity), turnaround | 2 | – | 15 MHz | sigrok `swd` |
| 31 | Atmel PDI | F | T BC SR F CRC(parity) | 2 | – | 1 MHz | sigrok `avr_pdi` |
| 32 | Microchip ICSP (PIC, 2-wire) | F | T BC SR F | 2-3 | – | 1 MHz | own model |

### Synchronous family status

| # | YAML | L1 | L2 | Verified roles and oracle |
|---|---|---|---|---|
| 14 | `spi` | pass | pass (L3) | Controller modes 0-3 at 15 MHz, SPI pin oracle |
| 15 | `spi_target` | pass | pass (L3) | Target modes 0-3 at 5 MHz, external controller model |
| 16 | `spi_flash_read` | pass | pass (L3) | 1-1-2 and 1-1-4 read at 15 MHz, flash target model |
| 17 | `microwire` | pass | pass | 93LCxx x8 READ, two sequential bytes and address rollover, sigrok `microwire` |
| 21 | `i2s`, `i2s_target` | pass | pass | 32-bit stereo at 32 and 48 kHz, controller TX and external-clock RX, sigrok `i2s` and WS timing model |
| 22 | `tdm` | pass | pass | DSP mode A transmitter with four or eight 32-bit slots at 1.875 MHz BCLK, sigrok `tdm_audio` and frame-sync timing model |
| 23 | `pdm` | pass | pass | Single-phase 64-bit TX/RX bursts at 2.048 and 3.072 MHz, rising-edge pin model |
| 24 | `sgpio` | pass | pass | SFF-8485 initiator at nominal 100 kHz, consecutive frames and three bits per drive |
| 26 | `psx` | pass | pass | 250 kHz digital-pad poll, interbyte ACK and timeout, PSX-SPX pin model |
| 27 | `nes_snes` | pass | pass | 100 kHz pad polling, sigrok `nes_gamepad` (8-bit NES) and `spi` (16-bit SNES) |
| 29 | `jtag` | pass | pass | Host-paced TAP scans for IDCODE, IR and BYPASS at nominal 469 and 938 kHz TCK, sigrok `jtag` and IEEE 1149.1 TAP model |
| 30 | `swd` | pass | pass | SWJ entry, DPIDR read, AP WAIT and FAULT at nominal 469 and 938 kHz SWCLK, sigrok `swd` and ADIv5 target model |
| 18 | `ssi` | pass | pass | 12-bit Gray at 1 MHz and 13-bit binary at 500 kHz, including the 25 µs monoflop, SICK SSI encoder and pin model |
| 19 | `biss_c` | pass | pass | 5 and 10 MHz single-encoder frames, fixed ACK latency, CDS and CDM low, BP3 status and CRC-6, BiSS C rev D2 pin model |
| 20 | `endat_22` | pass | pass | Mode 7 position and F1/F2 with CRC-5, bidirectional handoff and long recovery, nominal 937.5 kHz and 1.875 MHz, TI TIDUAL5 and ADI AN-2634 model |
| 25 | `xy2_100` | pass | pass | Nominal 1 and 2 MHz burst controller, two independent 16-bit axes with SYNC and even parity, pin model while upstream decoder is unavailable in the test installation |
| 28 | `mdio` | pass | pass | Clause 22 write/read and Clause 45 address/write/read at nominal 1 and 2 MHz, sigrok `mdio` and open-drain PHY turnaround model |
| 31 | `avr_pdi` | pass | pass | Physical enable, 8E2 STCS/LDCS RESET and 128-clock turnaround at nominal 500 kHz and 1 MHz, sigrok `avr_pdi` and XMEGA model |
| 32 | `pic_icsp` | pass | pass | PIC16F182x LVP key and 33-clock entry, LSB-first six-bit commands and framed 16-clock latch data at nominal 500 kHz and 1 MHz, DS41390C pin model |

## 3. Open-drain / multi-drop

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 33 | I2C controller + target (stretching, repeated start) | D | T E S BC SR F M RR OD | 2 OD | pull-ups | 100k / 400k | sigrok `i2c` |
| 34 | SMBus (PEC CRC-8, timeouts, ARA) | F | as I2C + CRC | 2-3 OD | pull-ups | 100k | sigrok `i2c` + own PEC check |
| 35 | PS/2 (device + host) | F | E BC SR F CRC(parity) OD | 2 OD | pull-ups | 10-16 kHz | sigrok `ps2` |
| 36 | 1-Wire (standard + overdrive, CRC-8) | D | T PC S CRC OD | 1 OD | pull-up | 15.4k / 125k | sigrok `onewire_link` |
| 37 | TI HDQ (battery gauge) | F C | T PC SR OD | 1 OD | pull-up | 5k | own model |
| 38 | HDMI-CEC | F | T PC SR F M RR OD | 1 OD | pull-up (3.3 V) | 400 bps | sigrok `cec` |
| 39 | Commodore IEC serial bus | F C | T E SR F OD SEQ+ | 3 OD | 5 V level shift | ~ 1 kB/s | own model |
| 40 | Apple Desktop Bus (ADB) | F C | T PC SR F OD | 1 OD | 5 V level shift | 10 kbps | own model |
| 41 | STM8 SWIM | F | T PC SR F OD | 1 OD | – | low-speed | sigrok `swim` |

### I2C status

| # | YAML | L1 | L2 | Verified roles and oracle |
|---|---|---|---|---|
| 33 | `i2c` | pass | pass | Nominal 100/400 kHz controller, sigrok `i2c`, repeated START, target stretch and absent-address NACK |
| 33 | `i2c_target` | pass | pass | Standard/Fast-mode 7-bit target, sigrok `i2c`, same-slot ACK, writes, reads and repeated START on a wired-AND bus |
| 39 | `commodore_iec` | Pass | Pass | Controller addresses one listener, changes ATN, sends an EOI-marked byte and unlistens at 30 and 50 us bit phases. Independent listener model, default trace matched. W16 checks data and listener handshakes against Figure 6-4 of the Commodore 64 Programmer's Reference Guide. |
| 40 | `apple_adb` | Pass | Pass | Two-byte Listen, Talk response and command-stop service request. Independent peripheral fixture at 291, 300 and 309 clocks per timing unit. Default trace matched. W16 independently checks Apple Guide to the Macintosh Family Hardware chapter 8, including command/data timing and service requests. Apple Table 8-14 calls for 65 us Sync, while AN591 Figure 2 shows 70 us. The captured 70.02 us exceeds the Apple window. The independent check stays opt-in pending a host timing decision and peripheral-fixture update. |

Both roles are evidence for row 33. The 1 MHz Fast-mode Plus controller is tracked in [B11](docs/backlog.md#b11-i2c-controller-rate-and-target-composition).

### Open-drain factory status

| # | YAML and role | L1 | L2 | Trace | Coverage |
|---|---|---|---|---|---|
| 37 | `hdq`, HDQ8 controller | Pass | Pass | Pass | 200 and 210 us nominal bits (6 MHz core). TI timing model checks break, recovery, LSB-first write/read, target turnaround and missing response. |
| 41 | `swim`, low-speed debug host | Pass | Pass | Pass | 15 and 16 core clocks per modeled SWIM clock. The pin model checks entry cadence at both settings. Sigrok `swim` checks synchronization, ROTF, address and reply at both, and entry detection at the default. |
| 38 | `cec`, polling initiator | Pass | Pass | Pass | 2.3, 2.4 and 2.5 ms nominal data bits on the 600 kHz core preset. After an initially stuck bus clears, two contenders start together, the losing initiator retries, and sigrok `cec` checks the winning frame and both directed polls. |
| 35 | `ps2`, device TX and host-command RX | Pass | Pass | Pass | 32 and 40 us nominal clock halves on the 6 MHz core preset. Sigrok `ps2` checks the device byte and its odd parity. The fixture checks a 120 us inhibit, a host command on rising edges and the device's ACK. |
| 34 | `smbus`, controller | Pass | Pass | Pass | 47 and 94 kHz modal SCL rates on 6 and 12 MHz cores, respectively. Sigrok `i2c` checks Write Byte with PEC and a polled Alert Response. The fixture holds SCL low and checks release within 25–35 ms. |

## 4. Pulse-time coded (pulse codec block)

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 42 | WS2812 / SK6812 | D | PC SR F | 1 PP | level shift | 800 kbps | sigrok `rgb_led_ws281x` |
| 43 | DShot150/300/600 (CRC-4) | F | PC SR F CRC | 1 PP | – | 600 kbps | own model |
| 44 | RC PPM (CPPM, 8 ch) | F | PC F | 1 PP | – | 22.5 ms frames | own model |
| 45 | NEC IR (TX + RX) | D | PC SR F M | 1-2 PP | IR LED / receiver | 38k-carrier option via T | sigrok `ir_nec` |
| 46 | Philips RC-5 | F | BP SR F | 1-2 PP | IR | 36k carrier | sigrok `ir_rc5` |
| 47 | Sony SIRC (12/15/20-bit) | F | PC SR F | 1-2 PP | IR | 40k carrier | sigrok `ir_sirc` |
| 48 | DHT11 / DHT22 | F C | PC SR OD | 1 OD | pull-up | – | own model |
| 49 | N64 / GameCube Joybus | F | PC SR F OD | 1 OD | pull-up | 250 kbps | own model |
| 50 | SENT (SAE J2716, CRC-4 nibbles) | D | PC F CRC | 1 PP | – | 3 µs tick | own model |
| 51 | SAE J1850 VPW | F | PC SR F CRC | 1 | J1850 xcvr | 10.4 kbps | sigrok `sae_j1850_vpw` |
| 52 | IRIG-B (DC level shift) | F C | PC F | 1 PP | – | 100 pps | own model |
| 53 | DCF77 time code (from receiver module) | F | PC SR | 1 in | DCF77 module | 1 bps | sigrok `dcf77` |
| 54 | Wiegand 26/34 | F | PC SR F | 2 OD | pull-ups | – | sigrok `wiegand` |
| 55 | Morse (CW keyer + auto-speed decoder) | F C | PC F, auto-baud | 1 | – | 5-40 WPM | sigrok `morse` |
| 56 | Kansas City Standard (cassette FSK) | F C | T PC SR F | 1-2 | RC filter | 300 / 1200 bps | own model |

### Pulse-time family status

Evidence below is from the local generic protocol bench. The catalogue count
requires L2 in CI. Gate-level and physical fixtures are pending.

| # | YAML and role | L1 | L2 | Trace | Coverage |
|---|---|---|---|---|---|
| 36 | `onewire`, controller | Pass | Pass | Pass | Standard-speed reset, presence and Read ROM, with 65 and 75 us nominal slots. The pulled-up target returns a Dallas/Maxim CRC-8 ROM. Sigrok `onewire_link` and `onewire_network` check the bus, and the host receives the eight ROM bytes. |
| 36 (overdrive) | `onewire_overdrive`, controller | Pass | Pass | Pass | Preconfigured DS2431 target, 8.33 and 8.75 us nominal slots. Sigrok decodes the reset, presence and ROM, and the host receives the CRC-bearing ROM. |
| 42 | `ws2812`, transmitter | Pass | Pass | Pass | 800 kbps, one latched word per update. Tested GRB with 50 and 280 us reset and GRBW with 80 us reset. The timing model checks all bits and sigrok `rgb_led_ws281x` checks the RGB fields. |
| 43 | `dshot`, transmitter | Pass | Pass | Pass | Tested 150, 300 and 600 kbps. Unidirectional throttle, telemetry request and XOR checksum. The pulse oracle checks both duties and rejects a corrupt checksum in its unit test. |
| 44 | `rc_ppm`, transmitter | Pass | Pass | Pass | Eight 1 to 2 ms channel intervals with 300 us markers and a sync gap. Model and RTL passed at 20 and 22.5 ms nominal frame periods. The W15 Paparazzi-based oracle passed. Exact RTL edge measurements covered 20 and 22.5 ms frames and consecutive all-1000 and all-2000 us channels. |
| 45 | `nec_ir`, envelope TX and demodulated RX | Pass (PyPy 3.11) | Pass | Pass (compact replay) | Tested 557.5, 562.5 and 567.5 us marks in RTL. NEC address and command with inverse bytes, trailing mark and repeat. The RX sequencer checks both mark and space widths with a kit timer. Sigrok `ir_nec` checks the envelope. The full-rate model ran 7,263,968 clocks. Compact replay matched 21,791,898 pin values. |
| 50 | `sent`, sensor transmitter | Pass | Pass | Pass | SAE J2716 Fast Channel, 56-tick sync, status and six data nibbles, without a pause pulse. Tested recommended CRC-4 at 3.0 us and legacy at 3.6 us. The host packs the CRC and the independent pin decoder recomputes it. |
| 52 | `irig_b`, DC level shift TX | Pass | Pass | Pass | 100 pulses/s at 600 kHz and 1 MHz core presets. RCC 200-16 model checks the 2/5/8 ms widths, reference and position markers, and the time-of-year and year fields. |
| 55 | `morse`, baseband keyer | Pass | Pass | Pass | 5 and 40 WPM on the 60 kHz core preset. Sigrok `morse` decodes `E T / A`. The timing oracle checks dot, dash and 1/3/7-unit spaces. |
| 54 | `wiegand`, reader TX | Pass | Pass | Pass | H10301 and H10306 with two open-drain lines, 350 us nominal cells, 50 us (26-bit) and 90 us (34-bit) low pulses and 24 ms inter-frame space on the 6 MHz core preset. Sigrok `wiegand` checks frame boundaries and bit order. |
| 48 | `dht`, controller | Pass | Pass | Pass | DHT11 with a 20 ms start and DHT22 with a 1.2 ms start at 60 MHz. The peer supplies a 40-bit reply, sigrok `am230x` checks measurements and checksum, and the host receives all five octets. |
| 49 | `joybus`, console host | Pass | Pass | Pass | 250 kbps probe and reset/probe, N64 at 4 us reply delay and GameCube at 6 us. Independent wire model checks both stop pulses and the three-byte identification reply. An unhandled command checks the host timeout. |
| 46 | `rc5`, envelope transmitter | Pass | Pass | 889 us | 880, 889 and 900 us nominal half cells in 60x simulation. Sigrok `ir_rc5` checked both toggle values, address, command and start bits. |
| 47 | `sony_sirc`, envelope transmitter | Pass | Pass | 12 bits | 12-, 15- and 20-bit pulse-width words, each sent three times at nominal 45 ms spacing. Independent waveform model in 60x simulation. W16 independently checks the SB-Projects envelope timing, wire order and 45 ms repeat cadence. |
| 53 | `dcf77`, receiver-module input | Pass | Pass | tick_clocks=24 | Full time-code minute at simulated tick counts 24 and 32. RX FIFO carries pulse bits and the missing-second marker. Sigrok `dcf77` checked the BCD date/time and all three parities. |
| 51 | `j1850_vpw`, transmitter | Pass | Pass | Nominal | VPW 10.4 kbit/s nominal frame in 4x simulation. Timing quanta of 450, 480 and 510 clocks cover short/long pulse polarity, SOF/EOF and the CRC-8 residue. W16 independently checks NXP AN1731 transmit pulse windows, byte order, EOF and CRC residue. |
| 56 | `kansas_city`, FSK transmitter | Pass | Pass | 300 baud | Digital 1200/2400 Hz tones, 300 baud KCS and 1200 baud CUTS in 25x simulation. Independent carrier and byte-framing model. W16 independently checks the BYTE cassette framing and the carrier cycle count per bit. |

Timing references for the bench profiles. [DS18B20 Rev. 6](https://www.analog.com/media/en/technical-documentation/data-sheets/ds18b20.pdf), [DS2431 Rev. 16](https://www.analog.com/media/en/technical-documentation/data-sheets/DS2431.pdf), [WS2812B-V5/W](https://www.world-semi.com/web/userfiles/productfile/WS2812B_V5WDatasheet_V6.1_EN.pdf), [SK6812](https://cdn-shop.adafruit.com/product-files/1138/SK6812%20LED%20datasheet%20.pdf), [Betaflight DShot](https://betaflight.com/docs/development/API/Dshot), [FlySky PPM](https://www.flysky-eu.com/manuals/pl18-ultra.pdf#page=63), [NEC timing, Microchip AN2933](https://ww1.microchip.com/downloads/en/Appnotes/AN2933-DC-Motor-Control-with-Touch-Interface-and-IR00002933A.pdf), [SAE J2716 APR2016](https://dokumen.pub/sent-single-edge-nibble-transmission-for-automotive-applications-j2716-2016-04.html).


## 5. Line-coded / framed

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 57 | CAN 2.0A/B (arbitration, ACK, error frames) | D | T E S BC SR F M CRC ST RR | 2 PP | CAN xcvr | 125k to 1M | sigrok `can` |
| 58 | HDLC / SDLC (flags, 0-bit stuffing, CRC-16/X.25) | D | T S SR F M CRC ST NZ | 2 PP | – | up to 4 Mbps | own model |
| 59 | USB 1.1 low-speed (NRZI, stuffing, CRC5/16, SYNC/EOP) | D | T E S BC SR F M CRC NZ ST DP RR | 2 DP | 1.5k pull, series R | 1.5 Mbps | sigrok `usb_signalling`/`usb_packet` |
| 60 | USB Power Delivery BMC (4b5b, CRC-32) | D | T S BP LUT SR F M CRC | 1-2 | CC transceiver | 300 kbps | sigrok `usb_power_delivery` |
| 61 | 10BASE-T (Manchester, NLP, CRC-32) | D | T E S BP SR F M CRC + **packet buffer** | 2-4 | magnetics + oscillator | 10 Mbps | own model + Wireshark pcap |
| 62 | MIL-STD-1553B (Manchester II, 3-bit sync) | F | T S BP SR F M CRC(parity) | 2-3 | 1553 xcvr | 1 Mbps | own model |
| 63 | ARINC 429 (bipolar RZ, label, parity) | D | T PC SR F CRC(parity) BRZ | 2 BRZ | line driver | 12.5k / 100k | own model |
| 64 | S/PDIF (biphase-mark, B/M/W preambles) | D | T S BP SR F M | 1 PP | optical or coax driver | 48 kHz frames | sigrok `spdif` |
| 65 | SMPTE LTC timecode | F C | T S BP SR F M | 1 PP | – | 2.4 kbps | own model |
| 66 | DALI (Manchester, 1200 bps) | F | T S BP SR F | 2 | DALI PHY | 1200 bps | sigrok `dali` |
| 67 | ARM SWO (Manchester or NRZ) | F | T S BP SR F | 1 in | – | up to 6 Mbps | sigrok `arm_itm` (direct SWO bypasses the TPIU formatter, Arm DDI 0337H §11.2.3) |

### Line-coded / framed status

| # | YAML | L1 | L2 | Trace | Profiles and coverage |
|---|---|---|---|---|---|
| 57 | `can` | 125 kbit/s (70%) and 500 kbit/s (60%) | 125 kbit/s (70%) and 500 kbit/s (60%) | 500 kbit/s | Standard and extended data frames, CRC-15, stuffing, ACK, EOF/IFS, and arbitration loss. Upstream sigrok `can` plus the [Bosch CAN 2.0 Part B](https://www.tekeye.uk/downloads/can2spec.pdf) frame checks. |
| 58 | `hdlc` | 125 kbit/s (mark) and 312.5 kbit/s (flags) | 125 kbit/s (mark) and 312.5 kbit/s (flags) | 312.5 kbit/s | NRZ and NRZI TX, NRZI RX, flags and mark idle, two-octet body with FCS-16, abort and bad-FCS rejection, checked against [RFC 1662 section 5 and Appendix C.2](https://www.rfc-editor.org/rfc/rfc1662.html#section-5). |
| 60 | `usb_pd_bmc` | 270.27, 300 and 329.67 kbps | 270.27, 300 and 329.67 kbps | 300 kbps | SOP transmit with the pool 4b5b LUT and host CRC-32; matched-clock RX delivers raw symbols. Sigrok `usb_power_delivery` plus a USB PD 3.2 model. |
| 63 | `arinc429` | 12.5 and 100 kbps | 12.5 and 100 kbps | 100 kbps | Bipolar RZ TX and RX, reversed label byte, four-bit NULL gap, RX parity rejection. ARINC 429 Part 1 model (no sigrok decoder installed). |
| 64 | `spdif` | 24 and 32 kHz | 24 and 32 kHz | 32 kHz | Stereo TX with B/M/W preambles, 24-bit audio, V/U/C/P bits, 192-frame blocks. Sigrok `spdif` plus an IEC 60958-1 model. TX only. |
| 59 | `usb_ls` | 1.5 Mbit/s, phases 30 and 32 | 1.5 Mbit/s, phases 30 and 32 | Phase 32 | Address-zero EP0 IN-to-NAK, LS idle, SYNC, NRZI, receive stuffing, PID and CRC5, keep-alive, EOP and response timing. Includes bad-CRC and wrong-address token rejection. Upstream sigrok `usb_signalling`/`usb_packet` plus the [USB 1.1 timing and packet model](https://doksi.net/en/get.php?lid=1971). |
| 61 | `tenbase_t` | 10 Mbit/s | 10 Mbit/s | 10 Mbit/s | Fixed 64-byte MAC frame from IMEM, Manchester, preamble, SFD and hardware CRC-32. Digital TX pair checked against [IEEE 802.3 clauses 3 and 14](https://www.my-wire.de/schnittstellenbeschreibung/ethernet.pdf#page=382). Packet SRAM TX, zero differential idle, NLP and RX remain open. |
| 65 | `smpte_ltc` | 24, 25 and 30 fps | 24, 25 and 30 fps | 30 fps | One 80-bit word at 20x simulation speed. ST 12-1 model checks the BCD address, user nibbles, sync and polarity correction. W16 independently checks the SMPTE ST 12-1 biphase timing, BCD, sync, polarity correction and user bits. |
| 66 | `dali` | Pass | Pass | Nominal | Forward 16-bit query and backward 8-bit reply. Upstream sigrok `dali` checked both at 390, 417 and 440 us nominal half cells in 60x simulation. |
| 62 | `mil1553` | 1 Mbit/s | 1 Mbit/s | phase=25 | An addressed BC command and one data word followed by terminal status, plus Transmit Status Word. Independent sync, Manchester II, parity and turnaround checks. RX phases 24, 25 and 26 for both transfers. W16 independently checks MIL-STD-1553B word sync, Manchester II, parity, addressing and response time. |
| 67 | `arm_swo`, `arm_swo_manchester` | Pass | Pass | Both defaults | Direct ITM NRZ at 1 and 3 Mbit/s with sigrok `uart`/`arm_itm`. Matched-clock Manchester at 250 and 500 kbit/s with one- and two-byte blocks checked against Arm DDI0314H. W16 independently checks Arm DDI 0314H Manchester start, data, stop and matched-clock timing. |

These design-set rows still need L3. The HDLC oracle was written from RFC 1662
in the implementation session, so the separate-author/session requirement
remains open. See [B13](docs/backlog.md#b13-can-and-hdlc-profile-limits).
## 6. Parallel / display

| # | Protocol | Ph | Key blocks | Pins | Ext HW | Target speed | Oracle (verify) |
|---|---|---|---|---|---|---|---|
| 68 | Intel 8080 / Motorola 6800 LCD bus (incl. HD44780 4-bit) | D | T SR x8 F PAR | 11-12 | – | 2-5 MHz | own model |
| 69 | IEEE 1284 SPP (Centronics) | F | T SR x8 F E PAR | 10 | 5 V level shift | 150 kB/s | sigrok `parallel` |
| 70 | HUB75 LED matrix (RGB x2, ABCD, CLK/LAT/OE) | F | T BC SR x6 F PAR | 13 | 5 V buffers | 10 MHz CLK | own model |

### Parallel / display status

| # | YAML | L1 | L2 | Trace | Profiles and coverage |
|---|---|---|---|---|---|
| 68 | `lcd_8080` | 24 and 48 clocks/phase | 24 and 48 clocks/phase | 24 clocks/phase | 8080-I controller, eight-bit command and data writes, register reads with dummy cycles, host RX, and turnaround checked against [ILI9341 sections 7.1.2-7.1.4 and 19.3.1](https://www.digikey.com/htmldatasheets/production/1640716/0/0/1/ILI9341-Datasheet.pdf#page=226). |
| 69 | `ieee1284_spp` | 48 and 96 clocks/phase | 48 and 96 clocks/phase | 48 clocks/phase | Compatibility-mode byte writes, nStrobe/BUSY/nAck, sigrok `parallel` on both nibbles and printer handshake model |
| 70 | `hub75` | 32 and 64 columns | 32 and 64 columns | 32 columns | One RGB row pair on a 16-row panel, ABC addresses 5 and 2, 24- and 48-clock phases, panel shift/latch/OE model W16 compared the captured RGB columns, latch, blanking and row selection with the Waveshare interface and MBI5124 timing. |

## 7. Stretch (only after 60 are counted)

| # | Protocol | Why it is a stretch |
|---|---|---|
| S1 | CAN FD (bit-rate switch through config bank B, CRC-17/21) | Data phase above 2 Mbps is tight at 60 MHz with resync |
| S2 | USB 1.1 full-speed | 5 clocks per bit at 60 MHz; RX DPLL is marginal |
| S3 | I3C SDR | Per-bit OD/PP switch + T-bit; full speed is not reachable |
| S4 | PECI | Variable-speed bit timing, CRC-8 FCS |
| S5 | MIPI SPMI | Arbitration sequence |
| S6 | TI Spy-Bi-Wire | Time-multiplexed JTAG on 2 wires |
| S7 | MFM / FM floppy read | Needs the Miller mode + a long DPLL lock |
| S8 | DisplayPort AUX | Differential Manchester, 1 Mbps, needs AC coupling |
| S9 | Dreamcast Maple Bus | 2 Mbps phase-swapped 2-wire |
| S10 | MII (10 Mbit mode) | 12 pins + 2 clocks in |
| S11 | VGA timing (sync + low-res pixels) | Pixel clock must be an integer divide of clk |

## Bonus signal interfaces (not counted)
- Servo PWM
- Quadrature encoder
- STEP/DIR
- Frequency/period counter
- Logic-analyser capture (sniffer mode)
- Clock generator

## M2 sizing recount (2026-12-15)

The M2 cuts (2 lanes, a pool of 1, no config bank B, 2-deep lane FIFOs) were checked one by one in
`docs/architecture.md` §5. **69 core protocols stay reachable; #61 10BASE-T also needs the
512x32 packet-buffer SRAM (decision D4), which makes 70.** The host link (~4.5 Mbit/s) caps the
*sustained* rate of HUB75 (#70), ARM SWO (#67) and 3 Mbaud UART (#1): they still count, at the
rates the CI tests use.

## Block coverage check

Every block must be used by at least 3 design-set protocols, so that none is shaped by a single protocol:

| Block | Design-set users |
|---|---|
| Pulse codec | 1-Wire, WS2812, NEC IR, SENT, ARINC 429 |
| Biphase family | USB PD, 10BASE-T, S/PDIF |
| Stuffer | CAN, HDLC, USB LS |
| NRZI | USB LS, HDLC / SDLC. A third candidate is bidirectional DShot (GCR + NRZI). |
| Symbol LUT | USB PD. **Only 1**: add bidirectional DShot GCR and 4b5b on 10BASE-T link pulses as checks, or drop the LUT and do 4b5b with `JTAB` |
| Multi-bit shift (x4, x8) | QSPI, 8080 |
| Response rules | I2C, CAN, USB LS |
| Diff pair / BRZ / OD pin modes | USB LS / ARINC 429 / I2C + 1-Wire |
