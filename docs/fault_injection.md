# Fault campaigns

Add named profiles beside the protocol's `test` section. The normal compiler ignores
profiles unless `--fault NAME` is selected.

```yaml
fault_profiles:
  - name: parity_flip
    type: flip
    lane: tx
    pos: data_bits + 1
    mag: 1
    len: 1
    repeat: 0
    fire_at: fault_fire
    expect: {decode: {reject: "UART: bad parity"}}
```

`type` accepts `flip`, `glitch`, `skew`, `stretch`, `shorten`, `nostuff`, `drop`
and `dup`. `injector` defaults to `fi` and can be `fi2`. `pos`, `mag`, `len`,
`repeat` and `idle` accept integer expressions over protocol parameters. Their
defaults are `0`, `1`, `1`, `0` and `1`. `pos` counts pool bit strobes after the
trigger, with zero starting immediately. `repeat` specifies additional firings,
each requiring another trigger. Optional `rand: {mask, seed}` selects the LFSR
position and magnitude and reloads the seed after the image reset.

| Type | Hardware effect |
| --- | --- |
| `flip` | Invert the pool line for `mag` bit strobes. |
| `glitch` | Invert the pool line for `mag` core clocks. Zero represents 256 clocks. |
| `skew` | Select a different delay tap for `len` bit strobes. `mag` encodes the signed four-bit skew. |
| `stretch` | Hold the owner kit's timer for `mag` core clocks. Zero represents 256 clocks. |
| `shorten` | Kick the timer, which reloads its configured phase. The effect depends on the phase and kick time. |
| `nostuff` | Either injector can inhibit the TX stuffer it owns. Pulse during the open stuffing window before the due stuff decision. |
| `drop` | Hold the output at `idle` until another trigger. |
| `dup` | Either injector can suppress one pop of its owner's current TX FIFO head. The shifter still loads the word and the next transfer reads the same head. An empty FIFO ignores the pulse. |

The DUP pop gate keeps its own synthesis hierarchy. With the gate flattened,
the mapped UART startup trace showed an X in the host address on a write at
11.624 µs and in kit 0's TX FIFO write pointer one clock later. The reference
netlist decoded the same SPI write as `0x0107`, a kit configuration byte.
The FIFO push register is at `0x011d`. The sequencer was halted, both its
configuration write and kit MOV write were low, and protocol outputs were
disabled. The host address comes from reset SPI state, serialized address
bits and a byte increment. In binary hardware those inputs select the
configuration register independent of unprogrammed kit or fault state.
Preserving the hierarchy eliminates this propagation in the synthesized UART
test. UART also passes the DUP fault and its unfaulted control on that netlist.

Put `fire_at` on the owning lane's existing sequencer program. It defaults to
`fault_fire`. The compiler inserts separate `act fi_arm` and `act fi_fire`
instructions before the instruction at the label. Branches to that label execute
both actions. Place the label after the idle wait and before the first timer
restart when possible. The actions occupy two thread slots and the line injector
adds eight clocks before pin routing. An insertion within a live frame can also
change the intervals between edges.

Use `fire_once: true` for a recurring label that should fire only until the
first injector completion. This leaves the lane's sticky `fi_done` set so it
can guard the hook on subsequent visits. The UART DUP profile uses this guard
to replay the first word and then drain the rest of the TX FIFO.

Line faults need a pin driven by `sout` or `pool_line`. The compiler selects the
pool line in the corresponding output mux. `seq_pins` selects SETP directly, so
those lanes can exercise timer faults. For a `seq_pins` lane that explicitly
shifts via instructions, set `manual_shift: true` and leave the pulse codec free.
The compiler uses its RX valid output to suppress the automatic pool-paced shift.
`lane_out1` cannot select the pool line. For a fault campaign, the compiler can
move its source to a free `lane_out2` or `lane_out3` while keeping the external
pad. A sequencer that controls OE must use the new lane output's OE bit.

Optional `params` supplies profile defaults that `-D` can override. Optional
`test` adjusts the fixture in both runs. `expect` applies only to the faulted
run and can override `receive` values or `min_invalid`/`max_invalid`, `device_expect`,
or `decode.expect_list`. `decode.reject` requires an `AssertionError` from the
decoder whose message matches the given regular expression. Override `sigrok`
if the normal clean-frame annotations no longer apply. When `expect.fi_done`
is true, put `done_at` at a slack label that executes after the injector finishes.
That hook copies the sticky flag to the sequencer IRQ code register using code
`0xF1`. The bench reads it over host SPI at RTL and at gate level.

```sh
python3 sw/weavec/weavec.py uart --fault parity_flip -D period=48 -o test/build/proto
python3 sw/model/run_proto.py uart --fault parity_flip
cd test
make proto-fault P=uart
make proto-fault P=uart F=parity_flip GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT=/foss/designs/.ttlocal/pdk
```

L4 requires the faulted run to show the specified reaction from the receiving
lane, bench device, or pin decoder. The unfaulted control uses the same fixture,
routing and instruction slots, with NOPs in place of the two injector actions.
It must pass its normal checks and differ on an independent reaction. The completion
flag is additional evidence that the injector fired. `make proto-fault` runs L1
and RTL, or L1 and gate simulation with `GATES=yes`. It writes one JUnit case per
selected profile to `test/results_fault_<protocol>.xml` and the individual checks
to `test/build/scoreboard/<protocol>/l4.json`. A later run for that protocol
replaces both reports. The scoreboard lists passing declared profile names even
when another profile fails.

The UART loopback checks parity and framing from the receiving lane's sampled
FIFO bits and independently on TXD. The CAN pilot stretches bits near a CRC or
stuffing decision. Its bench receiver withholds ACK for an invalid frame. The
I²C target fixture has a configurable SCL watchdog. A high or low timeout aborts
the address transaction and the controller observes a NACK. The watchdog limit
belongs to the fixture.

CAN, HDLC and USB low speed use the hardware stuffer in RX mode. Their TX
programs therefore cannot demonstrate `nostuff`. The top-level lockstep test
configures a TX stuffer, observes the resulting bit stream on a pin, and tests
FI2 on each of two kits and with a mismatched stuffer owner.

`make proto-fault P=uart_selftest` runs the on-chip UART loopback demonstration.
The RX sequencer computes parity and checks the stop bit. It pushes `0x100` for
bad parity or `0x200` for a bad stop bit into its FIFO, and the control returns
the received payload. The host reads those status words over SPI.

| Protocol | Profile | Type | Expected reaction | Detected by |
| --- | --- | --- | --- | --- |
| UART | `duplicate_tx_word` | `dup` | Receives `55 55` in place of `55` | UART pin oracle, Sigrok and WEAVE RX FIFO |
| HDLC | `fcs_bit_stretch` | `stretch` | Rejects the octet-aligned frame after an FCS mismatch | Independent HDLC pin decoder |
| HDLC | `stuffed_run_stretch` | `stretch` | Rejects a run of six ones in the frame body | Independent HDLC pin decoder |
| HDLC | `off_grid_kick` | `shorten` | Rejects a run that falls off the bit grid | Independent HDLC pin decoder |
| SENT | `data_interval_stretch` | `stretch` | Rejects a valid-width data nibble after a CRC-4 mismatch | Independent SAE J2716 pin decoder |
| SENT | `short_low_kick` | `shorten` | Rejects a low pulse of four ticks or less | Independent SAE J2716 pin decoder |
| USB low speed | `nak_sync_stretch` | `stretch` | Rejects a NAK that ends mid-byte | USB host bench decoder |
| USB low speed | `nak_eop_kick` | `shorten` | Rejects a NAK with an interrupted two-bit SE0 | USB host bench decoder |
| USB PD | `symbol_boundary_flip` | `flip` | Rejects a data symbol with a missing BMC boundary | USB PD pin decoder |
| USB PD | `crc_symbol_stretch` | `stretch` | Rejects a packet after a legal 4b5b substitution corrupts CRC-32 | USB PD pin decoder |
| 10BASE-T | `mac_bit_glitch` | `glitch` | Rejects a Manchester-valid frame after an FCS mismatch | Ethernet pin decoder |
| 10BASE-T | `manchester_half_stretch` | `stretch` | Rejects a bit cell with no mid-bit transition | Ethernet pin decoder |
| ARINC 429 | `pulse_stretch` | `stretch` | Rejects an overlong active RZ pulse | Independent ARINC 429 pin decoder |
| ARINC 429 | `null_kick` | `shorten` | Rejects a bit cell shortened in its NULL half | Independent ARINC 429 pin decoder |
| S/PDIF | `parity_stretch` | `stretch` | Rejects a subframe with odd parity | S/PDIF pin decoder |
| S/PDIF | `bmc_glitch` | `glitch` | Rejects a payload bit with a missing BMC boundary | S/PDIF pin decoder |
| `spi` | `mosi_bit_flip` | `flip` | MOSI byte changes from `0x55` to `0x15`. | SPI pin oracle and bench target |
| `spi` | `mosi_sample_glitch` | `glitch` | MOSI byte changes from `0x55` to `0x75`. | SPI pin oracle and bench target |
| `spi_flash_read` | `address_msb_flip` | `flip` | Flash observes address `0x923456` in place of `0x123456`. | Bench flash target |
| `spi_flash_read` | `address_low_byte_glitch` | `glitch` | Flash observes address `0x1234D6` in place of `0x123456`. | Bench flash target |
| `i2s` | `left_sign_flip` | `flip` | Left sample becomes `0x80000000`, right stays at zero. | I²S pin oracle and bench receiver |
| `i2s` | `right_sample_glitch` | `glitch` | Right sample becomes `0x20000000`, left stays at zero. | I²S pin oracle and bench receiver |
| `jtag` | `tck_low_stretch` | `stretch` | TCK low interval falls outside the configured timing. | TAP pin oracle |
| `jtag` | `tck_high_restart` | `shorten` | Restart from phase zero lengthens a TCK high interval. | TAP pin oracle |
| `swd` | `turnaround_stretch` | `stretch` | The DPIDR request-to-turnaround clock interval exceeds the configured timing. | SW-DP pin oracle |
| `swd` | `read_parity_clock_restart` | `shorten` | Restart from phase zero lengthens the clock interval into the DPIDR read parity sample. | SW-DP pin oracle |
| `onewire` | `invert_reset` | `flip` | The bus has no complete reset pulse in the reset and presence window. | DS18B20 pin oracle |
| `onewire` | `command_drop` | `drop` | Presence completes, the target sees no command, and the controller reads eight `0xFF` bytes. | Sigrok, DS18B20 bench target and WEAVE RX |
| `ws2812` | `high_pulse_stretch` | `stretch` | The first LED high pulse falls outside both symbol timing windows. | WS2812B pin oracle |
| `ws2812` | `pixel_drop` | `drop` | The receiver latches no pixel in place of `0x000000`. | WS2812B pin oracle |
| `nec_ir` | `missing_leader` | `drop` | The receiver cannot acquire the NEC leader. | NEC envelope oracle |
| `nec_ir` | `split_data_mark` | `glitch` | The first data mark after the leader has an invalid width. | NEC envelope oracle |

`spi_target` has no L4 profiles. In `src/kit.v`, synchronous target mode drives
MISO from `sbit` and clocks the shifter from external `target_sample`. The pool
line and timer hold/kick signals cannot affect the transfer. In synchronous
controller mode, `baud_en` and `baud_restart` also bypass `p_hold` and `p_kick`,
so the controller profiles use data line faults.
