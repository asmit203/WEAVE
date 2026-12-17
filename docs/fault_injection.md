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
| `nostuff` | Pulse the primary injector's inhibit input to the same kit's hardware stuffer. Time the pulse to the stuff decision. |
| `drop` | Hold the output at `idle` until another trigger. |
| `dup` | Generate the injector's duplicate pulse. The frozen chip leaves this pulse unconnected to the lane FIFO. |

Put `fire_at` on the owning lane's existing sequencer program. It defaults to
`fault_fire`. The compiler inserts separate `act fi_arm` and `act fi_fire`
instructions before the instruction at the label. Branches to that label execute
both actions. Place the label after the idle wait and before the first timer
restart when possible. The actions occupy two thread slots and the line injector
adds eight clocks before pin routing. An insertion within a live frame can also
change the intervals between edges.

Line faults need a pin driven by `sout` or `pool_line`. The compiler selects the
pool line in the corresponding output mux. `seq_pins` selects SETP directly, so
those lanes can exercise timer faults. For a `seq_pins` lane that explicitly
shifts via instructions, set `manual_shift: true` and leave the pulse codec free.
The compiler uses its RX valid output to suppress the automatic pool-paced shift.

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

`make proto-fault P=uart_selftest` runs the on-chip UART loopback demonstration.
The RX sequencer computes parity and checks the stop bit. It pushes `0x100` for
bad parity or `0x200` for a bad stop bit into its FIFO, and the control returns
the received payload. The host reads those status words over SPI.

| Protocol | Profile | Type | Expected reaction | Detected by |
| --- | --- | --- | --- | --- |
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
