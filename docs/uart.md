# UART

The UART recipe gives one kit to TX on `uo0` and one to RX on `ui0`. TX uses one
sequencer thread to load frames. RX starts on a falling edge and places the
sampled frame in its FIFO without a sequencer thread.

| Parameter | Values | Default |
| --- | --- | --- |
| `period` | Core clocks per data bit. At 60 MHz, use `200000` for 300 baud, `521` for approximately 115.2 kbaud, or `20` for 3 Mbaud. | `20` |
| `data_bits` | 5 through 9, least-significant bit first | `8` |
| `parity` | `0` none, `1` even, `2` odd, `3` mark, `4` space | `0` |
| `stop_half_bits` | `2` for one stop bit, `3` for 1.5, `4` for two | `2` |
| `rx_period_offset_pct` | Signed RX bit-period offset for clock mismatch tests | `0` |

The recipe selects the extended timer range automatically when an unscaled bit
period would exceed the divider. TX counts half-bit ticks in 1.5-stop-bit mode.
RX samples the first stop bit in every mode, as the TL16C550C does. An all-low
frame reports a framing error and the receiver rearms on the next falling edge.
[TI TL16C550C line control register](https://www.ti.com/lit/ds/symlink/tl16c550c.pdf#page=27)

## Host FIFO words

Use `pack_tx(data, data_bits, parity, stop_half_bits)` from
[`sw/weavec/uart.py`](../sw/weavec/uart.py). It inserts the start bit and parity,
fills the stop and idle bits high, and expands the symbols for half-bit timing.
Write the encoded word to the TX kit through `tx_stage` and `tx_push`. The
default 8N1 encoding is `0xFFFFFE00 | (data << 1)`.

The RX kit exposes data in the low `data_bits` bits, then the sampled parity bit
if enabled, then the first stop bit. `unpack_rx(word, data_bits, parity)` returns
the payload and separate parity and framing error flags. Read `rx_word` before
popping the entry through `rx_pop`.

## Verification

```sh
cd test
make proto P=uart D="period=20 data_bits=9 parity=2 stop_half_bits=3"
make uart-check
make uart-slow-check
```

The Python kit tests cover all 75 format combinations. `uart-check` compares TX
pin transitions against an independent waveform, drives back-to-back RX frames,
checks parity and framing errors and recovery, and exercises receiver clock
offsets in both directions. It exercises the extended timer at a shorter
period suitable for gate simulation. `uart-slow-check` runs a full-duplex 300-baud case
with Verilator. Set `UART_SIGROK=sigrok-cli` to decode the captured TX waveforms
with the upstream UART decoder, as the milestone CI job does. The waveform
timing check covers the full two-stop-bit interval. The fast suite can run
against a gate-level netlist with `GATES=yes`.

The extended UART passed 152 software tests, 16 fast RTL cases, and the
full-duplex 300-baud RTL case. The same 16 fast cases passed on the post-CTS
netlist, including the extended timer configuration. Sigrok decoded eight TX
waveforms, including 300 baud. The 9-bit odd-parity, 1.5-stop-bit test at 3 Mbaud
matched the whole-chip model over 187,710 pin comparisons. Yosys proved the
timer with scaling disabled equivalent to the prior timer RTL. All 11 SPI
controller regression cases passed, including cases that share slots with UART.
The final routed netlist also passed the extended timer test and both 3 Mbaud
receiver clock-offset cases.

The first routed build of the extended UART missed setup by 0.799 ns at the slow
corner (27 violations). Every failing path started at the sequencer's kit binding
register `kb3` and ran through the bound-kit readback mux into the register file.
The sequencer now registers a one-hot copy of the binding (`ks3`) and selects the
kit readback with an AND-OR mux, and the flow repairs setup again after global
routing (`RUN_POST_GRT_RESIZER_TIMING`). The rebuilt design (`asmit/m4_uartfix`)
has +2.618 ns setup and +0.065 ns hold slack with no violations at any corner,
69.1% utilization, zero DRC, LVS, and antenna violations, and passes Tiny Tapeout
precheck. Its routed netlist passes the five top-level gate tests, all five
protocol YAMLs, all 16 UART cases, the 11 SPI mode cases,
and the 11 SPI target and flash cases. Electrical checks still report 125
slew and 51 capacitance warnings (worst slew 3.8 ns against a 2.5 ns limit).
