<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

WEAVE is a protocol emulator built from generic, reusable hardware blocks (baud/timer generator, edge detector, sampler, bit counter, shift register, FIFO) that a host wires into a protocol datapath. This version (milestone M1) contains one lane, configured as a UART transmitter and receiver, plus a 256 x 16 IHP SRAM that will hold the sequencer programs.

The host talks to the chip over SPI (mode 0, SCK up to clk/8):

| Byte | Write | Read |
| ---- | ----- | ---- |
| 0 | `0x02` (auto-increment) or `0x0A` (fixed address) | `0x03` or `0x0B` |
| 1, 2 | address high, low | address high, low |
| 3.. | data | 1 dummy byte, then data |

Address map:

| Address | Register |
| ------- | -------- |
| `0x0000` | ID (`0x57`) |
| `0x0001` | version (`0x01`) |
| `0x0002` | scratch |
| `0x0100`-`0x0102` | lane 0 baud divider, 16.8 fixed point clocks per bit |
| `0x0103` | frame: [3:0] data bits (5-9), [4] 2 stop bits, [5] parity on, [6] odd parity, [7] RX majority filter |
| `0x0104` | TX pin: [4:0] `0x00`-`0x05` = `uo_out[n]`, `0x08`-`0x0F` = `uio[n-8]`, [5] invert |
| `0x0105` | RX pin: [4:0] `0x00`-`0x04` = `ui_in[n]`, `0x08`-`0x0F` = `uio[n-8]`, [5] invert, [6] internal loopback |
| `0x0106` | control: [0] TX on, [1] RX on, [2] IRQ when RX data waits, [7] flush FIFOs |
| `0x0107` | status: [0] TX FIFO empty, [1] TX full, [2] RX empty, [3] RX full, [4] frame error, [5] parity error, [6] overrun, [7] TX busy |
| `0x0110` | TX data (write pushes a byte) |
| `0x0114` | RX data (read pops a byte); `0x0115`-`0x0117` hold the rest of the popped word: bit 16 frame error, bit 17 parity error |
| `0x1000`-`0x11FF` | SRAM, byte addressed |

## How to test

1. Reset the design. Read address `0x0000` over SPI: it returns `0x57`.
2. Set the baud divider (for 115200 Bd at 60 MHz, the reset value `0x0208D5`), the TX pin to `uo_out[0]` (write `0x00` to `0x0104`) and the RX pin to `ui_in[0]` (write `0x00` to `0x0105`).
3. Write `0x03` to `0x0106` to turn TX and RX on.
4. Write bytes to `0x0110`: they come out of `uo_out[0]` as 8N1 UART frames.
5. Send UART frames into `ui_in[0]` and read them from `0x0114`.

## External hardware

An SPI host (the demo board's RP2350) on `ui_in[7:5]` / `uo_out[7]`, and a USB-UART adapter or a logic analyser on the protocol pins.
