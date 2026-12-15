<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

WEAVE is a protocol emulator built from generic hardware blocks (timers, edge detectors, samplers, bit counters, shift registers, FIFOs, CRC / NRZI / stuffing / biphase / pulse coders, a symbol LUT and a fault injector) that a host wires into protocol datapaths.

- **Sequencer:** one 6-thread barrel core runs the programs. It has a 1024 x 16 IHP SRAM as instruction memory and an 8-entry slot table that shares the cycles between threads. The instruction set is in `isa/weave_isa.yaml`.
- **Protocol kits:** each of the 4 kits holds the blocks one protocol needs (timer, 2 edge detectors, sampler, bit counter, shift register, 2 x 32-bit TX/RX FIFOs) and 16 source muxes. A thread bound to a kit fires its actions and waits on its events.
- **Shared pools:** the extras pool (2 timers, 2 shift registers, bit counter, pattern matcher) and the line-coder pool (which includes the fault injectors) are shared between the kits.
- **Packet buffer and pins:** a 512 x 32 SRAM holds long frames. A pin router connects the kits to the pins.

The host talks to the chip over SPI (mode 0, SCK up to clk/8):

| Byte | Write | Read |
| ---- | ----- | ---- |
| 0 | `0x02` (auto-increment) or `0x0A` (fixed address) | `0x03` or `0x0B` |
| 1, 2 | address high, low | address high, low |
| 3.. | data | 1 dummy byte, then data |

Address map (configuration registers are write-only: the host keeps a copy and checks its writes against the checksum):

| Address | Block |
| ------- | ----- |
| `0x0000` | ID (`0x57`); `0x0001`-`0x0002` write checksum; `0x0003` control (reset 0): [0] pin outputs on, [1] sequencer IRQ, [5:2] kit 0-3 IRQ |
| `0x0100`-`0x04FF` | kits 0-3 (one page each): config `0x00`-`0x19`, TX word `0x1A`-`0x1D` (`0x1D` pushes), RX pop `0x1E`, status `0x14` |
| `0x0800` | sequencer: halt / step masks, slot table, kit binding, IMEM load (`0x18`-`0x1B`), PC and register debug reads |
| `0x1000` | line-coder pool |
| `0x1200` | extras pool |
| `0x1300` | packet buffer |
| `0x2000` | pin router |

## How to test

1. Reset the design. Read address `0x0000` over SPI: it returns `0x57`.
2. Write zeros to every configuration page (the configuration flops have no reset).
3. Configure kit 0 as a UART transmitter and route its output to `uo_out[0]`, then write `0x03` to `0x0003`.
4. Load the UART program into the instruction memory and start thread 0.
5. Write words to kit 0's TX FIFO: they come out of `uo_out[0]` as 8N1 frames.

Steps 3 and 4 are spelled out in `test/test.py` (`test_uart_tx`).

## External hardware

An SPI host (the demo board's RP2350) on `ui_in[7:5]` / `uo_out[7]`, and a USB-UART adapter or a logic analyser on the protocol pins.
