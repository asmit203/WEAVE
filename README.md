![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# WEAVE: protocol emulator + fault injector

Entry to the Jane Street protocol emulator ASIC competition (Tiny Tapeout, IHP SG13CMOS5L, 8x4 tiles).

WEAVE has four parts:
- a host-loaded config table, which wires reusable bit-level blocks into a per-protocol datapath;
- a tiny sequencer per lane, which decides when the blocks act;
- a target of 60+ protocols, all expressed as firmware;
- a hardware fault injector, which can corrupt any of those protocols on purpose.

Status: **M2** (sizing): the silicon in this repo is still the M1 datapath proof (host SPI bridge,
one lane running UART TX/RX built from generic blocks). M2 added every pool block (CRC, NRZI,
stuffer, biphase family, pulse codec, symbol LUT, fault injector, pattern matcher) with unit
tests, and fixed the architecture from hardened proxies: 2 lanes, a pool of 1 + 2 fault
injectors, a packet-buffer SRAM. See [docs/architecture.md](docs/architecture.md) and
[docs/info.md](docs/info.md) (register map).

- Build plan: [BUILD_INSTRUCTIONS.md](BUILD_INSTRUCTIONS.md)
- Protocol catalogue: [PROTOCOLS.md](PROTOCOLS.md)
- Datasheet: [docs/info.md](docs/info.md)

## Credits

- SRAM power step (`librelane_plugin_sram_pdn.py`, `odb_stripes.py`) and SRAM demo: Tiny Tapeout B.V. and Ken Pettit, Apache-2.0.
- IHP SRAM behavioural model (`test/sram_model`): IHP, Apache-2.0.

## What is Tiny Tapeout?

Tiny Tapeout is an educational project that aims to make it easier and cheaper than ever to get your
digital and analog designs manufactured on a real chip. To learn more and get started, visit https://tinytapeout.com.
