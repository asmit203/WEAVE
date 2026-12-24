# WEAVE, the chip that attacks the bus

WEAVE is a reprogrammable protocol emulator and hardware fault injector for the Jane Street ASIC competition. It targets an 8×4 Tiny Tapeout slot in IHP SG13CMOS5L at 60 MHz. A host loads a YAML recipe's configuration and sequencer code over SPI. The recipe defines the pin routing, bit timing and bus decisions.

- **Reprogram it.** Apple Desktop Bus uses one recipe to time an open-drain wire, send Listen commands, read Talk replies and detect service requests. [Worked example and board bring-up](docs/info.md)
- **Break a frame on purpose.** Stretch a SENT data interval by one tick. It still encodes a legal nibble, but the receiver rejects the frame on CRC. [Fault profiles and coverage](docs/fault_injection.md)
- **Check the evidence.** The frozen design counts **70 protocols** against a target of **60**. At RTL, **75 protocol scenarios and 40 fault profiles** passed. Raw routed simulation of the submitted netlist recorded **107 passes and 8 X failures**. Each failing case passed with ten binary power-up patterns. That diagnostic covers the tested patterns. [Scoreboard](docs/scoreboard.md) · [Verification and reproduction](docs/verification.md)

Verilog frozen in under four days. 70 protocols. Roughly $430 of AI usage at API list prices. [Time and cost](docs/ai_usage.md#time-and-cost)

[Documentation site](https://asmit203.github.io/WEAVE/) · [Protocol catalogue](PROTOCOLS.md) · [Architecture](docs/architecture.md) · [AI usage](docs/ai_usage.md)

The SRAM power step and example come from Tiny Tapeout B.V. and Ken Pettit. The SRAM behavioural model comes from IHP. Both are Apache-2.0. Ideas adopted from other competition entries are listed in the [credits](docs/architecture.md#credits).
