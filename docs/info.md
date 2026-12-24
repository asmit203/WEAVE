# WEAVE, the chip that attacks the bus

WEAVE is a reprogrammable protocol emulator with two hardware fault injectors. Load a protocol over SPI, check that it works, then make a specific bit or edge go wrong and see how the receiver reacts. This is our entry to the Jane Street ASIC competition, built for an 8×4 Tiny Tapeout slot in IHP SG13CMOS5L.

## How it works

A YAML recipe assigns pins, connects reusable timing and data blocks, and supplies the sequencer program. The host compiler, weavec, emits an ordered SPI load image with the configuration and assembled instructions. Loading a different image changes the protocol. The recipe can use a timer to keep exact bit timing while a sequencer thread waits for an event, changes pin direction or decides what to send next. [Compiler](../sw/weavec/weavec.py) · [ISA](../isa/weave_isa.yaml)

Four protocol kits each have a timer, two edge detectors, a sampler, a counter, a shifter and two-word TX and RX FIFOs. A six-thread sequencer shares a 1024×16 instruction SRAM through an eight-slot schedule. The kits can also claim shared blocks for CRC, stuffing, line coding, pulse coding and symbol lookup. A pin router assigns kit signals to pads. A separate 512×32 SRAM provides packet storage. [Top-level RTL](../src/project.v) · [Architecture](architecture.md)

### Add Apple Desktop Bus with a YAML recipe

Apple Desktop Bus (ADB) is a single-wire, open-drain bus. Its command and reply timings are different from UART or I²C. The catalogue marks ADB as a protocol the hardware was not designed around. All the configuration and code that run on WEAVE are in one YAML file. The simulation peripheral and independent decoder live in Python. [ADB recipe](../protocols/apple_adb.yaml) · [Catalogue](../PROTOCOLS.md)

1. Give the host lane one kit and one thread. Route the drive and readback signals to the same pad, `uio0`, in open-drain mode. This lets the program pull the wire low, release it and read the peripheral's response on the same pin.
2. Set the timer to 300 core clocks per tick. At 60 MHz that is 5 µs. In the YAML program, use `SETP` to pull low or release and `WAIT tick` to count intervals. The attention pulse holds low for 160 ticks. Each command bit takes 20 ticks. A one holds low for seven ticks and a zero holds low for 13.
3. Put the command in TX word bits 7:0 and a two-byte Listen payload in bits 31:16. The program releases the bus after the command and branches on the command and line state. It can send the Listen payload, read a two-byte Talk reply or report a peripheral holding the line low for service. The fixture exercises all three paths. The RX FIFO returns `0xA631` for the Talk reply and `0x10000` for the service request. [ADB recipe and vectors](../protocols/apple_adb.yaml)
4. From the repository root, compile the recipe and check the capture in the whole-chip model. The independent pin decoder checks command and reply timing against chapter 8, Table 8-14 of the Apple Guide to the Macintosh Family Hardware. The scoreboard records L1, L2 and raw L3 passes for ADB. [Decoder](../sw/weavec/spec_oracles.py) · [Scoreboard](scoreboard.md)

```sh
python sw/weavec/weavec.py apple_adb
python sw/model/run_proto.py apple_adb
```

This pattern applies to a new protocol that fits the available pin count, timing and block routes. Specify its framing, timing, pin assignments and event-driven program in YAML. Then load the compiled image over SPI. Add a peer fixture or independent decoder on the host when the existing checks do not cover the new protocol. [Protocol recipe guide](factory.md)

### Make a valid-looking SENT symbol fail its CRC

In the `sent/data_interval_stretch` profile, the injector pauses the kit timer for one tick, or 3 µs at the default setting. On the wire, the interval between falling edges for the first data nibble grows from 19 to 20 ticks. Both widths encode legal nibbles. The receiver sees an 8 where the clean control sends a 7. The transmitted CRC still belongs to the original frame, so the independent receiver model reports `SENT CRC mismatch`. The control uses the same route and sequencer slots and decodes normally. [SENT recipe](../protocols/sent.yaml) · [Receiver model](../sw/weavec/spec_oracles.py) · [Fault campaign method](fault_injection.md)

A trigger and a position select where the fault hits. A profile can flip the line, inject a glitch, change delay, stretch or kick the timer, suppress a stuffed bit, drop output or replay a TX word. It can use a fixed position or a seeded selection. The available faults depend on the active route. `spi_target` and `lcd_8080` have no fault profiles. CAN and I²C use timer faults only. FI2 NOSTUFF is covered by directed tests only. [Fault types and routing](fault_injection.md) · [Directed tests](../test/test_lockstep.py)

### Results

| Evidence | Result |
| --- | --- |
| Counted standards | **70**, against a target of **60**. Separate roles, speeds and variants can share one counted entry. [Rules](../PROTOCOLS.md) · [Scoreboard](scoreboard.md) |
| RTL scenarios | **75 protocol scenarios and 40 fault profiles passed**. [Scoreboard data](scoreboard.json) · [Reproduction](verification.md#reproduce-the-results) |
| Raw routed gate simulation | **105 passes, 8 X failures**, and 2 NEC IR cases still running at this commit. Both passed on the previous netlist of the same RTL. Seven of the eight failing scenarios have passed all ten binary power-up patterns. `irig_b` has passed one so far, and passed all ten on the previous netlist. Those runs support X-pessimism as the explanation and cover ten patterns per case. [Gate report](gl_scenarios.md) · [Failure list](verification.md#routed-gate-simulation) |
| Design set | **19 of 20** reached L2 plus raw L3. [Scoreboard](scoreboard.md) |
| Physical signoff | **71.74%** utilisation, **+4.20 ns** setup, **+0.263 ns** hold, **1** max-slew and **1** max-cap violation. Routed DRC, LVS and antenna checks each reported **0**. Tiny Tapeout precheck passed. [Routed metrics](architecture.md#4-whole-chip-proxy) · [Signoff evidence](verification.md#signoff) |

The baseline includes UART, SPI controller and target, and I²C controller and target. The higher-speed profiles include a 1.5 Mbit/s USB low-speed endpoint-zero NAK responder and a 10 Mbit/s digital minimum-size Ethernet frame transmitter. The scoreboard lists the specific roles and speeds exercised. The evidence is from simulation and local signoff. [Scoreboard](scoreboard.md) · [Profile limits](backlog.md#b16-lcd-usb-low-speed-and-ethernet-profile-limits)

GitHub Actions passed on `a6c06bc` (tag `milestone-m7-submission`): the [chip build](https://github.com/asmit203/WEAVE/actions/runs/51519091454) with precheck and the top-level gate test, the [RTL test and scoreboard run](https://github.com/asmit203/WEAVE/actions/runs/51519091469), and the [documentation build](https://github.com/asmit203/WEAVE/actions/runs/51519091468). The CI gate test covers the top-level suite. The per-protocol gate campaign above ran locally on the netlist from that chip build.

## How to test

This is a board bring-up procedure derived from the simulated UART loopback and SPI loader. The expected observations below are predictions for a physical board. [UART recipe](../protocols/uart.yaml) · [Pin-level testbench](../test/test_proto.py)

1. With power off, connect the logic analyser to `uo[0]`. For the optional loopback, hold `ui[0]` high with a pull-up during setup and leave the loopback jumper open. Connect the SPI host and ground as listed below. Select WEAVE on the Tiny Tapeout board and supply the 60 MHz core clock. Keep host CS high and SCK low outside transfers.
2. Pulse `rst_n` low with the core clock running. Allow at least ten core clocks low and ten after release. Use SPI mode 0, MSB first, at 1 MHz for bring-up. With CS low, send `03 00 00 00 00` in hex. The last byte received should be `57`. The fourth byte is a dummy. [Host bridge](../src/host_bridge.v) · [SPI test helper](../test/test.py)
3. Compile the UART image from the repository root. It sets up 8N1 at about 115.2 kbaud with TX in kit 0 and RX in kit 1.

   ```sh
   python sw/weavec/weavec.py uart -D period=521 -o test/build/board
   ```

4. Have the RP2350 or other SPI host replay the `image` list in the generated `uart.json` in order. For a `reset` record, pulse reset as in step 2. For each `write` record, assert CS, send `02`, the address high byte, the address low byte and all the data bytes, then release CS. Wait at least one SPI clock between transactions. The image initialises configuration, loads the program and enables outputs at the end. Replay it after reset or reselection. [Image format](../sw/weavec/weavec.py) · [Configuration map](../isa/weave_cfg.yaml)
5. Allow at least 100 core clocks after the load and check that TX on `uo[0]` is high. To run the loopback, connect `uo[0]` to `ui[0]` at this point. Keeping RX high during loading prevents a startup transition from being read as a start bit. Wait until kit 0 status at `0x0114` has bit 4 clear, then send `02 01 1A FE FF FF AA`. This queues the encoded word `0xFFFFFEAA` for payload `0x55`. Decode `uo[0]` at 115200 baud, 8N1. Expect idle high, a low start bit, `0x55` least-significant bit first, and a high stop bit. [UART encoding](uart.md) · [FIFO byte order](../isa/weave_cfg.yaml)
6. For loopback, wait until kit 1 status at `0x0214` has bit 3 clear. Read four bytes at `0x0218` with command `03` and one dummy byte. Expect `55 01 00 00` in wire order. The low eight bits hold the payload and bit 8 is the sampled stop bit. Pop the word with `02 02 1E 00`. [RX format](uart.md) · [Testbench readback](../test/test_proto.py)

## External hardware

The UART procedure needs a Tiny Tapeout demo board with WEAVE, an SPI host such as the demo board's RP2350, and a logic analyser or logic-level USB-UART receiver. Use a common ground and match the demo board's I/O voltage. The optional UART loopback needs a pull-up and a jumper. [Platform notes](../BUILD_INSTRUCTIONS.md#0-key-facts)

| Tiny Tapeout signal | Use |
| --- | --- |
| `clk`, `rst_n` | 60 MHz core clock and active-low reset |
| `ui[5]`, `ui[6]`, `ui[7]` | Host MOSI, SCK and active-low CS |
| `uo[7]`, `uo[6]` | Host MISO and IRQ |
| `ui[4:0]` | Configurable protocol inputs, including UART RX on `ui[0]` |
| `uo[5:0]` | Configurable protocol outputs, including UART TX on `uo[0]` |
| `uio[7:0]` | Configurable bidirectional protocol pins, including ADB on `uio[0]` |

The board procedure uses the assignments in [info.yaml](../info.yaml). The host SPI ceiling is core clock divided by eight, or 7.5 MHz at 60 MHz. Open-drain profiles need pull-ups. Protocols with separate electrical signalling need the appropriate fixture, such as a CAN or RS-485 transceiver. USB low-speed and 10BASE-T results exercise digital signals in simulation. [Pin assignments](../info.yaml) · [Electrical fixtures by protocol](../PROTOCOLS.md)
