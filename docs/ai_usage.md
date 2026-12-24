# How this chip was made, and how AI was used

I made the design decisions for WEAVE. AI agents implemented them, tested them and helped trace bugs under my direction.

## My part

- **Architecture.** The main ideas are mine: a pipelined sequencer shared between protocol threads, reusable hardware blocks that any protocol can claim instead of one fixed block per protocol, and on-chip SRAM for programs and packet data. [Design decisions](architecture.md#1-decisions)
- **Fault injector.** The headline feature was my idea: a chip that can break a bus on purpose, in hardware, to test how the other device reacts. [Fault injection](fault_injection.md)
- **Flexibility over speed.** I chose to accept a slower implementation where that kept the chip more flexible, because the goal is to load protocols it was not designed for.
  - **USB:** WEAVE targets low-speed USB at 1.5 Mbit/s. Full-speed USB at 12 Mbit/s would leave only 5 core clocks per bit at 60 MHz. [Protocol catalogue](../PROTOCOLS.md)
  - **UART:** the rated top speed is 3 Mbaud, in bursts. All kits share one host link and have two-word FIFOs. Deeper FIFOs would have cost area without removing that limit. [Decision D5](architecture.md#1-decisions)
- **Protocol selection.** I decided which protocol families to include. [Protocol catalogue](../PROTOCOLS.md)
- **Test plan.** I decided how much testing the design needed and which tests to include. Agents wrote and ran them.
- **Direction.** I decided what to build, chose between the options the agents measured, set the target of 60 protocols and decided when to freeze the hardware.
- **Debugging.** When bugs came up, I pointed to the part of the design I suspected and proposed ways to fix it. Agents then implemented and tested the fixes.

## What AI did

- **Implementation.** Agents wrote most of the RTL, the compiler, the models, the protocol recipes and the test benches from my design direction. They also worked out detailed settings, ran the layout experiments and drafted this documentation.
- **Testing in parallel.** Several agents worked at the same time in separate checkouts, each on its own protocols or checks. One agent coordinated them and reviewed their work before merging it.
- **Fault tracing.** Agents also traced some faults on their own. For example, one traced an unknown value in gate-level simulation to the jump logic in the sequencer. I approved the change before it went into the chip (`a64c377`, decision D28).

The main AI tools were Claude Opus 5.5 and Codex (gpt-6.2-sol). Claude Opus 5.6 helped with the final verification run, this documentation and the project site. Git history records all three as co-authors.

The chip was built and checked with standard open-source design tools, which are not AI: LibreLane with OpenROAD and Yosys for synthesis and layout, Magic, KLayout and Netgen for physical checks, and Icarus Verilog, Verilator and cocotb for simulation.

## Time and cost

The Verilog went from first commit to frozen in under four days, and the whole project has commits on seven days. I worked mainly with Claude Opus 5.5 and GPT-6.2 Sol. At API list prices, the logged usage comes to roughly $430, or about $6 per protocol. What kept it small was the design: one set of shared blocks, so a new protocol is a YAML file and not new hardware.

The cost is an estimate from local token logs up to 24 December 2026.

## How AI work was checked

Generated code was not accepted because it looked right. It had to pass checks that do not depend on the agent that wrote it:

- **Independent decoders.** Captured signals go through upstream Sigrok decoders, or through decoders written from the protocol specification. The scoreboard names the decoder and records where a separate session wrote it. [Scoreboard](scoreboard.md)
- **Model against RTL.** A cycle-accurate model and the RTL run the same traffic and are compared on every clock. [Lockstep tests](../test/test_lockstep.py)
- **Proof.** The sequencer fix has a recorded equivalence proof against the version before it. [Verification](verification.md#sequencer-equivalence)
- **Open failures.** Eight gate-level scenarios still fail with unknown values. They stay recorded as failures next to the follow-up runs that explain them. [Gate results](gl_scenarios.md)

**An example.** An agent wrote the Apple Desktop Bus recipe. A separately written decoder then found that its Sync pulse was 70.02 µs long, outside Apple's timing window. The recipe was changed to 65 µs and checked again at both tolerance limits (commits `3a3a648` and `5997861`).
