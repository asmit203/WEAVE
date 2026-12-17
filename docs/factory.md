# Adding a WEAVE protocol

Pick a named standard from [the priority queue](../PROTOCOL_PRIORITY.md) and
check its framing, timing, and fixture against the nearest starter. The
[catalogue](../PROTOCOLS.md) defines what counts and the evidence levels.

| `--family` | Starting point |
| --- | --- |
| `async_nrz` | UART edge-framed RX and FIFO-driven TX. See Modbus RTU for frame gaps and driver enable. |
| `sync_clocked` | SPI controller with a paired capture kit. |
| `open_drain` | I²C controller with clock stretching. See UPDI for single-wire turnaround. |
| `pulse_time` | IrDA SIR transmit with a pool pulse codec. |
| `line_coded_framed` | CRC-16 append and bit stuffing from the CAN chain test. |
| `parallel` | 8080-style 8-bit write bus with select and write strobes. |

1. **Scaffold.** From the repository root, run
   `python tools/new_proto.py <name> --family <family> --oracle model`.
   Use `--oracle sigrok:<decoder>` to scaffold an upstream decoder check.
   The command writes `protocols/<name>.yaml` and registers its TODO oracle
   and any peer-device stub in [bench.py](../sw/weavec/bench.py).
   `--force` replaces the YAML and the named generated bench hooks, including
   edits inside their marker comments.
2. **Fill the YAML.** Set the title, timing parameters, vectors and FIFO
   encoding from the spec. Read the selected file in
   [protocols/_templates/](../protocols/_templates/) for its lane, pin and
   program defaults. Add the needed lane overrides and timing checks to the
   generated YAML. `extends:` merges params and lane config and appends
   checks. A lane's `pins` map and `program` each replace the inherited
   value in full. The generated YAML owns `pool` and `test`.
3. **Fill the bench hooks.** Have a separate author or session implement the
   reference oracle from the spec and cite its section. The oracle receives
   captured pin levels and returns decoded values for comparison. For
   sigrok, fill `test.sigrok` with channel names, decoder options and
   expected annotations. Remove `test.decode` and its generated oracle hook
   if sigrok covers the full capture check. Use `SIGROK_CLI` and
   `SIGROK_REQUIRED=1` for the proof. For a peer fixture, fill the device
   constructor, return a fixture with `initial()`, `step(out)` and `got`,
   and check the expected device response in YAML.
4. **Run L1 and L2.** In the IIC-OSIC-TOOLS container, run
   `make proto P=<name>` from `test/`. It compiles the YAML, runs the Python
   model and runs the cocotb RTL test. Both simulations use the same vectors
   and oracle.
5. **Sweep and record.** Repeat `make proto P=<name> D="param=value ..."` for
   each claimed role and speed, including timing limits. Fill the YAML
   `roles`, `speeds`, `oracle` and `faults` from the results. Record the
   evidence level and exact passing cases in the
   [catalogue status row](../PROTOCOLS.md). The official count requires
   independent L2 evidence in CI for a distinct protocol.

## Worked example · UART starter check

Generate a UART profile to verify the factory path.

```sh
python tools/new_proto.py uart_factory_example --family async_nrz --oracle model
```

Keep the inherited UART TX and RX lanes, set the title to `UART factory example`,
and use the scaffold's 8N1 format and loopback vectors. In `bench.py`, replace
the body of the generated `factory_uart_factory_example_oracle` with:

```python
return uart_oracle(cap, params, **opts)
```

Run the default and a slower timing point from `test/`:

```sh
make proto P=uart_factory_example
make proto P=uart_factory_example D="period=48"
```

At a 60 MHz core clock those settings exercise 3 Mbaud and 1.25 Mbaud. Once
both pass, the status evidence is UART TX and RX, L1 + L2, existing UART
capture oracle, and no fault cases. Record it against the existing UART
row. The example adds no protocol to the count.
