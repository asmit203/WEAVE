# Verification

WEAVE's `rtl-freeze` tag is `3cf2f06`. The scoreboard's RTL evidence uses `a64c377`, and the freeze tag contains the same RTL. The submitted layout is the GitHub Actions build of `a6c06bc` (tag `milestone-m7-submission`) with LibreLane 3.1.0. It adds the decorative Metal4 signature and has no RTL change. The raw gate campaign ran on that build's netlist. The scoreboard counts 70 standards against a target of 60 and reports 19 of 20 design-set standards at L2 plus raw L3. The remaining design-set standard is `lcd_8080`. [Scoreboard](scoreboard.md) · [Scoreboard data](scoreboard.json) · [Routed design](architecture.md#4-whole-chip-proxy)

## What each level checks

| Level | Test | Recorded result |
| --- | --- | --- |
| L1 | Run the compiled image in the whole-chip Python model. Check pin captures, peer reactions and applicable FIFO results. | Per-recipe verdicts in the scoreboard |
| L2 | Load through the simulated host SPI pins and run the same fixtures against Verilog RTL. This is the simulation threshold for a counted standard. | 75 protocol scenarios passed |
| L3 | Run the pin-level harness on the routed netlist with the IHP cell models and behavioural SRAM. Use the raw four-state result for scoring. | 105 passes and 8 X failures across 75 protocol and 40 fault scenarios. Two NEC IR scenarios were still running at this commit. |
| L4 | Compare each injected fault against a matched unfaulted run and require the expected receiver or decoder reaction. | 40 profiles passed with the Python model and RTL. The gate report records the raw gate verdicts for those profiles. |

[Counting and evidence rules](../PROTOCOLS.md) · [Per-recipe evidence](scoreboard.json) · [Raw gate results](gl_scenarios.md) · [Fault methodology](fault_injection.md)

The 70 counts are distinct standards. The 75 are recipe scenarios, so extra roles and formats can share a count. In the archived JUnit results, `results_<protocol>.xml` contains the RTL protocol cases, and `results_fault_<protocol>.xml` contains one RTL verdict per selected fault profile. The scoreboard records the protocol verdicts and passing fault names. GitHub Actions passed on `a6c06bc` (tag `milestone-m7-submission`): the [test run](https://github.com/asmit203/WEAVE/actions/runs/51519091469) completed all 16 protocol shards and counted 70 standards, and the [chip build](https://github.com/asmit203/WEAVE/actions/runs/51519091454) passed precheck and the top-level gate test. The committed scoreboard reflects local evidence, and the per-protocol gate campaign runs locally. That campaign uses the netlist from the CI submission artifact, identified by its SHA-256. An earlier campaign on the LibreLane 3.1.0rc1 netlist gave the same verdict for every scenario finished so far. The workflow pins LibreLane 3.1.0 so later builds use the same tool version. [Scoreboard generator](../tools/scoreboard.py) · [Test workflow](../.github/workflows/test.yaml) · [GDS workflow](../.github/workflows/gds.yaml)

### Independent oracles and controls

L1 and L2 share stimulus and expected reactions. Where an upstream Sigrok decoder is available, the harness runs it on captured signals. Other checks use pin decoders written from specification sections. The scoreboard names the oracle and identifies independently authored sessions where recorded. The ADB decoder, for example, flagged a 70.02 µs Sync pulse outside the Apple timing window before the YAML changed to 65 µs. See commits `3a3a648` and `5997861`. [Sigrok adapter](../sw/weavec/sigrok.py) · [Spec oracles](../sw/weavec/spec_oracles.py) · [Oracle provenance](scoreboard.md)

The L4 control preserves the route and instruction slots and replaces the injector actions with NOPs. It must pass the clean transaction and differ on a receiver or decoder check. For some profiles the bench also reads a sequencer IRQ code to confirm that the injector finished. The SENT stretch case demonstrates a CRC rejection after a legal-width symbol changes value. [Fault harness](../test/fault_campaign.py) · [SENT recipe](../protocols/sent.yaml)

### Cycle-by-cycle models

Cocotb compares the sequencer, kits, shared blocks and whole-system behavior with cycle models. The tests exercise seeded FIFO traffic, slot scheduling, redirects and register and pin behavior. Directed tests check that a duplicate replays the FIFO head and that FI2 NOSTUFF affects the matching stuffer owner. Four local runs used seeds `2401` through `2404`. A separate protocol trace test compares the model and RTL at the pins on each simulated clock. Lockstep checks the implementation against the model, while the waveform oracle checks the protocol at the boundary. [Models](../sw/model/) · [Lockstep tests](../test/test_lockstep.py) · [Protocol trace test](../test/test_proto_trace.py)

### Sequencer equivalence

A mapped BiSS-C fetch propagated X from the unreset 64-bit register-file window into the new PC during an unconditional jump. With the known inputs fixed at that fetch, Yosys SAT proved the selected PC bit was one for every binary assignment of the 64 free bits. The RTL patch isolates the unconditional target in a dedicated synthesis hierarchy. A second Yosys check compared the two RTL sequencers and proved all 2,060 binary equivalence cells. BiSS-C and SMPTE LTC also passed on the patched synthesized netlist. The cone proof covers the observed fetch and the equivalence proof covers the sequencer change. [Architecture decision D28](architecture.md#1-decisions) · [Sequencer RTL](../src/seq.v)

### Routed gate simulation

The raw gate suite uses four-state startup, the normal reset and SPI load sequence, and the same pin-level checks used at RTL. The SRAM model is shared by both simulations. The raw report contains 105 passes and eight X failures. `nec_ir` and `nec_ir/split_data_mark` simulate for hours and were still running on this netlist at this commit. The scoreboard's raw gate verdict for `nec_ir` comes from the previous netlist, where both scenarios passed. Their new results are added to the evidence bundle when they finish. [Gate test setup](../test/Makefile) · [Gate report](gl_scenarios.md)

| Raw X failures | Binary power-up result |
| --- | --- |
| `avr_pdi`, `lcd_8080`, `mdio`, `mil1553`, `uart_selftest` | 10 of 10 patterns passed for each |
| `irig_b` | 1 of 1 passed so far. 10 of 10 passed on the previous netlist |
| `uart_selftest/framing_flag`, `uart_selftest/parity_flag` | 10 of 10 patterns passed for each |

The diagnostic harness initialises storage to binary values during reset and releases it before reset ends. It checks the submitted netlist's hash and runs the same stimulus and oracle. The patterns were all-zero, all-one and eight seeded assignments from 2401 through 2408. The passes support X-pessimism as the explanation for the raw failures. They cover the tested states. L3 still uses the raw results. [Binary diagnostic harness](../tools/gate_powerup.py) · [Pattern matrix](gl_scenarios.md#binary-power-up-on-raw-failures)

### Signoff

| Routed metric for the CI build of `a6c06bc` | Value |
| --- | ---: |
| Utilisation | 71.74% |
| Worst setup slack at the 60 MHz target | +4.198 ns |
| Worst hold slack | +0.263 ns |
| Setup / hold violations | 0 / 0 |
| Max-slew / max-cap violations | 1 / 1 |
| Routed DRC / LVS / antenna | 0 / 0 / 0 |
| Tiny Tapeout SG13CMOS5L precheck | Passed in GitHub Actions and locally |

The remaining slew violation is on the packet SRAM data input `pbuf/A_DIN[31]`: 0.637 ns against a 0.595 ns limit, in the slow corner only. The capacitance violation is on the flip-flop output `_61770_/Q`: 0.335 pF against a 0.300 pF limit, in all three corners. The same run reports 54 violations against the configured fanout limit of eight. The metrics, violation report and precheck results are in `signoff/` in the evidence bundle. [Routed metrics](architecture.md#4-whole-chip-proxy) · [Residual electrical checks](backlog.md#reroute-with-the-unconditional-jump-selector)

## Reproduce the results

Run the commands from the repository root unless the command changes directory. For RTL, use Bash with Python 3.11, GNU Make, Icarus Verilog and Sigrok. Install a recent Verilator for the longer timing cases. Dependency versions and Sigrok decoder setup are recorded in the test action. The Python compiler, model and tooling commands also run from a local Python environment with the listed packages. [Python dependencies](../test/requirements.txt) · [Simulation environment](../.github/actions/setup-tests/action.yml)

### Compiler, L1, L2 and L4

```sh
python tools/gen_isa.py --check
python tools/gen_cfg.py --check
python -m pytest -q sw tools
python sw/model/run_proto.py sent --fault data_interval_stretch
```

The model command runs both the clean and faulted frames. For the corresponding RTL check and the full RTL protocol and fault scoreboard, run the commands below. The complete sweep is a batch job. [Make targets](../test/Makefile) · [Scoreboard runner](../tools/scoreboard.py)

```sh
(cd test && make proto P=sent && make proto-fault P=sent F=data_interval_stretch)
SIGROK_CLI=sigrok-cli python tools/scoreboard.py --run --check
```

### Lockstep and sequencer equivalence

The lockstep invocation below runs one of the archived seeds. Repeat with `SEED=2402`, `2403` and `2404` for the rest. [Cocotb lockstep](../test/test_lockstep.py)

```sh
(
  cd test
  SEED=2401 ROUNDS=40 COCOTB_RESULTS_FILE=results_lockstep.xml make COCOTB_TEST_MODULES=test_lockstep
  python -m cocotb_tools.check_results results_lockstep.xml
)
```

Using Yosys 0.71, reproduce the sequencer equivalence check from the revisions on either side of the jump change. This is the command sequence from the archived `seq_binary_equivalence.log`, with the inputs taken from Git. It compares the baseline at `2b1f092` with `a64c377`.

```sh
(
proof_dir=$(mktemp -d)
git archive 2b1f092 src | tar -xf - -C "$proof_dir"
mkdir -p "$proof_dir/patched"
git archive a64c377 src | tar -xf - -C "$proof_dir/patched"
cd "$proof_dir"
yosys -Q -p '
  read_verilog -DSIM -Isrc src/seq.v
  hierarchy -top weave_seq
  proc
  opt_clean
  design -stash prior_seq
  read_verilog -DSIM -Ipatched/src patched/src/seq.v
  hierarchy -top weave_seq
  setattr -mod -unset keep_hierarchy
  flatten
  proc
  opt_clean
  design -stash patched_seq
  design -copy-from prior_seq -as gold weave_seq
  design -copy-from patched_seq -as gate weave_seq
  equiv_make gold gate equiv
  hierarchy -top equiv
  equiv_simple -seq 2
  equiv_induct -seq 4
  equiv_status -assert
'
)
```

The mapped fetch check uses the archived `fetch_pc_proof.v` cut, with the captured known inputs already fixed. With `FETCH_PROOF` set to that file and `PDK_ROOT` to the matching PDK installation, run the following. Both files are in `fetch_proof/` in the evidence bundle.

```sh
lib="$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_typ_1p20V_25C.lib"
yosys -Q -p "read_liberty -ignore_miss_func -ignore_miss_dir -ignore_miss_data_latch \"$lib\";
  read_verilog \"$FETCH_PROOF\"; hierarchy -check -top fetch_pc_proof; flatten; opt;
  sat -verify -enable_undef -set-def-inputs -prove result 1 -show-inputs -show-outputs"
```

### Gate results and physical signoff

To inspect existing results, set `RAW_RESULTS` to the directory containing the archived `results_gl_*.xml`, `BINARY_RESULTS` to the directory of `binary_*.xml`, and `RTL_RESULTS` to the directory with the RTL XML and scoreboard JSON inputs. The gate report tool checks that the binary results identify the same netlist as the raw reports. All of them are in the [evidence bundle](https://github.com/asmit203/WEAVE/releases/download/milestone-m8-submission/weave-evidence.zip), with the routed netlist and the signoff and precheck logs. Set `RAW_RESULTS` and `RTL_RESULTS` to its `results/` directory, `BINARY_RESULTS` to `binary_powerup/` and `NETLIST` to `signoff/tt_um_asmit203_weave.v`.

```sh
python tools/scoreboard.py --results-dir "$RTL_RESULTS" --check
mkdir -p test/build
python tools/gl_scenarios.py "$RAW_RESULTS" --protocols-dir protocols \
  --binary-results "$BINARY_RESULTS" --output test/build/gate-report.md
```

For a gate rerun, set `NETLIST` to the submitted `tt_um_asmit203_weave.v` and `PDK_ROOT` to the matching IHP PDK root. The submitted netlist used for the report has SHA-256 `fe32ed028e8702ca228a2a550b33d025be70bed55f4498b3caca8f96608f0acb`. This raw rerun shows the expected X failure on `uart_selftest`. The follow-up command reproduces the ten binary checks for that scenario. [Gate setup](../test/Makefile) · [Binary harness](../tools/gate_powerup.py)

```sh
cp "$NETLIST" test/gate_level_netlist.v
(
  cd test
  make -B GATES=yes PDK=ihp-sg13cmos5l PDK_ROOT="$PDK_ROOT" FST=-none \
    COCOTB_TEST_MODULES=test_proto COCOTB_RESULTS_FILE=results_gl_uart_selftest.xml PROTO=uart_selftest
  python -m cocotb_tools.check_results results_gl_uart_selftest.xml
)
python tools/gate_powerup.py --netlist "$NETLIST" \
  --netlist-sha256 fe32ed028e8702ca228a2a550b33d025be70bed55f4498b3caca8f96608f0acb \
  --pdk-root "$PDK_ROOT" --results test/build/gate-powerup --scenario uart_selftest
```

For the full raw batch, run that Make invocation per recipe with its name in `PROTO` and in `results_gl_<protocol>.xml`. For each recipe with fault profiles, replace `uart_selftest` below with the recipe name. The runner uses a separate gate simulation for each control and fault so every case gets its own power-up. Move the resulting XML immediately so it keeps the gate verdict and leaves any RTL results under their original names in the RTL run directory. Run the RTL and gate batches in separate checkouts or save the RTL XML first. Preserve the failing XML. [Fault harness](../test/fault_campaign.py)

```sh
(
  cd test
  p=uart_selftest
  PDK=ihp-sg13cmos5l PDK_ROOT="$PDK_ROOT" FST=-none \
    python fault_campaign.py "$p" --gates yes --separate-powerups
  mv "results_fault_$p.xml" "results_gl_fault_$p.xml"
)
```

To combine a new raw batch with binary results, record the verified netlist hash in the `weave_gl_sha256` attribute on each raw JUnit root. The binary harness uses all ten patterns for the eight raw failures. The published binary matrix skips the three long NEC IR cases that already passed raw. [Gate report reader](../tools/gl_scenarios.py)

To regenerate the physical run, use a fresh checkout of `milestone-m8-submission` with the local Tiny Tapeout environment described in the scripts. The host command uses LibreLane 3.1.0 and the pinned IHP PDK. It hardens, prints metrics, packages the submission, runs precheck and performs a top-level gate smoke test. The output is separate from the gate scenario campaign. [Toolchain setup](../tools/setup_local_harden.sh) · [Harden script](../tools/harden_local.sh) · [Signoff driver](../tools/ci_local.sh)

```sh
bash tools/ci_local.sh --signoff --committed asmit/weave_signoff_repro
```
