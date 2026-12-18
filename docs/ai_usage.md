# AI usage

Git history records Claude Opus 5.5 and Codex (gpt-6.2-sol) as co-authors. The entries cover protocol recipes, test fixtures, independent reference decoders, RTL fixes, routing experiments, gate startup diagnostics and the release merge. For example, `da5092f` adds the ADB recipe and peripheral fixture, `3a3a648` adds a separate ADB pin decoder, `a64c377` changes the sequencer's jump logic, and `e702dca` records the binary gate matrix. Claude is credited on the `3cf2f06` merge. These are attributions recorded in commits.

Codex drafted this write-up from the frozen sources, Git history and archived test results. It regenerated the score and gate summaries from saved results and checked the worked examples against the models.

The checks used for this work are visible in the repository. Named-spec pin decoders and upstream Sigrok decoders check captured data and timing. The Python model and RTL run shared vectors, and lockstep tests compare cycle-by-cycle behavior. The sequencer change has a recorded binary equivalence proof. The four-state gate failures remain in the raw scoreboard after the binary diagnostics. [Oracle provenance](scoreboard.md) · [Lockstep tests](../test/test_lockstep.py) · [Proof and signoff](verification.md) · [Gate verdicts](gl_scenarios.md)

The ADB history gives a concrete example of checking agent-assisted work. The independently implemented pin decoder found a 70.02 µs Sync pulse outside the Apple timing window. A later change to the YAML and peer fixture set a 65 µs Sync pulse and rechecked the nominal and two tolerance endpoints. The scoreboard identifies the independent ADB oracle session. See commits `3a3a648` and `5997861). [ADB recipe](../protocols/apple_adb.yaml) · [Independent decoder](../sw/weavec/spec_oracles.py) · [Scoreboard](scoreboard.md)

**TODO(author)** Confirm the human review and acceptance steps for agent-produced RTL, protocol recipes, and verification evidence.

**TODO(author)** Confirm any additional AI tools, models, or material uses beyond the Git attributions, and confirm which design decisions the author made or approved.
