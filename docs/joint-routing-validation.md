# Joint P/N routing validation

This report records the local free-router branch's optional joint routing stage and its
validation during the USB3 hub task. It is an engineering checkpoint, not manufacturing
acceptance of the modified PCB.

## Scope and transactional behavior

The search routes both legs from a shared heading-aware ribbon before ordinary nets.
It supports same-layer paths, matched endpoint via pairs, explicit AC-capacitor net segments,
and optional bounded narrow escapes. Narrow escapes keep their actual segment widths in SES.
Candidate and final physical-copper clearance checks use
`DesignRulesChecker.getAllClearanceViolations()`; connectivity is required before commit.
Rejected routes restore the caller's board snapshot. The ordinary autorouter is not counted as
a joint-routing success.

Three-pin connector nets may use a short local branch and a coupled remote trunk. Mirrored
duplicate connector pins can need independent local stitches; their lengths and via counts
are explicitly distinguished from the coupled trunk. Each local stitch has a 4 mm bound.
Unsupported topology, unreachable launches, state-budget exhaustion, timeouts, and rejected
physical candidates remain visible in the per-pair report.

The optional `router.min_trace_width_um` sets a hard floor for automatic narrowing through
the existing board rule. It does not rewrite input copper or repair undersized net classes.
The value rounds upward to a representable whole trace half-width and preserves a stricter
imported floor. This differs from `router.neck_width_um`, a retry parameter that alone does not
bound all pin-neckdown paths.

## Final board result (2026-12-10)

The VL822 hub board (129 components, 425 pads, 20 pair segments, 4 layers) was routed end to
end through the MCP (`pcb_flow_autoroute` with `doImport:false`, independent audits, a
validation sidecar, then `pcb_flow_import_routing`) and imported into the editor.

- JAR `freerouting-joint-888646ae3585.jar`, built from `60edd113` (priority pairs first, in
  `priority_net_classes` order). Single core, seed 1, priority
  `$1N5348,$1N5351,SSRX1+,SSRX1-,HSD1+,HSD1-`, endpoint guides plus 17 power pin escape guides,
  no local connection guides.
- Final job `full-route-03`: kernel COMPLETED in 187 s, 20/20 pairs joint, 0 unrouted, 176 vias,
  output clearance set identical to the 4-item input baseline (0 new).
- Independent audits on the frozen job inputs: all 20 pairs and 21 endpoint paths connected with
  equal transition types; five full TX channels (across the AC capacitors) within 0.127 mm;
  HSD0 paths A/B within the reviewed 1.27 mm branched budget; minimum width 5 mil.
- Editor DRC after pour rebuild: one item, the whole-net HSD0 length tolerance (27.8 mil against
  the editor's global 10 mil). For the branched Type-C pair the whole-net length is not a path
  measurement; the per-path budget above is the accepted gate. No geometry errors.

The first MCP route (`full-route-02`, same parameters) also produced three Slot Region clearance
errors: the MCP DSN preparation grew round NPTH holes for the 0.3 mm board-edge rule but not the
polygonal oval slot of the Type-C shell. That was fixed in the MCP (`dsn_prep.py`) and the board
rerouted; this was not a router fault.

Default-off equivalence was repeated with the final JAR: RC4 and H723, seeds 0 and 1, all four
SES byte-identical to native and no joint stage run
(`E:/HomeProject/free-router/runs/usb3-hub-20261209/off-equivalence-888646/results.json`).

## Earlier board checkpoint (2026-12-09)

The following historical milestone is not the final artifact. The later shared physical matcher,
connector path audit, endpoint guides, atomic return vias, and per-leg obstacle changes require
fresh validation. No final JAR or fully routed modified board has been accepted yet.

The actual 129-component compact-capacitor export is:

`E:/HomeProject/free-router/runs/usb3-hub-20261209/after-compact/work/route.dsn`

SHA-256: `9b474d074f32ef89d1ee7b84d072d1742a8a1647c4cb0f9fa1c6452a98e6e84a`.

It contains 425 physical pads and 20 explicit pair segments. The preceding virtual-placement
probe routed 18/20 jointly with no added physical clearance violations. The two TX0 AC segments
were independently checked, with approximately 0.000003 mm and 0.000002 mm skew, and 2/2
and 0/0 signal vias respectively. These results supported the actual CTX9/10 placement change;
they do not replace a final run against the actual export above. TX1 pre-cap and HSD0 remain
unrouted in that combined probe, and SSRX2 still has 0.452880 mm skew against a 0.127 mm limit.

The modified board has four conservative DSN clearance conflicts from a mechanical NPTH
inflation used during preparation. The actual editor reports no corresponding geometry error.
They must remain identifiable baseline conflicts; a new violation cannot be accepted by simply
subtracting input and output counts. Each final SES has a sibling `<output.ses>.violations.json`
with schema `freerouting-clearance-diff/v1`, exact `inputDsnSha256` and `outputSesSha256`, and
`baseline` and `output` arrays. Records contain `type`, `layer`, and a geometry-sensitive
`identity`. Importers validate hashes and use the complete set difference, reject duplicate
identities, and compare the log's absolute final count with the output array. The engine emits
`Final physical DRC: incomplete connections: N, clearance violations: M` from that same scan.

Endpoint guides are full-width, bounded physical polylines in DSN millimetres, with optional
paired signal vias and `reference_vias`. The latter are generated and checked atomically;
preparation may remove existing wiring, so return vias cannot be assumed to survive an export.
All guided copper, including explicit signal and return vias, remains protected while the true
joint trunk and physical matcher run. CLI callers use the complete compact JSON array string
in `--router.autorouter.pair_joint_endpoint_guides_json=...`, not a filename or the typed-array
field. Strict JSON decoding occurs after settings merge. Tests exercise real CLI parsing and
merge, nested coordinates, inherited return-via fields, malformed input, mutually exclusive
forms, default-off behavior, and physical rollback.

For HSD0, the four paths are U1 to USB5 A6/A7 and U1 to USB5 B6/B7. They must be audited
with separate layer vertices and explicit ordinary-via and plated-pin transitions. Total net
copper length does not measure these branched paths. A previous candidate had 4 versus 2
crossings on its B paths and is rejected. A reused-local-via trunk is under validation; its
acceptance requires all four actual endpoint paths, both skew budgets, and zero added DRC.
Equal transition counts alone do not imply equal EM delay for different hole geometries.

The 90-test regression run `free-router-cli-guide-quality-2` passed. It includes shared-envelope
versus opposite-leg copper and THT rejection, preservation of own-net junction access, bounded
lateral connector launches, typed barrel counts, physical no-shunt matching, endpoint guides,
CLI merge, rollback, minimum width, and architecture boundaries. A new positive CLI test also
caught missing protection of guide/reference vias before length matching; the implementation now
retains those audited holes. CLI packaging, `spotlessCheck`, and both Checkstyle tasks passed.
Two final-local declarations removed the new warnings without changing behavior; the packaging
job `free-router-cli-candidate-package` then froze the artifact below. Existing warnings remain
488 in main and 444 in tests.

The actual-board default-order control routed 18/20 pairs jointly in 34.93 seconds. HSD1 was
connected and matched to about 0.11 mm; TX1 pre-cap lost its bottom escape after earlier copper,
HSD0 failed its four-path spread check, and SSRX2 retained about 0.45288 mm skew. A separate
TX1 bottom-guide route passed with 0.023779 mm skew and two signal vias on each leg. Priority
is required to preserve that escape in the combined diagnostic. These remain diagnostic results,
not a full-board success.

The full-MCP diagnostic candidate is
`E:/HomeProject/free-router/runs/usb3-hub-20261209/artifacts/freerouting-joint-dcbf3386db43.jar`,
SHA-256 `dcbf3386db43cc7e632e8706aed26805231cc72214ddab89249d9537b2c86217`.
The adjacent `handoff-dcbf3386db43.json` binds the exact input, guide, parameter and JAR hashes
and records a complete argv array. `router-params-dcbf3386db43.json` contains the compact CLI
JSON guide value, six-minute job timeout, one thread, 200,000 states and a 10-second search stop
per pair, TX1 priority, 127-micrometre floor, and 0.2 mm minimum meander amplitude. There is no
hard aggregate pair-stage deadline. This candidate is for `doImport:false`; it has outstanding
SSRX2/HSD0 quality questions and must pass full connectivity and independent electrical-path,
power, and physical-clearance audits before import.

After the final artifact is frozen, repeat the four RC4/H723 seed 0/1 byte comparisons below;
the old equivalence evidence predates the later shared matcher changes.

## Historical first verified build

Artifact:

`E:/HomeProject/free-router/runs/usb3-hub-20261209/artifacts/freerouting-joint-6d71d630ee64.jar`

SHA-256: `6d71d630ee6423ed02137afe78bd5ceb2d49f4fdd4c57ef0d52b6353d78fa3e6`

The build keeps the existing branch version. It does not replace the deployed JAR, installed
CLI, or shared user settings.

All computation below used a single worker/core: Java
`-XX:ActiveProcessorCount=1 -XX:+UseSerialGC`, Gradle `--max-workers=1`,
`-Dorg.gradle.parallel=false`, and `--no-daemon`. Independent benchmark JVMs ran sequentially.

## Historical first targeted tests and quality gates

The following 45 tests passed with no failures or errors:

| Test class | Tests | Main coverage |
| --- | ---: | --- |
| `PairJointRouterTest` | 17 | Joint geometry, paired vias, bounded escapes, complete rollback, caller snapshot preservation, connector branches, and default-off behavior |
| `MinimumTraceWidthTest` | 4 | Optional floor, cloning and CLI input, preservation of stricter floors, and real neckdown routing above the floor |
| `NeckWidthSettingsTest` | 3 | Existing neck-width settings |
| `ModuleBoundariesArchTest` | 20 | Package boundaries |
| `SpecctraPackageArchTest` | 1 | Specctra I/O boundary |

`spotlessCheck`, `checkstyleMain`, and `checkstyleTest` completed successfully.
The three new Java files have zero Checkstyle warnings. Existing repository warnings remain
488 in main sources and 444 in tests. These gates were run by the bounded
`free-router-pair-joint-quality` job.

All hooks passed on the changed files, and the localization check passed for 965 keys.
The required `pre-commit run --all-files` completed with one existing CodeSpell failure:
three identifier occurrences in `SkewSource.java` lines 134-136 and a token in
`scripts/build/free-router-native-windows.cmd` line 38. These files are unchanged by this work. Every other full-repository hook passed. This baseline gate failure
remains visible; it was not suppressed. `git diff --check` also passed.

## Historical first default-off output equivalence

The new flags were absent. Four frozen legacy inputs were rerouted with their original
settings: 30 autorouter passes, 4:55 timeout, optimizer and fanout off, automatic neckdown off,
undesired-direction cost 1.25, and one worker. Each output was byte-identical to the frozen SES,
and the joint stage did not run. All four retained the baseline's zero unrouted connections and
four existing clearance violations.

| Fixture | Item-order seed | SES SHA-256, identical before and after | Seconds |
| --- | ---: | --- | ---: |
| rc4 | 0 | `bd395015900cec35f979e605881e8457813181656efd4942e23db35be37f7cc9` | 45.000 |
| h723 | 0 | `6bd0ec3d64367238b08f314558899d004bba2d84c7aa7c52f77326fdaf427a70` | 42.531 |
| rc4 | 1 | `5336ecbd8040db42edafb9b79657d65d869df250ba8aa3127683a7366632646a` | 51.797 |
| h723 | 1 | `79a9e8d9b4e42820c3cd83955a7c98bb1b0389b3a2b3d9b4fa5c52be355a451a` | 51.875 |

Input SHA-256:

- rc4: `468ad712897c1ae9a7fb86829c1b82ad6276dbe32324f59f4df7eee61b1ae8e9`
- h723: `44aa10f747440b70f23af190112057c2971cd3f3a51f82b98fb4af3c6c7d1de1`

Frozen inputs live under `E:/HomeProject/free-router/runs/fork-proto/eq-native/`.
Commands, logs, routed outputs, and the machine-readable comparison result live under
`E:/HomeProject/free-router/runs/usb3-hub-20261209/off-equivalence/`.

This demonstrates compatibility on these four cases. It is not a proof for all possible boards.

## Historical original high-speed board probe

Input: `E:/HomeProject/free-router/runs/usb3-hub-20261209/before/work/route.dsn`.

The original VL822 board provides 24 constrained pairs, including named USB3 nets and anonymous
segments across AC capacitors. Rules use a 9.5 mil trunk width and 6.05 mil gap.
The probe enables 5 mil escapes bounded to 0.8 mm, the 127 um narrowing floor,
80,000 states per layer, and a 10 second per-pair stop. It applies the CLI's synchronous board
preparation before measuring physical clearance.

The final original-board probe routed 21 of 24 pairs jointly in 5.651 seconds. Physical
clearance violations remained 2 before and after; no new violation was accepted. It left 185
ordinary/failed connections incomplete because this probe runs only the joint stage.

The three failures remain explicit:

| Pair | Result |
| --- | --- |
| `IN_SSRX1+/IN_SSRX1-` | No legal paired endpoint escape on the alternate layer after the first-layer search |
| `$1N5348/$1N5351` | No legal paired endpoint escape |
| `HSD0-/HSD0+` | Mirrored connector local stitches exceeded 4 mm; attempted lengths were 7.4712 and 5.3628 mm |

The planned inventory/ECO revision removes the VL160 and its `IN_` pairs. The other failures
must be reevaluated on the modified placement; they are not counted as successes.

Earlier raw-loader probes counted 10 input clearance violations. Eight involved overlapping
netless pads before the CLI's netless-pad connection processing. After the normal synchronous
load preparation, the comparable baseline is 2. The remaining two are existing inner-layer
conduction/obstacle geometry, not new joint-route copper.

Evidence:
`E:/HomeProject/free-router/runs/usb3-hub-20261209/before/work/joint-only-final-prepared.txt`
and the adjacent SES.

## Remaining acceptance work

The full routing run and editor readback are done (see "Final board result"). Joint geometry alone
does not establish USB 10 Gbit/s signal integrity: several original-board pairs still exceed
their skew targets before length matching. Final acceptance must check all required pair
segments, gap, per-segment width, bounded narrow escapes, equal paired-via spans, endpoint
connectivity, physical clearance, and post-matching skew.

The editor import must preserve SES segment widths. A later uniform net-width rewrite would
erase the explicitly bounded 5 mil escapes and invalidate this test. Final plane connectivity,
manufacturing rules, and stackup/impedance review remain separate from the search result.
