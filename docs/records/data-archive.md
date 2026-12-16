# Hardware data archive manifest

The raw hardware telemetry (CSV time series and settle logs) lives
in the operator's private data archive OUTSIDE this repository;
paths below are relative to that archive's root. The small
`.dwells.json` sidecars — the tuning records, dwell verdicts, and
demodulated estimates the documentation quotes — are tracked
in-repo under `data/` (one per starred file below). Checksums are
SHA-256 at the archival date stated by each section; the older tables
below were archived on 2026-07-28. The control-rate sections (`e0/`,
`e1_prod/`, `e1_cal/`, `r4_bounded/`; checksums taken 2026-11-04)
are kept on a separate volume of the same private archive; their paths are
relative to that volume's project folder. The learning-study sections
(`learning-ilc-20261112-224931/`, `learning-ilc-20261112-234148/`,
checksums taken 2026-11-19; `learning-fel-20261119-220423/`, checksums
taken 2026-12-11) are kept on the same separate volume; their
paths are relative to the learning study's own folder there. A citation in the project records
is verifiable by checking the named file against its hash. Project
records and code comments cite these datasets by
bare filename (e.g. `track8.csv`, `pass1.csv`, `p1_j1_survey_r2.csv`)
— every such name resolves to a row in the tables below.

## `m8-tracking/` — M8 torque-tracking runs (2026-07-21)

| file | role | sha256 |
|---|---|---|
| `track.csv` | M8 bring-up tracking run (development) | `77103401ff5b98748220e9dcac06d678efa5f2fa75e5806f28552f17a0887534` |
| `track2.csv` | M8 bring-up tracking run (development) | `03d0a1fb0f8315bcfff696a8058f1e65f8b311e4ab4c04aca1b38778f84950fe` |
| `track3.csv` | M8 bring-up tracking run (development) | `b781db3606148f5710e0d732ee1b238cb2f145cf4f395fa6c797b0b30463ebb9` |
| `track4.csv` | M8 bring-up tracking run (development) | `0cebc358e014f4594722ac91163c9e422ded67c57570a0abc70f642ec2a1c214` |
| `track5.csv` | M8 bring-up tracking run (development) | `a156b5a505b79ef41763f7c743f48ab4a27fb82888ea6845c4f72413df2d54c3` |
| `track6.csv` | M8 bring-up tracking run (development) | `73ff4d00d12b2d029fa4ceb1e26eb895f6ab62aeef98ea2937b043ff4960b5d1` |
| `track7.csv` | Run 7: full-scale ~4-5 Hz oscillation evidence; P2 anchor source; cited in theory/computed-torque.md; input for the documented reopening path | `7daa40b87a44e5115643a3d5d5c0a4b75eefb5decd223bacc1aec328b68e9db6` |
| `track8.csv` | Run 8: full-scale oscillation evidence (manual power cut); cited in theory/computed-torque.md | `b64d079636c8c5803e60b5556e7e1d5f27e6580ab35bd5741d570f93c4bdc7cf` |

## `pass1/` — Pass-1 instrumentation validation (2026-07-23)

| file | role | sha256 |
|---|---|---|
| `pass1.csv` | Pass-1 instrumentation validation at scale 0.5; cited in history.md (pass-1 evidence); P1 anchor source | `a33b8efcde6acd3d7313f5eb190fb84768a8d38d3cd4a53e70ee287ffca0177c` |
| `pass1.csv.settle` | Settle-gate log of the pass-1 validation run | `b7caa9b04f251372ec65f1dc210cc986cce9d5ee3cf1d1200144e2b790575df9` |

## `p1-holds/` — P1 hold diagnostics and qualification (2026-07-27)

| file | role | sha256 |
|---|---|---|
| `p1_hold_s050.csv` \* | Hold-diagnostic session 1 at joint-0 scale 0.5 (log overwritten twice before unique naming; final run only) | `3a5fbd091d8313992077e6421d23de2710d4e56d6a57bc2ec721125e967c9691` |
| `p1_hold_s050.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050.csv.dwells.json`) | `edb4919cff42eb265fe5a2ab1f41cadc3c5e135dd65ce846cf3c5c86e31d94a5` |
| `p1_hold_s050_r1.csv` \* | Hold session 2 run 1 (live integrator): joint-2 integrator-stiction hunting | `87a01a57be2cc5c3708a0adfbf7e9c7deee0631c679258f9aebd07352702b197` |
| `p1_hold_s050_r1.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_r1.csv.dwells.json`) | `89b12f22a471cf10c28cb4aa2ca0e79076e11421bf0d3abfb96889fa7430b2ec` |
| `p1_hold_s050_r2.csv` \* | Hold session 2 run 2 (live integrator): hunting recurrence | `8e91f48a431734531684549f557d8f0666b930f4b78c5b303d51b9d75a80909d` |
| `p1_hold_s050_r2.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_r2.csv.dwells.json`) | `7b058704c9d08dec10e951baebaf8f84be1895b2663fa491ebf1630fc8187822` |
| `p1_hold_s050_r3.csv` \* | Hold session 2 run 3 (live integrator): hunting recurrence | `fceefa570b83f36085637577ba40dbfd3cbb9ff1cb61bf7305fecf80f52175e6` |
| `p1_hold_s050_r3.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_r3.csv.dwells.json`) | `61cdf4aef3d01e68dfda9f99c6cf08d107a01b6857932dd8ab5e3598c107cc7e` |
| `p1_hold_s050_fz_r1.csv` \* | Frozen-integral qualifying hold 1/3 PASSED (30 s) (sidecar predates bias recording — analyzer refuses it by design) | `309460038b22681c62985f20e0bcc8888c71fe7cde6411b973feb64ab7f6d7e4` |
| `p1_hold_s050_fz_r1.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_fz_r1.csv.dwells.json`) | `59dc021ef89bdd11c7ff056c43c33099b74f84df38dfddfe4908d1921715acc0` |
| `p1_hold_s050_fz_r2.csv` \* | Frozen-integral qualifying hold 2/3 PASSED (30 s) (sidecar predates bias recording — analyzer refuses it by design) | `a8e9319369a269f7507de86aedd2a3318fdad4bbec8c9f4a74e7c6d21c6ec4be` |
| `p1_hold_s050_fz_r2.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_fz_r2.csv.dwells.json`) | `00031606dc4a784d158dccf9700c43b538a260ece3fee1527974be64c5962677` |
| `p1_hold_s050_fz_r3.csv` \* | Frozen-integral qualifying hold 3/3 PASSED (30 s) (sidecar predates bias recording — analyzer refuses it by design) | `7d212604bff0c2a6e2d5d67afd9bc87614d628c2f77a6830b10d282fbcd7b93f` |
| `p1_hold_s050_fz_r3.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_s050_fz_r3.csv.dwells.json`) | `4ac40feb740937f1c55d272078c8af31409abb3a482a11834e7c3d5e0beedcfb` |
| `p1_hold_prod_r1.csv` \* | Production-path equivalence hold PASSED (30/30 s) | `8902128f52e8dc9e7ffbce555459f765030dfdf5df6fdf8f9e87cd88000838f9` |
| `p1_hold_prod_r1.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_prod_r1.csv.dwells.json`) | `d18f28dbd79dcf45a867eea4aa27ab58441f646e6be4821eba45ba1de360d0bd` |
| `p1_hold_prod_r2.csv` \* | Re-qualification hold under per-joint latching (integral_policy 2) PASSED | `1f549c5ea6ae3aa70f7074b45f1a7aebf5892d28937b1d3970fd6d7d22e68dde` |
| `p1_hold_prod_r2.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_hold_prod_r2.csv.dwells.json`) | `9d2814e52a4ea0e2039fc9cdd8f83481b8cb415663c7f1a3e45ff02d296ddd07` |

## `p1-ident/` — P1 joint-1 identification and amplitude pilots (2026-07-27)

| file | role | sha256 |
|---|---|---|
| `p1_j1_survey.csv` \* | FAILED first production survey (capture timeout, joint-3 winding) - NO probe data, never analyze | `c77e70e9706ec6274fcaa44d6f4feaf4c8433c3afa00a4e47e26641f6fe11cc9` |
| `p1_j1_survey.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_j1_survey.csv.dwells.json`) | `6c448b7599de088e50cf68e98b17e91844666435b63850970ae4400d3e166c82` |
| `p1_j1_survey.csv.settle` | Settle log of the failed survey attempt | `e62d806a40f559a817b34fdb18376ab9dbcea53473e9d25242cb818750a043fe` |
| `p1_j1_survey_r2.csv` \* | The null survey: joint 1 tick-frozen through 13/16 windows; cited in history.md (identification closure) | `0a905c086ce312f549f2dcaa0a9796eedbc30f2f65969982144eed830dd44a95` |
| `p1_j1_survey_r2.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_j1_survey_r2.csv.dwells.json`) | `60f7d80b447417ee5065dd0c3c1ca14ad3cbc1aff06d78a9bb6d383ee9a6ecd6` |
| `p1_j1_amp020.csv` \* | Amplitude pilot 0.20 Nm at 4.5 Hz (null); cited in the Closure | `054214d7955e597d2e3b46aecf4c7383a09912c6382dd6f21c13b36a96d1ea78` |
| `p1_j1_amp020.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_j1_amp020.csv.dwells.json`) | `5bb21d33cdad779b56317c43c3613f5cde62bac259a35ab0ab5c5e6e29104f5b` |
| `p1_j1_amp025.csv` \* | Amplitude pilot 0.25 Nm at 4.5 Hz (null); cited in the Closure | `36a9c554c6f3db77e233fa78f759a2b6367f76faab577f97b1c52484b3d2deaf` |
| `p1_j1_amp025.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_j1_amp025.csv.dwells.json`) | `5ead36919a419d8fbc08628ee3c92e0751e872c44fee7e50a6a69a189fa9a2bb` |
| `p1_j1_amp030.csv` \* | Amplitude pilot 0.30 Nm (hard cap) at 4.5 Hz (null) - the stop condition; cited in the Closure | `74cdf8e9a6bbcd5be17a55ccc0c10795b6f89e29334526bcc5189335e10964e1` |
| `p1_j1_amp030.csv.dwells.json` | sidecar of the above (also tracked at `data/p1_j1_amp030.csv.dwells.json`) | `b004cbcfc73111bc38f5e84efb740b3d8c8c9c78f7d9f98e7204b03a1d371a11` |

\* the run's `.dwells.json` sidecar is tracked in-repo under `data/`.

## `incidents-2026-07/` — parked-controller incident telemetry

Evidence of the two incidents that parked the current-mode
controllers; cited by `docs/records/history.md`,
`docs/hardware/bringup.md`, and the theory chapters. `track9.csv` was
logged as `track.csv` and renamed at archive time (the bare name
collides with the M8 entry above; the numbering continues runs 1–8).

| file | role | sha256 |
|---|---|---|
| `track9.csv` | 2026-07-28 x7_track scale-0.5 attempt: settle-phase pan anti-damping at 4.33 Hz, manual power cut; the run's (nearly empty) tracking log | `9969dc95a14f70b97a97fa89657623e5bc6ad12678c298259be4c317f311a7ca` |
| `track9.csv.settle` | settle-phase telemetry of the above: the 4.33 Hz growth 50 → 350 mrad p-p; basis of the settle-incident investigation | `ab599c6dbaf1e3ca5afa74b6bb055e7adae3ddfebf17c96ca6a2c87383a4d641` |
| `float1.csv` | 2026-07-29 FAILED x7_float test: untouched arm climbed upright (peak ~2.37 rad/s); basis of the M-GC0 addendum (history.md, gravity calibration) | `6e0f72a74adaf5db129053a37ceb1724e60b738181ff1c23b01156012247b6fe` |

## `gravity-calibration/` — M-GC3 calibrated float tests (2026-07-30)

Evidence of the gravity-calibration remediation's hardware milestone
(`docs/records/history.md`, M-GC3): the vendor-scale
configuration, marker-first release, displacement-bounded acceptance.

| file | role | sha256 |
|---|---|---|
| `float2.csv` | M-GC3 acceptance run: PASSED all four preregistered conditions (peak speed 0.024 rad/s, displacement 0.0123 rad, zero gates/clamps, final-second drift ≤ 0.0015 rad); marker 4.080 s, window complete | `de1f1a3b333b26534b5617d5494a9c194e6e9c4555e32fcbeb81c7b02141fbf1` |
| `float3.csv` | M-GC3 back-drive feel-check run (operator back-driving during the window — NOT acceptance evidence): reported distinctly lighter than the 2026-07-29 failed run; zero gates/clamps, 503/503 accepted | `f09057f289066be6d60a9154c97f71ba141e7daccd8b993670ba0df3da7726fd` |
| `feel_j1_diag1.csv` | Reviewer-authorized gate-free j1 diagnostic session (2026-07-31, v2 instrumented log: event marks + raw counts; NOT acceptance evidence): VALID — `--feel --gate-free` passes, 6001 rows, 9 operator event marks, zero clamps/gates on every axis. Findings: host goal smooth (max 4 counts/cycle over the whole run); static current delivery clean (stationary error ≤ 7 counts at goals up to ~300 counts); all 93 present-current steps > 30 counts (max 73 ≈ 0.47 Nm nominal) occurred DURING motion, none stationary — breakaway/reversal transients; the two most violent in-window transients coincide with the 31.15 s / 34.93 s notch marks | `cd7a2ddac280e2b313213e6c6fc789849e4930c51c98d9398494a755ecf2ba6f` |
| `feel_j0.csv` … `feel_j6.csv` | M-GC3 per-joint back-drive sessions (feel-check mode, one target joint each, bidirectional coverage log-confirmed on every target; NOT acceptance evidence). Reviewer disposition (2026-07-30, supersedes the preliminary stiction attribution): subjective feel FAILED on j1 (random notchiness; power-off check clean, so torque-ENABLED — suspects XM540 current regulation / load-dependent drivetrain friction / cross-axis j3 gate discontinuities (18 gated cycles in the j1 session, ≈1.01 Nm zeroed ~33.6 s while j1 was stationary — uncorrelatable, no event marks), NOT the gravity model: the trajectory replay agrees within ≈5 % near the high-command extreme; lower-load trajectories show amplitude ratios differing ~10–12 % with small absolute differences) and inconclusive/failed on j4 (hand-guided positive tendency; likely compensation-induced — replay shows rtctrl at ~1.4× the vendor model's twist amplitude, within 1–3 goal counts); j3/j6 pass (symmetric rigidity). Zero clamps, all submissions accepted; position gates by axis: j0 92 / j3 18 (j1 session) / j4 853 / j6 91 cycles (endpoint dwell) | j0 `290b95c786003e7a0c5666c65749a85d9a992d16457dfca16a02ee118f3c5ec6` j1 `d33b607c68c3a8eb2a2c4b354e69ffb56c43ddf674725aca8b92143dd7aedda8` j2 `b01a7299cf77fed9710097175530d3275afad39eacbb7d17d244e98f9bf45e73` j3 `2a5901b2dcad29499ae49d809112bb8977dc22c56b83ef4d387d4cefc1219316` j4 `b8af89f405ec5e4d668a90da14b6a1c2614ddaa035ff49667d454253712b6327` j5 `1ae7c471a86455d90937e864a6c963313147ddc66e60959919fdde23cb37fb26` j6 `3902dbcc17fc7c9b8aacb2577e2bc143da767ddbb8c660071ec1277407a565b6` |

## `follow-cbp-gain-sweep-20260827/` — servo-side gain sweep (2026-08-27)

Complete x7_follow simulation and hardware bundles for the position versus
current-based position comparison and the subsequent CBP gain sweep. The
archive also contains motor dumps, derived comparison plots, all intermediate
TOML configurations, and patches recovered from the reflog after the accidental
hard reset. The selected tuning and rejected alternatives are summarized in
[history.md](history.md#current-based-position-gain-decision-2026-08-27).

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Archive-wide inventory for 258 files (138 MiB); verified after copying from `backups/` and `/tmp` | `15e9749ec614e2e6d64e58b919b6e3790ca2b873cf38812568040968db7d83d4` |
| `README.md` | Decision summary, run inventory, source locations, and recovery notes | `bb15f9b844090abb1c8a86f1fbf1240ae21b0a1b00fd58aba171a38b8a32b8d5` |
| `follow-cbp-75pct-d-id5-p900-20260827-181857/manifest.toml` | First run of the selected tuning | `7e486653a024f8ca2becea728e757a744e7055ae937c632a2d4d55dffbded4cf` |
| `follow-cbp-75pct-d-id5-p900-20260827-182554/manifest.toml` | Selected-tuning repeat 1 | `74fdee3492f5084db5023725e7fac9aaa142c2a576e03d98a5189dcae12d0b61` |
| `follow-cbp-75pct-d-id5-p900-20260827-182636/manifest.toml` | Selected-tuning repeat 2 | `cc49732bd514ea66009a66290885efa8017b636510df74f39c5da000f1cda856` |
| `follow-cbp-25pct-d-20260827-192302/manifest.toml` | Rejected 25% D test | `0bd4e44f76fd7d9d26f10968bab278f638b2b8f1845da183ab5806816889072e` |

## `teaching-playback-20260828-143834/` — manual teaching and playback (2026-08-28)

Complete bundles for torque-off and calibrated gravity-compensation teaching,
the position/CBP dynamics simulations, and the corresponding hardware
comparison. The archived playback bundles use the torque-off taught trajectory;
the gravity-compensation teaching bundle retains its separately confirmed
trajectory and full-session log. Derived planner, simulation, and hardware
comparison figures and CSV summaries live under `analysis/`.

| file | role | sha256 |
|---|---|---|
| `teaching/manifest.toml` | Successful torque-off teaching: 1,924 raw samples, 1,152 ZVS frames, 11.520 s | `15a189f03964c7d68f4efcefb8d315b29970cac2974cda0378c3b09d0c6b43a6` |
| `teaching-gc/manifest.toml` | Successful gravity-compensation teaching: 2,514 raw samples, 1,216 ZVS frames, 12.160 s | `43b6b788dd4238a5c2337b60164abcc765d9a967be37e53fb12b9ad9d1733b06` |
| `simulation/position/manifest.toml` | Successful position-mode dynamics playback | `4961c4617dbdbec4d84af6fbaa8348101a6826b3663b429b7be5d28bc03d8483` |
| `simulation/cbp/manifest.toml` | Successful CBP dynamics playback with the selected tuned parameter input | `e54d6be7ded4c9d4d5bdc5638b26f3aa3a43e654ca49a46ad947648e3cc3001f` |
| `position/manifest.toml` | Successful position-mode hardware playback | `2e4f68d7f047a34ce92340b3b80db2c5846edbdd705bf800c1af29367aaba475` |
| `cbp/manifest.toml` | Successful tuned-CBP hardware playback | `74c2475f3e976eaf96a3270f5983eccff0facdfdc6200be7c0a406d263026f92` |
| `analysis/hardware-comparison.csv` | Per-joint hardware RMS and peak error comparison | `247abc0a34b612e3e5e778df848b76c6af7189ac4f9b3c2183335eab78f999ab` |

## `e0/` — control-rate E0 inventory (2026-11-03)

The torque-off inventory and the servo parameter baseline taken before E1;
cited in [history.md](history.md#control-rate-exploration-e0-and-e1-2026-11-03).
Archived 2026-11-04 from the copies kept untracked at the repository root.

| file | role | sha256 |
|---|---|---|
| `rate-e0-inventory-20261103.toml` | E0 inventory (`x7_bus_timing --inventory`): servo registers, adapter, latency timer, kernel and governors | `0fac4473549fbd3db8a62c63eb074bf799dcb3e9333bcebb80b0297bd752a5c6` |
| `x7-baseline-20261103.toml` | Servo parameter baseline (`dxl_inspect dump-params`, raw units) from the same session; records Return Delay Time 0 on every servo (B1) | `074077e022e3310fc2eb148fe9f446458a70a6658ac47010645ca0c294960ebd` |

## `e1_prod/` — control-rate E1 production traffic, legacy read path (2026-11-03)

33 torque-off probe runs of 60 s (`tools/e1_prod.sh` at `dba323d`), three files
each; the climbs stopped at the first clearly failing rate, so there is no
1000 Hz run and no loaded 500 Hz run. Exploration only, never acceptance
evidence; cited in [history.md](history.md#control-rate-exploration-e0-and-e1-2026-11-03).

| file | role | sha256 |
|---|---|---|
| `rate-e1-prod-cbp-100hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `58e55c57ffceef676a0d563a8800e2b5c7814d934d71f44eebe27c25773d4f03` |
| `rate-e1-prod-cbp-100hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `54d99690901eaa4a6524c82680e2b91a594a2ab17b43a00749f72cc71d13347e` |
| `rate-e1-prod-cbp-100hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `8ad66b8d2f17c5545324ff4e73ef94083f7e2c7ccedfabb32e8fbf537f2808e0` |
| `rate-e1-prod-cbp-100hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `b78e71883938f6ca60c1549a6c0febc60b91bafe911130bd18d3ba48303f35d3` |
| `rate-e1-prod-cbp-100hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `10f313cb5be9619854ef2b118af5cebe75205f58fe7005939c3c98fe4115a4aa` |
| `rate-e1-prod-cbp-100hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `7a358b86e2d96d05c549fd1ba569fd63edf725d3f5fb0f0f6e358e2bfe7ef06c` |
| `rate-e1-prod-cbp-100hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `fd6cb51fae5f2ea09cbe9f021bfc2dbc49dda4cc83986975e23b4d0435a06d74` |
| `rate-e1-prod-cbp-100hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `c3cf685831669f66039d14414da2e9dd3b8e62cea79c1ae40a02e3fff6cc3349` |
| `rate-e1-prod-cbp-100hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `c1b6c294c528f5383b32c896660d6425ed0e823c961dc7939150d9529b8ecc76` |
| `rate-e1-prod-cbp-100hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `c71afd97514c2dfbaacc8133a1d0611e5ae9b5fe92a706efc52b125bfe310a08` |
| `rate-e1-prod-cbp-100hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `e6fed7e52803c4e934c4ced5aeb35c4fe8e89843fa1869ef5b213f3b9f03ee7f` |
| `rate-e1-prod-cbp-100hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `b1c074b7c30e8219d422b0fc4b93c4dee4cd6a098d665fc1c45d632ae722a8d5` |
| `rate-e1-prod-cbp-200hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `8a8fbe57256f1ccd3a242739359597c010e020d2c43a5c4495d379b71db7949f` |
| `rate-e1-prod-cbp-200hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `44701ff56e484f119180b1e4a58abbf01d3132dab39e5654969d7c6ce66a8168` |
| `rate-e1-prod-cbp-200hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `3f0afe2bba7603ee45d6d9251cf7c9007bfbfa25a4228fbb66edeb2544ea7d5d` |
| `rate-e1-prod-cbp-200hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `f0bac077455f61744f9a8082894f9205234cc2a1af1f133250a31c428e32324a` |
| `rate-e1-prod-cbp-200hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `87655640b669f7d205455c892071a04df069f615c670b7a6ba024cbf40b59243` |
| `rate-e1-prod-cbp-200hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `cb75268b6d0500994faa99095cdf739447f8ceec1d47580cbfdba17a0ade957b` |
| `rate-e1-prod-cbp-200hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `053aa593e4bea35a25477c70d9ae48dc26e5cb0e0e4e561df481d49af0a1e557` |
| `rate-e1-prod-cbp-200hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `b48046646069698f1d88229a21aafd6535511bc28db5ce3a5c5bfb5e339157cc` |
| `rate-e1-prod-cbp-200hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `2922a58535c26e4f061ca63bbca62a72c4260d389ec63e971483031794201988` |
| `rate-e1-prod-cbp-200hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `6f98709604a4d73689af63a06d87fa8819d8df1032b6d62201d2e379dd9f00ed` |
| `rate-e1-prod-cbp-200hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `580f248abe267b8245270c2c14e098715b661aa3976d776be2e005a9b185061f` |
| `rate-e1-prod-cbp-200hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `65bc0d9ad30bfe3b47cfb7465433ebf49b5e19ff6fce7f4fabfe9631f7991842` |
| `rate-e1-prod-cbp-500hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `5f8934a28807d8f253dfe975d92785fdeb708ac3bd35e3d814495843fee66c07` |
| `rate-e1-prod-cbp-500hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `cc5511824fe0e122167a4c77717cae60768715dfbe2e36dc75b0865635d4b9a1` |
| `rate-e1-prod-cbp-500hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `4a4765039df5d680a4813aaf62d3336980453907eff967c92f77bbee4be0183f` |
| `rate-e1-prod-cbp-500hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `bca139160acd23370e9ca680bd3fe5f38c4bdb16b2453dd3c15248397f839299` |
| `rate-e1-prod-cbp-500hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `33b2358e7ad5420159648847b34e3137a54f71b56c7e958648a23b6f04e56e78` |
| `rate-e1-prod-cbp-500hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `2429f5a62269df2c1be6b564a386dace92bcd0f00b62acdda94ff259859688be` |
| `rate-e1-prod-cbp-500hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `1cbd0749dcc1ca249ba9dcc09d05824dc221aece840f716153878db71a1ea61e` |
| `rate-e1-prod-cbp-500hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `c3655844185714c87db896530bb1123e3d87a0d0fa67cb1273ebf6fc1343a835` |
| `rate-e1-prod-cbp-500hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `bc6a4b5515d632f8ae31927ac926b03d7d2ab0c05a9e6f8850f22c8fba64a9f7` |
| `rate-e1-prod-current-100hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `6382d2e118666edbf6172f79d72688e0b53b7af28a58e2b1d64025a53efee2f0` |
| `rate-e1-prod-current-100hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `e97404c266999289e41bbd26ffe5c1c95adf5bb4e23f7b7be591c3851b523770` |
| `rate-e1-prod-current-100hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `58cbe08ce001f87ea651ca2c8e47c58e9109bcd27129ca4ed77b4c579343b42f` |
| `rate-e1-prod-current-100hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `aa113e6c7d37684b5f2b9ea221979abc2070b244d27b2ffd7d0e55f702dd8645` |
| `rate-e1-prod-current-100hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `95c1afba85c13ab99972ea5005cc3c68a864917d4956b963bac9190e7b8c021c` |
| `rate-e1-prod-current-100hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `e1195b131d49939236dffbc2bc9ac015d8a1440d976e34ae227d38db7ca2da38` |
| `rate-e1-prod-current-100hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `fc61dd5cb1a8a31c78dc4aa004ebb2092ca43ba8bf5d0eadf502beaa17e1e038` |
| `rate-e1-prod-current-100hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `49228db5fb4f4006faf3556bce0635a7365cf982d4c0f2ab28ecc66c87237868` |
| `rate-e1-prod-current-100hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `55f08a1687d930e4e1d5b5f48708f2f68df8dc6f1af858974194bd8692946f75` |
| `rate-e1-prod-current-100hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `79635c97001e948e3734e7c1df80a5ebedd2704a8cd218ddf115d9eea5cd44a4` |
| `rate-e1-prod-current-100hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `e885ae930e56131ac2a26b41f5b57919a6bd7d1f0f286bd86fd8c8a7df0a9888` |
| `rate-e1-prod-current-100hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `c77f73b5d544a2e3a6655b8b45a3964bf38bd72fbe86398c30a2bb4c21e7ad3b` |
| `rate-e1-prod-current-200hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `24d770282353f74c92bce6183f5ab2d0524a7c2ca56f5cef77a1add0952c1078` |
| `rate-e1-prod-current-200hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `9877959ec4b42cea2d3ae63d1185f764d3420943fec7ef498ad6b07b3ecdbcbe` |
| `rate-e1-prod-current-200hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `d9d359d173bdd511e7c264d51e455b81c9a6961476b4d41a4970d6b19eda4556` |
| `rate-e1-prod-current-200hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `8d0cda714a801137e1f1fa0f59f3162d9f3de2e64a383073ae9f58688f36e9ec` |
| `rate-e1-prod-current-200hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `846ad7f7a662a331b0ee04a8bc250eabe789b5e3e8686af66cfa3c988a89f1cb` |
| `rate-e1-prod-current-200hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `30f79c3269cccb194a386d9ebe201908f7807b42ba06c1c938f3943577e97cb8` |
| `rate-e1-prod-current-200hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `d33c4c86694f205d5e2279481e3d9afef6ef479a8f65fc3c27860e0bfcbe2323` |
| `rate-e1-prod-current-200hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `21d843b0d5fde7f6797dabb47559823c7b112eddc9975606b89ae8b91c019614` |
| `rate-e1-prod-current-200hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `3bdca88efec0bcca797b28f038de14fb3f99a402e09a1bf8f8fe0cb8362f2936` |
| `rate-e1-prod-current-200hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `d64774f3ae974df49cbeeeb1d6ae2111442c2491010ffd654043e9c78588bdab` |
| `rate-e1-prod-current-200hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `00f9eadc218e8f86e8f72ba3cdd5ffd51e31b36e3fe0ccc98aafd563524fbd74` |
| `rate-e1-prod-current-200hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `4d154c61cc608831e668a74029962adb4886f4631f939f6f9c44d49d60256438` |
| `rate-e1-prod-current-500hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `1a763d7b0d60a3af459de1976ea82f459221e3d4d9d7a9ca4283e53be9a51771` |
| `rate-e1-prod-current-500hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `b60e933a6b49b49395bd2e59873e8376e785da0a1291868309195d0312418c5f` |
| `rate-e1-prod-current-500hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `22cf27cbedacfbc9f402d5ca2a1fb31edf7b684a7a3c22a8f1546d3e47f11062` |
| `rate-e1-prod-current-500hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `2f0e4d5cc38b83345a71ff76a3679bee520117e27273935c5139aa8b06140d38` |
| `rate-e1-prod-current-500hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `f4e8d5e7f1ff53c34b79ffa1b21f1fc31a14956daef3dd271632474325e3c952` |
| `rate-e1-prod-current-500hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `1d032d2a49b8d66a9f5311b17db8f196a41e39483a6113ddd2859aa0bfcfbfa4` |
| `rate-e1-prod-current-500hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `1bef59e06504b42fd559aab5e2d306d8df35264c4c7f5948be2c3327afb3d059` |
| `rate-e1-prod-current-500hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `66772f88cd35f45482dfd8e2db46c51bd512e788fd96aad29309e6d215679b10` |
| `rate-e1-prod-current-500hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `e2e6141fa9b79a7fb5aa55397cdd4397df33a6a40897fa13a93e9c18b37098d5` |
| `rate-e1-prod-position-100hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `dd296593e30e34b2567bc2b01c8659c55e66c27689eb6cb107f314eec85792ba` |
| `rate-e1-prod-position-100hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `3933e486e5e3f80edb2c0ec322bb73fae15450051710a4d1f3a28df867457e53` |
| `rate-e1-prod-position-100hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `66cb7f1958a340509c85d5a1a79f85ee880763f28254636cbe9b483be36d0b9e` |
| `rate-e1-prod-position-100hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `d427329cb4c77e98162b3c20e71475fb89213af836955d49cd4117705a05aa45` |
| `rate-e1-prod-position-100hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `c3eec470e59c576ce5015fc7c0619381b2a06cb30c5975a4f7138f905f0019cf` |
| `rate-e1-prod-position-100hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `26de64e5f9e07446fbf7361e3d0fd76282978670ad387711fb71dbbae4098a0a` |
| `rate-e1-prod-position-100hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `fdb4965f76c6cffb40185dccbee4196ec4319c2109ab3fe1007ae9694b1213f6` |
| `rate-e1-prod-position-100hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `e927012c5e5638364bb87cebf1a6fc05ab2689fb79067289952dd6258a237b46` |
| `rate-e1-prod-position-100hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `06072a3b8b89fd8dfe31704eaaef394720799f5914ab20056f850e3839c1ba86` |
| `rate-e1-prod-position-100hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `f8a061f336a7985cc531f50d186bcf075015b05b86c708bffdc8283337c22916` |
| `rate-e1-prod-position-100hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `904a4f935382056487d40aa9d0e16bdc10b58b75925a2c0b6e318fe26a4b5894` |
| `rate-e1-prod-position-100hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `460eecd7ed210767819033038a03944cd919b591d374ed57758a8afaaf0610ef` |
| `rate-e1-prod-position-200hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `2299aa052a207f2fc95b39758ae786b05b0f30f146cf65b0cf74b64b1222aace` |
| `rate-e1-prod-position-200hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `b9fa28a25d89e31bcfd3d1a0c4ec5e74b9ddfa2ff8d63e74c36c4bda49155365` |
| `rate-e1-prod-position-200hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `beb5f4ec381269b1020b6d16414dc8c41f51eae1bda090c28349b66a91a16a68` |
| `rate-e1-prod-position-200hz-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `1ad93286197c4228b59df5eab093edbea10ef2e13366392c67948e0dc41776ea` |
| `rate-e1-prod-position-200hz-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `d1cd64e444e3a217768185831d525c8d81a69d6ed038b5aa192211cac710904d` |
| `rate-e1-prod-position-200hz-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `98b37b4be33f128e4df9c16863eb63edb24e4536dcf4f9b9ed54b0ba60058bed` |
| `rate-e1-prod-position-200hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `1eff7d18f3c74a9bb24030f6ac46e6dbbd67820331ae65343f0fe97a58f48fc1` |
| `rate-e1-prod-position-200hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `662ac0544b1233c2c29ebedf3e1d7c3d97cd6259d86e4594a2bc304736b00130` |
| `rate-e1-prod-position-200hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `1e0076bf2aeeb89ad3de999afe720168b1bb7e9dfccc03815ce3a91264ac2eff` |
| `rate-e1-prod-position-200hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `8c67bd38245ea3749291033af8567f675a12fcb5723214ac9464d759e11c48c3` |
| `rate-e1-prod-position-200hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `de670c3643a73fd22992fa45966da918c86597225c0429920b09d9bca4c1829b` |
| `rate-e1-prod-position-200hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `3391abad4a3981c72c630aa99ad20ec3654008cbad07916aeb934b9337cc85b9` |
| `rate-e1-prod-position-500hz-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `bd81e647b9da764504f4d6bca801a896c4d5df0a7a1bd1fd6c1da94c1a77d484` |
| `rate-e1-prod-position-500hz-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `83810a462c96f0646424e2310d7fb9f20b65ff3b884b679aef0e249206d89458` |
| `rate-e1-prod-position-500hz-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `2c87a31ce58fd2480c079629261862706cff8872cf9e869da640c8efd37bb1dc` |
| `rate-e1-prod-position-500hz-rt-idle-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `3325f988b1bf19afffadee40bec3b41501bf5dd3aa5101f6ad9005d301d8ba9a` |
| `rate-e1-prod-position-500hz-rt-idle-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `50e11ec3aad96cce9d3f1c5f81071d17c61a36b13f7bb1be3b08d07900ca3f32` |
| `rate-e1-prod-position-500hz-rt-idle-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `846ecd90d1d21a2cf3a31b314e596c16051682021a931f118da93270f68a4d94` |
| `rate-e1-prod-position-500hz-rt-loaded-20261103-1.csv` | Legacy-path torque-off production-traffic run, per-cycle log | `953315719466233ca9513a8d0d43db9860f4c394efe7b957c92383106d5d058f` |
| `rate-e1-prod-position-500hz-rt-loaded-20261103-1.csv.run.txt` | Legacy-path torque-off production-traffic run, session record | `964073a82075e2666c61413452b822aa1dcca523ad8fccb176bba7b6cdeda0b4` |
| `rate-e1-prod-position-500hz-rt-loaded-20261103-1.csv.summary.toml` | Legacy-path torque-off production-traffic run, probe summary | `e6b3b8c89fae42f00316054d8a0d27875befcfc1f4f4189b51177183a79c8779` |

## `e1_cal/` — control-rate E1 calibration, legacy read path (2026-11-03)

Attempt 1 (two runs, `tools/e1_cal.sh` at `dba323d`) compared goal
read-backs, which the torque-off servos overwrite; attempt 2 (11 runs, at
`a16ff42`) acknowledges each write with a Model Number read. Overruns are
expected in calibration runs and never judged.

| file | role | sha256 |
|---|---|---|
| `rate-e1-cal-cbp-100hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `9dda66ea8bf5de704b271b7cf6d0086c00f43b56a7ffd5735e91d1026802dc70` |
| `rate-e1-cal-cbp-100hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `93c87ebc44f6913d47538586f6dea4a5800c280ad0ad966f371010506eb915a9` |
| `rate-e1-cal-cbp-100hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `b79ab52df28ba879539d130aa8f855146d8f0eccf59ff294ca34afae964cf279` |
| `rate-e1-cal-cbp-200hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `a96a9c25f2234195be503513a23130f1e4398015ac98a743c0302cef6116e76a` |
| `rate-e1-cal-cbp-200hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `002fe1849d33ce073ae52ae6a18ab8c2a9383ad418f08c34955c75dbf0b83692` |
| `rate-e1-cal-cbp-200hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `0d6dc571726124db81c515af6886239287033bd1ab5895bb5a82bc09171ca663` |
| `rate-e1-cal-cbp-500hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `11a805ee77e0be9ee398d7ba9bb29eaaac4e0f8529c10d524a5d588830ab1bc0` |
| `rate-e1-cal-cbp-500hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `7b65cbfbbd771d1790594ecadbc5e3367181ca67f84703a45e889af41693625f` |
| `rate-e1-cal-cbp-500hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `049d784b00e930eddfdff976619ffd65abad1970de89b712e06181a616c79702` |
| `rate-e1-cal-current-1000hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `69264eff8bc93b632ab9a74572dc90de5890950704aec08e54699a9d3bb6e250` |
| `rate-e1-cal-current-1000hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `9c99200aaada285dd4525386ae0b15232aeca01c3adfa780049657132e1c0d7f` |
| `rate-e1-cal-current-1000hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `3faaf3b8a3ddd46b5116f42f2dde10f6feb32af27d44596c74cf243aa98c5ffd` |
| `rate-e1-cal-current-100hz-20261103-1.csv` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; per-cycle log | `8fedf40d0414a1d1a95fa77a268e30afc734d844c70e6bc5ea8596057afe2bb2` |
| `rate-e1-cal-current-100hz-20261103-1.csv.run.txt` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; session record | `2c039cce8fa559cae8511bdafe48b9324e7cc557562fe4c4b998ee15ad0f5003` |
| `rate-e1-cal-current-100hz-20261103-1.csv.summary.toml` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; probe summary | `722ef615e3c7fd40381611f0528dba613dd46b806c959a78ddf974c379fbd934` |
| `rate-e1-cal-current-100hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `e1f712c5ebf5a4213111e50327e7bcec2d63f7d66dd9fa82dffa7532c34e6455` |
| `rate-e1-cal-current-100hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `c95905a0161de4777f4397d6cfad92aa84999dcd8fef874c25173bf64663edbd` |
| `rate-e1-cal-current-100hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `86965fa88a824db6b35e3a345a78467a67aa3c8b8661b50b2cb9da353b24a31b` |
| `rate-e1-cal-current-200hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `8d720a06cbfbf73677095dd28bca56a1f639e17d684a51005fd77fd8f3e1d989` |
| `rate-e1-cal-current-200hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `e4e45e061d13c671d368e9d4efe3f000e025e0a188eb78ec3a46eb7026f5e39b` |
| `rate-e1-cal-current-200hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `cd096414b91d32b88daa8b4f55a690b8e0a878a8962e2fedc270364c90f3cda6` |
| `rate-e1-cal-current-500hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `3f072e3e678137888d56139caf0239d958c3c9d0889e6e2b76590bbf1804fd5f` |
| `rate-e1-cal-current-500hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `a46b4434e6b61c3acd267659529337f876f0ac0dfdda671e8a55c518ce53456d` |
| `rate-e1-cal-current-500hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `ed0a25c712d7044023b01286b3c4ed50dd4a54cd5aac685d10591018133a9167` |
| `rate-e1-cal-position-1000hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `a8a882c1551424b861ef366d2e94b1b146268a62e8699ddcc5a881ef8a0ed835` |
| `rate-e1-cal-position-1000hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `4b91918f8afd8f71a68bdf45d6567a0710b23cccb0ed07eb41940216e45835bf` |
| `rate-e1-cal-position-1000hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `8a9a9a905eab15130931b26e2512dad7dca7f3e099726a905e59a6ba8dde9ffc` |
| `rate-e1-cal-position-100hz-20261103-1.csv` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; per-cycle log | `0ee10e7d646823b92578128ef12a58e2ba42876b1e100c13d5e9a9cf223db475` |
| `rate-e1-cal-position-100hz-20261103-1.csv.run.txt` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; session record | `84e1ce76df00b9820d20946f6a39df481ed0315534256234933763450f6c362f` |
| `rate-e1-cal-position-100hz-20261103-1.csv.summary.toml` | Calibration attempt 1 (goal read-back acknowledgement, summary version 1): per-write bounds only, no distribution; probe summary | `33b3380a231b50829695f4e64cb6a475bf216f24e96544b56c44d5d78a24e64b` |
| `rate-e1-cal-position-100hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `b49f107c2d8be4c58bed32c3b445ce0e36731ae68d3d453bbbf1258aee96f6ef` |
| `rate-e1-cal-position-100hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `c2e6cccbf5e31dd7c70a3018e6005a3400e74437a55b47ec948f9077a6163bdd` |
| `rate-e1-cal-position-100hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `bd11b92b48fcfaec4827369fc102e509c5725dc56fbb746cf5a84a8f56af1a32` |
| `rate-e1-cal-position-200hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `dd6d939e2c51a3c61fe163f87f16510209135ce942a92d2dc0651b451bf61711` |
| `rate-e1-cal-position-200hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `d5deb52d8f1bfa1ee9030e3c02506a1eab6e2ec7ae29b91efb2da9cadaa336b3` |
| `rate-e1-cal-position-200hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `498355a2ecc9a101912c616c275ff15f210124258c17ede9b6f77e185236a751` |
| `rate-e1-cal-position-500hz-rt-idle-20261103-2.csv` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `330a576e685c6021a53f0f21571abc24a4570d1921984932ebf35ab3a732aaac` |
| `rate-e1-cal-position-500hz-rt-idle-20261103-2.csv.run.txt` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `fffdd55b4cb295cb8b8a78565e5fce5b806b8aa27dd65f4539e97811715a73f2` |
| `rate-e1-cal-position-500hz-rt-idle-20261103-2.csv.summary.toml` | Calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `f65cb20ff095efadcac5216d47c9f7dba56a6391c24aff12e29858295b41fd06` |

## `r4_bounded/` — control-rate torque-off runs on the bounded read path (2026-11-04)

48 production-traffic runs (`tools/e1_prod.sh --read-path bounded --no-climb`)
and 11 calibration runs (`tools/e1_cal.sh --read-path bounded --rt-priority 80
--rt-cpu 3`) at `5f73a08`, with the 35 ms budget and an equal guard; three files
per run. The evidence for closing Phase R; cited in
[history.md](history.md#control-rate-phase-r-on-hardware-2026-11-04).

| file | role | sha256 |
|---|---|---|
| `rate-e1-cal-cbp-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `f00c49c27996725dc61b5c613c94a0c219e4370b5616326ef71fe857d9587e2e` |
| `rate-e1-cal-cbp-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `1314778741099e18944603c0d9239ba505de4a6da412e5d7a427230950b6f081` |
| `rate-e1-cal-cbp-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `fac3fd3936df65c8fa146031bdada979127cb00a0204c07122b9c6bfa30874f8` |
| `rate-e1-cal-cbp-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `c4106fb3893f034cbf4c25d61cba6a9d14d3b0b257da4f7d7cc55526bc8343e6` |
| `rate-e1-cal-cbp-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `ad15e28e81cf377fb4d2b22b7b50b4fff5fdf40226f5899965e0851940923fe7` |
| `rate-e1-cal-cbp-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `2f2c8b17da6d80218eaa2334ec48dd59a44c48645d3cee28b578c10f967160ef` |
| `rate-e1-cal-cbp-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `5b04fc3c1133b2181c091f3d86b277a66d24f6a0f5880f72f941792eb1ca86c8` |
| `rate-e1-cal-cbp-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `2e25d8d472d95e025203fbccb1eb995a38b8972acdd374632d96098311e2f110` |
| `rate-e1-cal-cbp-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `b2de2ac83b9ccc37f2a38318f1dfbedcd942797996c5912393a3b2e7936115f5` |
| `rate-e1-cal-current-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `eab11a69cfe50be13e5ad5bf28e1b07f6b138a2e6f6f149128f853259880e8b9` |
| `rate-e1-cal-current-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `747cb158bdaf09c2d5e939429642d0eabd509f29dbff215b5f766f4e83e8e046` |
| `rate-e1-cal-current-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `f9eff5d984203ec1ff8f405926eecd43f39a74a857cea4f5c94deb8a83c8517c` |
| `rate-e1-cal-current-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `f09039d6dc2c047e0084814980fea91e7fceab4155fea6f65bcf638c8e2e6edb` |
| `rate-e1-cal-current-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `09d47c825935293b0b03c43201a9d2add3ea7a99946a138d77b74776e58678ef` |
| `rate-e1-cal-current-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `e9170b4ee3f81f6ce99e94e3940f6c766bbdd8aef4b0067ee722e9aaba049566` |
| `rate-e1-cal-current-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `ac2f9a23330bbacfbe9939d1e62e8dd54d0d22d9f4fee59aff95889f51c0df3c` |
| `rate-e1-cal-current-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `944b0915251bef08c98a5e3cbde27a7cb12e7b14355f99267962d2e1bf4b486b` |
| `rate-e1-cal-current-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `3bcf23d58fb64c764cdbb58240614a01647d66ba37f3486dae5ec41db4261bcf` |
| `rate-e1-cal-current-1000hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `c2c743354b9681ddbe6dfa947fdad3b357b336e346eea058d6d96c41f81bbd80` |
| `rate-e1-cal-current-1000hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `67435610bea904ea73d40e7e6b6b78c893d96fb701e350781d8ed0c4f812ae65` |
| `rate-e1-cal-current-1000hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `0abfec858cfa5b81609e9e8316d390b1793be30796d2862003fcdd5b0959dfee` |
| `rate-e1-cal-position-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `04a3b37b41bdb5e6aa8edc70e5c5aee76bab7980e50c13a6f731c2b4ef1193ed` |
| `rate-e1-cal-position-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `35ff46a7bc49355166e3543c8294a4fae8381d5e6fc6003803b53eff6bcf027b` |
| `rate-e1-cal-position-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `7291193d4a20f5c817ce703343998319ba1de2aaf0471234ea7f26943df01093` |
| `rate-e1-cal-position-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `2b72013e9c364b5816de468925ef1eb8294d04dd89efe5369ad12a05f0ba4732` |
| `rate-e1-cal-position-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `ffdc08c24d429407e0a9bfb4220393aee0fb759d8955f4697c83e5ecee19c3e8` |
| `rate-e1-cal-position-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `a27665a3180de20ddcb906152dedebf7945359846ab1ab49242c05c5d67e6c25` |
| `rate-e1-cal-position-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `60fea0957cbd8d4efc0cbca560e4cbd76ec3655ea7e8186451809fb83de5d0d8` |
| `rate-e1-cal-position-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `3c45ab5aa50f7ed26b3b624591fe67621f25109c8d1db8b92c8899c3004af34b` |
| `rate-e1-cal-position-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `65aa20b353bd32e6b1277212dc1298da776e9a5c26f5d7baf3129b6e519614f0` |
| `rate-e1-cal-position-1000hz-rt-idle-bounded-20261104-1.csv` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), per-cycle log | `3b503048558c61312793b62c791a6c2937ceb11c9446e5c7f1091a4a016d2605` |
| `rate-e1-cal-position-1000hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), session record | `da7a1918e74441008b236646148aea53d5e46b32ae51b00324aad49a96c25b2d` |
| `rate-e1-cal-position-1000hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path calibration run (Model Number acknowledgement, SCHED_FIFO 80 on CPU 3), probe summary | `7a8e24fddbf9de1719d4eded7ff51c53445143a06c7ead1dd77637200e7f41b7` |
| `rate-e1-prod-cbp-100hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `671cef6e6dfe7715f1ab1bd1f9e4413196123802e5af585198ada70eb9a74f5f` |
| `rate-e1-prod-cbp-100hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `60210517fd48dbab95bbfdb38880e05e8eeba28c8f5bfb55b1a8a3acea455695` |
| `rate-e1-prod-cbp-100hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `6e1b9f1b26674da1af84481a0275abd118d33a5088f028dcafe5e0decf8de4e6` |
| `rate-e1-prod-cbp-100hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `60d8ec4e70cec6a15a7ff1f9b5fe06cc10bcb7863f0035167d40fced51dd7e87` |
| `rate-e1-prod-cbp-100hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `32bde24df342d6aaef7c22d4e29650645380d55e593837e4d63d438db274cd4a` |
| `rate-e1-prod-cbp-100hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `f33356ae18d5969c0a10ff0e3a71aa2b5ff287908f1e689b6547d0e0a7efb290` |
| `rate-e1-prod-cbp-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `e547dcaa3abed7e4ed4fafa3b74acef0e8216c9333da5b859341ed659d587c21` |
| `rate-e1-prod-cbp-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `81d5702859865851c57dbd0e54ab0331e5744823304f83877e57143098844e6c` |
| `rate-e1-prod-cbp-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `691d7868bd1f3cbdf73ded2c36c4ea3afbe00116a343476cebf99df35be001d2` |
| `rate-e1-prod-cbp-100hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `c5114ce684c2ac72358401652f5ec19dd0ed78da8da4b7b885d919f2e155cb17` |
| `rate-e1-prod-cbp-100hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `bb0cb7d751ec77d9d5f62338bedccea37df6b72094e5a3cdbb8072b04c174d15` |
| `rate-e1-prod-cbp-100hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `8839488b6fbefb58273364a6220b6e4460b9ea5878a7f7f4328e7cca3b0c208e` |
| `rate-e1-prod-cbp-200hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `f69a16c1132d9acce4a2d5b94381f50e2b61531b0c6295e41f0d1e424f093e95` |
| `rate-e1-prod-cbp-200hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `56af3ea0dad62d85bfb7306ae5e1af7628d5ed00bd4d1de6a03c39c0ad973c02` |
| `rate-e1-prod-cbp-200hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `9a5c7544c004a3a57ae97710a47409791de70626c9f0002ff89bf092843285b2` |
| `rate-e1-prod-cbp-200hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `531608a624d92f9fd5dcb50805d05609108cb512e9d76981446495466199de86` |
| `rate-e1-prod-cbp-200hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `498e4acaf0c5de657c79ed88105092adec65e835db83b492b0d8a18fcef80bfe` |
| `rate-e1-prod-cbp-200hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `5ec42093f6162175c56a8d002d91ce25da22d6b5aad9ac78359c93d8e2dde7d1` |
| `rate-e1-prod-cbp-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `3e7d4639d3ca28880680fae9f4b8afac95457fb6dd6bdf7a20309d99d04534a4` |
| `rate-e1-prod-cbp-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `45b8b87ac97cc9430024d7a366fa38403630d89897255a07ab8789994476223f` |
| `rate-e1-prod-cbp-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `8a807a3e48bbcb1355329ebfad7129eb908136cde913e1a0d1b85e1b7955e631` |
| `rate-e1-prod-cbp-200hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `4f5d504246fd67cad39f14d97b055bf544c0acc616f8f66aeaf05b9627fa49b8` |
| `rate-e1-prod-cbp-200hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `c58ae526ec93e9a095848b6df9b1aa37c81ae13b7cd3ce4e199252e3b2fb0abd` |
| `rate-e1-prod-cbp-200hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `1a26188ba787f1f8847015e33f385220b00c073ddd96cda1bed959091aee8e7e` |
| `rate-e1-prod-cbp-500hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `890ae600e92a566355c5bd51cb1446d6a0d6e39156d582ee0cbbb230e5738c65` |
| `rate-e1-prod-cbp-500hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `d7a4603c350bada11bfa3d216c91be8d4e95bf83f5ffe09bffbb83b512467d64` |
| `rate-e1-prod-cbp-500hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `6ed1db168b737bf4d6646c49bc80d739d58a690b98eea44c6a440f279f8ff2f2` |
| `rate-e1-prod-cbp-500hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `8a7421898b706ffcd24a392609813176a687e6bd2b4339f21c2f4affead44d39` |
| `rate-e1-prod-cbp-500hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `c4edfcb8b3a105e38b8e757e62623807c88607e55529bab940603eae5cbf2c59` |
| `rate-e1-prod-cbp-500hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `b3035150681582e90ed28098802695c1ac6aebe92beb10eba422d98fceaef2b1` |
| `rate-e1-prod-cbp-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `8ef604ae70e0215e9b81f0149ee8d034acf2f480bea16e6746fa8071544465eb` |
| `rate-e1-prod-cbp-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `da63ff396eafef3155a0d39afe33548b4fcb7be7f9baebf5a461f0081867bd3a` |
| `rate-e1-prod-cbp-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `bfb401df90af449c935379ca45dc06f754423a35b63d9dac8aed708302d5dd5b` |
| `rate-e1-prod-cbp-500hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `f589bddb6b68320ef6a64f0a21a12e48b1990a1c33ffbdb23ca969a687dfd201` |
| `rate-e1-prod-cbp-500hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `c213f4c9d373caa09c78ed6cc267d2eceb226fd05b44d57aee473001ed968600` |
| `rate-e1-prod-cbp-500hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `b8045fbb0be56f3813b89231a412ffe6d490dcd501435679c9ef14f2f9d6532d` |
| `rate-e1-prod-cbp-1000hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `06db56fbcd1ebc298fbb08b1244d761e313400fdf94fcec52892177014dc2a05` |
| `rate-e1-prod-cbp-1000hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `e1c222d5abf18943d7ad59e95b3310be952853e97271971b5b26382a5451d0ec` |
| `rate-e1-prod-cbp-1000hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `24856b92ca10eb083ff3aef062e6fa0096ad6d3889452257b8aae2fb989c553c` |
| `rate-e1-prod-cbp-1000hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `fb2c994316e88e8b9a7f826824722e0c7f611bf6c6cb51a86ae4d4ca721d3147` |
| `rate-e1-prod-cbp-1000hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `492fdc8844c3302ac6afea635cd6f42b43af719f501279414cd36496fceaa274` |
| `rate-e1-prod-cbp-1000hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `e352960aa1fb9cf250b5a5b44998ae2063da0ca9091ab704e6f5d4327ac48a00` |
| `rate-e1-prod-cbp-1000hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `4778b9f9f0f60970c424b37e0d81622cb1836ea63f61c7196da9760a6390b563` |
| `rate-e1-prod-cbp-1000hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `530541d1ec8f0fc4dbe5b1f14c03af0664ed2995156b475ea1d0ff3417212dfc` |
| `rate-e1-prod-cbp-1000hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `2481e24cc951249bfc29342cd655dff8856e7d94512774b076e80931f11045f3` |
| `rate-e1-prod-cbp-1000hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `75edf489e1a1db67253494efa80e7aa543d9d9fe5bb749892285cbf193c82f54` |
| `rate-e1-prod-cbp-1000hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `5474950b71824c9f460381af5995180c6e75fe592525012f1d1d2e1ae38871c0` |
| `rate-e1-prod-cbp-1000hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `3fff719d5dfba7b23544d51c5ae9623fb068d308071dba9ea616105964455388` |
| `rate-e1-prod-current-100hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `64e9d6078c76cd8fb60b3bb469e86f31fba2b6bb6a2e15b5fee6259d92271d91` |
| `rate-e1-prod-current-100hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `e836e29fb6368a39d1501e27c5de50f82d9f4d5d5ca8b5bcfaa1a484421a14aa` |
| `rate-e1-prod-current-100hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `a73444da9c4b90cf23af2cb27336c582a6ab980ff19227b029d85862fe3389fc` |
| `rate-e1-prod-current-100hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `d1f28882bcccd23725940102fb2c91ec36c11a4868e6e296fa7a6c44b3ab1f70` |
| `rate-e1-prod-current-100hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `92e3931028520662ede7e0e8d9270a5fcbb1570c0492e6b36151c6c7869e6cab` |
| `rate-e1-prod-current-100hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `0a9ae191e1520dd1203fa270ef272e4be03ca921f7c4de3b1d6f2f3b9bf8a876` |
| `rate-e1-prod-current-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `86272b87b7cb507dbb14dc63b98788e19524b6b0efdd838b938852c27f11d9db` |
| `rate-e1-prod-current-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `8cb56708f04a08aaaba3fe536cf63337fd4200baa90d13aceffa87f5a9247ff6` |
| `rate-e1-prod-current-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `130555da48a3720e4da91cf6a97acc2710a3aa9a95b374ce09c7e1d29fe5ca6f` |
| `rate-e1-prod-current-100hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `6877b1eda81471a90d59fe4d7c4fb6fe3aaa704663e4c01dfb16f25382562869` |
| `rate-e1-prod-current-100hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `cbddeea35db262148168d8ebf74393c5494463fdb953d183e5006cbb12ac03bb` |
| `rate-e1-prod-current-100hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `5af0b1440a35f5b12019f82507dab650fe0731a8a9491a2da60dc79e295f9ed0` |
| `rate-e1-prod-current-200hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `81cbbda002d35cad2c0fa5a2b041d087da8aab09c8e6bb8108b43b01965c1590` |
| `rate-e1-prod-current-200hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `2c2ab0e872f1d3e4e94d956d1b4ac26640bd5244d0e1d6ecea3b9dbae5975826` |
| `rate-e1-prod-current-200hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `111b62183f88cc06ec12e65ad9f6031f0b9148304c29ccc51c4af46828a5295f` |
| `rate-e1-prod-current-200hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `6f9404640d964833154daed3462487709c3fd09deed2f5ca6294aa112be67ba0` |
| `rate-e1-prod-current-200hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `524e8376d7cf5ec9fb5c2f10e9e166f2237f01a68cf29c35cfea887eadf830a8` |
| `rate-e1-prod-current-200hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `c9f0bef53ca1e351700c13cbba6b9763811eb8e134f6be9931c83d536d1f2ce5` |
| `rate-e1-prod-current-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `8827be0720471878b75db66523a7d989ea63014d11e432825e3b3a7f260dff13` |
| `rate-e1-prod-current-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `7b3166b9a89a01f6d7d7dd3f696942365342701c64e855652587847667ee59cf` |
| `rate-e1-prod-current-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `10423c7e412863211d69e887475aff106138e085de86482d2f5f97f5966fc1e5` |
| `rate-e1-prod-current-200hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `1fb7a6893d084534abf70041007ed8b6c2222e8811ef45cad0cca2313f9c1cc9` |
| `rate-e1-prod-current-200hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `bd316157aa17cb91aa3c4991c6d37409d37d912daa57adcd3236dd180c8f6f47` |
| `rate-e1-prod-current-200hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `af189aa083bfdccf3e9647bd5807e4a260cea3915dbe394b8f095646ed129782` |
| `rate-e1-prod-current-500hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `cea8afc82d086dc2ceb0b8870cea30dfa95b53df91f456bf89648798e06faf8d` |
| `rate-e1-prod-current-500hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `bae01aece0622c1725a45a0baea1e2c78c09120a51c1d3e49b6976c735667c55` |
| `rate-e1-prod-current-500hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `a9c87a959515b0488d042b88cd5dc3cdf630c344a56b4411b88665a3aa0a04dd` |
| `rate-e1-prod-current-500hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `51e13a5a0b165968b955e24e9ac39a2cb71eb647ece4bd6dedded025200d5661` |
| `rate-e1-prod-current-500hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `5fd4126c742054b8c73c0e7417f9e4ac321fa44cd51141e4f95a9e179eb70bec` |
| `rate-e1-prod-current-500hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `27477a21b4784f6f7d6f351b441fcbd575ed6767021f9b59505d8db0bee2b9c9` |
| `rate-e1-prod-current-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `f1515005a46b653398017fbffcc754650be6825f3624504baae8df58b7ca1cbe` |
| `rate-e1-prod-current-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `1095436bde158536c1b44b5d3f438957b60a92d9d950bb44532a146eea81fed7` |
| `rate-e1-prod-current-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `b18e393bc7df09f90f630d40fc4249c2f6cde39655ea5a425cfc02579c8fa4ca` |
| `rate-e1-prod-current-500hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `76d73169cfff2e6d450bebcb255f9d7c0ede82cc86d375a7a65fce4308e9177d` |
| `rate-e1-prod-current-500hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `87e843af886992dd2b77ef63012ca0842bdc3da91b53059638809ec2f16eda00` |
| `rate-e1-prod-current-500hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `1d9887b8b46b24d438c457a84e1efb41fd186fde4a4cbd5f61e635eb1eeb92f0` |
| `rate-e1-prod-current-1000hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `83ed9529692a7b35f4fd7e636ec2b986b697a23946f99ec14d878eb9cfe81efe` |
| `rate-e1-prod-current-1000hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `cd544a1a05e1c5f1cd9d1fca5934fd59ca84b2ff68cc2ca0744775e402a3c4e2` |
| `rate-e1-prod-current-1000hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `f48365a84ea5fc08063b8331fda0b5a232e9a44495819daf4e146004ca49957b` |
| `rate-e1-prod-current-1000hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `cc68ece37e041e994cfdadd50c77757c2d7e117f57d3645478e07e247381f234` |
| `rate-e1-prod-current-1000hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `de67e778f68638ede0711b8d58f835cd57eb3794d5006985650f739af0390ce8` |
| `rate-e1-prod-current-1000hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `678d81048abebb874fbdcd0823afd179a7afc1e3fab074c5df82be874fd281d7` |
| `rate-e1-prod-current-1000hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `05584337d7d0bd129ac3d873688975a98c440deec43f8e36424edc17bf2b4462` |
| `rate-e1-prod-current-1000hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `274e35f96ec0080650d1e930fc94ed1033a9f81532e84bbbb35e8db1d0cbe314` |
| `rate-e1-prod-current-1000hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `b68ece5705801d38e4fca59eb561077825757e47b1c762910ec37a69e8b7ad34` |
| `rate-e1-prod-current-1000hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `bac18970212ed11ed7797d6eccb45c2de77985569b5498d4bbba94100d5a6074` |
| `rate-e1-prod-current-1000hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `f75bbe2c4603e40d7e96900be88f289448381ca1475727a7c7a37e43becdd7b7` |
| `rate-e1-prod-current-1000hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `a1b359fabf030fca9f0d4b6eb0df9687ec41fd0c959f705e4eb0037adcbfff68` |
| `rate-e1-prod-position-100hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `b0c7758ae0f003fd08e5216cf77dd879011f20a6193500216e2749d0baa2f7e8` |
| `rate-e1-prod-position-100hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `0020e92aa20f76fdf3124ecdc992d37c3ca673dfdcb5c83c4b430c6134b1bbd5` |
| `rate-e1-prod-position-100hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `2ff3bce47e9bb78bc61e703c9ee97b53c1c91c755e37bac9143a94a109439320` |
| `rate-e1-prod-position-100hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `62ffb41f1ba1f00f8eafcbd238eb5105c81039d5aad7829b79a34ee4168f4558` |
| `rate-e1-prod-position-100hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `51084997e735301fd14fe074581460b9250abe41877ec562f3b2de8172a59365` |
| `rate-e1-prod-position-100hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `6c4fcce449407485c39c72d2447589b0a3f238c7b837e545d4435f62181fba9b` |
| `rate-e1-prod-position-100hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `49fafc9ebf203429b3cde3a17fded62947818e5146509d8eed14e62460056c59` |
| `rate-e1-prod-position-100hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `90ed86f1626cdc7eebf63ea627cb5034ed23a75f9e7f9ef7dce6dce31151fda9` |
| `rate-e1-prod-position-100hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `8d3911b9f41bf87f17d36083168dc07b23bd27c1826437faa0f91504d934ae34` |
| `rate-e1-prod-position-100hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `2b60e788f056322859568208e70e0ea0f25f314b7577720bb8945252b96f7b89` |
| `rate-e1-prod-position-100hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `b66d244a4d95acfb5bf0a79c232d713c31cc1268d03935bfef56a5cafa4bee7b` |
| `rate-e1-prod-position-100hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `f88554391222e345ccee7997ba0fdb88ffd8d55cf6b3602caea14f37849dfebd` |
| `rate-e1-prod-position-200hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `e4d629deac90580ea4a5bb1582f10bac227e3205e544a03998af25dbc9194887` |
| `rate-e1-prod-position-200hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `97145ad089a3faf48424d565d5398cbb1b505e2ee8a7bdfe50a65e258a1fcd7d` |
| `rate-e1-prod-position-200hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `08a413233d49b72516bc9f9db350333ff4e121febe9862bf4124deffa6e77865` |
| `rate-e1-prod-position-200hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `372d571f7253a4c92d5474955314404660e4fd259be8b1ee3ee0dc79b29da32d` |
| `rate-e1-prod-position-200hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `41f2a0ba27c6f3863869100893199a48eb0a4cc890bb446e1ced1154f576b982` |
| `rate-e1-prod-position-200hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `295c2400670ac6a725921ab908a8d856b84605003e40144b08d050cad69cf4df` |
| `rate-e1-prod-position-200hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `895a1c410c768378054a1c18ccf91643bfc38407a60ffabba69ac2a285c63feb` |
| `rate-e1-prod-position-200hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `4526540d5129895416008c04075bb6d6e6db3052266d785c43e7a00fb4067a8c` |
| `rate-e1-prod-position-200hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `b87891e3f6ba6d2295bea03a9d6ce9c843a8436a37e3a5b87acea109766b954b` |
| `rate-e1-prod-position-200hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `b03840efbbb945dfc1e960fa97a02f9424f1848130719a2c045e177625aed1ca` |
| `rate-e1-prod-position-200hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `1cbc4d7b5edc9bccf56bc5797a9cc18af85e2a9535a23389754d4540d21561a7` |
| `rate-e1-prod-position-200hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `53ca354e3f6ce49de870cdd11a1f21c8296a4adad7cccb247202e7a706052c37` |
| `rate-e1-prod-position-500hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `0e24b150ae7d105c50f57a4f959e626030997eaebe768cbb7210467c894b8ac1` |
| `rate-e1-prod-position-500hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `c5720ff1adb5a60405bce3c9b63f959967536631b8493692e450023313a3ec13` |
| `rate-e1-prod-position-500hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `68d655cff56da1ed42378bd8e720aed6580872995b60dd797d349a4bfe7ef89f` |
| `rate-e1-prod-position-500hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `10fbffcf1b6c9939c82f7668d5f157e4e4795536a1122ef5605ab9ebf97b388d` |
| `rate-e1-prod-position-500hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `d76e1d8ae5be5e31ce0b5db5fce7cba7459a644a8acda5f167cb32e3a5f188b7` |
| `rate-e1-prod-position-500hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `cd36ce05b6af64f6af5fc4678d6c68afe0aabf4037e708d7eb8e055174a977c6` |
| `rate-e1-prod-position-500hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `450b92bf517900a850d806cbd4acd323a91e93141fde7391f2f67c109d3e61af` |
| `rate-e1-prod-position-500hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `91d70c71c43b09fc31fc94929045e16ad2e9dc63baf831f8a9c69c284f7763d5` |
| `rate-e1-prod-position-500hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `c20c1b5895f9b782c786b2924979d57d4b3ce7fb87af648dd598572395f9885a` |
| `rate-e1-prod-position-500hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `fd9bde97d58c1005ca1b5edf4d029f96925166c7efe39b81012db2a9f1c9c2c3` |
| `rate-e1-prod-position-500hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `bc06f87391c010c63c6c08d4c32ecd725e904db69e06cfe6837affc5f113c78d` |
| `rate-e1-prod-position-500hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `25e7853a686eee350e5f5d6ace603c7142eb0f2cba2d3a711290790f2c05f452` |
| `rate-e1-prod-position-1000hz-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `aefb45c5c5d245e345200e511198d026bdd98cf561c915e96dec078ab85d8730` |
| `rate-e1-prod-position-1000hz-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `cd36e0d4a38629af15928ecd1da7feac05091833f660ff6315260f3c44b7f58d` |
| `rate-e1-prod-position-1000hz-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `60581e9f00b3436f1e2c03c49f06344b9ef34282c1742908107f994b231c9896` |
| `rate-e1-prod-position-1000hz-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `223c2e848ed5e359e9f73235b460f0a2f2a384f791db17e5e1f746112edc9c04` |
| `rate-e1-prod-position-1000hz-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `8b259e87c1561e3a434abf1fc40829adefdc9726eadb8cdb5a3c4d326e97f694` |
| `rate-e1-prod-position-1000hz-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `f2c79d6410defa822628a8610da2775decadce4acc1ad734ca592effa955c89d` |
| `rate-e1-prod-position-1000hz-rt-idle-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `f2935038815f4d4a863abd23291aba0202517078f3e9c0969db60ced7d97cba5` |
| `rate-e1-prod-position-1000hz-rt-idle-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `a76b79fc761fbacc554336aa8d9be74e41ec014e95bc3f0e2731de833ac303df` |
| `rate-e1-prod-position-1000hz-rt-idle-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `3c9a8384ca92a7076e38888ea73349f5024bfd781a8e1f8572cf2fb11adbe78c` |
| `rate-e1-prod-position-1000hz-rt-loaded-bounded-20261104-1.csv` | Bounded-path torque-off production-traffic run, per-cycle log | `b36c7115106d68a4de7b2b34c20950685a2e3ce0cef290c7f06e17684db857b1` |
| `rate-e1-prod-position-1000hz-rt-loaded-bounded-20261104-1.csv.run.txt` | Bounded-path torque-off production-traffic run, session record | `266c3bc51e0ebd71575eaef0888d6c496b00dfc9cda621fab15f8e006d5f4672` |
| `rate-e1-prod-position-1000hz-rt-loaded-bounded-20261104-1.csv.summary.toml` | Bounded-path torque-off production-traffic run, probe summary | `484e92366dbc31b47e9686521c426d596d9c3bdef714c080f4799d7e97e75e30` |

## `learning-ilc-20261112-224931/` — learning trials, first series (2026-11-12)

The first series of the
[learning trials](../hardware/learning-trials.md#the-first-series-and-the-home-tolerance)
on the taught demonstration reference (`x7_follow` with an offset, position
mode at 100 Hz, home tolerance 0.01 rad, at `d06bf09`): five zero-offset
runs, three of which ended `home_not_converged` at the elbow; H0 was not
completed and no learning trial was run. Cited in
[history.md](history.md#learning-between-trials-h0-and-h1-on-hardware-2026-11-12).
Checksums taken 2026-11-19. The table lists the hardware bundles (by
`manifest.toml`), their inputs and the analysis files; the sitting notes
(`notes.txt`) and the simulated series (`sim/`) are not listed.

| file | role | sha256 |
|---|---|---|
| `follow.toml` | Follow configuration of the series: the baseline run's `[control]`, `[home]` (`tolerance_rad = 0.01`), `[reference_processing]` and `[finalization]`; the tightened `[safety]`; servo-like `[simulation]` | `1bc416e6388fadf3e222ac0f45489885e230cc494d4e309f60db748a65feb123` |
| `learn.toml` | Learn configuration: `config/follow_learn_example.toml` with `[ilc] phi = 0.5` | `dba83d2e2d9f8795c0d3c851b3b58ebf3e0b558a4e445aeb632f27ca40c74e6a` |
| `reference.zvs` | The taught reference; equals the reference of the archived position-mode baseline bundle | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `offset_0.csv` | Zero offset (trial 0) | `0897d49bc2ee3f5c342377dec4818aa8626f89a7ce56490b03d0cc7a120f54cb` |
| `h0_repeat_2runs.json` | `repeat` over the two successful runs (`zero_1.1`, `zero_2.2`): repeatable 19.76 mrad (debiased), non-repeatable 0.82 mrad, initial-state spread 3.07 mrad | `d9753132808bbdafc1ffa750ac85c668ca294154cfd74f3d972e973d7205f612` |
| `anatomy_zero_1.1.json` | `anatomy` of `zero_1.1/hardware.csv` | `78bd109571dd076f8c96663a8f5caad7fac946681055f2f8f0c467b542d43207` |
| `anatomy_zero_2.2.json` | `anatomy` of `zero_2.2/hardware.csv` | `76d53dc72ea3d5fc6638d715023178ca6dbf539d2219465fa069e3472951fba9` |
| `params_1_after.toml` | Servo parameter dump of opening 1 after the series' last run; byte-identical to `params_1_before.toml` and `params_1_first.toml` | `e9044e28528771295f98ee0c2b91bb4fd8e4513ef718c335bcc760c3de1305a9` |
| `params_1_before.toml` | Servo parameter dump of opening 1 at power-on, before the first follower run | `e9044e28528771295f98ee0c2b91bb4fd8e4513ef718c335bcc760c3de1305a9` |
| `params_1_first.toml` | Servo parameter dump of opening 1, named for after the first run but taken after the last | `e9044e28528771295f98ee0c2b91bb4fd8e4513ef718c335bcc760c3de1305a9` |
| `zero_1/manifest.toml` | Zero-offset run, ended `home_not_converged` (elbow 15.3 mrad) | `63e2043f61ad751e96ad05249351a08325a2bacaa4523b4a423fdf175cd3fba8` |
| `zero_1.1/manifest.toml` | Zero-offset run (repeat of `zero_1`): success, home 7.7 mrad, worst tracking 103.6 mrad | `6bf8b24a81355a08cd352e8d728bb17e5121cc1ed17ab3101c6db7ef2224a7e5` |
| `zero_2/manifest.toml` | Zero-offset run, ended `home_not_converged` (elbow 19.9 mrad) | `8d51aa09ae22e8e9ac5276c659837b1d068f3982fd2f8f41a719361ec33c8761` |
| `zero_2.1/manifest.toml` | Zero-offset run (repeat of `zero_2`), ended `home_not_converged` (elbow 21.5 mrad) | `07e8e69b2b2c465459a21de74ae6948b29bf19d0db1cb4caa2e2bdae97d2d25a` |
| `zero_2.2/manifest.toml` | Zero-offset run (second repeat of `zero_2`): success, home 9.2 mrad, worst tracking 104.8 mrad | `e2e7e9d84f2dfc325bfdc3d52e5af943c768b3427de868bf1ee906a539542b5e` |

## `learning-ilc-20261112-234148/` — learning trials, second series: H0 and H1 (2026-11-12)

The second series of the
[learning trials](../hardware/learning-trials.md#results), declared with
home tolerance 0.02 rad and otherwise as the first, at `d06bf09`: H0 (three
zero-offset runs) and H1 (five ILC updates and trials, aggregate RMS 20.340
to 2.094 mrad), then the owner's replays of the stored offsets for a video,
which are not part of the result. Cited in
[history.md](history.md#learning-between-trials-h0-and-h1-on-hardware-2026-11-12).
Checksums taken 2026-11-19. The table lists the hardware bundles (by
`manifest.toml`), their inputs, the analysis files and the sitting notes
(`notes.txt`, now closed: the series is closed and nothing further runs in
it). Not listed: the derived directories `sim/`, `report/`, `animation/`,
`fel_prep_sigma0.12_superseded/`, `fel/` (the preparation of H2: the learn
configuration, zero offset and weights, a simulated series, the settings
search) and `home_tolerance_20261119/` (the home-sequence analysis of
2026-11-19), which hold simulations, figures, clips and analyses, no
hardware telemetry. H2 (feedback-error learning) ran in a third series of
its own, which has its own section below.

| file | role | sha256 |
|---|---|---|
| `follow.toml` | Follow configuration: the first series' with `[home] tolerance_rad = 0.02` | `4a0dba9854f8d353e91dc3c0b028ec3826c03d971ceb22a3090ec022f770e0b1` |
| `learn.toml` | Learn configuration: `config/follow_learn_example.toml` with `[ilc] phi = 0.5` (the first series' file) | `dba83d2e2d9f8795c0d3c851b3b58ebf3e0b558a4e445aeb632f27ca40c74e6a` |
| `reference.zvs` | The taught reference (the first series' file) | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `offset_0.csv` | Zero offset (H0 runs and trial 0); equals the first series' file | `0897d49bc2ee3f5c342377dec4818aa8626f89a7ce56490b03d0cc7a120f54cb` |
| `offset_1.csv` | Offset of update 1, from `trial_0`: max 50 mrad (elbow), trial-step clamp on 12 samples, max rate 0.147 rad/s | `2518bba0de160c14c0671e6031c3cc51b23d44e4e6a73d342c420bc5f0962307` |
| `offset_2.csv` | Offset of update 2, from `trial_1` | `35f96c67bad07ae7f1329f219faa251410c5a3a4eb43e8b47e059d3dbd60a105` |
| `offset_3.csv` | Offset of update 3, from `trial_2`: max 85 mrad, max rate 0.258 rad/s, no clamp | `0351176385e9a7ae6145f4bbcfbc47034abad4891cee4cbc0aea52596a273978` |
| `offset_4.csv` | Offset of update 4, from `trial_3`: max 92 mrad, max rate 0.278 rad/s, no clamp | `5e06ba5eefb74297050d3759bcf16e10d51ca66ee034f25f6d15781ef3304c5d` |
| `offset_5.csv` | Offset of update 5, from `trial_4`: max 96 mrad, max rate 0.286 rad/s, no clamp | `f052839b893eb73b661ac44e837b9d950ab7e20d86308360b9bb472f60bcd263` |
| `report_1.toml` | Report of update 1 (reads `trial_0`, writes `offset_1.csv`) | `15ab9ce8c0e69dc7ea1977582c4ccd2f9127ccc73444ec48113782b31f1718c6` |
| `report_2.toml` | Report of update 2 (reads `trial_1`, writes `offset_2.csv`) | `1995e7e04c1227f089a2e7d7317aaa701ec2ec4f3e650368a26f919bb8c92394` |
| `report_3.toml` | Report of update 3 (reads `trial_2`, writes `offset_3.csv`) | `61c17da0513e2197d853943f14f37a3b6664d128fb716298df9e949d6dd58a38` |
| `report_4.toml` | Report of update 4 (reads `trial_3`, writes `offset_4.csv`) | `acc38184be9ce6bee2b3b5e0a2c3d253df15eeb04d01a8270dd53d2d8d377216` |
| `report_5.toml` | Report of update 5 (reads `trial_4`, writes `offset_5.csv`) | `21fbbdb5d0fd13fe729f34374a6f39de7be57b02198b0255e2f0767abc91ef04` |
| `h0_repeat.json` | H0 `repeat` over `zero_1`, `zero_2` and `trial_0`: repeatable 20.070 mrad (debiased), non-repeatable 0.750 mrad (3.7 %), initial-state spread 1.534 mrad | `c9048199952f5601adb2dd5c7e09841aaedec3b48a2625fa4d42c0bb7db02ad2` |
| `anatomy_trial_0.json` | `anatomy` of `trial_0`: aggregate RMS 20.340 mrad, above 3 Hz 0.788 mrad | `4276fe6256731ee7bd98fc3a8b18511103e3a60393cbcc0cb5e37ae28cb8eb8c` |
| `anatomy_trial_1.json` | `anatomy` of `trial_1`: aggregate RMS 10.145 mrad, above 3 Hz 0.753 mrad | `bc7d33baccb9feabc4a1663e7910c866ba9f0e9274c3ab03e01c3dbcf186802d` |
| `anatomy_trial_2.json` | `anatomy` of `trial_2`: aggregate RMS 6.011 mrad, above 3 Hz 0.719 mrad | `41101d7a7837e000f956fb371ce70138ccbee7989d216d314af593327a2a7111` |
| `anatomy_trial_3.json` | `anatomy` of `trial_3`: aggregate RMS 3.853 mrad, above 3 Hz 0.766 mrad | `4c96f6e703fb29cb76595ebcd41050bf19e65e1597b7ee3f971f250b4a590c3f` |
| `anatomy_trial_4.json` | `anatomy` of `trial_4`: aggregate RMS 2.658 mrad, above 3 Hz 0.771 mrad | `ae672c0d0bc78f4bf61ce01bf33e493886479edec6795fbaedec8a0f889ea2be` |
| `anatomy_trial_5.json` | `anatomy` of `trial_5`: aggregate RMS 2.094 mrad, above 3 Hz 0.780 mrad | `383b0e380160f8f4fc12d445f58ff1314a6812542dade754b64edf6a63536446` |
| `anatomy_zero_1.json` | `anatomy` of `zero_1`: aggregate RMS 19.854 mrad, above 3 Hz 0.764 mrad | `5d7d70894dcd13eff2ca500d3242493f3a68ba8e4c87ad08e2d24b9c7954ece9` |
| `anatomy_zero_2.json` | `anatomy` of `zero_2`: aggregate RMS 20.054 mrad, above 3 Hz 0.767 mrad | `25546e2b54505274513f8ed2db267673c03028b5b918796c091e9fd06eb84e16` |
| `params_1_after_h0.toml` | Servo parameter dump after H0 (opening 1, same power-on session as the first series); byte-identical to the earlier dumps | `e9044e28528771295f98ee0c2b91bb4fd8e4513ef718c335bcc760c3de1305a9` |
| `params_1_after_h1.toml` | Servo parameter dump after H1; byte-identical to every earlier dump of the session | `e9044e28528771295f98ee0c2b91bb4fd8e4513ef718c335bcc760c3de1305a9` |
| `notes.txt` | Sitting notes of the series, closed (nothing further runs in the series) | `5b5767c8186b30258e7cb53792e377f570b2ef046933bc60f496dcb3ad7277ae` |
| `zero_1/manifest.toml` | H0 run 1 (zero offset): success, home 13.8 mrad, worst tracking 106.0 mrad | `dbaefbd98875ef03a7fdb57b5f22cb7ca0439126f5f0e045ae12029582febde4` |
| `zero_2/manifest.toml` | H0 run 2 (zero offset): success, home 12.3 mrad, worst tracking 106.7 mrad | `7df78e3de833105f61ab833d43ddf5046fdf39446f423db787c36dbacaa6c656` |
| `trial_0/manifest.toml` | H0 run 3 and H1 trial 0 (zero offset): success, aggregate RMS 20.340 mrad | `5995e1e626462b84d00033bf4e1fbb5a21b3c448119578c85598c932a8a35e59` |
| `trial_1/manifest.toml` | H1 trial 1 (offset 1): success, aggregate RMS 10.145 mrad | `18550cfc95c94d617875ed02b1ed2e646cb29c8a282d7510ab8a6dadf1f72a26` |
| `trial_2/manifest.toml` | H1 trial 2 (offset 2): success, aggregate RMS 6.011 mrad | `1bde7b61c3401437cfc53fe136f21a5572e05098011ebec8830bd06fd0a0fdef` |
| `trial_3/manifest.toml` | H1 trial 3 (offset 3): success, aggregate RMS 3.853 mrad | `f3b20d7bd09c35b21e92299c07987f19d3fecdd68a64e6c55642da54de0e3943` |
| `trial_4/manifest.toml` | H1 trial 4 (offset 4): success, aggregate RMS 2.658 mrad | `cd1f4e9b8b9cb05f287e5ee826e7829f206a14bdfcb9ae7fc614db5bd6ed5257` |
| `trial_5/manifest.toml` | H1 trial 5 (offset 5): success, aggregate RMS 2.094 mrad | `19204effe5602d36ccf6408615b4fb6003d323c5e9df378b3bb05bbf6148291d` |
| `replay-20261113-002542/trial_0/manifest.toml` | Replay of offset 0 for the video, not part of the result | `88639212c6bc695da6dcb7dc2686dc6312c586f3c57c7be86fc0956e047829e9` |
| `replay-20261113-002953/trial_0/manifest.toml` | Replay of offset 0 for the video, not part of the result | `403722135a1876a159967b112c10711ffd8e129be22834f885cc68873a78abc7` |
| `replay-20261113-002953/trial_1/manifest.toml` | Replay of offset 1 for the video, not part of the result | `c66fdd46abe7d54d39359f0ef391716a073f016dd52299d075147f0a6b9ee913` |
| `replay-20261113-002953/trial_2/manifest.toml` | Replay of offset 2 for the video, not part of the result | `d3518f607e6a55de093773aab5e23ec311c4b755735cf2663021032137bdcab0` |
| `replay-20261113-002953/trial_3/manifest.toml` | Replay of offset 3 for the video, not part of the result | `ded3607a99e75de4d4ac7b53730748c9a67d31a48604e49874cca5eb6bb403af` |
| `replay-20261113-002953/trial_4/manifest.toml` | Replay of offset 4 for the video, not part of the result | `2a78bbdd7051be13c5b09fa5a6160638b03ab83718a107451f361de23811edaa` |
| `replay-20261113-002953/trial_5/manifest.toml` | Replay of offset 5 for the video, not part of the result | `00720095224c53968f9fd4d738f396d2bff3f09704ff55bb4ef8b52068072a7e` |

## `near1k-20261128/` — near-1 kHz sitting 1, torque off (2026-11-28)

`x7_bus_timing` runs on the arm with torque off (profile `current`, bounded
read path, Fast Sync Read, motion-only feedback, SCHED_FIFO 80 on CPU 3):
the host-timer baseline and the reply-paced loop at 3 Mbps, the reply-paced
loop at 4 Mbps after the servos were switched with `dxl_set_baud`, and four
15 s reply-paced runs at 4 Mbps with a pause of 100, 200, 300 and 400 us
after each write. Kept on the same volume as the control-rate sections;
checksums taken 2026-11-28.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 14 files (seven per-cycle logs and their probe summaries, 33 MiB); verified against the originals after copying | `2626be72dc49d822deb6b0485d21b9b0413b457e5902c683ff12a9f4bd102824` |
| `r1-grid-3m.csv` | Host timer at 1000 Hz, 3 Mbps, 60 s: mean 658.1 Hz | `8a71c34e151ad4d1e3d8694bc2a699ebe6574a51671b73773f61f21a0752c100` |
| `r2-reply-3m.csv` | Reply-paced, 3 Mbps, 60 s: mean 999.994 Hz, two gaps near 2 ms (both on full-feedback cycles) | `90476a82669b9052df1e77cab89c9ae7c3efdb70817402b26051128a79a5f664` |
| `r3-reply-4m.csv` | Reply-paced, 4 Mbps, 60 s: mean 1000.025 Hz, largest gap 1.126 ms | `9233ba5fab4baa2568907e5a1d405621747bea86fead8e2164c02af4e01966ef` |
| `s-gap400-4m.csv` | Reply-paced, 4 Mbps, 400 us pause, 15 s: mean 944.5 Hz (the pause no longer fits) | `6cbb247aefe782d959701b9502df51dbf3db3ad167e30c812190c5903807310a` |

## `near1k-s2-20261130/` (near-1 kHz sitting 2, first torque on, 2026-11-30)

The first powered runs of the reply-paced loop: a 60 s torque-off probe at
the float's read deadline (`x7_bus_timing`, budget 3 ms, guard 2 ms), a
100 Hz float as the reference, and five gravity floats on the reply-paced
loop (`x7_float --loop reply`, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor
calibration). One earlier 8 s supported run without a release marker was
not kept. Kept on the same volume as the control-rate sections; checksums
taken 2026-11-30.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 8 files (99 MiB); verified against the originals after copying | `87840350d36055595d06e1d8bae91e474616b8d97b915dfc2a043c4d7bf14ab3` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 999.9 Hz, largest gap 2.182 ms, no failures | `f9cf4ac42c8543cf33721d00625b61e932a7008469f425b0ed25ca05a32e338d` |
| `p1-probe.summary.toml` | Probe summary of the above | `276a939d0bf03fb62a245201f7fa610c9617e57f2463d7b0ec4b7737dfc18296` |
| `f1-grid-100hz.csv` | 100 Hz float, the reference: 14.6 s, ended by the operator 10.99 s after the marker | `054710e3882cd57e7590307e9ea6248853cc1b2d1182d4f1ec4c0430266a1c90` |
| `f2-reply-supported.csv` | 1 kHz float 1: 14.2 s, marker at 4.67 s, ended by the operator; largest gap 1.155 ms. Despite its name the run has a release marker; whether the hands were off was not recorded | `d3eb54b91bb3248149a86aa69300d2ba9e10b5015a4dc7ba0d6e2ab97a72dd68` |
| `f3-reply-1khz.csv` | 1 kHz float 2: 23.5 s, ended by the operator; the arm moved by hand; largest gap 1.164 ms | `f069aabff629582897c2ca03259771f1182dd7dbf2ac518cc1a6a585fc5a7366` |
| `f4-reply-1khz-long.csv` | 1 kHz float 3: 53.3 s, 50 s window completed; the arm moved by hand; largest gap 1.234 ms | `7231651381a6ee748270071f47d762f1e69a8d0b3d98c1c6a7f3835a6108e890` |
| `f4-reply-1khz-long-2.csv` | 1 kHz float 4: 52.6 s, 50 s window completed; the arm moved by hand; largest gap 1.111 ms | `9c5df0cc2d2ac17c240bd4c762d9d55740b13fc6c6567ee6c955e851547d38d7` |
| `f4-reply-1khz-long-3.csv` | 1 kHz float 5: 49.7 s, ended by the operator; the arm moved by hand; largest gap 1.101 ms | `1efc5b9ff68c1d787254abe87f23487bcaebaf7108d11474804fa6ef69bbb788` |

## `near1k-s3-20261130/` (near-1 kHz sitting 3, wrist PD, 2026-11-30)

The first feedback controller on the reply-paced loop: a 60 s torque-off
probe, then `x7_pd` on the wrist rotation joint (canonical joint 6, servo
id 8) at gain levels 1 to 3 on the reply-paced loop (SCHED_FIFO 80 on
CPU 3, 4 Mbps, vendor calibration) and at level 1 on the 100 Hz loop. Hold
runs have no reference motion; move runs carry one 0.3 rad motion out and
back. Every run was ended by the operator unless noted. Kept on the same
volume as the control-rate sections; checksums taken 2026-11-30.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 16 files (90 MiB); verified against the originals after copying | `7f44c3f7bb87486827646317572aa88cec4e8a62ea40dfa3168433a21594c823` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 1000.0 Hz, largest gap 1.173 ms, no failures | `9565b34f34a6806796e7bc68586e31af45baf61d1db047d3cee28fffeb4737d8` |
| `p1-probe.summary.toml` | Probe summary of the above | `266267e34d351f836401f04dff6594eed3f8b9d0c0d0975c537c5fe7855ce1af` |
| `w1-hold-l1.csv` | Level 1 hold, 14.2 s: the wrist was not twisted; timing data only | `9b25b428aac0b6710b27b6c66137d1af8ef608a4a974439d11f1ab6d2c7fe691` |
| `w1-hold-l1-2.csv` | Level 1 hold, 24.1 s: the operator moved the wrist bend joint (joint 5), not the controlled one; timing data only; one interval of 1.629 ms | `69198f9af73f1b6e9222e4e1480b3f5266ed07ee40f76a22f3a3c45b41af6394` |
| `w1-hold-l1-3.csv` | Level 1 hold, 22.2 s: six twists of 7 to 18 degrees, feedback torque up to 0.44 Nm | `55b792991a9eb1fa4e5985d932d7e8c7cf1325a56459f048420787321e8dc4d6` |
| `w2-move-l1.csv` | Level 1 move, 8.0 s: ended on the marker timeout, the motion never started | `c7507f77248543c3a7584d0c693bbc32b17f12e6a135570376bffee5c027f16a` |
| `w2-move-l1-2.csv` | Level 1 move, 9.9 s: largest error 1.9 degrees; ended 0.85 s after the motion | `5b8dbb474924ac4b8d84c41cf8e4a6db9a519a8c279a60263ee9b926f3ba6f27` |
| `w2-move-l1-3.csv` | Level 1 move, 12.7 s: largest error 2.0 degrees, 0.8 degrees at rest afterwards | `cded2b67450e6a50e605da96e574a031a99ea5ed8540159f1da3f2d9e9394c89` |
| `w3-hold-l2.csv` | Level 2 hold, 8.6 s: no twist; rest data | `c2c464fef7a57af9783aaccfd47441bbc86d5f57f09675a771085842aeb92724` |
| `w3-hold-l2-2.csv` | Level 2 hold, 16.5 s: no twist; rest data (a rest position with almost no encoder flicker) | `60f4da792db82690209f3b6437191f0d3e1472b457f7fbf1e383b0c67165b64c` |
| `w3-hold-l2-3.csv` | Level 2 hold, 13.2 s: five twists of 3.7 to 5.3 degrees, feedback torque up to 0.29 Nm | `d262151267f664b4ab13e48e8c524e926ea45b4d3fc6f635d50669b690369159` |
| `w4-move-l2.csv` | Level 2 move, 11.1 s: largest error 1.25 degrees, 0.44 degrees at rest afterwards | `96b7d6d234e4a6ac51625e5da7c54b2d5e89a615ae4ffe2b04e3681d014f67bb` |
| `w5-hold-l3.csv` | Level 3 hold, 12.1 s: four twists of 2.6 to 2.8 degrees, feedback torque up to 0.34 Nm | `fb179c54166295a2a2cf50c42744690de8c5c2a7e0ed546be626ec8d05294efe` |
| `w6-move-l3.csv` | Level 3 move, 8.9 s: largest error 0.77 degrees, 0.18 degrees at rest afterwards | `9f791c2c13a4d0d2ec3206e1e7315d258bcf5a972da8fc2a76dc52a44f85e280` |
| `w7-hold-l1-100hz.csv` | Level 1 hold on the 100 Hz loop, 13.2 s: five twists of 4.8 to 9.3 degrees | `5bcbb93878dd16856f51e73d61370b6ca51d66c069d208f7d9d45b3f6e3fbb4b` |
| `w8-move-l1-100hz.csv` | Level 1 move on the 100 Hz loop, 10.1 s: largest error 2.0 degrees, 0.6 degrees at rest afterwards | `2893411cf4d570d3f9352330497c49dd4a038fb55dd940e6cfe129160c55964c` |

## `near1k-s4-20261130/` (near-1 kHz sitting 4, wrist PD with the velocity hysteresis, 2026-11-30)

The second wrist sitting of the day: a 60 s torque-off probe, then `x7_pd`
on the wrist rotation joint with `--velocity-hysteresis` at gain levels 1
to 3 (a hold run with twists by hand and a move run each), and two level 3
rest runs with the default velocity estimate. Reply-paced loop, SCHED_FIFO
80 on CPU 3, 4 Mbps, vendor calibration. Every run was ended by the
operator unless noted. Kept on the same volume as the control-rate
sections; checksums taken 2026-11-30.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 11 files (82 MiB); verified against the originals after copying | `d586f617365e008c706c29e8a3c6d21cf7f6e9e1719f556f7955540472bac067` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 1000.0 Hz, largest gap 1.162 ms, no failures | `5285cae97c27c249bd5d642c5dd6103f34fffa84287b33a092984a77c48df243` |
| `p1-probe.summary.toml` | Probe summary of the above | `ab43cd3f76266418e968a4fd93279ad5d4df9c3eff5ca616b2473f13af92d54e` |
| `v1-hold-l1-hyst.csv` | Level 1 hold with the option, 27.6 s: six twists of 5.5 to 6.9 degrees | `fcb53af64b1622661a75e888665c2f2d81005795016c18b6754112cd41275007` |
| `v2-move-l1-hyst.csv` | Level 1 move with the option, 16.7 s: largest error 1.9 degrees, 0.5 degrees at rest afterwards | `2e972831812e8807bf78b46d2bbb96a00d9f252ae0af60407acb0205fa964848` |
| `v3-hold-l2-hyst.csv` | Level 2 hold with the option, 28.0 s: six twists of 2.7 to 3.3 degrees | `b98edfb503cd927f4e638c84d902d4c876a7c257b1ab4e8c9d6f06e06f6336f6` |
| `v4-move-l2-hyst.csv` | Level 2 move with the option, 12.8 s: largest error 1.2 degrees, 0.1 degrees at rest afterwards | `8b38433f032ab17452eaa65415b5da13bb544f2910817d2e3d59cc4ef59954da` |
| `v5-rest-l3-default.csv` | Level 3 rest, default estimate, 8.0 s: ended on the marker timeout; rest data in a position with almost no encoder flicker | `37811b7a1ee18b0fc9e7a9733cdbd28b8ee339b7a69c11626d3c4836ddf4b61a` |
| `v5-rest-l3-default-1.csv` | Level 3 rest, default estimate, 13.5 s: no twist; a rest position with little encoder flicker (16 to 40 changes per second) | `c204641e9b5f404cb33583ef9997aece2e3f8865e58489b538efdae710206aed` |
| `v6-hold-l3-hyst.csv` | Empty: the start was refused (shoulder tilt outside its start range) before the log header was written | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| `v6-hold-l3-hyst-1.csv` | Level 3 hold with the option, 27.4 s: six twists of 2.3 to 3.1 degrees, then 7 s at rest within one count | `4b2c1fff7322aea9e8299633c75aa8e8bcb252b200694b6d33588d7bc8ec4b7b` |
| `v7-move-l3-hyst.csv` | Level 3 move with the option, 13.8 s: largest error 0.8 degrees, 0.1 degrees at rest afterwards | `c44aa6a822dfea2780c571c5aa000c2c42c0ef3554c1aa9cbdad2b87552b98a1` |

## `near1k-s5-20261201/` (near-1 kHz sitting 5, elbow PD, 2026-12-01)

The first sitting on the elbow: a 60 s torque-off probe, then `x7_pd
--joint elbow` at gain levels 1 to 3, one run at a time (a hands-off hold,
then pushes by hand). Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps,
vendor calibration. The elbow never returned after a push (requests up to
the 0.5 Nm cap did not start a return), one run was ended by the motion stop,
and seven launches failed before the control loop started. Kept on the same
volume as the control-rate sections; checksums taken 2026-12-01.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 17 files (68 MiB); verified against the originals after copying | `3b7ba1963d0743fb6a49b68b571a0322e4bb435c4f1d443d1d58e17cab7f3694` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 999.9 Hz, largest gap 1.863 ms, no failures | `6d4dc3add8897b7c6ef9cc864a8ea748141944f73dfea3df769621724bd19526` |
| `p1-probe.summary.toml` | Probe summary of the above | `b69b89d165796ea42cbd6d43186ca7893c0359e4a362514bffc7efe1110db749` |
| `e1-hold-l1.csv` | Level 1 hold, hands off, 21.3 s: every joint within 0.26 degrees after the marker, elbow within one count | `d3e38809f60aabee7c0e78536991f74f600995edf3c7cf142310dda0c9fb700c` |
| `e2-nudge-l1.csv` | Level 1, 18.2 s: elbow pushed 20.7 degrees down and stayed; ended by the motion stop (forearm twist 30.1 degrees from the release posture) | `d4402a8af5df35e558c21b40290aba8659253b8367b977799a6541baea1f77ad` |
| `e2-nudge-l1-2.csv` | Header only: activation failed (`P-gain write failed on id 2`) | `fa0a57c480c0370a11b1ea30c5b320b6c5d409b65d5e7603f0a9b7a3fabfee57` |
| `e2-nudge-l1-3.csv` | Level 1, 8.0 s: no release marker (timeout), the elbow floated throughout | `a9a4aba67ba0009450d16cebf7c63de487d2a21f6ab3cf38e119fdeec556aba4` |
| `e2-nudge-l1-4.csv` | Header only: the switch to current mode failed mid-sequence, release confirmed (same bytes as `e2-nudge-l1-2.csv`) | `fa0a57c480c0370a11b1ea30c5b320b6c5d409b65d5e7603f0a9b7a3fabfee57` |
| `e2-nudge-l1-5.csv` | Level 1, 13.5 s: elbow pushed 13.5 degrees down and stayed | `fabf9a9f563a83b79fdd3661e34c22ab39c45a0399a0c64f663889a044045090` |
| `e5-hold-l2.csv` | Header only: the switch to current mode failed mid-sequence, release confirmed | `dd08baca0e0608ad637ac90d30b538d3d9ae88fd051a631f462ccac02edeebde` |
| `e5-hold-l2-2.csv` | Header only: activation failed (`P-gain write failed on id 3`); same bytes as `e5-hold-l2.csv` | `dd08baca0e0608ad637ac90d30b538d3d9ae88fd051a631f462ccac02edeebde` |
| `e5-hold-l2-3.csv` | Header only: the switch failed mid-sequence, release confirmed; same bytes | `dd08baca0e0608ad637ac90d30b538d3d9ae88fd051a631f462ccac02edeebde` |
| `e5-hold-l2-4.csv` | Header only: activation failed (`P-gain write failed on id 7`); same bytes | `dd08baca0e0608ad637ac90d30b538d3d9ae88fd051a631f462ccac02edeebde` |
| `e5-hold-l2-5.csv` | Header only: the switch failed mid-sequence, release confirmed; same bytes | `dd08baca0e0608ad637ac90d30b538d3d9ae88fd051a631f462ccac02edeebde` |
| `e5-hold-l2-6.csv` | Level 2, 10.9 s, after a servo power cycle: 2.6 s hands off, then elbow pushed 4.3 degrees down and stayed | `5b430f45194fc6863dca05dee7b41dcfda36fef57bb96b00c30d687b063454b0` |
| `e6-nudge-l2.csv` | Level 2, 11.9 s: elbow pushed 21.4 degrees down and stayed against a 0.37 Nm request | `52c9440d3f9d44bb96353d441f11ac4a6ab9f3688ed4d07c5007c21cf181d237` |
| `e6-nudge-l2-up.csv` | Level 2, 16.5 s: elbow lifted 21.4 degrees and stayed against a 0.37 Nm request | `e65b192615fb944d8230f56717dac7b30e7e8ece4970a088431951951b95f6d3` |
| `e9-nudge-l3.csv` | Level 3, 19.0 s: 5.5 s hands off, then elbow pushed 20 degrees down and stayed with the PD at its 0.5 Nm cap for 8 s | `32c20caf8e188c721e0f41341b5725d88cf778d6d33a826d36f090b3b0c3612a` |

## `near1k-s6-20261201/` (near-1 kHz sitting 6, elbow breakaway probe, 2026-12-01)

The first sitting of the breakaway probe: a 60 s torque-off probe, then
ten launches of `x7_pd --joint elbow --loop reply --breakaway`, one at a
time, hands off, at ceilings of 0.6, 0.8 and 1.0 Nm. Reply-paced loop,
SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration. Every run was at its
own posture (the posture of an earlier run could not be reproduced by
hand). Kept on the same volume as the control-rate sections; checksums
taken 2026-12-01.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 12 files (134 MiB); verified against the originals after copying | `71261d549c1d3bd1eeb22ccaa92f24e403ff060cc7a1f1ab8e81c2147bd46f60` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 999.8 Hz, largest gap 2.355 ms, no failures | `1889cb73f26d3921a38958143aaaae8e0ed0474f5cbee26581a2e55f582bab3e` |
| `p1-probe.summary.toml` | Probe summary of the above | `26405a7d38db17bf4983de47d486d49e470f1683f8825e99fab1c8d83f80df21` |
| `b1-pos-06.csv` | Positive, ceiling 0.6 Nm, 42.5 s (ended at the window's end): none detected through 0.600 Nm; the forearm twist rolled 2.7 degrees right after the release | `96527e41f01473fd8ea69f69d70c70fadd24e14a22813ed01bfb41f6a26aa643` |
| `b2-neg-06.csv` | Negative, ceiling 0.6 Nm, 24.2 s: none detected through 0.600 Nm | `f96056abc71ce33c53d6c181b2a4d4b89638f4fef497c23e62abfaaf0fa7dfd3` |
| `b7-pos-08.csv` | Positive, ceiling 0.8 Nm, 25.6 s: none detected through 0.800 Nm. Refused by `check_float_log.py --pd` as it stood that day, at its second row (the reference held from the first row before the marker); validates since the rule was corrected | `270bb9b3b9039817d3674f4fcf78cd6e84f93e84a8db68ba48bf2a6ad00ee740` |
| `b8-neg-08.csv` | Negative, ceiling 0.8 Nm, 37.9 s: detected at 0.525 Nm (none through 0.500); the elbow moved 2 counts and stayed | `4b9dddf35f41d73b20d529e67f43cff26cc8b4ac5d73af42bdeb299f1068bafd` |
| `b8-neg-08-2.csv` | Negative, ceiling 0.8 Nm, 15.9 s: detected at 0.525 Nm (none through 0.500), 4 counts; ended 1.2 s later by the 10 ms feedback limit (an 11.7 ms stall, `stop=feedback_gap`). Refused by the checker as it stood that day (`read_failed` without a counted failure); validates since the rule was corrected | `5b2b6301edc29ca9d774d71e90578a98c55b6fa1873e71e0a00c4d0489cf9f4b` |
| `b9-pos-10.csv` | Positive, ceiling 1.0 Nm, 28.8 s: detected at 0.925 Nm (none through 0.900); the elbow moved 9 counts (0.79 degrees) and stayed | `613d8f7b05312e660231f37eb21f8aa6ed63706ce5f24d09b8dc6447a0b6e65f` |
| `b9-pos-10-2.csv` | Positive, ceiling 1.0 Nm, 24.7 s, elbow bent 136 degrees, approached from above: detected at 0.625 Nm (none through 0.600), 4 counts | `93a09a539a521ca14e4b85aef0e8a164f1e2b94f9f040f7b74699322db2a2efa` |
| `b9-pos-10-3.csv` | Void, 8.0 s: no release marker (timeout), no bias applied | `b06715fef62446a27252a1e01efef381b24afccad5d919fe7121b52b60e3e877` |
| `b9-pos-10-4.csv` | No result, 4.6 s: ended by the motion stop 0.53 s after the marker (forearm twist 30.1 degrees from the release posture), no bias applied | `5999fc58e7f91fd9d8b860a3638cb940f85a7884ac8033f5d51e3482784bacdb` |
| `b9-pos-10-5.csv` | Positive, ceiling 1.0 Nm, 28.1 s: detected at 0.925 Nm (none through 0.900) after two counts of slow drift; 5 counts in all | `d545555c5716a663d98ee3e57210d59a1e5520d13aa896a81528aee50a8fc5b5` |

## `near1k-s7-20261202/` (near-1 kHz sitting 7, breakaway probe in both directions, 2026-12-02)

The first sitting of the two-direction probe: a 60 s torque-off probe,
then seven launches of `x7_pd --joint elbow --loop reply --breakaway
positive-negative` or `negative-positive`, one at a time, hands off, at
ceilings of 0.6 and 0.8 Nm. Reply-paced loop, SCHED_FIFO 80 on CPU 3,
4 Mbps, vendor calibration. Each launch at its own posture; the two
staircases of a launch share one. Kept on the same volume as the
control-rate sections; checksums taken 2026-12-02.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 9 files (135 MiB); verified against the originals after copying | `bc34b3481b003947243564d4c1dc9fb91bbeeb5fa26e0977ab27b282257e2fdc` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 1000.0 Hz, largest gap 1.133 ms, no failures | `10ae1bb398e81020d600a860b41e53974cb84f893d8dce8bed649435f410d84a` |
| `p1-probe.summary.toml` | Probe summary of the above | `f56e87a0d38e856c63909aed650aa2585d525913e4f080c8d957e4af5049d299` |
| `two1-pn-06.csv` | Positive then negative, ceiling 0.6 Nm, 41.1 s: none detected through 0.600 Nm in either direction; the upper-arm twist reached the other-joint limit exactly (6.5 counts) during the first staircase | `cb9202244729bb02e4c23064b7ef5223f90745f2b48f901595ee696726c707c3` |
| `two2-np-06.csv` | Negative then positive, ceiling 0.6 Nm, 34.8 s: none detected through 0.600 Nm in either direction; every joint within one count | `4d715e17efec9889a34917baa59ae2804c544e0997e08d8477b3eeae8acb2511` |
| `two3-pn-08.csv` | No result, 6.9 s: ended by the motion stop 3.27 s after the marker (forearm twist 30.1 degrees from the release posture; it was turning at 5 degrees per second at the marker), no bias applied | `2c017d8907b915f06d0591c1f0050e8aef6d2183ae7af233c2b39b526ae77934` |
| `two3-pn-08-2.csv` | Positive then negative, ceiling 0.8 Nm, 41.4 s: positive none detected through 0.800 Nm; negative detected at 0.725 Nm (none through 0.700) after one count of drift from 0.625 Nm | `a3dc0b4bf3a0f647a701bef05ea46e19103bb9e5fef7c83b7eba3d59e91f4e44` |
| `two4-np-08.csv` | Negative then positive, ceiling 0.8 Nm, 49.0 s: negative detected at 0.700 Nm (none through 0.675); positive none detected through 0.800 Nm; the upper-arm twist stood 6.0 counts from its still value for the last 6 s of the first staircase | `c86d7d35207ff762bbb3920cb5cb6f62a035c0fe022f8ed034dfe3fa07907431` |
| `two5-pn-08.csv` | Positive then negative, ceiling 0.8 Nm, forearm 46 degrees from vertical, 33.3 s: positive detected at 0.675 Nm (none through 0.650), but the elbow had stepped 2.7 counts at 0.375 Nm and stayed there, under the threshold; negative detected at 0.500 Nm (none through 0.475) | `2bf04f5a9bc1cb6602f0cb24afcf830384f612f9f7fd9bb8fc4677f8e1fb3bcb` |
| `two6-np-08.csv` | Negative then positive, ceiling 0.8 Nm, forearm 48 degrees from vertical, 37.0 s: negative detected at 0.575 Nm (none through 0.550); positive detected at 0.650 Nm (none through 0.625) | `999a4d693040f7db6f10a2e1db3392a469e22c1dd16aa19dd41b51c5ae89331d` |

## `near1k-s8-20261202/` (near-1 kHz sitting 8, the two-direction probe under the count rule, 2026-12-02)

The first sitting of the probe with its comparisons in encoder counts
(`compare=counts` on every log's probe line): a 60 s torque-off probe,
then seven launches of `x7_pd --joint elbow --loop reply --breakaway
positive-negative` or `negative-positive --breakaway-ceiling 0.8`, one at
a time, hands off. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps,
vendor calibration. Four launches with the forearm raised (48 to 52
degrees from vertical), three with it near level (82 to 86 degrees).
Kept on the same volume as the control-rate sections; checksums taken
2026-12-02.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 9 files (143 MiB); taken from the originals and verified on the copies | `20baadb4116636515a493f1f6b275ec7b32ab7d3d9c71f1a858e3e847336e607` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: lowest 10 s window 1000.0 Hz, largest gap 1.193 ms, no failures | `2082074953515ea04cc0fa8c957b32c53da53f63e65c81b3b11dd6e88656d5c6` |
| `p1-probe.summary.toml` | Probe summary of the above | `73e786beaa9aa6e77ceb82da3a55e94035ad597965ea483f350581e7a0cc3fc0` |
| `rep1-pn-08.csv` | Positive then negative, forearm raised, 32.3 s: positive detected at 0.525 Nm (none through 0.500); negative detected at 0.525 Nm (none through 0.500) | `94c6a9e6144255bd5309bb0204568bf855d49fe6d8834bec3633710451b5c411` |
| `rep2-np-08.csv` | Negative then positive, forearm raised, 33.0 s: negative detected at 0.525 Nm (none through 0.500); positive detected at 0.650 Nm (none through 0.625) after 1.5 counts held from 0.525 Nm | `c32b058677afe87ffe19052e511307fec77ee5cb207e1bbebcebd0c343f3698b` |
| `rep3-pn-08.csv` | Positive then negative, forearm raised, 27.9 s: positive detected at 0.425 Nm (none through 0.400); negative detected at 0.400 Nm (none through 0.375) | `6a53fa927cb3608d88cfe9e9cff75839faddab7c00876029244c2c641a132bfd` |
| `rep4-np-08.csv` | Negative then positive, forearm raised, 38.6 s: negative detected at 0.650 Nm (none through 0.625); positive detected at 0.675 Nm (none through 0.650) after one count held from 0.475 Nm | `47250853394651eef5a0e5bfaa67335d8d5889e53c0f158b1d20eaacb8071854` |
| `rep5-pn-08.csv` | Positive then negative, forearm near level, 38.0 s: positive none detected through 0.800 Nm; negative detected at 0.625 Nm (none through 0.600) | `2039c80d02580700e678378e982e53249ff0d3ca5501036b8cf98025fb7d82a0` |
| `rep6-np-08.csv` | Negative then positive, forearm near level, 43.1 s: negative detected at 0.700 Nm (none through 0.675); positive no result, ended at 0.575 Nm by the other-joint limit (the upper-arm twist, one sample at 7 counts after creeping to 6) | `e2a4a0d1673be577ca60539209f3bb9403e2c1be03ec78f0b982a9eca2814075` |
| `rep6-np-08-2.csv` | Negative then positive, forearm near level, 44.0 s: negative none detected through 0.800 Nm; positive detected at 0.725 Nm (none through 0.700) | `b2270210f5fa47fd7107db48c7575f07e1c911e162014f6101ee6638f8c82f69` |

## `near1k-s9-20261203/` (near-1 kHz sitting 9, elbow PD candidate A, hands-off hold, 2026-12-03)

The first run of candidate A (8 Nm/rad, 0.25 Nm s/rad, feedback capped
at 1.0 Nm) on the arm: a 60 s torque-off probe, then one launch of
`x7_pd --joint elbow --loop reply --level A`, hands off, on the program
built at `2437b4a`. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps,
vendor calibration. Kept on the same volume as the control-rate
sections; checksums taken 2026-12-03.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 3 files (21 MiB); taken from the originals and verified on the copies | `260a9f11a47dccccded5f44c330fb24ee1f5d9553ce10821cab25934a9fea1fa` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: 60,003 cycles, mean 1000.04 Hz, largest period 1.256 ms, no failures | `73482aee5bdc1e13378d2a9d9fdab1b6817467abe46f526a15e58fa5b60d8864` |
| `p1-probe.summary.toml` | Probe summary of the above | `1553e46bb9908bae32ebb790cb780b78c07f8dfb563ace134b4cbfed592d058e` |
| `h1-hold-a.csv` | Hold at candidate A, hands off for 21.07 s, ended by the operator: the scored window passes (1 count, 0.108 Nm, RMS ratio 1.00); the cap, the limiter and the motion stop never acted | `d41e201fcbf517eabeeee3eb8615580012229a3192df230e6b44e0262e920661` |

## `near1k-s10-20261203/` (near-1 kHz sitting 10, elbow PD candidate A, 10 degree reference step, 2026-12-04)

The first commanded motion at candidate A on the arm: two launches of
`x7_pd --joint elbow --loop reply --level A --step`, one in each
direction, on the program built at `4f116bd`. Reply-paced loop,
SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration. The directory
carries the date of its shell setup and of the torque-off probe
(2026-12-03); the two step runs are of 2026-12-04. Kept on the same
volume as the control-rate sections; checksums taken 2026-12-04.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 4 files (34 MiB); taken from the originals and verified on the copies | `5a1a34a94cc97d4aad17b72094b56b8db92c82dde4bba95da6a7024822e7c03a` |
| `p1-probe.csv` | Torque-off probe of 2026-12-03, reply-paced, 60 s: 60,002 cycles, mean 1000.03 Hz, largest period 1.528 ms, no read or write failures | `1d30bca54e2e05f5827abce242632562b99dfc09545af3d58dc40c8a920d433b` |
| `p1-probe.summary.toml` | Probe summary of the above | `2e6f0f3a239cfcc0cfed0930fb66bf713177df960cd862c09c637ace2cef4e45` |
| `s1-step-pos.csv` | Positive step (the elbow straightens), ended by the operator 8.70 s after it: the step passes (peak 10 ms encoder speed 1.53 rad/s, at rest after 0.23 s, overshoot 1.43 deg, 1.34 deg past); the hold before it misses the ripple figure (ratio 1.504); no motion stop | `867babd1f9fe4e57534e4c22a298b9575d2b9d6a84d933b4f07362508be3e6cf` |
| `s2-step-neg.csv` | Negative step (the elbow bends further), ended by the operator 12.65 s after it: the hold passes (1 count, 0.109 Nm, RMS ratio 0.93) and the step passes (1.53 rad/s, at rest after 0.17 s, no overshoot, 0.16 deg short); no motion stop | `de19cf7f74311c7389c63dd984f8c9f2a5fb1f1037fa856688b9f2c736acef5f` |

## `near1k-s11-20261204/` (near-1 kHz sitting 11, the elbow alone follows the taught motion, 2026-12-04)

The first moving reference on the arm in current mode: one launch of
`x7_pd --joint elbow --loop reply --level A --track` with
`--speed-stop 2`, on the program built at `1bc26cf`. The elbow follows
its own column of the motion taught on 2026-09-01, at the recorded
speed; the other six joints float. Reply-paced loop, SCHED_FIFO 80 on
CPU 3, 4 Mbps, vendor calibration. Kept on the same volume as the
control-rate sections; checksums taken 2026-12-04.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 4 files (29 MiB); taken from the originals and verified on the copies | `c172cd239425156503ac4ec507af505b638139c35cbc47301524e47fc7782c83` |
| `motion.zvs` | The recorded motion the run followed (1405 frames, 0.01 s apart): a copy of the `teaching/trajectory.zvs` of the 2026-09-01 tracking session; the log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `p1-probe.csv` | Torque-off probe, reply-paced, 60 s: 59,994 cycles, mean 999.90 Hz, one read timeout (recovered; largest period 5.025 ms) while the host was doing other work | `8d5f46060371cdd8d4fd1f2a59ab31a3c1172ae3c6803a79ab5427f67213353c` |
| `p1-probe.summary.toml` | Probe summary of the above | `846f0893606aee7d521fa3cada45a5bf7ce5108d2bf263ab1aab1346b4d5d790` |
| `t1-track.csv` | The elbow follows the taught motion after a home move of 26.3 deg, ended by the operator 5.9 s after the motion's end: completed (arrival +1.05 deg, tracking error at most 4.86 deg, RMS 2.02 deg, fastest 50 ms mean 0.83 rad/s against the 2 rad/s stop, no bound acting, 1000.04 Hz with no read or write failure); no motion stop | `fc0c6336c3beb6a6940a82ba1a9416a3a83f183e4e53bce719b85925c5ef4b15` |

## `near1k-s12-20261204/` (near-1 kHz sitting 12, the elbow's repeat with the friction feedforward at 0.2 Nm, 2026-12-04)

The repeat of sitting 11's run with one setting changed: one launch of
`x7_pd --joint elbow --loop reply --level A --track` with
`--speed-stop 2`, on the program built at `94a100e` (friction
feedforward 0.2 Nm instead of 0.5 Nm). The same motion file, window and
speed stop; the other six joints float. Reply-paced loop, SCHED_FIFO 80
on CPU 3, 4 Mbps, vendor calibration. Kept on the same volume as the
control-rate sections; checksums taken 2026-12-04.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 7 files (37 MiB); taken from the originals and verified on the copies | `ea5c10865bce89a57bd2210e77c3cb1f1ab1780882cf5510fdfa1bb361ab7bf8` |
| `motion.zvs` | The recorded motion the run followed: the same file as sitting 11's, copied from that sitting's directory; the log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `p1-probe.csv` | Torque-off probe at 18:46, reply-paced, 60 s: 60,002 cycles, mean 1000.03 Hz, largest period 1.278 ms, no read or write failures | `d6afe12e07d52eb9393d57162bb6c4095f15866b4dadeda022d16a3aba325d83` |
| `p1-probe.summary.toml` | Probe summary of the above | `f14bfaf5ee4f0d2d8628ddb383c0023d9fecad0c5ea151de45d117208ace41a0` |
| `p1-probe-2.csv` | Empty (0 bytes): a retyped probe command whose summary name already existed; the tool created the log, then refused. No bus traffic was recorded | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| `p1-probe-3.csv` | Torque-off probe at 19:22, right before the run, reply-paced, 60 s: 60,002 cycles, mean 1000.03 Hz, largest period 1.323 ms, no read or write failures | `787ca81f7e807beb323459a9e1ffa4b09176bc154e94cf0d82d686e0842df481` |
| `p1-probe-3.summary.toml` | Probe summary of the above | `a760ef76f348fa19fcee64424243ef7d6a00ab274d84b7a96e791b943e607ee8` |
| `t2-track.csv` | The elbow follows the taught motion after a home move of 32.8 deg, ended by the operator 4.5 s after the motion's end: completed (arrival -0.97 deg, tracking error at most 3.29 deg, RMS 1.30 deg, fastest 50 ms mean 0.77 rad/s against the 2 rad/s stop, no bound acting, 1000.03 Hz with no read or write failure); no motion stop | `ec5d227a167a96ab683feb7a88b7ae3f221b564ac63222bb901ed3aaa23fd084` |

## `near1k-s13-20261207/` (near-1 kHz sitting 13, the three small joints: a hold, a step each way and the taught motion, 2026-12-07)

Thirteen launches of `x7_pd --loop reply --level A` on the program
built at `931447a`, with `--joint wrist`, `flex` and `forearm` in turn:
a hold, `--step positive`, `--step negative` (5 degrees) and `--track`
with `--speed-stop 2 --evaluation-time 35`. One joint under the PD in
each run; the other six float. No run had a read or write failure or a
capped update. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor
calibration. Kept on the same volume as the control-rate sections;
checksums taken 2026-12-07.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 16 files (168 MiB); taken from the originals and verified on the copies | `a81822a1622c079ea8c67b87c5b98e8e6f1d2ce85a408aac79c8ccb083c7b8b5` |
| `motion.zvs` | The recorded motion the three track runs followed: the same file as sitting 11's, copied from sitting 12's directory; each log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `p1-probe.csv` | Torque-off probe at 10:19, right before the first run, reply-paced, 60 s: 60,001 cycles, mean 1000.01 Hz, largest period 1.709 ms, one overrun, no read or write failures | `14b58d8f8e50a658a33a367f9e3dd7e3cedfde970f71118546b9b1ee6b75fc43` |
| `p1-probe.summary.toml` | Probe summary of the above | `4db8b89f7319c4533cb2dbb0a43ae986e49b7be57e7a8f1e1589f49bbfcd55bd` |
| `w1-hold.csv` | Wrist rotation (servo ID 8), hold: ended by the motion stop 15.2 s after the marker, the floating forearm twist (servo ID 6) 30.1 deg from the release posture; the wrist rotation itself within one count. A valid log of an unsuccessful run | `de52e5432ab4dad52b1f1236f32c84dcea31bf40709186ec48384d3de8ffe9c8` |
| `w1-hold-2.csv` | Wrist rotation, the hold repeated: 18.0 s after the marker, within one count, every other arm joint within one count; ended by the operator | `fc4461904ee76eb84fdcce4cbc8fdcad22c1b6edf0f2c7254c48dd95fb717b4f` |
| `w2-step-pos.csv` | Wrist rotation, +5 deg step 8 s after the marker: 90 percent in 0.17 s, no overshoot, rests 0.08 deg short, feedback at most 0.49 Nm, fastest 50 ms mean 0.96 rad/s | `91fff25c273d0e60469027271e4079c6078dde0a277b86afbd7de6f558b76d42` |
| `w3-step-neg.csv` | Wrist rotation, -5 deg step: 90 percent in 0.19 s, no overshoot, rests 0.09 deg short, feedback at most 0.44 Nm, 0.98 rad/s | `dc963dd7d338a4b2e992d287964ae47936a86e13c540b92147debe65f90beb06` |
| `w4-track.csv` | Wrist rotation follows its column of the taught motion after a home move of 16.1 deg: completed (tracking error at most 0.40 deg, RMS 0.10 deg, no bound acting) | `15baf06b40bbc44379d4945c65ee503eaa74c1e8d37d0500caa564a7c280a9e9` |
| `f1-hold.csv` | Wrist flex (servo ID 7), hold: 17.7 s after the marker, within one count; ended by the operator | `b960f24b9cf8459ffd14c3ba72efc5fb74a2d0ed264d324970d34bff9b985378` |
| `f2-step-pos.csv` | Wrist flex, +5 deg step: moves 4.13 deg and rests 0.87 deg short with the feedback near 0.08 Nm, no overshoot, feedback at most 0.44 Nm, 0.86 rad/s | `2fe9c9731876a5e69b46e6ea81a12b6bc730a319eb4865c4d4e4a1b01bc1ef88` |
| `f3-step-neg.csv` | Wrist flex, -5 deg step: moves 4.39 deg and rests 0.60 deg short, no overshoot, feedback at most 0.43 Nm, 0.77 rad/s | `867b850199cc2fdf55e0bb5a0558f98eafd727da7d553ca5963168c47d4e8454` |
| `f4-track.csv` | Wrist flex follows its column of the taught motion after a home move of 24.5 deg: completed (tracking error at most 1.29 deg, RMS 0.53 deg, no bound acting), ended by its 35 s window. The floating forearm twist rolled to +81 deg (at most 1.14 rad/s over 50 ms) and back during the run | `45f5445e1029e4e4de97ea80bae7b7d9300abce50a56b3b706c3a74808abdcb8` |
| `r1-hold.csv` | Forearm twist (servo ID 6), hold: 22.9 s after the marker, one count off its reference with flickers to two; ended by the operator | `cadcceff7a81c38f6ccd8aef999cc50f3e871e9e5da23cd40eaf7f6cb9f99144` |
| `r2-step-pos.csv` | Forearm twist, +5 deg step: 90 percent in 0.12 s, overshoot 0.19 deg, on its reference from 0.2 s, feedback at most 0.44 Nm, 1.17 rad/s | `9b65a2edcaad057386867db1eb9286e309b30857907f986b41a1fad95683209e` |
| `r3-step-neg.csv` | Forearm twist, -5 deg step: 90 percent in 0.18 s, no overshoot, rests 0.17 deg short, feedback at most 0.45 Nm, 0.98 rad/s | `b42dab917d9d4b690147b7fed0fab7b95177bb5e1c0512624af425d2b6c3d944` |
| `r4-track.csv` | Forearm twist follows its column of the taught motion after a home move of 0.4 deg: completed (tracking error at most 0.80 deg, RMS 0.34 deg, no bound acting), ended by the operator 7.7 s after the motion's end | `1f23f96b1235a2542cfb4632ab86ed4afebf52699096eae9730b924fbc61c053` |

## `near1k-s14-20261207/` (near-1 kHz sitting 14, the three large joints: the shoulder pan, the upper-arm twist and the shoulder tilt, 2026-12-07 and 2026-12-08)

Fourteen launches of `x7_pd --loop reply --level A` with `--joint pan`,
`twist` and `tilt`: holds, `--step positive` and `--step negative` (5
degrees on the pan and the twist, 10 on the tilt) and `--track` with
`--speed-stop 2`. The first hold ran with the default velocity estimate;
every later run with `--velocity-hysteresis` (the option of `fe2c1ce`);
the steps from `p2g-step-pos.csv` on also with `--rest-on-grid`, on the
operator's build of `eef3a69`. The pan's negative step with the grid was
not run. One joint under the PD in each run; the other six float. Two
runs have one failed read each; no run has a write failure. Reply-paced
loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration. Kept on the
same volume as the control-rate sections; checksums taken 2026-12-08.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 25 files (234 MiB); taken from the originals and verified on the copies | `251b171529b4293cc1cd20b927bb9a52da9a92b1fd1d88ec7b18a7ae10353762` |
| `motion.zvs` | The recorded motion the three track runs followed: the same file as sitting 11's, copied from sitting 13's directory; each log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `probe1.csv` | Torque-off probe on 2026-12-07 at 14:07, before the first run, reply-paced, 60 s: 60,002 cycles, largest period 1.331 ms, no read or write failures | `d8efcb3edec02eaef96889c5a52023d6109cf36a337bfcc682313207e32101e6` |
| `probe1.summary.toml` | Probe summary of the above | `267ab4f86f11c61892be7366e7aa845f1c665e6b4ecc8ff791b30d725c5d2a0f` |
| `p1-hold.csv` | Shoulder pan (servo ID 2), hold with the default velocity estimate (2026-12-07): the reading swings over three to four counts about four times a second (47 percent of the rows off the reference, ripple 37 mNm, 0.123 Nm at the most); ended by the operator. The sitting paused here | `67e6dbf6738238bc911d19fa48563ef8147b3e0c353198e3d9c4335c10fcd685` |
| `probe2.csv` | Torque-off probe on 2026-12-08 at 11:28, 60 s: 60,002 cycles, largest period 1.321 ms, no read or write failures | `39ecbbd93f5c0e4dd4434cb03bfe745b7577c49b5548bb9c48d8d3383bfeb200` |
| `probe2.summary.toml` | Probe summary of the above | `01666d57e80ad6ed0c46f2b6aa4f7e81adce871d4b40c59c8f8f79cc08ee3103` |
| `p1h-hold.csv` | Shoulder pan, hold with `--velocity-hysteresis`: quiet (0.7 percent of the rows off the reference, ripple 2.0 mNm, 0.025 Nm at the most); one failed read 8.35 s after the marker (a feedback interval of 6.03 ms), the run went on | `08f3628b4e52b177e83f90ecc62dd95525839fae7e538aabc5a0ac2c4809ee73` |
| `probe3.csv` | Torque-off probe at 11:51, after the failed read, 60 s: 60,002 cycles, largest period 1.280 ms, no read or write failures | `b33e68deabb1fba53ff009140c09db862fe942aceba1879f36ac2c6c2107cda3` |
| `probe3.summary.toml` | Probe summary of the above | `3bee73a77ba3c35198a5db193d8195591c2c1829e0c046a83c4c5b2b25b8930a` |
| `p2h-step-pos.csv` | Shoulder pan, +5 deg step with the hysteresis: 90 percent in 0.107 s, overshoot 0.89 deg, 0.92 rad/s, feedback at most 0.698 Nm; then swings over three to four counts until the run's end (ripple 24 mNm, 0.127 Nm at the most); one failed read 15.73 s after the marker (7.00 ms) | `98d60d913240f8b99ad26640e7ca01ddd4aa8a8826f47704600302fdedb746b5` |
| `p3h-step-neg.csv` | Shoulder pan, -5 deg step with the hysteresis: 90 percent in 0.100 s, overshoot 0.98 deg, 0.92 rad/s, 0.698 Nm; then swings as after the positive step (ripple 24.1 mNm, 0.131 Nm at the most) | `da03d85d5644cf18f1fe8151cadbae16af916d3192dd28e2d66b065cd90b0011` |
| `probe4.csv` | Torque-off probe at 13:50, on the build of `eef3a69`, 60 s: 60,002 cycles, largest period 1.584 ms, one overrun, no read or write failures | `30e44f544a941d303e2079186e9f13644d5039f3aa2847988910de2247740e9f` |
| `probe4.summary.toml` | Probe summary of the above | `1e07c8b14609d4365fc5544b536a4e8c86872c8fb8265ac713c86fcd4e8fb7d3` |
| `p2g-step-pos.csv` | Shoulder pan, +5 deg step with the hysteresis and `--rest-on-grid`: the step is not taken (the pan was not within one count of its anchor before it); a 30 s hold with the reference on a reading that swings over three to four counts (ripple 22 to 24 mNm, 0.141 Nm at the most); ended by its window | `7b74aaf100a888b1ef959aa9a3495bb7f31782fb9b613d849d694bf812d67cb5` |
| `u1h-hold.csv` | Upper-arm twist (servo ID 4), hold with the hysteresis: quiet (0.7 percent of the rows off the reference, ripple 2.1 mNm, 0.025 Nm at the most); ended by the operator | `9627afc2ea157d50fc8e9ef44c97e7c66faf7bde11108f68f4f7461bb1bd1356` |
| `u2g-step-pos.csv` | Upper-arm twist, +5 deg step with both options: at rest in 0.38 s, overshoot 1.49 deg, 0.75 rad/s, feedback at most 0.687 Nm, rests one count short | `116a4b1e3d3fcb94d9e05d552d6413cc1b80c373f2ef474382ee0b2d0c29f07b` |
| `u3g-step-neg.csv` | Upper-arm twist, -5 deg step with both options: at rest in 0.35 s, overshoot 0.97 deg, 0.80 rad/s, 0.712 Nm, rests five counts short | `0d5640fec9cde68d616d906bd128c354c427f3ef2f31bc45b8f4e2bd03430c7d` |
| `u4h-track.csv` | Upper-arm twist follows its column of the taught motion after a home move of 13.6 deg: completed (tracking error at most 1.25 deg, RMS 0.57 deg, no bound acting). The floating forearm twist (servo ID 6) rolled 91.5 deg, from 17 to 92 deg in about 1.6 s (1.04 rad/s over 50 ms), and stayed there | `f6cd376027fa64a6afdac92634defa47f4f66c409c2e8de9fbfd8fccd2f3e53a` |
| `t1h-hold.csv` | Shoulder tilt (servo ID 3), hold with the hysteresis, released 58 deg back: the reading alternates between the reference and one count below it, 0.023 Nm at the most; ended by the operator | `535ced54e8e0f1130e401ce51f7eb142b87e6daacf024c54218f40b49dd172fe` |
| `t3g-step-neg.csv` | Shoulder tilt, -10 deg step with both options, from 39 to 29 deg back (lifting): at rest in 1.01 s, overshoot 3.16 deg, 0.92 rad/s, the 1.0 Nm cap on 101 rows, rests on the reference | `b6e0f04a0aed7041b9be34b6ab9a557ae5dcae97b45d27969c92094b3cc27d06` |
| `t2g-step-pos.csv` | Shoulder tilt, +10 deg step with both options, from 5 to 15 deg back: at rest in 0.89 s, overshoot 2.37 deg, 0.64 rad/s, the cap on 207 rows, rests two to three counts past, `at-the-cap` raised; three feedback intervals of 1.54, 1.64 and 3.03 ms 1.5 s after the step, no failed read | `d269aaf5a09974df56b2368523640ed36cb58ddb9298ab6abe40c5cc5c33588e` |
| `probe5.csv` | Torque-off probe at 15:27, before the tilt's track, 60 s: 60,002 cycles, largest period 1.235 ms, no read or write failures | `5e4ff87b42e87791bba3b5a88a5f3a4a95fd2107d0079a4ca7f992fb1fd47d48` |
| `probe5.summary.toml` | Probe summary of the above | `a16e562e016d9ac98c6934d39808e2140b59ba4afc902b4811dbc51121968ebc` |
| `t4h-track.csv` | Shoulder tilt's column of the taught motion after a home move of 15.8 deg: the program completed, but the tilt stood still for nearly all of it (15.3 deg forward for 11.3 s with -0.93 to +1.21 Nm applied beyond the gravity term and the 1.0 Nm cap on 641 rows, one slip of 6.3 deg, then 21.6 deg forward for 12.8 s); the reference left it by at most 8.20 deg (RMS 3.70 deg) and ended 4.13 deg away (description corrected after the archive, 2026-12-08) | `00cc7798cce784b09db3bab192206f055e67f419b6d799c404a0a61b84ba8691` |
| `p4h-track.csv` | Shoulder pan follows its column of the taught motion after a home move of 83.1 deg: completed (tracking error at most 1.08 deg, RMS 0.53 deg, no bound acting); swings over three to four counts in both rests (0.145 Nm at the most) | `233894f9c78d43e5c825d78631ea03fec1ac290d91d97cde9fe0b897459e7a1d` |

## `near1k-s15-20261208/` (near-1 kHz sitting 15, the shoulder pan with half the damping and the shoulder tilt's lift with a 1.5 Nm cap, 2026-12-08)

Eleven launches of `x7_pd --loop reply --level A --gains` on the
operator's build of `9c2631e`, after two torque-off probes: the pan's
hold and `--step positive` with `kd=0.125` and `--velocity-hysteresis`
(three holds, three steps), and the tilt's `--step positive` of 10
degrees with `kp=10,cap=1.5`, `--velocity-hysteresis` and
`--rest-on-grid` (five runs, the first released leaning back). One
joint under the PD in each run; the other six float. One run was ended
by the arm's feedback-gap stop and one by the motion stop; no run has a
failed bus read or a write failure. Reply-paced loop, SCHED_FIFO 80 on
CPU 3, 4 Mbps, vendor calibration. In the order the files were made.
Kept on the same volume as the control-rate sections; checksums taken
2026-12-08.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 15 files (144 MiB); taken from the originals and verified on the copies | `66e58b011931fbba581446847eb55bfb1b1007ca1b28c0250630cf6fc3da7210` |
| `probe1.csv` | Torque-off probe at 18:57, reply-paced, 60 s: 59,981 cycles, two failed reads (timeouts 15.5 s and 19.7 s into the run), largest period 5.021 ms, no write failures; the developer's self-tests ran on the host in those seconds | `370214b5af99ca6a307bc8d6f5851e8b4432dcdd49918a38cfac5c67e07c48a9` |
| `probe1.summary.toml` | Probe summary of the above | `1cd7f0eef7e88dae17673b403ebce2e841e7bde6d5e10f24fe651bd86a87a85c` |
| `probe2.csv` | Torque-off probe at 19:06, on a host left alone, 60 s: 60,000 cycles, largest period 2.016 ms, no read or write failures | `11750c4cc8673becbb418498fcb6fc4263a62613b1aab7c00c505833de535f57` |
| `probe2.summary.toml` | Probe summary of the above | `1b2acc23608569b48edbf79c3c936bfd3549976d60a96b99fea58f175f7b8a3d` |
| `p5k-hold.csv` | Shoulder pan (servo ID 2), hold with `kd=0.125` and the hysteresis: swings over three to four counts for seconds 1 to 5 after the release (ripple 16 to 18 mNm), then quiet for 18 s; ended by the operator | `6bf859418d031ba4b59a6352dd2a9dcc8bb7611dcb4dec4605914df1c65e08b2` |
| `p6k-step-pos.csv` | Shoulder pan, +5 deg step with `kd=0.125`: the step is not taken (the pan was not within one count of its anchor before it); the pan swings for the whole 30 s (ripple about 20 mNm); ended by its window | `4a86de758b5a096d09bfa8fb182cae586c9330967a0ea4d59264ee487177b48a` |
| `t5-lift-cap15.csv` | Shoulder tilt (servo ID 3), +10 deg step with `kp=10,cap=1.5` and both options, released 43.7 deg BACK (gravity term -0.51 Nm): the step goes with gravity, 13.8 deg at the peak, 1.29 rad/s, the cap on 28 rows, at rest 3.34 deg past its reference against 0.58 Nm for 9.5 s. Not a lift | `6e188107f3c7c3613333c58869320d8f036976379a1865a24b0d4fccb2b470d2` |
| `t5-lift-cap15-2.csv` | Shoulder tilt, the same step from 28.8 deg forward (gravity term 2.25 Nm, the cap 0.67 of it): lifts 6.94 deg in 0.46 s, 0.46 rad/s, the cap on 126 rows, then stands 3.12 deg short against 0.54 Nm for 7.7 s; the floating upper-arm twist travels 5.7 deg afterwards | `3f1bd877cab8e4a692ee7d9138323a515e1d77c545e800a962526a9726d4351d` |
| `t5-lift-cap15-3.csv` | Shoulder tilt, the same step from 38.1 deg forward (gravity term 2.51 Nm, the cap 0.60 of it): creeps 5 counts in 0.1 s, then stands 9.9 s with the feedback at the cap (9,970 rows) | `97aaa3546112701a2ed5ef18aa970e7f64fb4afa601b8d1090efcc01e60b1608` |
| `p5k-hold-2.csv` | Shoulder pan, hold with `kd=0.125`: quiet for 16.6 s, then ended by the arm's feedback-gap stop (19.6 ms from a write to the next read's start; no bus read timed out) | `80e520eea5cefa5a7a18111ecb931ae7f24d9156965cd5b92661f8f77575ab1b` |
| `p5k-hold-3.csv` | Shoulder pan, hold with `kd=0.125`: quiet for 16 s; ended by the operator | `abf67e2d4775d65f6f70a0d80bd1c16b8e0d2d023ee4e16a01b0484862338f39` |
| `p6k-step-pos-2.csv` | Shoulder pan, +5 deg step with `kd=0.125`: taken, 1.86 deg too far, 1.20 rad/s; swings for about 7 s after it, then a one-count flicker to the run's end | `d32277b522ea4df5495a11709c43689be4b0eccb942d27a6dd281ef2d6d75eb0` |
| `p6k-step-pos-3.csv` | Shoulder pan, +5 deg step with `kd=0.125`: taken, 2.03 deg too far, 1.14 rad/s; swings for about 6 s after it, then quiet | `d06d532260af133b8138fc553c56080433fe66ba4b82561b13f4e25fb85d3786` |
| `t5-lift-cap15-4.csv` | Shoulder tilt, the same step from 21.6 deg forward (gravity term 1.82 Nm, the cap 0.82 of it): lifts 9.49 deg, 0.68 rad/s, the cap on 77 rows, 0.55 deg short at rest; ended by the motion stop 7.05 s after the step, when the floating forearm twist (servo ID 6) was 30.1 deg from its release reading (the upper-arm twist 18.7 deg) | `543720c454a5bc7b01ba63ca9efd8633e90afaf0be7551d91d1c80903fb7d10e` |
| `t5-lift-cap15-5.csv` | Shoulder tilt, the same step from 23.9 deg forward (gravity term 1.95 Nm, the cap 0.77 of it): lifts 9.40 deg, 0.74 rad/s, the cap on 94 rows, 0.71 deg short at rest; the other joints stand | `e9d76a3aebf745da31368d9c746a24ab05b01d724d01dc9981c26cbb9d8319cb` |

## `near1k-s16-20261209/` (near-1 kHz sitting 16, the shoulder tilt's lifting step with a 2.0 Nm cap, 2026-12-09)

Three launches of `x7_pd --loop reply --joint tilt --level A --gains
kp=12,cap=2 --velocity-hysteresis --rest-on-grid --step positive
--lift-only` on the operator's build of `26d7a95`, after one torque-off
probe. The tilt under the PD, the other six joints floating; every run
ended by the operator, none with a failed bus read, a write failure or
a motion stop. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor
calibration. In the order the files were made. Kept on the same volume
as the control-rate sections; checksums taken 2026-12-09.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 5 files (42 MiB); taken from the originals and verified on the copies | `e10b36e5b27a55c23bb89f99ac18fd48815cc02d9521aec6ab7fde9d4057ce15` |
| `probe1.csv` | Torque-off probe at 11:52, reply-paced, 60 s: 60,002 cycles, largest period 1.300 ms, no read or write failures | `8be6933a84497fb3e97ad7eaa234d99e7a35ce55f03ad8bf3a9d75bb34b25d1a` |
| `probe1.summary.toml` | Probe summary of the above | `594526876ffc3328bf55136325fed082b94ff0522cb275b0bff35101e79595a1` |
| `t6-lift-cap20.csv` | Shoulder tilt (servo ID 3), +10 deg step from 24.7 deg forward (gravity term 1.77 Nm): peak 2.38 deg past the reference after 0.33 s, 1.07 rad/s, the cap on 15 rows, at rest 1.76 deg past against 0.37 Nm; the floating forearm twist (servo ID 6) still rolling at the release, the floating upper-arm twist (servo ID 4) travels 18.4 deg after the lift | `d01b09b77724051f5757d548861d83d3a3fe96e6b50ed3013fd79e0d8f0c87bb` |
| `t6-lift-cap20-2.csv` | Shoulder tilt, the same step from 22.0 deg forward (1.79 Nm), every joint still at the release: peak 1.93 deg past after 0.31 s, 1.01 rad/s, the cap on 14 rows, at rest 1.57 deg past against 0.33 Nm; the upper-arm twist travels 9.9 deg after the lift | `3c3fede2cfda3677c9cfc27251fbe88089ef2c322bea3e1cca049ff46a636053` |
| `t6-lift-cap20-3.csv` | Shoulder tilt, the same step from 40.1 deg forward (2.52 Nm): no overshoot, 0.67 rad/s, the cap on 31 rows, at rest 0.79 deg short with 0.17 Nm; the reading at rest has single rows two counts lower across a count that is never read | `760df6799aa42f40dc20555fe57dc13a812f4e14dddab480433e0a882714140f` |

## `near1k-s17-20261209/` (near-1 kHz sitting 17, one step per large joint with more damping, 2026-12-09)

Eight launches of `x7_pd --loop reply --level A --gains ...` on the
operator's build of `26d7a95`, after one torque-off probe: the shoulder
pan with `kd=0.375`, the upper-arm twist and the elbow with
`kd=0.3125`, the shoulder tilt's lift with `kp=12,kd=0.5,cap=2` and
`--lift-only`. One joint under the PD, the other six floating; every
run ended by the operator, none with a failed bus read, a write failure
or a motion stop. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps,
vendor calibration. In the order the files were made. Kept on the same
volume as the control-rate sections; checksums taken 2026-12-09.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 10 files (85 MiB); taken from the originals and verified on the copies | `cff5d25a72460332cb2ad39585850059bc84d44dd2d90ebe4d328ba9b141f0d0` |
| `probe1.csv` | Torque-off probe at 13:35, reply-paced, 60 s: 60,002 cycles, largest period 1.475 ms, no read or write failures | `6068ca10d8f4a2d0ba4fed76056f89d2f78ae2e9a827471dccf22d01bb824a33` |
| `probe1.summary.toml` | Probe summary of the above | `d3a04ebba913332ebf6942d0a7bb4450581298ece0c733ad0cf520e505d3986b` |
| `d1-pan-pos.csv` | Shoulder pan (servo ID 2), `kd=0.375`, velocity hysteresis, +5 deg step: 0.19 deg past the reference after 0.17 s, 0.77 rad/s; quiet before the step, the known swing after it (span 3 counts, 47 of 2,000 rows outside the rest band) | `3b51afb175c74ced440290f3e7ac0e6bd2d27955ca1aa99cabad81e6c4b652ed` |
| `d2-pan-neg.csv` | Shoulder pan, the same setting, -5 deg step: 0.54 deg past after 0.17 s, 0.89 rad/s; a weak swing after the step (21 of 2,001 rows outside the rest band, longest run 2) | `12fe9112db8438e79b5e06f78fdab22852c09b81c9ed9c40b0840d7498036434` |
| `d3-twist-pos.csv` | Upper-arm twist (servo ID 4), `kd=0.3125`, velocity hysteresis, references on the grid, +5 deg step: 1.05 deg past after 0.21 s, 0.77 rad/s, at rest 0.28 deg short | `865599b67315a5989f5f070c8f5d9aea44a899a39ba96a0055365ce1f88e35c3` |
| `d4-twist-neg.csv` | Upper-arm twist, the same setting, -5 deg step: 0.53 deg past after 0.22 s, 0.71 rad/s, at rest 0.11 deg short | `cf459940fb19e98678ee2dbdc47d9fe5db44967065903c84d0305a050da50966` |
| `d5-elbow-pos.csv` | Elbow (servo ID 5), `kd=0.3125`, +10 deg step (straightening): 1.34 deg past after 0.25 s, 1.20 rad/s, the cap on 45 rows, at rest 1.24 deg past against 0.17 Nm | `b85855736239e1aa73307f5fb526072dfa3aeec7730976d8457434d5bebb25b6` |
| `d6-elbow-neg.csv` | Elbow, the same setting, -10 deg step (bending): no overshoot, 1.26 rad/s, the cap on 31 rows, at rest 1.12 deg short with 0.16 Nm | `1a7d04676694c9f73b3840c1a7ba9ab0aa0e91bbd8490867248be3fe2a51ef23` |
| `d7-tilt-shallow.csv` | Shoulder tilt (servo ID 3), `kp=12,kd=0.5,cap=2`, velocity hysteresis, references on the grid, `--lift-only`, +10 deg step from 15.7 deg forward (gravity term 1.26 Nm): 1.32 deg past after 0.29 s, 1.11 rad/s, the cap on 12 rows, at rest 0.99 deg past against 0.21 Nm; the floating upper-arm twist travels 24.8 deg after the lift (25.4 deg from its place at the release) | `889489a36aa5aff023e747c60b4d4b5c65994d81035952dd4670722781a15655` |
| `d8-tilt-deep.csv` | Shoulder tilt, the same setting, the same step from 45.2 deg forward (2.67 Nm): lifts 7.2 deg without overshoot, 0.52 rad/s, the cap on 29 rows, at rest 2.90 deg short with 0.61 Nm | `0e196c28eaf316d290bbbe42669fa1d7966041b99bb9a3dcf4b65b27283bbd60` |

## `near1k-s18-20261209/` (near-1 kHz sitting 18, the shoulder tilt on the taught motion with a fixed and a load-following friction level, 2026-12-09)

Four launches of `x7_pd --loop reply --joint tilt --level A --gains
kp=12,kd=0.5,cap=2,effort=2.5 ... --velocity-hysteresis --track
motion.zvs --speed-stop 2` on the operator's build of `9b85972`, after
a torque-off probe, with a second probe after the run that reported a
failed read: twice the fixed 0.2 Nm friction level, twice
`ff_friction=0.05,ff_lift=0.33,ff_lower=0.33`. The tilt under the PD,
the other six joints floating; every run completed its track and was
ended by the operator, none with a write failure or a motion stop.
Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration.
The sheet planned three runs; the second load-following run and the
second fixed run were made outside it, on the owner's decision. In the
order the files were made. Kept on the same volume as the control-rate
sections; checksums taken 2026-12-09.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 9 files (85 MiB); taken from the originals and verified on the copies | `58ec1c5efd5b49a2986b4d18bab8d1aac14e886238a60366f52c63ca8c434a5c` |
| `motion.zvs` | The recorded motion the four track runs followed: the same file as sitting 11's, copied from sitting 14's directory; each log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `probe1.csv` | Torque-off probe at 17:41, reply-paced, 60 s: 60,002 cycles, largest period 1.322 ms, no read or write failures | `72f6841cb6e4beebbdd05c54c451e4a0b59627941239b62743913cd760d418c4` |
| `probe1.summary.toml` | Probe summary of the above | `8fe43a0c89a8cc0ab1ee338f389d6130e24d2edf8c8debdf74ea7632064d191f` |
| `f1-tilt-fixed.csv` | F1, the fixed 0.2 Nm level: over the motion largest error 6.12 deg, rms 2.16 deg, stalled 3.87 s, +1.49 deg at the end; gravity term on the first posture 1.82 Nm; no flag, no failed read | `9347250df31545a168a7fcf2fe6783523a009385683124d37336b4835d95ea26` |
| `f2-tilt-load.csv` | F2, the level following the load (0.05 Nm + 0.33 of the gravity term): largest 3.78 deg, rms 1.10 deg, stalled 2.71 s, -0.94 deg at the end; 1.86 Nm. One failed read (one feedback interval of 5.84 ms, 13.7 s into the motion); the floating forearm twist (servo ID 6) travels 46.8 deg (`passive-travel` flag). The between-run check pauses on both | `d88905f80f39ae67807639a6e47b5b212086c7b5fb0d44d661dc26dd402d287c` |
| `probe2.csv` | Torque-off probe at 17:50 after the failed read, 60 s: 60,001 cycles, largest period 1.343 ms, no read or write failures | `6443ab1c71bcca8d31f81c1568de48ddb933da3b95d4dcdfeb8edc2aec3d017a` |
| `probe2.summary.toml` | Probe summary of the above | `6200cce57c1a67e29e26998ed107d62237d7eddd651ea04671e67a06ab260410` |
| `f2-tilt-load-2.csv` | F2's command once more (outside the sheet): largest 3.54 deg, rms 1.15 deg, stalled 2.85 s, -1.15 deg at the end; 1.79 Nm; no flag, no failed read, the forearm twist does not move | `e1435a283649163e92d93e20953922a69a68837b1f333c64553ff9f35cad6d07` |
| `f3-tilt-fixed.csv` | F3, the fixed level again (made after the pause, outside the sheet's order): largest 4.27 deg, rms 2.00 deg, stalled 3.67 s, +2.63 deg at the end; 1.77 Nm; one flag (`off-reference: after`), no failed read | `20e0d05b18ba54fae0ba429046c90631e910c7e39011e3a72a65ecde4568d8da` |

## `near1k-s19-20261210/` (near-1 kHz sitting 19, all seven arm joints under the PD: a hold, the home move with a dwell, the taught motion twice, 2026-12-10)

Four launches of `x7_pd --loop reply --joint all --level A
--velocity-hysteresis` on the operator's build of `96b3f96`, after a
torque-off probe, from the upright release: a hold (`--gains
pan:kd=0.375 --gains tilt:kp=12,kd=0.5,cap=2 --gains twist:kd=0.3125`),
then three tracks with `--speed-stop 2` and, beside those gains,
`tilt:effort=2.5`, `forearm:ff_friction=0.02` and
`flex:ff_friction=0.08`: one on `dwell.zvs`, two on `motion.zvs`. All
seven arm joints under the PD, the gripper floating; every track
completed (`DONE`, `bad_sample=0`), no update at any bound, no failed
read or write, no motion stop. Reply-paced loop, SCHED_FIFO 80 on CPU
3, 4 Mbps, vendor calibration. The sheet's check paused after the
dwell run (the elbow at rest 4.04 degrees off, the case the sheet
leaves to the owner and the developer) and after the first track (the
pan swinging over 4 counts while it waited); the second track was made
outside the sheet's condition, on the owner's decision. In the order
the files were made. Kept on the same volume as the control-rate
sections; checksums taken 2026-12-10.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 8 files (146 MiB); taken from the originals and verified on the copies | `c54069a2c9651278a07cb477a53f3fe2e4fbcc6549b99e7aca42548eb53ccdf1` |
| `probe1.csv` | Torque-off probe at 11:18, reply-paced, 60 s: 59,999 cycles, largest period 2.636 ms, no read or write failures | `bd9d38d27e61d055ff4e603111271ab5df1044878afff56d572fbf50954c5353` |
| `probe1.summary.toml` | Probe summary of the above | `c8dd692be56614a278adc169f2c3d6a646d7567504594ec7e0b620ae715afd33` |
| `motion.zvs` | The recorded motion the two track runs followed: the same file as sitting 11's, copied from sitting 14's directory; each log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `dwell.zvs` | The dwell run's motion: the recorded motion's first frame 500 times (5.39 s with the rests) | `04826bb681e6eee908e370b036ee3a2e545eb6a248c5ffa1a249627ea4c4767a` |
| `a1-hold.csv` | A1, the hold of all seven joints, 20 s (119 columns): every joint within 0.2 deg of its release, largest feedback 0.15 Nm (the pan); 1000.03 Hz, largest feedback interval 1.106 ms; no flag; ended at the window's end | `15887909a01418d94269b6ff33124997dce48a8fe090a1525a247248dd8ee1a1` |
| `a2-dwell.csv` | A2, the home move (12.77 s, the pan's 97.6 deg) and the dwell (148 columns): the elbow moves in five slips of 1 to 5 deg and rests 4.04 deg short through the dwell and after it, held by its friction against 0.56 Nm of feedback; the tilt +1.97 deg, the others within 0.65 deg; 1000.03 Hz, largest interval 1.193 ms; one flag (`off-reference` on the elbow, dwell and after) | `b2e9be03a7edda93436792f9b192b5b3017691b27b69b4d4d9450b69236483c5` |
| `a3-track.csv` | A3, the home move and the taught motion: over the motion largest error and rms pan 1.02 and 0.48 deg, tilt 4.15 and 1.88, twist 1.22 and 0.42, elbow 3.83 and 1.99, forearm twist 0.75 and 0.17, wrist flex 1.13 and 0.45, wrist rotation 0.44 and 0.14; standing 3.80 s (tilt) and 2.28 s (elbow); the elbow 2.90 deg short on arriving; fastest joint 0.83 rad/s; 1000.03 Hz, largest interval 1.138 ms; one flag (`swinging-at-rest` on the pan while it waited: 4 counts across a code its reading skips) | `f11a2a372a37005fb1eed1d37a54c77c2e50078b3dd26034c5e3f38750405532` |
| `a4-track.csv` | A4, A3's command once more (outside the sheet's condition): pan 1.06 and 0.48 deg, tilt 4.27 and 1.70, twist 1.21 and 0.42, elbow 4.55 and 1.91, forearm twist 0.72 and 0.17, wrist flex 1.05 and 0.43, wrist rotation 0.43 and 0.14; standing 3.49 s (tilt) and 2.32 s (elbow); the elbow 2.29 deg short on arriving; the pan quiet while it waited; 999.98 Hz, one interval over 1.5 ms (1.603 ms); one flag (`rings`: the pan early in the home move, 22 reversals in one second over 7 counts, and the forearm twist in the motion, 16 over 10 counts) | `a453371f573f6a148bed5c5af979fbe729bf6e432b42a71384ff29cc14c3c530` |

## `near1k-s20-20261210/` (near-1 kHz sitting 20, all seven arm joints with friction feedforward levels inferred from sitting 19, the elbow's level in two stages, 2026-12-10)

Six launches of `x7_pd --loop reply --joint all --level A
--velocity-hysteresis` on the operator's build of `96b3f96`, after a
torque-off probe, from the upright release. Two holds with sitting
19's gains (`--gains pan:kd=0.375 --gains tilt:kp=12,kd=0.5,cap=2
--gains twist:kd=0.3125`), the second a repeat on the owner's decision
after the first one's pan swung. Then three tracks with `--speed-stop
2` and, beside those gains, `tilt:effort=2.5` and the friction
feedforward levels `pan:ff_friction=0.03`, `tilt:ff_friction=0.45`,
`twist:ff_friction=0.03`, `forearm:ff_friction=0.02`,
`flex:ff_friction=0.08`, `wrist:ff_friction=0.02`: one on `dwell.zvs`,
one on `motion.zvs`, and two on `motion.zvs` with
`elbow:ff_friction=0.3` (0.2 before), the second of them after the
owner had closed the sitting, behind a second probe. All seven arm joints under the
PD, the gripper floating; every track completed (`DONE`,
`bad_sample=0`), no update at any bound, no write failure, no motion
stop; one failed read in the fifth launch, at rest after its motion.
Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration.
Under the sheet's fourth version the owner decided each start; the
check's verdict for every run is in its row. In the order the files
were made. Kept on the same volume as the control-rate sections;
checksums taken 2026-12-10.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 12 files (211 MiB); taken from the originals and verified on the copies. The first nine were archived first (their inventory then: `744885e7...`); the second probe and the repeat of B4 were added the same day, the nine rechecked | `ed089891ca6affedc824c7d235ba89daf4d7c418908030858d76e0de99959185` |
| `probe1.csv` | Torque-off probe at 14:22, reply-paced, 60 s: 60,003 cycles, largest period 1.187 ms, no read or write failures | `5f19a91debb4c688c42a20096ca580fec4b50c265ba13171c0d419a11315939e` |
| `probe1.summary.toml` | Probe summary of the above | `ba83e612748e97a2b723d4404a29fabcbbce59ec939dceab64a9d5055f890432` |
| `motion.zvs` | The recorded motion the two track runs followed: the same file as sitting 19's, copied from its directory; each log's `# track:` line carries this hash | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `dwell.zvs` | The dwell run's motion: the recorded motion's first frame 500 times (5.39 s with the rests); the same file as sitting 19's | `04826bb681e6eee908e370b036ee3a2e545eb6a248c5ffa1a249627ea4c4767a` |
| `b1-hold.csv` | B1, the hold of all seven joints, ended by the operator 17.6 s after the release: the pan, released at -29 counts (3 from the code -32 its reading skips), swings from t=4.4 to 10.9 s over 6 to 8 counts at 13 to 23 reversals a second, its feedback over 0.57 to 0.70 Nm; the upper-arm twist with it over 4 counts (0.31 to 0.35 Nm); both stop by themselves and are quiet for the last 10 s; the other joints within 3 counts; no update at any bound; 1000.03 Hz, largest feedback interval 1.177 ms. The check pauses (`swinging-at-rest`: pan, twist, and two reversals of the wrist rotation) | `5cfa830211f02799790a0e4403fb35abb413c56fa41df356c0d46984d3518ea7` |
| `b1b-hold.csv` | B1's command once more, on the owner's decision (outside the sheet, which plans no repeat), to the window's end at 20 s: the pan released at +21 counts (11 from the skipped code 32); every joint within 2 counts, no flag; 1000.03 Hz, largest interval 1.068 ms. The check allows the next run | `dbfac4e53a9040f666d55aaa9df0382fa3bba47e9e7adedbbd04bc1edb604c4c` |
| `b2-dwell.csv` | B2, the home move (12.87 s, the pan's 98.3 deg) and the dwell with the new friction feedforward levels on the pan, the tilt, the twist and the wrist rotation: `DONE`; the elbow 2.37 deg short on arriving and 2.42 deg off through the dwell and after it; the tilt +2.03 deg; largest error in the home move pan 0.30 deg, tilt 2.11, twist 0.37, elbow 3.91, wrist rotation 0.29; no update at any bound; 1000.03 Hz, largest interval 1.207 ms. The check pauses for the elbow's rest error alone | `ec364f1c1db2d9e168a9c1f85be9a1935f3d41c650e8ac67a71fc4a0b17450b6` |
| `b3-track.csv` | B3, the home move and the taught motion with B2's settings (the elbow's level 0.2 Nm): `DONE`; over the motion largest error and rms pan 0.43 and 0.15 deg, tilt 4.08 and 1.16, twist 0.68 and 0.21, elbow 4.83 and 2.11, forearm twist 0.64 and 0.17, wrist flex 1.06 and 0.43, wrist rotation 0.26 and 0.06; standing 2.63 s (tilt) and 2.67 s (elbow); the elbow 4.75 deg short on arriving (the limit is 5) and 0.62 deg off at the end; no update at any bound; 1000.01 Hz, one interval over 1.5 ms (1.654 ms). The check pauses (`rings`: the forearm twist, 13 reversals of the error in the second from t=26.57 s, over 6 counts) | `9077396c5b37060928daaa906ea4611ae29b3d4d10bd4e83b4e8385035fede65` |
| `b4-track.csv` | B4, B3's command with the elbow's level at 0.3 Nm, on the owner's decision after B3's pause: `DONE`; pan 0.47 and 0.15 deg, tilt 2.91 and 1.05, twist 0.61 and 0.19, elbow 3.64 and 1.43, forearm twist 0.73 and 0.17, wrist flex 1.18 and 0.42, wrist rotation 0.22 and 0.05; standing 2.73 s (tilt) and 2.13 s (elbow); the elbow 2.11 deg short on arriving and 1.14 deg off at the end; no flag, no update at any bound. One failed read at t=36.67 s, 2.7 s after the motion's end with the arm at rest (one feedback interval of 6.027 ms, no joint moved by more than a count); 999.90 Hz. The check pauses for that read and interval | `16799d27ed2e8a4eaa05bc85140f32712d3b4351576031daa1222fb004e0a346` |
| `probe2.csv` | Second torque-off probe at 14:57, before the repeat of B4 and because of B4's failed read: 60,000 cycles, no read or write failures; the probe counts 3 overruns and 3 skipped periods (none in the first probe), largest period 2.435 ms | `ee5e6d79d81d457a7ecb01fed618eb4e3a0f245c9beeda3f84d6450d141ec1ed` |
| `probe2.summary.toml` | Probe summary of the above | `5fa895dc7a02fada6b596cf056714c00b17e6ecb9a3e29df7bf79d71b32a2f06` |
| `b4b-track.csv` | B4's command once more, on the owner's decision after the sitting's end and the clean second probe (the sheet ends a sitting on a failed read): `DONE`; pan 0.43 and 0.15 deg, tilt 3.44 and 1.14, twist 0.67 and 0.21, elbow 3.49 and 1.38, forearm twist 0.66 and 0.17, wrist flex 1.06 and 0.47, wrist rotation 0.26 and 0.06; standing 2.79 s (tilt) and 1.78 s (elbow); the elbow 2.11 deg short on arriving and 0.97 deg off at the end; no update at any bound, no failed read; 1000.04 Hz, largest interval 1.235 ms. The check pauses (`rings`: the forearm twist, 12 reversals in the second from t=26.26 s) | `7b170628b52b7cc5f7a6ee9a0f5b2604a96fdad2d5a62ce2cbd04e85f0764422` |

## `near1k-baseline-20261210/` (the taught motion under the servos' own 100 Hz modes: position mode and current-based position mode, a fresh baseline for the near-1 kHz study, 2026-12-10)

Nine launches of `x7_follow --bundle` on the operator's build of
`96b3f96` (`--filter low-pass --interpolation shape-preserving-cubic`,
the reference `motion.zvs`), each a complete bundle directory (source
and effective TOML, model and meshes, reference, `hardware.csv`,
`result.toml`, its own `manifest.toml`). Five position-mode starts
under the example's home tolerance of 0.01 rad, of which one completed
and four ended in `home_not_converged` (the elbow sticking inside the
tolerance after the home correction); then, on the owner's decision,
three position-mode runs and one current-based position run under a
home tolerance of 0.03 rad, all completed. No bus failure and no
shutdown fault in any launch; every run ended at its prompt. The
servos' operating mode was read before, written back to 0 afterwards
with the torque read as off, and read again. The table lists the
inventory, the motion, the readouts and each bundle's `manifest.toml`;
every other file is in `SHA256SUMS` and in its bundle's manifest. In
the order the files were made. Kept on the same volume as the
control-rate sections; checksums taken 2026-12-10.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 205 files (89 MiB): nine `x7_follow --bundle` directories, the motion and five servo-state readouts; taken from the originals and verified on the copies | `4c331d83bd529077f4098e1c8a0f76715421641470bc04810a40ce7621954469` |
| `motion.zvs` | The recorded motion every run followed: the same file as sittings 19 and 20, copied from sitting 20's directory | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `servo-state-before.txt` | Before the first run, 18:09: operating mode, torque switch and the three position gains of servos 2 to 9 (40 reads, complete): mode 0, torque 0, gains 800/0/0 on all eight | `220f4cfc227be7998b8e3d3e8e1ddaab9615b1cb66c2a883ac8abb0b1e038ed0` |
| `position/manifest.toml` | First position-mode start, 18:14, home tolerance 0.01 rad (`config/follow_example.toml`): `home_not_converged` at 0.0123 rad (the elbow), 3408 cycles, ended at the abort prompt | `9747c659aa09a8d67bea8471ba611e9b4f18c2c2f4dcd1d4f71f1c5945b3bc18` |
| `position-2/manifest.toml` | Second start, 18:15, same command: `success`, home 0.0061 rad, 2818 cycles; over the motion largest error and rms pan 1.95 and 0.69 deg, tilt 2.82 and 1.16, twist 1.43 and 0.42, elbow 5.94 and 2.86, forearm twist 1.20 and 0.30, wrist flex 2.57 and 0.74, wrist rotation 0.32 and 0.08 | `132d6e6fc47c938d1ee6abb8cb13a50b352f3908d677589cea2e8a9c7b057c74` |
| `position-3/manifest.toml` | Third start, 18:16: `home_not_converged` at 0.0153 rad (the elbow, 10 counts past the goal), 1488 cycles | `affc6bee992f9b839ef515153190770758e7626ad7a001bc331a553df5138314` |
| `position-4/manifest.toml` | Fourth start, 18:16: `home_not_converged` at 0.0153 rad (the elbow), 1400 cycles | `015a0a59e2a46cee43d6cd7f2a87dc3fe2530ab9ada837ebc52c10c01b674719` |
| `position-5/manifest.toml` | Fifth start, 18:18: `home_not_converged` at 0.0153 rad (the elbow), 1209 cycles | `9b3345416091b578c67695f56583c4f336ca6f5a60cd047862e16ac1043dd217` |
| `servo-state-before-f2.txt` | Before the runs under the 0.03 rad home tolerance, 18:48: mode 3 (as position mode left it), torque 0, gains 800/0/0 on all eight | `9a87d72c8f7ec32687842aa8490090382698071f51e2784a62629cf6674b341a` |
| `pos03/manifest.toml` | Position mode under `config/follow_near1k_baseline.toml` (home tolerance 0.03 rad), 18:49: `success`, home 0.0123 rad at the second measurement, 2678 cycles; pan 1.95 and 0.71 deg, tilt 2.80 and 1.16, twist 1.48 and 0.42, elbow 5.72 and 2.78, forearm twist 1.20 and 0.30, wrist flex 2.57 and 0.74, wrist rotation 0.33 and 0.08 | `f0b9324cc12eedd1df55ecaf4711d5937bc810cea36d18f49264cf94a0bde4b4` |
| `pos04/manifest.toml` | The same command once more, 18:54 (the owner's repeat and name): `success`, home 0.0138 rad, 4259 cycles (22 s at the end prompt); tilt 2.77 and 1.14 deg, elbow 5.72 and 2.77 | `6f43729eaaccc1f26e01c01384de4da78ad4c33247eb16865cee2c47f0b2a318` |
| `pos05/manifest.toml` | The same command a third time, 18:54 (the owner's repeat and name): `success`, home 0.0153 rad, 2765 cycles; tilt 2.82 and 1.16 deg, elbow 5.94 and 2.87 | `0644db2f997694e62bd7a988dad3f11ecb8535aa7f2de908964164349f1d311b` |
| `cbp/manifest.toml` | Current-based position mode, 18:56, the tuning `config/follow_cbp_75pct_d_id5_p900_params.toml`, every joint limited to 2.5 Nm, home tolerance 0.03 rad: `success`, home 0.0015 rad, 2307 cycles; pan 0.64 and 0.19 deg, tilt 5.99 and 2.69, twist 1.11 and 0.24, elbow 4.41 and 2.34, forearm twist 0.42 and 0.10, wrist flex 0.79 and 0.33, wrist rotation 0.23 and 0.07 | `79c1db7f4e71c01e8e7d9f797cd52f51c76e8a19d729e74fc6efad5b8ddc29a2` |
| `servo-state-after-runs.txt` | After the last run, 18:58: mode 5, torque 0, the tuning's gains (position gain 900 on ID 5, damping gain 3525, 6375 on ID 3) | `dfd22bc33513c632448476f51f546464af003706e4263476dcf4ce27bfb45dcb` |
| `servo-state-restored.txt` | After operating mode 0 was written back with the torque read as off: the same 40 values as before the first run (the file is byte-identical to `servo-state-before.txt`) | `220f4cfc227be7998b8e3d3e8e1ddaab9615b1cb66c2a883ac8abb0b1e038ed0` |
| `servo-state-after-power.txt` | The handoff's last readout: the same 40 values again (byte-identical). Despite its name it was taken without a power cycle between it and the readout before (the owner's account); the servos were switched off only after sitting 21 | `220f4cfc227be7998b8e3d3e8e1ddaab9615b1cb66c2a883ac8abb0b1e038ed0` |

## `near1k-s21-20261210/` (near-1 kHz sitting 21, the arm pushed by hand under the all-joint PD: a hold and the taught motion, 2026-12-10)

Eight launches of `x7_pd --loop reply --joint all --level A
--velocity-hysteresis` after a torque-off probe, from the upright
release, with sitting 20's gains and friction feedforward levels (the
elbow's 0.3 Nm): one hold, then seven of the taught motion, the first
five on the operator's build of `96b3f96` with `--speed-stop 2`, the
last two on a build of `82e2aeb` with `--speed-stop 6` (that commit
raises the option's upper bound from 4 to 6 rad/s and changes nothing
else in the program). The owner pushed the arm by hand in the hold and
in four of the tracks, to feel its reaction; where and how is his and
is not recorded. No read or write failure in any launch. Reply-paced
loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor calibration. The reviewer
had recommended holding the manual runs; running them, and the 6 rad/s
bound, were the owner's decisions. In the order the files were made.
Kept on the same volume as the control-rate sections; checksums taken
2026-12-10.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 11 files (254 MiB); taken from the originals and verified on the copies | `579d372b470882e5db351255cf5ce73541fac896af65372674b15fd3887fe7fc` |
| `motion.zvs` | The recorded motion every track followed: the same file as sittings 19 and 20 | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `probe1.csv` | Torque-off probe at 19:25, reply-paced, 60 s: 60,003 cycles, largest period 1.203 ms, no overruns, no read or write failures | `fe80230c57a3c1610e6df88d1b4fd7f6ffc17def6c8b895c1d2d7a7589c2898a` |
| `probe1.summary.toml` | Probe summary of the above | `0d9243fbc68cd97f91f191df78094238c313edef8f8be9ddf9de06774948db95` |
| `c1-hold.csv` | C1, the hold of all seven joints from the upright release, pushed by hand: three pushes in the log, the elbow up to 14.7 deg off its reference at 1.26 rad/s, the tilt 6.2, the pan 6.1, the twist 6.2; the elbow's feedback at its cap in 1287 updates (the pan's and the twist's in one each); no stop; ended by the operator 17.9 s after the release | `10918b0bf8af01b540f4fd3847b9c5b0d7a1ac3b517c875a4effb354c3b42964` |
| `c2-track.csv` | C2's first launch: the track refused at the release (the home move and the motion did not fit the 40 s window), the arm held at its release posture; one interval of 1.98 ms; ended by the operator | `25cf8c3b171e7926b070f9f70adc4d02b219540c212359a41ae5adfd5c7d6bc6` |
| `c2-track-2.csv` | The home move and the taught motion, not pushed: `DONE`, no update at a cap; 1000.05 Hz, largest interval 1.212 ms; over the motion largest error and rms pan 0.50 and 0.16 deg, tilt 4.26 and 1.10, twist 0.70 and 0.21, elbow 3.97 and 1.53, forearm twist 0.71 and 0.18, wrist flex 1.12 and 0.43, wrist rotation 0.20 and 0.05 | `0b02b901038d79df8661ee9324e23bcc760decc699cae2602c202e3ff98c1ed4` |
| `c2-track-2-2.csv` | The same once more, not pushed: `DONE`, no update at a cap; 1000.04 Hz, largest interval 1.155 ms; pan 0.49 and 0.17 deg, tilt 2.92 and 1.05, twist 0.61 and 0.21, elbow 3.55 and 1.49, forearm twist 0.70 and 0.18, wrist flex 1.15 and 0.37, wrist rotation 0.21 and 0.06 | `39cfe57f02ee4a9db8e74d8684afea974a3438bed096a110bdb6a679698462bd` |
| `c2-track-3.csv` | Pushed 3.4 s into the motion: the elbow 40 deg off its reference with its feedback at the cap (940 updates), back at 2.02 rad/s after the release: the 2 rad/s speed stop at t=26.28 s | `d2b1ed555e942d835511976f6b8841241b9396eb23e39415847a9b6766942664` |
| `c2-track-4.csv` | A first push survived (the elbow 6.0 deg off, the tilt 5.4); then the pan held 15 deg behind its reference for 0.8 s, back at 2.02 rad/s: the 2 rad/s speed stop at t=23.56 s | `caf6d09854825b95e38fccc8e564ace9f6f674153a8e171cdedb05b91b61cd80` |
| `c2-track-stop-6.csv` | The build of `82e2aeb` with `--speed-stop 6` (the owner's name for the log): two pushes survived (the elbow 9.3 deg off; then 21.6 deg off, back at 2.02 rad/s and within 2 deg after 0.22 s); a third carried the elbow 33.7 deg past its reference: TRACK LOST at t=31.59 s, the arm holding powered after it; ended by the operator | `01a74129cd048ba613e5464fb599eb43bbd4acd6535d425ea5b60d6fba7cad50` |
| `c2-track-stop-6-2.csv` | The same command once more: the first push carried the elbow 28.4 deg behind its reference: TRACK LOST at t=25.52 s; ended by the operator | `e2d2acbe5860a7d4c1b40a05a5e64adb4cc87b26d49850d7b9d4fb219ae61d59` |

## `learning-fel-20261119-220423/`: learning trials, third series, H2 (2026-12-11)

The third series of the
[learning trials](../hardware/learning-trials.md#h2-of-the-third-series),
declared with home tolerance 0.03 rad and otherwise the second series'
follow configuration, at `5ed2ea7` with the arm's bus at 4 Mbps: H2 (two
zero-offset runs, trial 0, and five feedback-error-learning updates and
trials, aggregate RMS 19.311 to 3.838 mrad). Cited in
[history.md](history.md#learning-between-trials-h0-and-h1-on-hardware-2026-11-12).
Checksums taken 2026-12-11. The table lists the hardware bundles (by
`manifest.toml`), their inputs (offsets and weights), the analysis files and
the sitting notes (`notes.txt`, closed: the series is closed and nothing
further runs in it). Not listed: the derived directories `sim/` (the
simulated series) and `report/` (the report page of the experiment, its
figures as PNG and SVG, and the scripts and data behind them), which hold
no hardware telemetry.

| file | role | sha256 |
|---|---|---|
| `follow.toml` | Follow configuration: the second series' with `[home] tolerance_rad = 0.03` | `849df9d85bfbb1132484d5d4a7e976a148c5b9a7b68d3de4f4809b2fb7d63740` |
| `learn-fel.toml` | Learn configuration: `config/follow_learn_example.toml` with `[fel] step = "least-squares"`, `gain = 0.5` and `[fel.regressors] smooth_sigma_s = 0.25`; equals the second series' `fel/learn-fel.toml` | `a5e6033f7458d0b3beb83123ae857b91c387112c078b67a75a3e3cb7f71050c8` |
| `reference.zvs` | The taught reference (the first two series' file) | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `offset_0.csv` | Zero offset (zero-offset runs and trial 0); equals the first two series' file | `0897d49bc2ee3f5c342377dec4818aa8626f89a7ce56490b03d0cc7a120f54cb` |
| `offset_1.csv` | Offset of update 1, from `trial_0`: max 47.4 mrad (elbow), max rate 0.149 rad/s | `5344ad7adaf704ea8e315e72df8e206dfc1c73801b5a37d25d2a569e33db2a40` |
| `offset_2.csv` | Offset of update 2, from `trial_1`: max 70.8 mrad (elbow), max rate 0.272 rad/s | `b48e7093415c6bc6ceb4248df6a0ca9958fee3768a361d2eacd789afb982bcdf` |
| `offset_3.csv` | Offset of update 3, from `trial_2`: max 82.8 mrad (elbow), max rate 0.363 rad/s | `37cf6eebb22a7810db4bddabb96e70c905cd2d6be1d6bbb665a2c37d0dee8009` |
| `offset_4.csv` | Offset of update 4, from `trial_3`: max 89.9 mrad (elbow), max rate 0.429 rad/s | `4a9dde41cdaf13ac79dff0bb4e75e1e2adcd187bf407f95aaa840815620ed4c9` |
| `offset_5.csv` | Offset of update 5, from `trial_4`: max 94.4 mrad (elbow), max rate 0.474 rad/s | `6f759af5ba5d6bc8c06b61c2895f37ba3eec2ea6b37dd925e0545909849b0e90` |
| `weights_0.toml` | Zero weights (trial 0) | `96b359529652c2e9cb284ec407400d9af4aeaa2fa579101d8cc6ad4793e1798e` |
| `weights_1.toml` | Weights of update 1, from `trial_0` | `2a932d7ec10c5d91239bf348009fcbf9687009eb34a3ea5941c81405a557d44a` |
| `weights_2.toml` | Weights of update 2, from `trial_1` | `44be4fe7c1a4150a209c5838a3c544d272d323521e7f8ae118b0a86b8faa6142` |
| `weights_3.toml` | Weights of update 3, from `trial_2` | `838c4f6a620fd550241723dc148fa74e456ff66fc45c01b1c08c90e6057c3871` |
| `weights_4.toml` | Weights of update 4, from `trial_3` | `055f6af6043b95652929f94f1f42585f4864fa506d9371938f1266efc95186fd` |
| `weights_5.toml` | Weights of update 5, from `trial_4` | `bedcbf580930a24cd1d4354b524d159c6b93e9719b285d51b30f0911ad117ff8` |
| `report_1.toml` | Report of update 1 (reads `trial_0`, 200 hold rows; writes `offset_1.csv` and `weights_1.toml`) | `4af50c022ad15adf359d49c1077c59d5754acecc81a51ce41ec3bc6e0dfe2325` |
| `report_2.toml` | Report of update 2 (reads `trial_1`, 189 hold rows; writes `offset_2.csv` and `weights_2.toml`) | `159b357726e26020f4cfecd4d92e4424709a813d6d0f72760975f8872518eec6` |
| `report_3.toml` | Report of update 3 (reads `trial_2`, 200 hold rows; writes `offset_3.csv` and `weights_3.toml`) | `4aaeb15a28e9c0b3d1d71b8b0bf65ef671ad98df2b6d929181067d40e2ef6cdd` |
| `report_4.toml` | Report of update 4 (reads `trial_3`, 172 hold rows; writes `offset_4.csv` and `weights_4.toml`) | `1e6b4ee42a2134b216a80dfd03b0aad4528c2c924bd6da5b8b7d18b2b0e94585` |
| `report_5.toml` | Report of update 5 (reads `trial_4`, 192 hold rows; writes `offset_5.csv` and `weights_5.toml`) | `033057ce67223b806524a6c1fee780f5dfbc60e067ce8594c751be8c87054336` |
| `h0_repeat.json` | `repeat` over `zero_1`, `zero_2` and `trial_0`: repeatable 19.211 mrad (19.208 mrad debiased), non-repeatable 0.604 mrad (3.1 %), initial-state spread 6.136 mrad | `74e46c7937945e87549609c8a5d6421d12bd2cbd21e7a06f9b2c3cb630f027a3` |
| `anatomy_0.json` | `anatomy` of `trial_0`: aggregate RMS 19.311 mrad, above 3 Hz 0.748 mrad | `09d1337b678da17311733a8667d66e2e4947a9112d809d2e3a339c5da70f1491` |
| `anatomy_1.json` | `anatomy` of `trial_1`: aggregate RMS 10.577 mrad, above 3 Hz 0.815 mrad | `e72561edab4aa4331ac643f12337eb5c1696b4d6146ae6113c565e21e503ac6d` |
| `anatomy_2.json` | `anatomy` of `trial_2`: aggregate RMS 6.495 mrad, above 3 Hz 0.750 mrad | `3c82a436b2e8189611e93fee0ffcf80a08482f110f357bf54e55eb8e3fb9ba4c` |
| `anatomy_3.json` | `anatomy` of `trial_3`: aggregate RMS 4.857 mrad, above 3 Hz 0.758 mrad | `2035c1860bec839015adfa13fef020c49dfa232473b9953c142301748727e1dd` |
| `anatomy_4.json` | `anatomy` of `trial_4`: aggregate RMS 4.137 mrad, above 3 Hz 0.752 mrad | `af54e29340e10ffa305e397facb694b646fa8bffe0b47d07a853a8d5e46c49b8` |
| `anatomy_5.json` | `anatomy` of `trial_5`: aggregate RMS 3.838 mrad, above 3 Hz 0.731 mrad | `6926c4bb0295d39175be2e8df5b228afe57bf68dcd5c529cc8a09ef394ff49b3` |
| `anatomy_zero_1.json` | `anatomy` of `zero_1`: aggregate RMS 19.027 mrad, above 3 Hz 0.749 mrad | `3412aff47b065d98744747bf29cb9c9b3eaef275d8dbb98ac91d4000bd72bf62` |
| `anatomy_zero_2.json` | `anatomy` of `zero_2`: aggregate RMS 19.312 mrad, above 3 Hz 0.765 mrad | `a1c4ef660982377588b503baf458f1a6ca359327cdea8d4f536aa59d399b0e06` |
| `params_1_after.toml` | Servo parameter dump of opening 1 after the series' last run (`trial_5`); byte-identical to `params_1_first.toml` | `5cd50def841d0b70d4a33568eea7c685bd3ba16840cf4d7cb0ffaecb00a9a376` |
| `params_1_before.toml` | Servo parameter dump of opening 1, before the first follower run; differs from the later dumps only in `operating_mode` (0 against 3) | `12d9a2bdadb7f42f7374df95f2355ea95ee9885d405acc84e38f2afc3d77cbbe` |
| `params_1_first.toml` | Servo parameter dump of opening 1 after the first follower run (`zero_1`) | `5cd50def841d0b70d4a33568eea7c685bd3ba16840cf4d7cb0ffaecb00a9a376` |
| `notes.txt` | Notes of the series, closed (nothing further runs in the series): the declarations and preparation of 2026-11-19, the reviewer's re-verification of 2026-12-11, the sitting notes, the reviewer's verification after the sitting (with its correction of the rate attribution), and the owner's decisions and closure | `212ceb53ef23effc0af1e17d752aadcd6ee7b46e1358b1a8f282261640441180` |
| `zero_1/manifest.toml` | Zero-offset run 1: success, home 10.7 mrad, worst tracking 99.8 mrad | `6cdff0e627bca2ca3c330c4f9998e017b6689599a197d3535ca6996b8e8f6479` |
| `zero_2/manifest.toml` | Zero-offset run 2: success, home 12.3 mrad, worst tracking 102.1 mrad | `8717bcf954db21bc534b9bb3e2f21fd1cfddbeca00b5f74cbbdd11b12c99e82b` |
| `trial_0/manifest.toml` | Zero-offset run 3 and H2 trial 0 (zero offset): success, aggregate RMS 19.311 mrad | `7c302273fd0d8c0a3c5914e5fd549e18d174117a658f1c846f848fd3f64a956a` |
| `trial_1/manifest.toml` | H2 trial 1 (offset 1): success, aggregate RMS 10.577 mrad | `dfb14f986cd7671555278c43b6a639d88f22960ca84fc769d4e0d634491d39df` |
| `trial_2/manifest.toml` | H2 trial 2 (offset 2): success, aggregate RMS 6.495 mrad | `898837a0966eedd8d292b4c38230646a56f29f985a32bedd838ca536efa1b663` |
| `trial_3/manifest.toml` | H2 trial 3 (offset 3): success, aggregate RMS 4.857 mrad | `336a7045bd1056b67c3810f03cd02efbb674d3a5794cdf94753791b8470177c3` |
| `trial_4/manifest.toml` | H2 trial 4 (offset 4): success, aggregate RMS 4.137 mrad | `9ef2b58d434cd982963b4356286c2c10418ea391ef5ce6cddf5037c7522ed92b` |
| `trial_5/manifest.toml` | H2 trial 5 (offset 5): success, aggregate RMS 3.838 mrad | `79e8550371b9cd80548343c429d9211e8c3a9c9701bc07d905f8944a772da248` |

## `near1k-s22-20261216/` (near-1 kHz sitting 22, the taught motion again on the build of `main`: a hold and two tracks, 2026-12-16)

Sitting 20's B1 and B4 commands once more, from the upright release,
on a build of `fcc2a9c` (`main`, version 0.2.0; `x7_pd` sha256
`4c4f770dcfda...`), the first powered runs since the near-1 kHz and
learning branches were merged and `x7_pd` took its loop preset, PD
setup and track checks from the library. `x7_pd --loop reply --joint
all --level A --velocity-hysteresis` with sitting 20's gains; the two
tracks with its friction feedforward levels (the elbow's 0.3 Nm) and
`--speed-stop 2`. No read or write failure and no update at a bound in
any launch. Reply-paced loop, SCHED_FIFO 80 on CPU 3, 4 Mbps, vendor
calibration. Track figures are `pd_track.py`'s, over the motion's
14.44 s with its rests. In the order the files were made. Kept on the
same volume as the control-rate sections; checksums taken 2026-12-16.

| file | role | sha256 |
|---|---|---|
| `SHA256SUMS` | Inventory of the 7 files (114 MiB); taken from the originals and verified on the copies | `9148d0d57be6053bdf4741c9906cfcfb819d7370a364621b1a73d8ee094e723d` |
| `motion.zvs` | The recorded motion both tracks followed: the same file as sittings 19 to 21 | `fdbd9f6f3c3f67338d6573396c5a20f84b869a693e6442afbeda933854c0709a` |
| `probe1.csv` | Torque-off probe at 16:56, reply-paced, 60 s: 60,001 cycles, mean 1000.009 Hz, one overrun (largest period 1.521 ms), no read or write failures | `0bdec355c270a17da4f6ed1d19154c433805fa432ac3011bd6e45ddbefbdeefa` |
| `probe1.summary.toml` | Probe summary of the above | `84aa953b5fda7f6d6379e99d08bcc26cb63b3b473d5f7d6c2c18a75f43d15ce6` |
| `d1-hold.csv` | VOID attempt, never to enter analysis: no release marker within 8 s of `READY` (the operator was reading the console); the PD never engaged, the arm floated until the timeout's verified shutdown; 8003 cycles at 1000.03 Hz | `be8fc94685c7a2c628c2b30900583402d231964ffb8d0ffe7ca2d3a350a5a8e8` |
| `d1-hold-2.csv` | D1, the hold of all seven joints with sitting 19's gains: no flag, every joint within 0.18 deg of its release, fastest 0.06 rad/s; 1000.03 Hz, largest interval 1.163 ms; ended by the operator 14.07 s after the release | `8a3047a87a1e64cdf2bd760317f782ae97283eca5537a3c5547b5cd51dbb0178` |
| `d2-track.csv` | D2, the home move and the taught motion: `DONE`; the elbow arrived 4.22 deg short; the forearm twist's `rings` (12 reversals in the second from t=27.09 s); 1000.03 Hz, largest interval 1.523 ms; over the motion largest error and rms pan 0.53 and 0.16 deg, tilt 3.92 and 1.20, twist 0.83 and 0.22, elbow 4.24 and 1.68, forearm twist 0.67 and 0.17, wrist flex 1.04 and 0.35, wrist rotation 0.26 and 0.06 | `dedd2eb9c3db629578275ddfcf08005df0ac58e3431167ccec98776a075a68db` |
| `d2-track-2.csv` | D2 once more, 12 s after the first ended: `DONE`; the elbow arrived 2.29 deg short; the forearm twist's `rings` (16 reversals in the second from t=27.42 s); 1000.06 Hz, largest interval 1.150 ms; pan 0.50 and 0.16 deg, tilt 2.89 and 1.05, twist 0.65 and 0.20, elbow 3.38 and 1.45, forearm twist 0.67 and 0.18, wrist flex 1.09 and 0.37, wrist rotation 0.20 and 0.05 | `0684d237a9ef518fbd97840c395d9d34176249f142bd05863f60aeb36d97ae6f` |
