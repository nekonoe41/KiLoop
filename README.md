# KiLoop — Closed-Loop KiCad 10 PCB Layout & Fail-Closed Electrical Verification Engine

[![KiLoop Fail-Closed Verification CI](https://github.com/nekonoe41/KiLoop/actions/workflows/kiloop-ci.yml/badge.svg?branch=main)](https://github.com/nekonoe41/KiLoop/actions/workflows/kiloop-ci.yml)

> **Experimental Research Preview (`v0.7` / R6 + R7 Engine) — Honest Scope & Boundary**  
> This repository implements an **open fail-closed PCB electrical verification & co-design engine** wired to official KiCad `10.0.9` ERC/DRC, `ngspice-42`, and `XC-DSC v4.00`.  
> - **What is verified**: Zero false `PASS` under `strict_model=True` (G1–G3, 20/20 zero-private-dependency Tier-1 tests), **4-layer `dsPIC33AK512MPS506` QFN64 carrier achieving `INTEGRATED_PASS` with zero P13 electrical-model `WARN`** (`rp_model=PASS`, `loop_l_model=PASS` at `5.87 nH`, `pdn_model=PASS`, `spice_model=VERIFIED_PASS`, KiCad `ERC=0` errors, `DRC=0` errors, 13 fab Gerber/Drill files; note static adapter `p9_status` remains `WARN`), SparkFun-5 `15/15` closed pass, **0 new DRC errors across all 18/18 unseen OSS board runs** (`-70.7%` unconnected vs R5, 0 regressions), and a **head-to-head FreeRouting CLI `v2.6.0` benchmark across 11 licensed OSS boards** (`6/11` vs `1/11` PASS; across the **7 boards where FreeRouting emitted `.ses`**, FreeRouting introduced **`53` new KiCad `10.0.9` DRC errors** vs **`0`** for `r6_improved`, with `23` vs `27` unconnected; including the 4 `TIMEOUT_NO_SES` boards at 60s brings total unconnected to `376` vs `61`).  
> - **What is NOT claimed**: `p13_electrical_engine.py` operates strictly at **`MODEL_LUMPED_PROXY`** and is **not** physical 3D EM / SI / PI / EMI compliance certification or fabrication sign-off. Unseen-board routing closed on `3/9` two-layer runs (90s budget) and `0/9` four-layer runs (60s budget); dense four-layer closure remains open (on `r6_u5_mcu_datalogger`, FreeRouting `v2.6.0` closed in `19.0s` whereas `r6_improved` left `0 DRC err / 3 unconn`).

## 1. Why Fail-Closed First? (Eliminating False `PASS` Structurally)

Most automated/AI PCB demos emit visually plausible traces while silently passing when simulators are absent, evaluation frequency bands are malformed, or unrouted/unconnected stubs mask return-path violations. Round 6 (`r6-freeze-v3`) eliminates false `PASS` states structurally before optimizing routing capability:

![Audited P0 Anti-False-PASS Matrix](pcb/phase9_15/assets/fig3_p0_false_pass_matrix.svg)

## 2. Real MCU Carrier Co-Design & Zero P13 Electrical-Model WARN 4-Layer Verification (`dsPIC33AK512MPS506` QFN64)

![Arm A vs Arm E Carrier Layout and PDN Impedance](pcb/phase9_15/assets/fig1_g4_arm_a_vs_arm_e_pdn.svg)

All hardware/EDA checks were executed on official **KiCad `10.0.9`** (`kicad-cli`) and **`ngspice-42`** (`** ngspice-42 : Circuit level simulation program`), with independent read-only audit recorded in [`pcb/phase9_15/REVIEW_R6.md`](pcb/phase9_15/REVIEW_R6.md).

In **Round 7**, upgrading the exact same `dsPIC33AK512MPS506` QFN64 schematic (`ERC=0` errors) and PDN/thermal specification to a standard **4-layer `SIG-GND-GND-SIG` stackup** (JLC04161H-7628 1.6 mm: `F.Cu` 0.035 / PP `0.20 mm` / `In1.Cu` solid `GND` / Core `1.065 mm` / `In2.Cu` solid `GND` / PP `0.20 mm` / `B.Cu` 0.035) with 6 DRC-verified GND stitching vias and inner-layer track keepouts (injected as deterministic input-template constraints in [`scripts/build_carrier_4l.py`](scripts/build_carrier_4l.py); automated router-driven return-via insertion is planned for R8) eliminated **all 49 P13 electrical-model warnings (`49 -> 0`)** and cut the switcher hot-loop inductance by **64.6%** (`16.59 nH -> 5.87 nH`). PDN impedance targets follow the low-current carrier budget (`VDDCORE`: `1.1 V × 5% / 0.10 A = 0.55 Ω`, modeled band max `0.247 Ω @ 100 MHz`; `+3V3`: `3.3 V × 5% / 0.15 A = 1.10 Ω`, modeled band max `0.157 Ω @ 100 kHz`).

![Real Routed 4-Layer Copper Artwork](pcb/phase9_15/assets/fig6_r7_carrier_4l_layout.svg)

![2-Layer Arm E vs 4-Layer Zero P13 Electrical-Model WARN Carrier](pcb/phase9_15/assets/fig5_r7_carrier_2l_vs_4l.svg)

| Metric (Official KiCad `10.0.9` + `ngspice-42`) | 2-Layer Arm A (R6) | 2-Layer Arm E (R6) | **4-Layer SIG-GND-GND-SIG (R7)** |
| :--- | :---: | :---: | :---: |
| KiCad `10.0.9` ERC / DRC (`routing_legality`) | `ERC=0` err / `PASS` | `ERC=0` err / `PASS` | **`ERC=0` err / `PASS`** (`0` new err, `0` unconn) |
| Pipeline Exit Code / Wall Time | `rc=1` / `106.33s` | `rc=0` / `79.48s` | **`rc=0` / `36.36s`** |
| `integration_status` / `reasons` / `p9_status` | `GATE_FAIL` / — / `WARN` | `INTEGRATED_PASS` / `[]` / `WARN` | **`INTEGRATED_PASS` / `[]` / `WARN`** |
| P13 Electrical Findings (`MODEL_LUMPED_PROXY`) | FAIL | `WARN` (`49` P13 warnings) | **`PASS` (`0` err, `0` warn, `0` info)** |
| `rp_model` (`RP-SLOT-001` / `RP-STITCH-001`) | `FAIL` | `WARN` (`41` + `7`) | **`PASS` (`0` + `0`)** |
| `loop_l_model` (`U1` Buck Hot-Loop, WARN `15.0 nH`) | `FAIL` | `WARN` (`16.59 nH`) | **`PASS` (`5.87 nH`, `-64.6%`)** |
| `pdn_model` (`VDDCORE` / `+3V3` band max $Z$) | `PASS` | `PASS` | **`PASS` (`0.247 Ω` / `0.157 Ω`)** |
| `spice_model` (`ngspice-42`) | `VERIFIED_PASS` | `VERIFIED_PASS` | **`VERIFIED_PASS`** |
| Relocated Verify / Neg Control (`no_pdn_config`) | — | `rc=0` / `rc=2 BLOCKED` | **`rc=0 INTEGRATED_PASS` / `rc=2 BLOCKED`** |
| Fab Export (`kicad-cli` Gerber + Excellon Drill) | — | — | **`13` files (`gerber_rc=0`, `drill_rc=0`)** |

## 3. Head-to-Head Router Benchmark: FreeRouting CLI `v2.6.0` vs `r6_improved` (11 Licensed OSS Boards)

Under identical unrouted `.kicad_pcb` inputs, identical wall-clock budgets (`90s` G6 2L, `60s` G6 4L & SparkFun-5), and identical official **KiCad `10.0.9` DRC with zone refill (`drc_individual_diff.py`)**, we compared `r6_improved` against **FreeRouting CLI `v2.6.0`** (`-mp 5`, chosen so FreeRouting emits `.ses` within the 60s–90s budget rather than timing out inside `-mp 100` post-route optimization).

Why does open-loop Specctra DSN/SES routing fail KiCad `10.0.9` DRC? Because FreeRouting operates on an exported `.dsn` netlist without re-running KiCad's copper zone refill and mask checks; when the `.ses` is imported back and zones are refilled in KiCad `10.0.9`, traces routed near board edges, thermal spokes, and fine-pitch pads trigger **53 new DRC errors** (`copper_edge_clearance`, `solder_mask_bridge`, `starved_thermal`, `clearance`). By contrast, `r6_improved` evaluates official KiCad `10.0.9` DRC inside its closed loop and maintains **0 new DRC errors across all 11 boards**.

For strict fairness, note that **353 of FreeRouting's 376 aggregate unconnected items (93.9%)** come from the 4 boards that hit `TIMEOUT_NO_SES` at 60s (`u4`, `u6`, `dpad`, `nav`), and `-mp 5` stops early on fast boards (`lis3dh`, `u3`, `bmv080`). Restricting strictly to the **7 boards where FreeRouting emitted `.ses`**, unconnected counts are comparable (`23` vs `27`), while new KiCad `10.0.9` DRC errors are **`53` (FreeRouting) vs `0` (`r6_improved`)**.

![FreeRouting v2.6.0 vs KiLoop Benchmark](pcb/phase9_15/assets/fig4_r7_freerouting_vs_r6.svg)

| Suite / Board | Layers | Budget | FreeRouting `v2.6.0` (`-mp 5`)<br>new_err / unconn / Verdict / Wall | `r6_improved` (seed 42; 3-seed)<br>new_err / unconn / Verdict / Wall |
| :--- | :---: | :---: | :---: | :---: |
| `r6_u1_fader_buddy` (Apache-2.0) | 2L | 90s | `1` (`starved_thermal`) / `3` / FAIL / 57.6s | `0` / `7` (7,7,7) / FAIL / 79.8s |
| `r6_u2_wio_sx1262` (CC-BY-SA 4.0) | 2L | 90s | `3` (`copper_edge_clearance`) / `7` / FAIL / 61.4s | `0` / `17` (17,17,17) / FAIL / 80.4s |
| `r6_u3_sf_stc31` (CC-BY-SA 4.0) | 2L | 90s | `44` (`edge:18, mask:16, clr:6, therm:4`) / `7` / FAIL / 14.1s | **`0` / `0` / PASS (3/3)** / 25.0s |
| `r6_u4_can_bus_analyzer` (CERN-OHL-P v2) | 4L | 60s | `TIMEOUT (NO_SES)` / `99` / FAIL / 60.0s | `0` / `14` (5,14,14) / FAIL / 54.1s |
| `r6_u5_mcu_datalogger` (MIT) | 4L | 60s | **`0` / `0` / PASS** / 19.0s | `0` / `3` (4,3,2) / FAIL / 53.7s |
| `r6_u6_stepper_controller` (MIT) | 4L | 60s | `TIMEOUT (NO_SES)` / `138` / FAIL / 60.1s | `0` / `20` (20,20,22) / FAIL / 54.3s |
| `sparkfun_bmv080` (CC-BY-SA 4.0) | 2L | 60s | `4` (`therm:3, mask:1`) / `4` / FAIL / 15.2s | **`0` / `0` / PASS (3/3)** / 32.0s |
| `sparkfun_lis3dh_micro` (CC-BY-SA 4.0) | 2L | 60s | `0` / `2` / FAIL / 9.0s | **`0` / `0` / PASS (3/3)** / 7.8s |
| `sparkfun_qwiic_dpad` (CC-BY-SA 4.0) | 2L | 60s | `TIMEOUT (NO_SES)` / `58` / FAIL / 60.0s | **`0` / `0` / PASS (3/3)** / 29.5s |
| `sparkfun_qwiic_imu_bmi330` (CC-BY-SA 4.0) | 2L | 60s | `1` (`starved_thermal`) / `0` / FAIL / 20.5s | **`0` / `0` / PASS (3/3)** / 14.1s |
| `sparkfun_qwiic_nav` (CC-BY-SA 4.0) | 2L | 60s | `TIMEOUT (NO_SES)` / `58` / FAIL / 60.0s | **`0` / `0` / PASS (3/3)** / 53.7s |
| **`.ses`-Emitted Subset (7 boards)** | 2L+4L | 60s/90s | **53 new DRC err / 23 unconn / 1/7 PASS** | **0 new DRC err / 27 unconn / 4/7 PASS** |
| **G6-Unseen Subtotal (6 boards)** | 2L+4L | 90s/60s | **48 new err / 254 unconn / 1/6 PASS** | **0 new err / 61 unconn (mean 58.7) / 1/6 PASS** |
| **SparkFun-5 Subtotal (5 boards)** | 2L | 60s | **5 new err / 122 unconn / 0/5 PASS** | **0 new err / 0 unconn / 5/5 PASS (15/15 seeds)** |
| **Combined 11 OSS Boards** | 2L+4L | 60s/90s | **53 new DRC err / 376 unconn / 1/11 PASS** | **0 new DRC err / 61 unconn / 6/11 PASS** |

![G5 and G6 Routing Capability Benchmarks](pcb/phase9_15/assets/fig2_g5_g6_unseen_benchmark.svg)

## 4. Gate Summary (R6 G0–G7 + R7)

| Gate | Scope | Verdict | Primary Evidence |
| :--- | :--- | :---: | :--- |
| **G0** | Git Source Restoration | **PASS** | Historical R5 and freeze/submission snapshots audited; source main unchanged (private history not included) |
| **G1–G3** | [P0] Strict Fail-Closed Electrical Gates | **PASS** | Tier-1 standalone **20/20 OK** (`3.6s`, zero private deps); full P13+CLI **31/31 OK** |
| **G4** | [P1] 2-Layer `dsPIC33AK512MPS506` Carrier | **PASS** (`MODEL_LUMPED_PROXY`) | Arm E `INTEGRATED_PASS` (`rc=0`, `pdn=PASS`, `spice=VERIFIED_PASS`, `rp=WARN`, `loop=WARN`) vs Arm A `GATE_FAIL` |
| **G5–G6** | Router Improvement (Focus 3, SF5, Unseen 6) | **PARTIAL** | SparkFun-5 **`15/15` CLOSED PASS**; G6-Unseen **`0` new DRC errors across 18/18 runs**, `-70.7%` unconnected, `0` regressions |
| **G7** | Empty-Dir Reproducibility & Audit | **PASS** | Clean `git archive r6-freeze-v3` repro **16/16 OK** (`79.80s`) |
| **R7-Bench** | Head-to-Head FreeRouting `v2.6.0` (11 OSS Boards) | **COMPLETE** | `r6_improved` **6/11 PASS, 0 new DRC err, 61 unconn** vs FreeRouting `v2.6.0` **1/11 PASS, 53 new DRC err, 376 unconn** (`.ses` 7-board subset: **0 vs 53 DRC err**, `27` vs `23` unconn) |
| **R7-4L** | 4-Layer `dsPIC33AK512MPS506` Carrier | **PASS** (`MODEL_LUMPED_PROXY`) | **`rc=0`, `INTEGRATED_PASS`, `0` P13 electrical errors / `0` P13 warnings** (`p9_status=WARN`), `L_loop=5.87 nH (-64.6%)`, `relocated verify rc=0`, 13 fab Gerber/Drill files |

## 5. One-Command Reproduction (Zero Private Dependencies for Tier-1 & 4L Carrier Generator)

Clone the public `nekonoe41/KiLoop` repository and run the Tier-1 suite below. Install Python 3.11, ngspice and the NumPy/SciPy/Shapely Python packages first. The R6 evidence files describe the historical Lab-stage audit; they do not imply that private branches/tags or the full historical fixtures are available in the public repository.

```bash
git clone https://github.com/nekonoe41/KiLoop.git
cd KiLoop

# Tier-1 (zero private deps — auto-clones public kicad-happy-ref @ 6b9767e and runs 20/20 P0+P13 tests)
bash scripts/bootstrap_r6_repro.sh --clone-upstream --tier1

# Generate the 4-layer SIG-GND-GND-SIG dsPIC33AK carrier input directly from tracked fixtures (zero private deps)
python3 scripts/build_carrier_4l.py

```

The GitHub Actions workflow [`.github/workflows/kiloop-ci.yml`](.github/workflows/kiloop-ci.yml) runs Tier-1 (`20/20` tests with `ngspice` and pinned public `kicad-happy-ref`) on pushes and pull requests targeting `main`. The historical extended fixtures are not included; the public CI runs Tier-1, not the full historical suite.

## 6. Key Artifacts & Primary Evidence

- [`pcb/phase9_15/RESULTS_R6.md`](pcb/phase9_15/RESULTS_R6.md) — Complete Round 6 primary evidence tables (G0–G7, `r6-freeze-v3` snapshot)
- [`pcb/phase9_15/REVIEW_R6.md`](pcb/phase9_15/REVIEW_R6.md) — Independent read-only THS-RED audit record & caveats
- [`pcb/phase9_15/structured_verdicts_r6.json`](pcb/phase9_15/structured_verdicts_r6.json) — Machine-readable gate verdicts (`r6-verdicts-1.1`)
- [`pcb/phase9_15/r6_evidence/`](pcb/phase9_15/r6_evidence/) — Round 6 raw JSON summaries (`g4_summary.json` with 2L Arm E P13 breakdown, `g5_combined_summary.json`, `g6_unseen_combined_summary.json`)
- [`pcb/phase9_15/r7_evidence/`](pcb/phase9_15/r7_evidence/) — Round 7 raw JSON summaries (`r7_freerouting_g6_summary.json`, `r7_freerouting_sf5_summary.json`, `r7_carrier_4l_summary.json`)
- [`pcb/fixtures/dspic33ak_carrier_arm_e/`](pcb/fixtures/dspic33ak_carrier_arm_e/) — Tracked self-authored `dsPIC33AK512MPS506` carrier inputs (`.kicad_sch`, `.kicad_pcb`, `.kicad_pro`, BOM, PDN config)
- [`scripts/build_carrier_4l.py`](scripts/build_carrier_4l.py) — Deterministic 4-layer `SIG-GND-GND-SIG` carrier generator
- [`pcb/phase9_15/ARTICLE_DRAFT_R6_JP.md`](pcb/phase9_15/ARTICLE_DRAFT_R6_JP.md) — Japanese technical write-up for external publication

## 7. Remaining Open Challenges & License

1. **Dense 4-Layer Closure**: Fine-pitch pad-escape and congestion-driven rip-up/reroute to push unseen 6-board closure from `3/18` toward `9/18+` (including matching FreeRouting's `19.0s` closure on `r6_u5_mcu_datalogger` while keeping `0` DRC errors).
2. **Router-Driven Return-Via Stitching**: Integrate automatic GND return-via insertion directly into `p10_router.py` so 4-layer boards do not rely on input-template stitching vias.
3. **Physical Lab Correlation**: Fabricate the 4-layer `dsPIC33AK512MPS506` carrier from the exported Gerber/Drill package and correlate `ngspice-42` PDN/ripple predictions against VNA and oscilloscope measurements.

**License & Visibility**: Engine code, scripts, and self-authored `dsPIC33AK` carrier fixtures are licensed under the [MIT License](LICENSE). Third-party open-source benchmark boards referenced in G5/G6/R7 remain under their respective upstream licenses (Apache-2.0, MIT, CC-BY-SA 4.0, CERN-OHL-P v2) and are not redistributed here.

The converted Microchip DFP metadata and other dependencies are described in [third-party notices](THIRD_PARTY_NOTICES.md).
