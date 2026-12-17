# KiLoop Round 6 — Results & Primary Evidence

**Provenance**: Historical Lab-stage PCB-engine audit, prior to extraction as KiLoop. Private source history is not included.  
**Frozen Code Tag**: `r6-freeze-v3` (`not published`, tag object `not published`)  
**Initial R6 Freeze Tag (preserved)**: `r6-freeze` (`not published`)  
**R5 Authoritative Base Commit**: `not published`  
**Verification Tooling**: Official KiCad `10.0.9` (`kicad-cli`), `ngspice-42` (`** ngspice-42 : Circuit level simulation program`) on 0-CU Colab CPU (all runtimes deleted after execution)  
**Overall Round 6 Verdict**: **P0/P1 All-PASS (G0–G4, G6-Mid, G7 PASS; G4 Arm E `INTEGRATED_PASS`) / Overall `PARTIAL`** (hard 4L unseen routing closure remains open at 60s; `main` promotion: **NOT APPROVED**)

## 1. Gate Summary (G0–G7)

| Gate | Scope | Verdict | Primary Evidence Summary |
| :--- | :--- | :--- | :--- |
| **G0** | Git Source Restoration & History Preservation | **PASS** | Historical audit: restored the R5 base from its archived transfer bundle, verified six tags, imported the R5 configuration and preserved the source main branch. The archived private refs and transfer bundle are not in this public release. |
| **G1** | [P0] Strict Model No False PASS | **PASS** | Separated execution, verification, applicability, and aggregate statuses in `p13_electrical_engine.py` and `cli.py`. Blocked `SKIPPED_NO_SIMULATOR`, `SIMULATED_UNVERIFIED`, `DECK_EMITTED_ONLY`, `NO_PDN_RAILS`, timeouts, numerical mismatch, and unknown/invalid statuses from ever converting to `PASS` under `strict_model=True`. |
| **G2** | [P0] PDN Required-Rail Authority & Config Validation | **PASS** | Unified required-rail discovery across schematic pins, device domains, IC loads, `rail_specs`, capacitors, parasitics, and planes. Enforced strict `pdn_config.json` validation (unknown/missing keys, types, NaN/Inf/<=0, inverted/OOB eval bands -> `BLOCKED`/`ValueError`, device & hash binding). Verified 100 nF single-cap `Z_target=0.1 Ω` fails cleanly (`1.58785 Ω`) and fails closed on inverted/OOB bands. |
| **G3** | [P0] Return Path & Loop Inductance Authority | **PASS** | Restricted `RP-MODEL` THT antipad exclusion to actually connected signal-terminating THT pads (rejecting same-net unconnected THT pads, foreign-net THT pads, and NPTH). Enforced device-model physical VIN/GND/SW pin authority and `routed_path_complete=False` rejection (`UNKNOWN`) in `LOOP-L-MODEL`. |
| **G6-Mid** | Independent Read-Only P0 Audit | **PASS** | Independent auditor caught `cli.py:2932` `_optional_import_p13()` bug, fixed in `audited fix snapshot`, re-audited -> **`MID_AUDIT_PASS`** across all external counterexamples and CLI probes. |
| **G4** | [P1] Real `dsPIC33AK512MPS506` QFN64 M7 Carrier | **PASS (`MODEL_LUMPED_PROXY`)** | Implemented full `DS70005591D` §2.4–2.7 Buck decoupling (`L_CORE` 10 µH Würth `74479777310A`, `C_VCORE` 10 µF Murata `GRM21BR71C106KE15L` + `C_VCORE_HF` 100 nF Samsung `CL10B104KB8NNNC`, `C_SWVDD_BULK` 10 µF + `C_SWVDD_HF` 100 nF, `C_AVDD` 100 nF, QFN64 EP paste ratio `-0.20` + 4 thermal vias, `FID1..FID3`, 19-part real-MPN BOM), XC-DSC v4.00 build OK. Added 2-layer clock return-path guard in `p10_router.py` (`audited freeze snapshot`). On Colab KiCad `10.0.9` + `ngspice-42`: **Arm E achieved `INTEGRATED_PASS`** (`rc=0`, `79.48s`, `ERC=0`, `routing_legality=PASS`, `constraint_authority=PASS`, `electrical_model=PASS`, `spice=PASS/VERIFIED_PASS`, `pdn=PASS`, `rp=WARN`, `loop=WARN`), relocated verify **`INTEGRATED_PASS`**, Arm A baseline **`GATE_FAIL`**, negative control (`no_pdn_config`) **`BLOCKED`**. |
| **G5** | [Main Research] Router Capability Improvement | **PARTIAL** | Implemented Edge.Cuts cutout/notch keepouts, weighted dense A* + budget guard, custom pad primitive geometry (`gr_poly`/`gr_rect`/`gr_circle`/`gr_line`), and Step-4 cleanup/R&R budget reserve. Official KiCad `10.0.9` DRC: **SparkFun-5 × 3 seeds = `15/15` CLOSED PASS** (`0/0` on all 15 runs including `sparkfun_qwiic_nav`), `r4_u2_stcc4` **`16 -> 0` CLOSED PASS (`14.67s`)**, `r4_u5_im19` unconn **`19 -> 3` (-84.2%, `new=0`)**, `r4_u6_antmicro_m2` unconn **`93 -> 21` (-77.4%, `new=0`)**. |
| **G6-Final** | Independent Unseen 6-Board Benchmark & Audit | **PARTIAL** | 6 genuinely unseen OSS boards (3× 2L, 3× 4L) at pinned SHAs × 3 seeds (18 runs/arm) on Colab KiCad `10.0.9` DRC: `total_new_errors` **`3 -> 0` (-100%, 0 new DRC errors across all 18/18 runs)**, `total_unconnected` **`600 -> 176` (-70.7%)**, **0 regressions on any board/seed**, `r6_u6_stepper_controller` **`138 -> 20–22` (-85%)**, `r6_u5_mcu_datalogger` **`20 -> 2–4` (-85%)**, `r6_u1_fader_buddy` **`10 -> 7` (custom-pad new DRC `44 -> 0`)**. Full `closed_pass` remained **3/18 (16.7%)** (`r6_u3_sf_stc31` 3/3). |
| **G7** | Reproducibility, Packaging & Audit Sync | **PASS** | Empty-directory `git archive r6-freeze-v3` restoration passed **16/16** R6 gate tests (`79.80s`). Local `test_p13_electrical_engine.py` + `test_cli.py` passed **31/31** (`22.91s`). All 4 Colab v3 tarballs verified clean (`tar -tzf` exit 0); all Colab runtimes deleted (`[]`). |

## 2. G4 Real `dsPIC33AK512MPS506` QFN64 M7 Carrier (Colab KiCad 10.0.9 + `ngspice-42`)

- **Datasheet Authority**: Microchip `DS70005591D` §2.4–2.7 (3 MHz Buck: `L1 = 10 µH`, `DCR < 1 Ω`, `Isat > 300 mA`; `VDDCORE` pin 56: `10 µF + 0.1 µF`; `SWVDD` pin 53: `10 µF + 0.1 µF`; `MCLR` pull-up `10 kΩ`; POSC crystal `<= 12 mm`).
- **Arm A vs Arm E Comparison** (`r6-freeze-v3`, 19 components, `seed=42`, `strict_model=True`, `strict_constraints=True`, official KiCad `10.0.9` ERC/DRC + `ngspice-42`):

| Metric | Arm A (Baseline Placement) | Arm E (Co-Design + 2L Clock RP Guard) |
| :--- | :---: | :---: |
| Official KiCad 10.0.9 ERC errors | 0 | **0** |
| Pipeline exit code / wall time | `rc=1` / 106.33s | **`rc=0` / 79.48s** |
| `routing_legality` (official KiCad DRC) | PASS | **PASS** (`0` new DRC, `0` unconnected) |
| `constraint_authority` | PASS | **PASS** |
| `pdn_model` | PASS | **PASS** |
| `spice_model` (`ngspice-42` numerical verify) | PASS (`VERIFIED_PASS`) | **PASS (`VERIFIED_PASS`)** |
| `loop_l_model` | FAIL | **WARN** |
| `rp_model` | FAIL | **WARN** (0 error-severity `RP-SLOT-001` crossings) |
| `electrical_model` / `integration_status` | `GATE_FAIL` / `GATE_FAIL` | **`PASS` / `INTEGRATED_PASS`** |
| Relocated artifact re-verify (`cli verify`) | — | **`rc=0`, `INTEGRATED_PASS`** |
| Negative control (`pdn_config=None`) | — | **`rc=2`, `electrical_model=UNKNOWN`, `BLOCKED`** |

## 3. G5 Router Improvement — Focus 3 & SparkFun-5 (Official KiCad 10.0.9 DRC)

### Focus 3 Boards (Seed 42, 60s Budget, Official KiCad 10.0.9 DRC)

| Board | `legacy_none` (new / unconn) | `legacy_photon` (new / unconn) | `r5_adaptive` (new / unconn) | **`r6_improved` (`r6-freeze-v3`)** (new / unconn / wall) |
| :--- | :---: | :---: | :---: | :---: |
| `r4_u2_stcc4` (2L, cutouts) | 16 / 0 (FAIL) | 19 / 0 (FAIL) | 16 / 0 (FAIL) | **0 / 0 — CLOSED PASS** (14.67s) |
| `r4_u5_im19` (4L, dense) | 0 / 19 (FAIL) | 1 / 19 (FAIL) | 0 / 19 (FAIL) | **0 / 3** (-84.2% unconn, 54.71s) |
| `r4_u6_antmicro_m2` (4L, notch) | 0 / 93 (FAIL) | 0 / 93 (FAIL) | 0 / 93 (FAIL) | **0 / 21** (-77.4% unconn, 54.45s) |

### SparkFun-5 × 3 Seeds (`7, 42, 73`, 60s Budget, Official KiCad 10.0.9 DRC)

- **15 / 15 runs** achieved **`CLOSED PASS`** (`raw_verdict_pass=True`, `new_errors=0`, `unconnected=0`):
  - `sparkfun_bmv080`: 3/3 (`0 / 0`, 32.02–33.95s)
  - `sparkfun_lis3dh_micro`: 3/3 (`0 / 0`, 7.81–8.44s)
  - `sparkfun_qwiic_dpad`: 3/3 (`0 / 0`, 29.48–29.89s)
  - `sparkfun_qwiic_imu_bmi330`: 3/3 (`0 / 0`, 14.13–15.78s)
  - `sparkfun_qwiic_nav`: **3/3 (`0 / 0`, 53.71–54.10s)** — eliminated R5's persistent 1 unconnected item across all seeds.

## 4. G6-Final Independent Unseen 6-Board Benchmark (`r6-freeze-v3`, 3 Seeds × 2 Arms = 36 Runs)

| Board (Layers, License) | `r5_adaptive` (new / unconn / pass) | **`r6_improved`** (new / unconn / pass) | Delta (R6 vs R5) |
| :--- | :---: | :---: | :--- |
| `r6_u1_fader_buddy` (2L, Apache-2.0) | 0,0,0 / 10,10,10 / 0/3 | **0,0,0 / 7,7,7** / 0/3 | unconn `-9` (-30.0%), 0 new DRC (custom-pad primitives fixed) |
| `r6_u2_wio_sx1262` (2L, CC-BY-SA 4.0) | 0,0,0 / 17,17,17 / 0/3 | 0,0,0 / 17,17,17 / 0/3 | tie (`segs 175 -> 200`, 0 new DRC) |
| `r6_u3_sf_stc31` (2L, CC-BY-SA 4.0) | 0,0,0 / 0,0,0 / **3/3** | 0,0,0 / 0,0,0 / **3/3** | **3/3 PASS**, fewer vias (23 vs 29) & segs (410–411 vs 435) |
| `r6_u4_can_bus_analyzer` (4L, CERN-OHL-P v2) | 1,1,1 / 15,15,15 / 0/3 | **0,0,0 / 5,14,14** / 0/3 | new `3 -> 0` (-100%), unconn `-12` (-26.7%) |
| `r6_u5_mcu_datalogger` (4L, MIT) | 0,0,0 / 20,20,20 / 0/3 | **0,0,0 / 4,3,2** / 0/3 | unconn **`-51` (-85.0%)**, 0 new DRC |
| `r6_u6_stepper_controller` (4L, MIT) | 0,0,0 / 138,138,138 / 0/3 | **0,0,0 / 20,20,22** / 0/3 | unconn **`-352` (-85.0%)**, `0 -> 1531–1558` segs, 0 new DRC |
| **Total (18 runs / arm)** | **3 new / 600 unconn / 3/18 PASS** | **0 new / 176 unconn / 3/18 PASS** | **-100% new DRC, -70.7% unconnected, 0 regressions** |

## 5. Known Limits & Next Round Recommendations

1. **Model Tier Boundary (`MODEL_LUMPED_PROXY`)**: `p13_electrical_engine.py` remains `MODEL_LUMPED_PROXY` (`arm_e` `rp_model=WARN`, `loop_l_model=WARN`) and does not constitute physical SI/PI/EMI compliance certification or fabrication sign-off.
2. **Hard 4L/2L Unseen Closure (3/18)**: Step-4 cleanup/R&R budget reservation and custom-pad geometry eliminated 100% of new DRC errors and cut total unconnected nets by 70.7% (`600 -> 176`), but fine-pitch pad-escape and multi-iteration congestion-driven rip-up/reroute remain needed to close the final 2–22 unconnected nets on dense 4L boards within 60s.
