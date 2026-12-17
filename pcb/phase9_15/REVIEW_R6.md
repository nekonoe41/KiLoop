# KiLoop Round 6 — Independent Audit Record (`REVIEW_R6.md`)

## 1. G6-Mid Independent P0 Audit (`MID_AUDIT_PASS`)

- **Initial Audit (`initial audit snapshot`)**: Independent read-only auditor returned `MID_AUDIT_FAIL` after discovering `cli.py:2932` invoked `_optional_import_p13()` instead of `_try_import_p13()` during `run_verify(..., pdn_config_path=...)`.
- **Fix & Re-Audit (`audited fix snapshot`)**: Fixed `cli.py:2932` to `_try_import_p13()`, added end-to-end CLI `pdn_config_path` regression test, and re-audited -> **`MID_AUDIT_PASS`** across all external audit counterexamples (`ngspice` missing, `VDDCORE` missing caps, inverted/OOB PDN band, same-net unconnected THT / NPTH antipad spoofing, incomplete/ambiguous `LOOP-L`).

## 2. G6-Final Independent Audit — `r6-freeze-v3` (THS-RED Read-Only)

- **Audited Frozen Code Target**: Historical, annotated Lab-stage `r6-freeze-v3` snapshot. The earlier `r6-freeze` was preserved. Private object IDs and source history are not part of the KiLoop distribution.
- **Verified Colab Tooling (all 4 raw logs `runs/r6/colab_*_v3.log`)**: `kicad-cli=10.0.9`, `ngspice=** ngspice-42 : Circuit level simulation program` (banner unmasked), all 4 tarballs (`r6_g4_out.tar.gz`, `r6_g5_sf5_out.tar.gz`, `r6_g6_2l_out.tar.gz`, `r6_g6_4l_out.tar.gz`) verified intact (`tar -tzf` exit 0) and byte-consistent with `pcb/phase9_15/r6_evidence/*.json`.
- **Git Integrity (G0)**: **PASS** — Verified ancestry from the archived R5 source, all 6 historical tags present, `main` untouched, `kicad-happy-ref` clean.
- **P0 Correctness Gates (G1, G2, G3)**: **PASS** — `test_p13_electrical_engine.py` + `test_cli.py` **31/31 OK** (`22.91s`), empty-directory `git archive r6-freeze-v3` R6 gate suite **16/16 OK** (`79.80s`); no false PASS paths remain under `strict_model=True`.
- **G4 Carrier Verification**: **PASS (`MODEL_LUMPED_PROXY` caveat)** — Arm E achieved `erc_errors=0`, `pipeline_rc=0` (`79.48s`), `routing_legality=PASS` (`0` new DRC, `0` unconnected on KiCad `10.0.9`), `constraint_authority=PASS`, `electrical_model=PASS` (`pdn_model=PASS`, `spice_model=PASS/VERIFIED_PASS`, `rp_model=WARN`, `loop_l_model=WARN`, `unknown_count=0`), and **`integration_status=INTEGRATED_PASS`**. Relocated verify confirmed **`INTEGRATED_PASS`** (`rc=0`). Arm A baseline remained `GATE_FAIL` (`rc=1`, honest contrast), and negative control `neg_no_pdn_config` failed closed (`rc=2`, `electrical_model=UNKNOWN`, `BLOCKED`).
- **G5 Router Improvement**: **PARTIAL** — SparkFun-5 × 3 seeds achieved **15/15 `CLOSED PASS`** (`new_errors=0`, `unconnected=0` on all 15 runs, including `sparkfun_qwiic_nav`). Focus 3: `r4_u2_stcc4` **`0/0` CLOSED PASS** (`14.67s`), `r4_u5_im19` **`0/3`** (`-84.2%` vs `r5_adaptive`'s `0/19`, `FAIL`), `r4_u6_antmicro_m2` **`0/21`** (`-77.4%` vs `r5_adaptive`'s `0/93`, `FAIL`).
- **G6-Unseen 6-Board Benchmark**: **PARTIAL** — 6 independently sourced, pinned-SHA, OSS-licensed unseen boards (3× 2L, 3× 4L) × 3 seeds (18 runs/arm): **`total_new_errors = 0`** across all 18/18 `r6_improved` runs (vs `3` for `r5_adaptive`, `-100%`), **`total_unconnected = 176`** (vs `600` for `r5_adaptive`, `-70.7%`), and **0 regressions** on any `(board_id, seed)` pair. Full `closed_pass` remained `3/18` (`r6_u3_sf_stc31` 3/3) because 5 dense 2L/4L boards retain `2–22` unconnected nets within the 60s budget.
- **Path-Leak Audit**: Verified **0 sandbox workspace path leaks** in tracked code and docs (only 3 non-PII default toolchain discovery constants remain in engine config).

## 3. Disclosed Caveats & Residual Limits

1. **Model Tier (`MODEL_LUMPED_PROXY`)**: G4 `INTEGRATED_PASS` (`rp_model=WARN`, `loop_l_model=WARN`) is strictly bounded to `MODEL_LUMPED_PROXY` and does not constitute physical SI/PI/EMI compliance certification or fabrication sign-off.
2. **Hard 4L/2L Routing Closure**: Remaining unconnected nets on Focus 3 (`r4_u5_im19`: 3, `r4_u6_antmicro_m2`: 21) and G6-Unseen (`176` total unconnected across 18 runs, `3/18` `closed_pass`) are disclosed openly as the primary R7 router research target.
3. **External R5 Transfer References**: `pcb/phase9_15/r5_configs/SHA256SUMS.txt` references two external R5 transfer files outside the committed repository tree.
4. **Resolved v1 Gaps**: Both `r6-freeze` v1 harness gaps (masked `ngspice` banner line 1 and SparkFun-5 tarball proxy `IncompleteRead` / stem mismatch) are fully resolved in `r6-freeze-v3`.

## 4. Final Decision

- **P0/P1 Gates (G0–G4, G6-Mid, G7)**: **ALL PASS** (including G4 Arm E `INTEGRATED_PASS` under `MODEL_LUMPED_PROXY`)
- **Overall Round 6 Verdict**: **`PARTIAL`** (honest THS-RED status reflecting remaining unconnected nets on hard 4L Focus/Unseen boards)
- **Historical source-main promotion**: **Not approved in the R6 audit.** This is separate from the permission to publish the reviewed KiLoop release.
