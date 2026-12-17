#!/usr/bin/env python3
"""Phase 14 Unified PCB Design Engine CLI (`python3 -m pcb.engine.cli`).

Thin, deterministic, zero-daemon single-entrypoint CLI integrating:
  - Phase 9  (`p9_kicad_happy_adapter`): pinned read-only `kicad-happy-ref` analysis
  - Phase 10 (`p10_router`): thermal-guarded fixed-placement router (`PHOTON -> None`)
  - Phase 11 (`p11_constraint_gen`): deterministic `HARD`/`SOFT`/`UNKNOWN` constraint compiler
  - Phase 12 (`p12_codesign`): `G32`/`N36`/`G75`/`PHOTON` co-design A-E ablation (separate namespace)
  - Phase 13 (`p13_electrical_engine`, optional): `MODEL`-scoped SI/PI/SPICE checks if installed

Subcommands:
  preflight   Verify source-lock.json commits/blobs, read-only upstream refs,
              kicad-happy pin, restricted-ID/secret hygiene, and tool versions.
  constraints Compile deterministic constraints.json (HARD/SOFT/UNKNOWN + sign-off gate).
  route       Run Phase 10 fixed-placement routing preserving canonical stem rule
              `<out_dir>/<method>/routed_<board>_s<seed>.kicad_pcb`.
  codesign    Run Phase 12 A-E co-design ablation in a separate output namespace.
  verify      Fail-closed official KiCad DRC diff (`drc_individual_diff.py`) +
              Phase 9 adapter + optional Phase 13 `MODEL` electrical checks.
  run         End-to-end pipeline (`preflight -> [constraints] -> route -> verify`).

Exit codes (strict contract):
  0 = PASS       All mandatory gates passed with valid authority and fresh evidence.
  1 = GATE_FAIL  Valid authority/evidence, but an engineering gate failed
                 (e.g., DRC new errors > 0, unconnected > 0, incomplete route, wall cap).
  2 = BLOCKED    Fail-closed governance/evidence/authority block
                 (missing/stale/invalid DRC JSON, hash mismatch, input mutation,
                  source-lock mismatch, read-only violation, missing authority).
"""
from __future__ import annotations

import os

# Pin BLAS/OpenMP threads before importing numpy/scipy via engine modules.
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("PYTHONHASHSEED", "0")

import argparse
import hashlib
import importlib
import inspect
import json
import pathlib
import platform
import re
import resource
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import uuid
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

ENGINE_DIR = pathlib.Path(__file__).resolve().parent
LAB_ROOT = ENGINE_DIR.parent.parent
WORKSPACE_ROOT = LAB_ROOT.parent
DEFAULT_SOURCE_LOCK = LAB_ROOT / "pcb" / "source-lock.json"
DEFAULT_KICAD_HAPPY_DIR = WORKSPACE_ROOT / "kicad-happy-ref"
PHASE7_REF_DIR = WORKSPACE_ROOT / "pcb-phase7-ref"
WAVE3_REF_DIR = WORKSPACE_ROOT / "pcb-wave3-ref"
P5_DIR = PHASE7_REF_DIR / "contrib" / "gemini" / "issue33" / "G75" / "p5_circuit_mechanics"

if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))
if str(P5_DIR) not in sys.path:
    sys.path.insert(0, str(P5_DIR))

SCHEMA_VERSION = 1
CLI_VERSION = "14.0.0"

RC_PASS = 0
RC_GATE_FAIL = 1
RC_BLOCKED = 2

STATUS_BY_RC: Dict[int, str] = {
    RC_PASS: "PASS",
    RC_GATE_FAIL: "GATE_FAIL",
    RC_BLOCKED: "BLOCKED",
}

# Runtime-mandatory upstream git blobs verified strictly in preflight.
REQUIRED_RUNTIME_BLOBS: Dict[str, Tuple[str, ...]] = {
    "phase7": (
        "contrib/gemini/issue33/G75/models.py",
        "contrib/gemini/issue33/G75/fields.py",
        "contrib/gemini/issue33/G75/router_drc.py",
        "contrib/gemini/issue33/G75/p5_circuit_mechanics/circuit_mechanics_pcb_v2.py",
        "contrib/gemini/issue33/G75/p5_circuit_mechanics/real_board_eval.py",
        "contrib/gemini/issue33/G75/p5_circuit_mechanics/drc_individual_diff.py",
        "contrib/gemini/issue33/G75/p5_circuit_mechanics/p7_five_board_eval.py",
    ),
    "wave3": (
        "contrib/gemini/issue33/n50/cluster_cpsat_opt/n36_pin_pps_reassign.py",
        "contrib/gemini/issue33/n50/evidence/N36.json",
    ),
}

# Credential / secret / unapproved-module patterns for hygiene preflight.
# Each entry is `(rule_name, compiled_regex, extensions_or_None_for_all)`.
# Patterns are checked without echoing raw secret values into logs or JSON.
_BUILTIN_RESTRICTED_PATTERNS: Tuple[Tuple[str, re.Pattern[str], Optional[Tuple[str, ...]]], ...] = (
    ("github_pat_token", re.compile(r"\b(?:ghp_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,})\b"), None),
    ("aws_access_key", re.compile(r"\bAKIA[0-9A-Z]{16}\b"), None),
    ("google_api_key", re.compile(r"\bAIza[0-9A-Za-z_-]{35}\b"), None),
    ("private_key_pem", re.compile(r"-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----"), None),
    (
        "not_adopted_distributor_import",
        re.compile(
            r"^\s*(?:import|from)\s+.*\b(?:provider_digikey|provider_mouser|provider_lcsc|provider_element14|distributor_core\.download)\b"
        ),
        (".py",),
    ),
)

_SCAN_SKIP_DIRS = {".git", "__pycache__", "runs", ".pytest_cache", "node_modules"}
_SCAN_EXTENSIONS = {".py", ".json", ".md", ".txt", ".yml", ".yaml", ".sh", ".c", ".h"}


# =============================================================================
# Core Deterministic Helpers
# =============================================================================


def sha256_file(path: pathlib.Path) -> str:
    """Return lowercase hex SHA-256 of a file."""
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def git_blob_sha1(path: pathlib.Path) -> str:
    """Compute exact Git blob SHA-1 (`sha1("blob <len>\\0" + bytes)`)."""
    data = path.read_bytes()
    header = f"blob {len(data)}\x00".encode("ascii")
    return hashlib.sha1(header + data).hexdigest()


def atomic_write_text(path: pathlib.Path, content: str) -> None:
    """Atomically write UTF-8 text to `path` via sibling temporary file + os.replace."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            f.write(content)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_name, str(path))
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def atomic_copy_file(src: pathlib.Path, dst: pathlib.Path) -> None:
    """Atomically copy `src` to `dst`."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{dst.name}.", suffix=".tmp", dir=str(dst.parent))
    try:
        with src.open("rb") as fin, os.fdopen(fd, "wb") as fout:
            shutil.copyfileobj(fin, fout)
            fout.flush()
            os.fsync(fout.fileno())
        os.replace(tmp_name, str(dst))
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def serialize_deterministic_json(data: Dict[str, Any], *, compact: bool = False) -> str:
    """Serialize dict to deterministic UTF-8 JSON with sorted keys."""
    if compact:
        return json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=False) + "\n"
    return json.dumps(data, indent=2, sort_keys=True, ensure_ascii=False) + "\n"


def _peak_rss_mb() -> float:
    return round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0, 2)


def _git_head_or_none(repo_dir: pathlib.Path) -> Optional[str]:
    if not repo_dir.is_dir():
        return None
    try:
        proc = subprocess.run(
            ["git", "-C", str(repo_dir), "rev-parse", "HEAD"],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        if proc.returncode == 0:
            return proc.stdout.strip() or None
    except Exception:
        pass
    return None


def _probe_tool_version(binary: str, version_args: Sequence[str] = ("--version",)) -> Dict[str, Any]:
    path = shutil.which(binary)
    if not path:
        return {"available": False, "path": None, "version": None}
    version_str: Optional[str] = None
    try:
        proc = subprocess.run(
            [path, *version_args],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        raw = (proc.stdout or proc.stderr or "").strip()
        if raw:
            version_str = raw.splitlines()[0].strip()
    except Exception as exc:
        version_str = f"probe_error: {exc}"
    return {"available": True, "path": path, "version": version_str}


def _try_import_p13() -> Optional[Any]:
    """Optionally import `pcb.engine.p13_electrical_engine` if present."""
    try:
        mod = importlib.import_module("pcb.engine.p13_electrical_engine")
        if callable(getattr(mod, "analyze_pcb_electrical", None)):
            return mod
    except ModuleNotFoundError as exc:
        if exc.name in ("pcb.engine.p13_electrical_engine", "p13_electrical_engine"):
            return None
        raise
    return None


def _collect_environment_info() -> Dict[str, Any]:
    pkgs: Dict[str, Optional[str]] = {}
    for mod_name in ("numpy", "scipy", "ortools", "shapely"):
        try:
            m = importlib.import_module(mod_name)
            pkgs[mod_name] = getattr(m, "__version__", "unknown")
        except Exception:
            pkgs[mod_name] = None
    p13_mod = None
    try:
        p13_mod = _try_import_p13()
    except Exception:
        p13_mod = None
    return {
        "python": platform.python_version(),
        "platform": platform.platform(),
        "cpu_count": os.cpu_count(),
        "omp_num_threads": os.environ.get("OMP_NUM_THREADS"),
        "openblas_num_threads": os.environ.get("OPENBLAS_NUM_THREADS"),
        "packages": pkgs,
        "tools": {
            "kicad_cli": _probe_tool_version("kicad-cli", ("--version",)),
            "ngspice": _probe_tool_version("ngspice", ("--version",)),
            "xc_dsc_gcc": _probe_tool_version("xc-dsc-gcc", ("--version",)),
        },
        "p13_electrical_engine_available": p13_mod is not None,
    }


def _rel_or_name(path: pathlib.Path) -> str:
    """Return workspace-relative path if inside Lab/workspace, else basename/str."""
    try:
        return str(path.resolve().relative_to(LAB_ROOT.resolve()))
    except ValueError:
        try:
            return str(path.resolve().relative_to(WORKSPACE_ROOT.resolve()))
        except ValueError:
            return str(path)


def _file_record(path: pathlib.Path, *, sha256: Optional[str] = None) -> Dict[str, Any]:
    resolved = path.resolve()
    digest = sha256 if sha256 is not None else sha256_file(resolved)
    return {
        "path": _rel_or_name(resolved),
        "bytes": resolved.stat().st_size,
        "sha256": digest,
    }


def build_run_manifest(
    *,
    command: str,
    exit_code: int,
    reasons: Sequence[str],
    inputs: Dict[str, Dict[str, Any]],
    outputs: Dict[str, Dict[str, Any]],
    stage_timings_ms: Dict[str, float],
    summaries: Dict[str, Any],
    status_domains: Optional[Dict[str, str]] = None,
    environment: Optional[Dict[str, Any]] = None,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    workspace_root: pathlib.Path = WORKSPACE_ROOT,
) -> Dict[str, Any]:
    """Build deterministic `run_manifest.json` with content-addressed core digest."""
    env_info = environment if environment is not None else _collect_environment_info()
    git_info = {
        "lab_commit": _git_head_or_none(LAB_ROOT),
        "phase7_ref_commit": _git_head_or_none(workspace_root / "pcb-phase7-ref"),
        "wave3_ref_commit": _git_head_or_none(workspace_root / "pcb-wave3-ref"),
        "kicad_happy_ref_commit": _git_head_or_none(kicad_happy_dir),
    }

    domains = dict(
        status_domains
        if status_domains is not None
        else {
            "routing_legality": "NOT_RUN",
            "constraint_authority": "NOT_RUN",
            "electrical_model": "NOT_RUN",
            "integration_status": STATUS_BY_RC[exit_code],
        }
    )

    deterministic_core = {
        "schema_version": SCHEMA_VERSION,
        "cli_version": CLI_VERSION,
        "command": command,
        "status": STATUS_BY_RC[exit_code],
        "exit_code": int(exit_code),
        "status_domains": domains,
        "reasons": list(reasons),
        "inputs": inputs,
        "outputs": outputs,
        "summaries": summaries,
    }
    core_bytes = json.dumps(deterministic_core, sort_keys=True, separators=(",", ":")).encode("utf-8")
    core_sha256 = hashlib.sha256(core_bytes).hexdigest()

    return {
        "schema_version": SCHEMA_VERSION,
        "cli_version": CLI_VERSION,
        "command": command,
        "status": STATUS_BY_RC[exit_code],
        "exit_code": int(exit_code),
        "status_domains": domains,
        "reasons": list(reasons),
        "deterministic_core_sha256": core_sha256,
        "git": git_info,
        "environment": env_info,
        "inputs": inputs,
        "outputs": outputs,
        "stage_timings_ms": {k: round(float(v), 3) for k, v in sorted(stage_timings_ms.items())},
        "peak_rss_mb": _peak_rss_mb(),
        "summaries": summaries,
    }


def _emit_manifest(manifest: Dict[str, Any], manifest_path: Optional[pathlib.Path], *, compact: bool = False) -> None:
    text = serialize_deterministic_json(manifest, compact=compact)
    if manifest_path is not None:
        atomic_write_text(manifest_path, text)


# =============================================================================
# Stage 1: Preflight (Source-Lock, Read-Only Refs, Pin, Hygiene, Tooling)
# =============================================================================


def _is_dir_read_only(path: pathlib.Path) -> bool:
    st_mode = path.stat().st_mode
    return (st_mode & (stat.S_IWUSR | stat.S_IWGRP | stat.S_IWOTH)) == 0


def _scan_restricted_identifiers(
    scan_dir: pathlib.Path,
    extra_patterns_file: Optional[pathlib.Path] = None,
) -> Dict[str, Any]:
    patterns: List[Tuple[str, re.Pattern[str], Optional[Tuple[str, ...]]]] = list(_BUILTIN_RESTRICTED_PATTERNS)
    if extra_patterns_file is not None:
        if not extra_patterns_file.is_file():
            raise FileNotFoundError(f"Restricted patterns file not found: {extra_patterns_file}")
        for idx, line in enumerate(extra_patterns_file.read_text(encoding="utf-8").splitlines(), start=1):
            pat = line.strip()
            if not pat or pat.startswith("#"):
                continue
            patterns.append((f"custom_pattern_{idx}", re.compile(pat), None))

    files_scanned = 0
    hits: List[Dict[str, Any]] = []
    if not scan_dir.exists():
        return {"passed": False, "files_scanned": 0, "hit_count": 0, "hits": [], "error": f"scan_dir missing: {scan_dir}"}

    for root, dirnames, filenames in os.walk(scan_dir):
        dirnames[:] = sorted(d for d in dirnames if d not in _SCAN_SKIP_DIRS)
        for fname in sorted(filenames):
            fpath = pathlib.Path(root) / fname
            ext = fpath.suffix.lower()
            if ext not in _SCAN_EXTENSIONS:
                continue
            # Do not flag regex definitions inside cli.py itself.
            if fpath.resolve() == pathlib.Path(__file__).resolve():
                continue
            files_scanned += 1
            try:
                text = fpath.read_text(encoding="utf-8", errors="ignore")
            except OSError:
                continue
            for lineno, line in enumerate(text.splitlines(), start=1):
                for rule_name, rx, allowed_exts in patterns:
                    if allowed_exts is not None and ext not in allowed_exts:
                        continue
                    if rx.search(line):
                        # Never echo matched value to avoid leaking restricted strings.
                        hits.append(
                            {
                                "file": _rel_or_name(fpath),
                                "line": lineno,
                                "rule": rule_name,
                            }
                        )
    return {
        "passed": len(hits) == 0,
        "files_scanned": files_scanned,
        "hit_count": len(hits),
        "hits": hits,
    }


def run_preflight(
    *,
    source_lock_path: pathlib.Path = DEFAULT_SOURCE_LOCK,
    workspace_root: pathlib.Path = WORKSPACE_ROOT,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    scan_dir: pathlib.Path = LAB_ROOT / "pcb",
    strict_all_blobs: bool = False,
    allow_writable_refs: bool = False,
    restricted_patterns_file: Optional[pathlib.Path] = None,
) -> Tuple[int, Dict[str, Any]]:
    """Run Phase 14 preflight verification. Returns `(exit_code, manifest)`."""
    t0 = time.perf_counter()
    reasons: List[str] = []
    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}

    sl_path = pathlib.Path(source_lock_path).resolve()
    ws_root = pathlib.Path(workspace_root).resolve()
    kh_dir = pathlib.Path(kicad_happy_dir).resolve()

    source_lock_report: Dict[str, Any] = {
        "valid_json": False,
        "photon_exp1_not_adopted": False,
        "sources": {},
    }

    if not sl_path.is_file():
        reasons.append(f"missing_source_lock: {sl_path}")
    else:
        inputs["source_lock"] = _file_record(sl_path)
        try:
            lock_data = json.loads(sl_path.read_text(encoding="utf-8"))
        except Exception as exc:
            reasons.append(f"invalid_source_lock_json: {exc}")
            lock_data = None

        if isinstance(lock_data, dict):
            source_lock_report["valid_json"] = True
            if lock_data.get("schema_version") != 1:
                reasons.append(f"source_lock_schema_version_mismatch: {lock_data.get('schema_version')!r}")
            neg = lock_data.get("negative_results") or {}
            photon_ok = neg.get("photon_exp1") == "NOT_ADOPTED"
            source_lock_report["photon_exp1_not_adopted"] = photon_ok
            if not photon_ok:
                reasons.append("governance_violation: photon_exp1 must remain NOT_ADOPTED")

            sources = lock_data.get("sources")
            if not isinstance(sources, list) or not sources:
                reasons.append("source_lock_missing_sources")
            else:
                for src in sources:
                    sid = str(src.get("id") or "")
                    cname = str(src.get("checkout_name") or "")
                    expected_commit = str(src.get("commit") or "")
                    cdir = ws_root / cname
                    req_set = set(REQUIRED_RUNTIME_BLOBS.get(sid, ()))

                    src_rep: Dict[str, Any] = {
                        "checkout_name": cname,
                        "expected_commit": expected_commit,
                        "exists": cdir.is_dir(),
                        "read_only": False,
                        "actual_commit": None,
                        "commit_verified": None,
                        "verified_blobs": 0,
                        "required_blobs_verified": 0,
                        "required_blobs_total": len(req_set),
                        "required_mismatches": [],
                        "required_missing": [],
                        "non_runtime_mismatches": [],
                        "non_runtime_missing": [],
                    }

                    if not cdir.is_dir():
                        reasons.append(f"missing_upstream_checkout: {cname}")
                        source_lock_report["sources"][sid] = src_rep
                        continue

                    ro = _is_dir_read_only(cdir)
                    src_rep["read_only"] = ro
                    if not ro and not allow_writable_refs:
                        reasons.append(f"upstream_not_read_only: {cname}")

                    actual_head = _git_head_or_none(cdir)
                    src_rep["actual_commit"] = actual_head
                    if actual_head is not None:
                        c_ok = actual_head == expected_commit
                        src_rep["commit_verified"] = c_ok
                        if not c_ok:
                            reasons.append(f"upstream_commit_mismatch: {cname} ({actual_head} != {expected_commit})")

                    blobs = src.get("git_blobs") or {}
                    for rel_path, expected_sha1 in sorted(blobs.items()):
                        fp = cdir / rel_path
                        is_req = rel_path in req_set
                        if not fp.is_file():
                            if is_req:
                                src_rep["required_missing"].append(rel_path)
                                reasons.append(f"missing_required_blob: {cname}/{rel_path}")
                            else:
                                src_rep["non_runtime_missing"].append(rel_path)
                                if strict_all_blobs:
                                    reasons.append(f"missing_blob_strict: {cname}/{rel_path}")
                            continue
                        actual_sha1 = git_blob_sha1(fp)
                        if actual_sha1 == expected_sha1:
                            src_rep["verified_blobs"] += 1
                            if is_req:
                                src_rep["required_blobs_verified"] += 1
                        else:
                            entry = {
                                "path": rel_path,
                                "expected": expected_sha1,
                                "actual": actual_sha1,
                            }
                            if is_req:
                                src_rep["required_mismatches"].append(entry)
                                reasons.append(f"required_blob_hash_mismatch: {cname}/{rel_path}")
                            else:
                                src_rep["non_runtime_mismatches"].append(entry)
                                if strict_all_blobs:
                                    reasons.append(f"blob_hash_mismatch_strict: {cname}/{rel_path}")

                    # Verify every required runtime blob is actually listed in source-lock
                    for req_rel in sorted(req_set):
                        if req_rel not in blobs:
                            src_rep["required_missing"].append(req_rel)
                            reasons.append(f"required_blob_unpinned_in_source_lock: {cname}/{req_rel}")

                    source_lock_report["sources"][sid] = src_rep

    # Verify kicad-happy-ref pin + read-only enforcement
    kh_report: Dict[str, Any] = {"verified": False, "read_only": False}
    try:
        from pcb.engine import p9_kicad_happy_adapter as p9

        kh_pin = p9.verify_upstream_pin(kh_dir)
        kh_ro = _is_dir_read_only(kh_dir)
        kh_report = {
            "verified": bool(kh_pin.get("commit_verified")),
            "read_only": kh_ro,
            "pinned_commit": kh_pin.get("pinned_commit"),
            "actual_commit": kh_pin.get("actual_commit"),
            "license": kh_pin.get("license"),
            "version": kh_pin.get("version"),
            "script_count": len(kh_pin.get("script_sha256s") or {}),
        }
        if not kh_ro and not allow_writable_refs:
            reasons.append("upstream_not_read_only: kicad-happy-ref")
    except Exception as exc:
        kh_report["error"] = str(exc)
        reasons.append(f"kicad_happy_pin_failed: {exc}")

    # Restricted identifier & secret hygiene scan
    try:
        scan_rep = _scan_restricted_identifiers(pathlib.Path(scan_dir), restricted_patterns_file)
        if not scan_rep["passed"]:
            reasons.append(f"restricted_identifier_scan_failed: hits={scan_rep['hit_count']}")
    except Exception as exc:
        scan_rep = {"passed": False, "error": str(exc)}
        reasons.append(f"restricted_identifier_scan_error: {exc}")

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    exit_code = RC_PASS if not reasons else RC_BLOCKED
    manifest = build_run_manifest(
        command="preflight",
        exit_code=exit_code,
        reasons=reasons,
        inputs=inputs,
        outputs=outputs,
        stage_timings_ms={"preflight_ms": elapsed_ms, "total_ms": elapsed_ms},
        summaries={
            "preflight": {
                "source_lock": source_lock_report,
                "kicad_happy": kh_report,
                "restricted_id_scan": scan_rep,
                "strict_all_blobs": strict_all_blobs,
            }
        },
        status_domains={
            "routing_legality": "NOT_RUN",
            "constraint_authority": "NOT_RUN",
            "electrical_model": "NOT_RUN",
            "integration_status": "PREFLIGHT_PASS" if exit_code == RC_PASS else "BLOCKED",
        },
        kicad_happy_dir=kh_dir,
        workspace_root=ws_root,
    )
    return exit_code, manifest


# =============================================================================
# Stage 2: Constraints (Phase 11 HARD / SOFT / UNKNOWN)
# =============================================================================


def _summarize_constraints_doc(doc: Dict[str, Any], gate_eval: Dict[str, Any]) -> Dict[str, Any]:
    s = doc.get("summary") or {}
    return {
        "schema_version": doc.get("schema_version"),
        "deterministic_sha256": doc.get("deterministic_sha256"),
        "hard_count": int(s.get("hard_count", 0)),
        "soft_count": int(s.get("soft_count", 0)),
        "unknown_count": int(s.get("unknown_count", 0)),
        "sign_off_blocking_unknown_count": int(s.get("sign_off_blocking_unknown_count", 0)),
        "advisory_unknown_count": int(s.get("advisory_unknown_count", 0)),
        "heuristic_rules_in_hard": int(s.get("heuristic_rules_in_hard", 0)),
        "provenance_coverage_pct": float(s.get("provenance_coverage_pct", 0.0)),
        "claim_scope": gate_eval.get("claim_scope"),
        "sign_off_status": gate_eval.get("status"),
        "allowed": bool(gate_eval.get("allowed")),
        "blocking_unknowns": gate_eval.get("blocking_unknowns", []),
    }


def run_constraints(
    *,
    schematic_path: pathlib.Path,
    pcb_path: Optional[pathlib.Path] = None,
    pro_path: Optional[pathlib.Path] = None,
    dru_path: Optional[pathlib.Path] = None,
    datasheet_cache_dir: Optional[pathlib.Path] = None,
    human_rules: Optional[pathlib.Path] = None,
    mcu_tables: Optional[pathlib.Path] = None,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    wave3_ref_dir: pathlib.Path = WAVE3_REF_DIR,
    claim_scope: str = "general",
    strict: bool = False,
    output_path: Optional[pathlib.Path] = None,
) -> Tuple[int, Dict[str, Any], Optional[Dict[str, Any]]]:
    """Run Phase 11 constraint compiler. Returns `(exit_code, manifest, constraints_doc)`."""
    t0 = time.perf_counter()
    reasons: List[str] = []
    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}
    doc: Optional[Dict[str, Any]] = None
    summary: Dict[str, Any] = {}

    sch_p = pathlib.Path(schematic_path).resolve()
    if not sch_p.is_file():
        reasons.append(f"missing_schematic: {sch_p}")
    else:
        inputs["schematic"] = _file_record(sch_p)

    pcb_p = pathlib.Path(pcb_path).resolve() if pcb_path is not None else None
    if pcb_p is not None:
        if not pcb_p.is_file():
            reasons.append(f"missing_pcb: {pcb_p}")
        else:
            inputs["pcb"] = _file_record(pcb_p)

    pro_p = pathlib.Path(pro_path).resolve() if pro_path is not None else None
    if pro_p is not None:
        if not pro_p.is_file():
            reasons.append(f"missing_pro: {pro_p}")
        else:
            inputs["pro"] = _file_record(pro_p)

    dru_p = pathlib.Path(dru_path).resolve() if dru_path is not None else None
    if dru_p is not None:
        if not dru_p.is_file():
            reasons.append(f"missing_dru: {dru_p}")
        else:
            inputs["dru"] = _file_record(dru_p)

    hr_p = pathlib.Path(human_rules).resolve() if human_rules is not None else None
    if hr_p is not None:
        if not hr_p.is_file():
            reasons.append(f"missing_human_rules: {hr_p}")
        else:
            inputs["human_rules"] = _file_record(hr_p)

    exit_code = RC_PASS
    if reasons:
        exit_code = RC_BLOCKED
    else:
        try:
            from pcb.engine import p11_constraint_gen as p11

            doc = p11.compile_constraints(
                schematic_path=sch_p,
                pcb_path=pcb_p,
                pro_path=pro_p,
                dru_path=dru_p,
                datasheet_cache_dir=datasheet_cache_dir,
                human_rules=hr_p,
                mcu_tables=mcu_tables,
                kicad_happy_dir=kicad_happy_dir,
                wave3_ref_dir=wave3_ref_dir,
            )
            gate_eval = p11.evaluate_signoff_gate(doc, claim_scope=claim_scope)
            summary = _summarize_constraints_doc(doc, gate_eval)

            if output_path is not None:
                out_p = pathlib.Path(output_path).resolve()
                atomic_write_text(out_p, p11.serialize_constraints_json(doc))
                outputs["constraints_json"] = _file_record(out_p)

            # Fail closed on missing authority whenever strict or non-general claim scope
            if gate_eval["status"] != "READY" and (strict or claim_scope != "general"):
                reasons.append(
                    f"missing_authority_signoff_blocked: scope={claim_scope}, "
                    f"blocking_unknowns={gate_eval['blocking_count']}"
                )
                exit_code = RC_BLOCKED
        except Exception as exc:
            reasons.append(f"constraints_compile_error: {exc}")
            exit_code = RC_BLOCKED

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    con_status = (
        "BLOCKED"
        if exit_code == RC_BLOCKED
        else ("PASS" if summary.get("sign_off_status") == "READY" else "ADVISORY_UNKNOWN")
    )
    manifest = build_run_manifest(
        command="constraints",
        exit_code=exit_code,
        reasons=reasons,
        inputs=inputs,
        outputs=outputs,
        stage_timings_ms={"constraints_ms": elapsed_ms, "total_ms": elapsed_ms},
        summaries={"constraints": summary} if summary else {},
        status_domains={
            "routing_legality": "NOT_RUN",
            "constraint_authority": con_status,
            "electrical_model": "NOT_RUN",
            "integration_status": "CONSTRAINTS_PASS" if exit_code == RC_PASS else "BLOCKED",
        },
        kicad_happy_dir=pathlib.Path(kicad_happy_dir),
    )
    return exit_code, manifest, doc


# =============================================================================
# Stage 3: Route (Phase 10 Fixed-Placement Router)
# =============================================================================


def _write_routed_board_atomic(
    p10: Any,
    board: Any,
    segs: List[Any],
    vias: List[Any],
    out_pcb: pathlib.Path,
    unrouted_pro: pathlib.Path,
    unrouted_dru: Optional[pathlib.Path] = None,
) -> Tuple[pathlib.Path, Optional[pathlib.Path]]:
    """Atomically write routed .kicad_pcb and matching .kicad_pro / .kicad_dru sidecars."""
    out_pcb.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{out_pcb.name}.", suffix=".kicad_pcb", dir=str(out_pcb.parent))
    os.close(fd)
    try:
        p10.write_routed_kicad_pcb(board, segs, vias, tmp_name)
        os.replace(tmp_name, str(out_pcb))
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    out_pro = p10.routed_pro_path(out_pcb)
    atomic_copy_file(unrouted_pro, out_pro)
    out_dru: Optional[pathlib.Path] = None
    if unrouted_dru is not None and unrouted_dru.is_file():
        out_dru = out_pcb.with_suffix(".kicad_dru")
        atomic_copy_file(unrouted_dru, out_dru)
    return out_pro, out_dru


def run_route(
    *,
    out_dir: pathlib.Path,
    board_id: Optional[str] = None,
    pcb_path: Optional[pathlib.Path] = None,
    pro_path: Optional[pathlib.Path] = None,
    method: str = "adaptive_photon_none",
    seed: int = 42,
    wall_budget_s: float = 120.0,
    cpsat_time_limit_s: float = 10.0,
    expected_input_pcb_sha256: Optional[str] = None,
    expected_input_pro_sha256: Optional[str] = None,
    constraints_path: Optional[pathlib.Path] = None,
    hard_constraints: Optional[Dict[str, Any]] = None,
    official_drc_validator: Optional[Callable[..., Dict[str, Any]]] = None,
    wall_deadline: Optional[float] = None,
) -> Tuple[int, Dict[str, Any], Optional[pathlib.Path]]:
    """Run Phase 10 fixed-placement routing. Returns `(exit_code, manifest, routed_pcb_path)`."""
    t0 = time.perf_counter()
    reasons: List[str] = []
    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}
    summaries: Dict[str, Any] = {}
    routed_pcb_out: Optional[pathlib.Path] = None
    fallback_ms = 0.0
    compiled_hard: Optional[Dict[str, Any]] = None

    from pcb.engine import p10_router as p10

    if method not in p10.SUPPORTED_MODES:
        reasons.append(f"unsupported_routing_method: {method!r}")
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return (
            RC_BLOCKED,
            build_run_manifest(
                command="route",
                exit_code=RC_BLOCKED,
                reasons=reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms={"route_ms": elapsed_ms, "total_ms": elapsed_ms},
                summaries=summaries,
                status_domains={
                    "routing_legality": "BLOCKED",
                    "constraint_authority": "NOT_RUN",
                    "electrical_model": "NOT_RUN",
                    "integration_status": "BLOCKED",
                },
            ),
            None,
        )

    # Resolve input .kicad_pcb, .kicad_pro, and optional .kicad_dru
    unrouted_pcb: Optional[pathlib.Path] = None
    unrouted_pro: Optional[pathlib.Path] = None
    unrouted_dru: Optional[pathlib.Path] = None
    resolved_board_id: Optional[str] = board_id
    try:
        if pcb_path is not None:
            unrouted_pcb = pathlib.Path(pcb_path).resolve()
            if not unrouted_pcb.is_file():
                raise FileNotFoundError(f"Input PCB not found: {unrouted_pcb}")
            unrouted_pro = pathlib.Path(pro_path).resolve() if pro_path is not None else unrouted_pcb.with_suffix(".kicad_pro")
            if not unrouted_pro.is_file():
                raise FileNotFoundError(f"Matching .kicad_pro not found: {unrouted_pro}")
            if not resolved_board_id:
                resolved_board_id = p10.canonical_board_id(unrouted_pcb.name)
        elif board_id is not None:
            unrouted_pcb, unrouted_pro = p10.resolve_board_inputs(board_id)
        else:
            raise ValueError("Either --board or --pcb must be specified for route")
        cand_dru = unrouted_pcb.with_suffix(".kicad_dru")
        if cand_dru.is_file():
            unrouted_dru = cand_dru
    except Exception as exc:
        reasons.append(f"missing_route_input: {exc}")

    # Optional constraints compilation -> extract router HARD constraints (fail closed on unsupported HARD!)
    constraint_domain_status = "NOT_RUN"
    if constraints_path is not None:
        cp = pathlib.Path(constraints_path).resolve()
        if not cp.is_file():
            reasons.append(f"missing_constraints_json: {cp}")
            constraint_domain_status = "BLOCKED"
        else:
            try:
                from pcb.engine import p11_constraint_gen as p11

                cdoc = json.loads(cp.read_text(encoding="utf-8"))
                gate_eval = p11.evaluate_signoff_gate(cdoc, claim_scope="general")
                inputs["constraints_json"] = _file_record(cp)
                summaries["constraints"] = _summarize_constraints_doc(cdoc, gate_eval)
                constraint_domain_status = "PASS" if gate_eval.get("status") == "READY" else "ADVISORY_UNKNOWN"
                compiled_hard = p10.compile_router_hard_constraints(cdoc)
            except p10.UnsupportedHardConstraintError as exc:
                reasons.append(f"unsupported_hard_constraint: {exc}")
                constraint_domain_status = "BLOCKED"
            except Exception as exc:
                reasons.append(f"invalid_constraints_json: {exc}")
                constraint_domain_status = "BLOCKED"

    if hard_constraints is not None:
        try:
            direct_hard = p10.compile_router_hard_constraints(hard_constraints)
            if compiled_hard is None:
                compiled_hard = direct_hard
            else:
                compiled_hard = p10.merge_router_hard_constraints(compiled_hard, direct_hard)
            if constraint_domain_status == "NOT_RUN":
                constraint_domain_status = "PASS"
        except p10.UnsupportedHardConstraintError as exc:
            reasons.append(f"unsupported_hard_constraint: {exc}")
            constraint_domain_status = "BLOCKED"
        except Exception as exc:
            reasons.append(f"invalid_hard_constraints: {exc}")
            constraint_domain_status = "BLOCKED"

    if reasons or unrouted_pcb is None or unrouted_pro is None or resolved_board_id is None:
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return (
            RC_BLOCKED,
            build_run_manifest(
                command="route",
                exit_code=RC_BLOCKED,
                reasons=reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms={"route_ms": elapsed_ms, "total_ms": elapsed_ms},
                summaries=summaries,
                status_domains={
                    "routing_legality": "BLOCKED",
                    "constraint_authority": constraint_domain_status,
                    "electrical_model": "NOT_RUN",
                    "integration_status": "BLOCKED",
                },
            ),
            None,
        )

    # Record & verify input SHA-256s BEFORE routing
    pcb_sha_before = sha256_file(unrouted_pcb)
    pro_sha_before = sha256_file(unrouted_pro)
    dru_sha_before = sha256_file(unrouted_dru) if unrouted_dru is not None else None
    inputs["unrouted_pcb"] = _file_record(unrouted_pcb, sha256=pcb_sha_before)
    inputs["unrouted_pro"] = _file_record(unrouted_pro, sha256=pro_sha_before)
    if unrouted_dru is not None and dru_sha_before is not None:
        inputs["unrouted_dru"] = _file_record(unrouted_dru, sha256=dru_sha_before)

    if expected_input_pcb_sha256 and pcb_sha_before.lower() != expected_input_pcb_sha256.lower():
        reasons.append(
            f"input_pcb_hash_mismatch: expected={expected_input_pcb_sha256}, actual={pcb_sha_before}"
        )
    if expected_input_pro_sha256 and pro_sha_before.lower() != expected_input_pro_sha256.lower():
        reasons.append(
            f"input_pro_hash_mismatch: expected={expected_input_pro_sha256}, actual={pro_sha_before}"
        )

    # Enforce canonical stem rule: <out_dir>/<method>/routed_<board>_s<seed>.kicad_pcb
    out_dir_resolved = pathlib.Path(out_dir).resolve()
    routed_pcb_out = p10.routed_pcb_path(out_dir_resolved, method, resolved_board_id, int(seed))
    try:
        base_cid, out_cid = p10.verify_filename_canonicalization(resolved_board_id, unrouted_pcb, routed_pcb_out)
    except Exception as exc:
        reasons.append(f"filename_canonicalization_failed: {exc}")
        base_cid, out_cid = "", ""

    if reasons:
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return (
            RC_BLOCKED,
            build_run_manifest(
                command="route",
                exit_code=RC_BLOCKED,
                reasons=reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms={"route_ms": elapsed_ms, "total_ms": elapsed_ms},
                summaries=summaries,
                status_domains={
                    "routing_legality": "BLOCKED",
                    "constraint_authority": constraint_domain_status,
                    "electrical_model": "NOT_RUN",
                    "integration_status": "BLOCKED",
                },
            ),
            None,
        )

    # Execute Phase 10 fixed-placement routing
    t_route0 = time.perf_counter()
    board = p10.load_kicad_board(resolved_board_id, str(unrouted_pcb), str(unrouted_pro))
    try:
        segs, vias, meta = p10.route_board_p10(
            board,
            mode=method,
            seed=int(seed),
            config=p10.P10Config(),
            wall_budget_s=float(wall_budget_s),
            cpsat_time_limit_s=float(cpsat_time_limit_s),
            wall_deadline=wall_deadline,
            official_drc_validator=official_drc_validator,
            hard_constraints=compiled_hard,
        )
    except p10.UnsupportedHardConstraintError as exc:
        reasons.append(f"unsupported_hard_constraint: {exc}")
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return (
            RC_BLOCKED,
            build_run_manifest(
                command="route",
                exit_code=RC_BLOCKED,
                reasons=reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms={"route_ms": elapsed_ms, "total_ms": elapsed_ms},
                summaries=summaries,
                status_domains={
                    "routing_legality": "BLOCKED",
                    "constraint_authority": "BLOCKED",
                    "electrical_model": "NOT_RUN",
                    "integration_status": "BLOCKED",
                },
            ),
            None,
        )
    out_pro, out_dru = _write_routed_board_atomic(
        p10, board, segs, vias, routed_pcb_out, unrouted_pro, unrouted_dru=unrouted_dru
    )
    route_ms = (time.perf_counter() - t_route0) * 1000.0
    fallback_ms = float(meta.get("fallback_cost_ms", 0.0) or 0.0)

    # Verify input immutability AFTER routing
    pcb_sha_after = sha256_file(unrouted_pcb)
    pro_sha_after = sha256_file(unrouted_pro)
    dru_sha_after = sha256_file(unrouted_dru) if unrouted_dru is not None else None
    if pcb_sha_after != pcb_sha_before or pro_sha_after != pro_sha_before or dru_sha_after != dru_sha_before:
        reasons.append("input_hash_mutated_during_routing")

    # Run independent Python DRC + Step 10.1 thermal check (with same HARD constraints!)
    t_drc0 = time.perf_counter()
    py_drc = p10.run_independent_drc_p10(
        str(routed_pcb_out),
        str(out_pro),
        resolved_board_id,
        check_thermal=True,
        hard_constraints=compiled_hard,
    )
    py_drc_ms = (time.perf_counter() - t_drc0) * 1000.0

    outputs["routed_pcb"] = _file_record(routed_pcb_out)
    outputs["routed_pro"] = _file_record(out_pro)
    if out_dru is not None and out_dru.is_file():
        outputs["routed_dru"] = _file_record(out_dru)

    total_conn = int(py_drc["total_connections"])
    routed_conn = int(py_drc["routed_connections"])
    completion_pct = round(100.0 * routed_conn / total_conn, 2) if total_conn > 0 else 100.0
    py_drc_viol = int(py_drc["independent_python_drc_violations"])
    py_starved = int(py_drc["py_starved_thermal"])
    total_wall_s = (route_ms + py_drc_ms) / 1000.0
    within_budget = bool(meta.get("within_wall_budget", total_wall_s <= float(wall_budget_s))) and (
        total_wall_s <= float(wall_budget_s)
    )

    summaries["route"] = {
        "board_id": resolved_board_id,
        "canonical_board_id": out_cid,
        "baseline_canonical_board_id": base_cid,
        "method": method,
        "seed": int(seed),
        "placement_mode": "fixed",
        "routed_pcb": _rel_or_name(routed_pcb_out),
        "routed_pro": _rel_or_name(out_pro),
        "routed_dru": _rel_or_name(out_dru) if out_dru is not None else None,
        "input_hashes_unchanged": (
            pcb_sha_after == pcb_sha_before
            and pro_sha_after == pro_sha_before
            and dru_sha_after == dru_sha_before
        ),
        "total_connections": total_conn,
        "routed_connections": routed_conn,
        "unrouted_connections": total_conn - routed_conn,
        "completion_pct": completion_pct,
        "wirelength_mm": round(float(py_drc["total_wirelength_mm"]), 3),
        "via_count": int(py_drc["via_count"]),
        "py_drc_violations": py_drc_viol,
        "py_starved_thermal": py_starved,
        "fallback_triggered": bool(meta.get("fallback_triggered", False)),
        "fallback_used": bool(meta.get("fallback_used", meta.get("fallback_triggered", False))),
        "fallback_selected": bool(meta.get("fallback_selected", False)),
        "fallback_cost_ms": round(fallback_ms, 3),
        "selected_attempt": meta.get("selected_attempt", method),
        "official_closed_pass": meta.get("official_closed_pass"),
        "hard_constraints_applied": compiled_hard is not None,
        "within_wall_budget": within_budget,
        "wall_budget_s": float(wall_budget_s),
    }

    # G1-C: Strictly separate internal pyDRC from official KiCad DRC and propagate official FAIL/BLOCKED
    raw_official = meta.get("official_drc_result")
    official_ran = (official_drc_validator is not None) or (raw_official is not None) or (meta.get("official_closed_pass") is not None)
    if official_ran:
        if raw_official is not None:
            norm_off = normalize_official_drc_callback_result(raw_official, expected_board_id=resolved_board_id)
            official_drc_status = str(norm_off["status"])
            official_closed_pass = bool(norm_off["closed_pass"])
            if not official_closed_pass and norm_off.get("reason"):
                summaries["route"]["official_drc_reason"] = norm_off["reason"]
        elif meta.get("official_closed_pass") is True:
            # Claimed closed_pass without structured provenance payload -> BLOCKED
            official_drc_status = "BLOCKED"
            official_closed_pass = False
            summaries["route"]["official_drc_reason"] = "missing_official_drc_result_payload"
        else:
            official_drc_status = "GATE_FAIL"
            official_closed_pass = False
    else:
        official_drc_status = "NOT_RUN"
        official_closed_pass = None

    py_drc_ok = (routed_conn >= total_conn) and (py_drc_viol == 0) and (py_starved == 0) and within_budget
    summaries["route"]["py_drc_status"] = "PASS" if py_drc_ok else "GATE_FAIL"
    summaries["route"]["official_drc_status"] = official_drc_status
    summaries["route"]["official_closed_pass"] = official_closed_pass

    if reasons:
        exit_code = RC_BLOCKED
    else:
        gate_fails: List[str] = []
        blocked_route: List[str] = []
        if routed_conn < total_conn:
            gate_fails.append(f"unrouted_connections={total_conn - routed_conn}")
        if py_drc_viol > 0:
            gate_fails.append(f"py_drc_violations={py_drc_viol}")
        if py_starved > 0:
            gate_fails.append(f"py_starved_thermal={py_starved}")
        if not within_budget:
            gate_fails.append(f"wall_budget_exceeded: {total_wall_s:.2f}s > {wall_budget_s:.2f}s")
        if official_ran:
            if official_drc_status in ("BLOCKED", "TIMEOUT"):
                blocked_route.append(f"official_drc_{official_drc_status.lower()}: {summaries['route'].get('official_drc_reason', '')}")
            elif not official_closed_pass:
                gate_fails.append(f"official_drc_failed: status={official_drc_status}")

        if blocked_route:
            reasons.extend(blocked_route)
            exit_code = RC_BLOCKED
        elif gate_fails:
            reasons.extend(gate_fails)
            exit_code = RC_GATE_FAIL
        else:
            exit_code = RC_PASS

    # NEVER report official routing_legality=PASS from internal pyDRC alone!
    if official_ran:
        routing_legality_domain = (
            "PASS" if (exit_code == RC_PASS and official_closed_pass is True) else
            ("BLOCKED" if exit_code == RC_BLOCKED else "GATE_FAIL")
        )
    else:
        routing_legality_domain = "NOT_RUN" if exit_code == RC_PASS else STATUS_BY_RC[exit_code]

    total_ms = (time.perf_counter() - t0) * 1000.0
    route_domains = {
        "routing_legality": routing_legality_domain,
        "constraint_authority": constraint_domain_status,
        "electrical_model": "NOT_RUN",
        "integration_status": (
            "ROUTE_ONLY_OFFICIAL_PASS" if (exit_code == RC_PASS and official_closed_pass is True) else
            ("ROUTE_ONLY_PYDRC_UNVERIFIED" if exit_code == RC_PASS else STATUS_BY_RC[exit_code])
        ),
    }
    manifest = build_run_manifest(
        command="route",
        exit_code=exit_code,
        reasons=reasons,
        inputs=inputs,
        outputs=outputs,
        stage_timings_ms={
            "route_ms": route_ms,
            "py_drc_ms": py_drc_ms,
            "fallback_ms": fallback_ms,
            "total_ms": total_ms,
        },
        summaries=summaries,
        status_domains=route_domains,
    )
    return exit_code, manifest, routed_pcb_out


# =============================================================================
# Stage 4: Codesign (Phase 12 A-E Ablation — Separate Output Namespace)
# =============================================================================


def run_codesign(
    *,
    out_dir: pathlib.Path,
    arms: Optional[Sequence[str]] = None,
    seeds: Sequence[int] = (7, 42, 73),
    wall_budget_s: float = 120.0,
    cpsat_time_limit_s: float = 10.0,
    require_toolchain: bool = False,
) -> Tuple[int, Dict[str, Any]]:
    """Run Phase 12 A-E Co-Design ablation in a dedicated output namespace."""
    t0 = time.perf_counter()
    reasons: List[str] = []
    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}
    summaries: Dict[str, Any] = {}

    out_root = pathlib.Path(out_dir).resolve()
    boards_dir = out_root / "codesign_boards"
    ablation_json = out_root / "p12_ablation.json"

    try:
        from pcb.engine import p12_codesign as p12

        if p12.N36_SCRIPT_PATH.is_file():
            inputs["n36_script"] = _file_record(p12.N36_SCRIPT_PATH)

        report = p12.run_p12_ablation(
            seeds=[int(s) for s in seeds],
            out_json=ablation_json,
            boards_dir=boards_dir,
            arms=arms,
            wall_budget_s=float(wall_budget_s),
            cpsat_time_limit_s=float(cpsat_time_limit_s),
        )
        outputs["p12_ablation_json"] = _file_record(ablation_json)

        gs = report.get("gate_summary") or {}
        compile_statuses = gs.get("c99_compile_statuses") or {}
        summaries["codesign"] = {
            "output_namespace": _rel_or_name(boards_dir),
            "target_mcu": report.get("target_mcu"),
            "seeds": report.get("seeds"),
            "fixed_placement_arms": sorted((report.get("fixed_placement_arms") or {}).keys()),
            "codesign_arms": sorted((report.get("codesign_arms") or {}).keys()),
            "all_schematic_pcb_parity_100pct": bool(gs.get("all_schematic_pcb_parity_100pct")),
            "unsat_negative_case_passed": bool(gs.get("unsat_negative_case_passed")),
            "all_vm_internal_drc_and_thermal_clean": bool(gs.get("all_vm_internal_drc_and_thermal_clean")),
            "c99_compile_statuses": compile_statuses,
            "comparisons_vs_arm_b": report.get("comparisons_vs_arm_b") or {},
            "official_kicad10_drc_status": gs.get("official_kicad10_drc_status"),
        }

        if require_toolchain and any(v == "BLOCKED_NO_TOOLCHAIN" for v in compile_statuses.values()):
            reasons.append("missing_authority_xc_dsc_toolchain: BLOCKED_NO_TOOLCHAIN")
            exit_code = RC_BLOCKED
        else:
            gate_fails: List[str] = []
            if not gs.get("all_schematic_pcb_parity_100pct"):
                gate_fails.append("schematic_pcb_parity_failed")
            if not gs.get("unsat_negative_case_passed"):
                gate_fails.append("unsat_negative_case_failed")
            if not gs.get("all_vm_internal_drc_and_thermal_clean"):
                gate_fails.append("vm_internal_drc_or_thermal_failed")
            if gate_fails:
                reasons.extend(gate_fails)
                exit_code = RC_GATE_FAIL
            else:
                exit_code = RC_PASS
    except Exception as exc:
        reasons.append(f"codesign_blocked_error: {exc}")
        exit_code = RC_BLOCKED

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    manifest = build_run_manifest(
        command="codesign",
        exit_code=exit_code,
        reasons=reasons,
        inputs=inputs,
        outputs=outputs,
        stage_timings_ms={"codesign_ms": elapsed_ms, "total_ms": elapsed_ms},
        summaries=summaries,
    )
    return exit_code, manifest


# =============================================================================
# Stage 5: Verify (Official KiCad DRC Diff + Phase 9 + Optional Phase 13 MODEL)
# =============================================================================


class KiCadDrcExecutionError(RuntimeError):
    """Fail-closed exception raised when local `kicad-cli pcb drc` fails, times out, or produces invalid output."""

    def __init__(self, message: str, record: Optional[Dict[str, Any]] = None) -> None:
        super().__init__(message)
        self.record: Dict[str, Any] = dict(record or {})


def _probe_kicad_cli_version(kicad_bin: str) -> Optional[str]:
    """Query `kicad-cli --version` before DRC execution without breaking mocked subprocess calls."""
    try:
        proc = subprocess.run(
            [kicad_bin, "--version"],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        if proc.returncode == 0:
            raw = (proc.stdout or proc.stderr or "").strip()
            if raw:
                return raw.splitlines()[0].strip()
    except Exception:
        pass
    return None


def _run_local_kicad_drc(
    pcb_path: pathlib.Path,
    out_json: Optional[pathlib.Path] = None,
    *,
    timeout_s: float = 90.0,
    attempt_root: Optional[pathlib.Path] = None,
    refilled_pcb_out: Optional[pathlib.Path] = None,
    source_lock_path: Optional[pathlib.Path] = DEFAULT_SOURCE_LOCK,
    cwd: Optional[pathlib.Path] = None,
    exit_code_violations: bool = True,
) -> Dict[str, Any]:
    """Run official `kicad-cli pcb drc` in a unique isolated attempt directory.

    Guarantees (G1 fail-closed):
      - Never reuses or inherits any preexisting DRC JSON file.
      - Copies `.kicad_pro` AND `.kicad_dru` sidecars if present; fails closed
        if an existing `.kicad_dru` (or `.kicad_pro`) cannot be copied verbatim.
      - Separates exit codes: `rc=0` (clean) and `rc=5` with `--exit-code-violations`
        (ran cleanly with violations) are valid executions; any other non-zero `rc`,
        timeout, missing/empty/corrupt JSON, or schema-invalid JSON raises
        `KiCadDrcExecutionError` (BLOCKED).
      - Persists the zone-refilled PCB (`--save-board`) alongside its sidecars
        and returns a hash-bound provenance record with command, CWD, version,
        returncode, and full stdout/stderr.
    """
    from drc_individual_diff import validate_drc_report

    pcb_p = pathlib.Path(pcb_path).resolve()
    if not pcb_p.is_file():
        raise KiCadDrcExecutionError(f"missing_input_pcb: {pcb_p}")

    kicad_bin = shutil.which("kicad-cli")
    if not kicad_bin:
        raise FileNotFoundError("kicad-cli not installed on host")

    input_pcb_sha = sha256_file(pcb_p)
    pro_src = pcb_p.with_suffix(".kicad_pro")
    dru_src = pcb_p.with_suffix(".kicad_dru")
    pro_exists = pro_src.exists()
    dru_exists = dru_src.exists()

    input_pro_sha: Optional[str] = None
    input_dru_sha: Optional[str] = None
    if pro_exists:
        if not pro_src.is_file():
            raise KiCadDrcExecutionError(f"unreadable_kicad_pro_sidecar: {pro_src}")
        input_pro_sha = sha256_file(pro_src)
    if dru_exists:
        if not dru_src.is_file():
            raise KiCadDrcExecutionError(f"unreadable_kicad_dru_sidecar: {dru_src}")
        input_dru_sha = sha256_file(dru_src)

    sl_sha: Optional[str] = None
    if source_lock_path is not None:
        sl_p = pathlib.Path(source_lock_path).resolve()
        if sl_p.is_file():
            sl_sha = sha256_file(sl_p)

    # Probe version BEFORE DRC execution so the DRC subprocess invocation is always last.
    kicad_cli_version = _probe_kicad_cli_version(kicad_bin)
    exec_cwd = pathlib.Path(cwd).resolve() if cwd is not None else LAB_ROOT.resolve()
    attempt_id = f"attempt_{pcb_p.stem}_{uuid.uuid4().hex[:12]}"

    # Unique per-attempt isolated working directory (never touches preexisting out_json before validation)
    if attempt_root is not None:
        aroot = pathlib.Path(attempt_root).resolve()
        aroot.mkdir(parents=True, exist_ok=True)
        work_dir = aroot / attempt_id
        work_dir.mkdir(parents=True, exist_ok=False)
        cleanup_work = False
    else:
        work_dir = pathlib.Path(tempfile.mkdtemp(prefix=f"p14_kicad_drc_{pcb_p.stem}_"))
        cleanup_work = True

    record: Dict[str, Any] = {
        "attempt_id": attempt_id,
        "input_pcb_path": str(pcb_p),
        "input_pcb_sha256": input_pcb_sha,
        "input_pro_path": str(pro_src) if pro_exists else None,
        "input_pro_sha256": input_pro_sha,
        "input_dru_path": str(dru_src) if dru_exists else None,
        "input_dru_sha256": input_dru_sha,
        "pro_copied": False,
        "dru_copied": False,
        "source_lock_sha256": sl_sha,
        "kicad_cli_version": kicad_cli_version,
        "cwd": str(exec_cwd),
        "command": [],
        "returncode": None,
        "timed_out": False,
        "stdout": "",
        "stderr": "",
        "execution_log": "",
        "refilled_pcb_path": None,
        "refilled_pcb_sha256": None,
        "refilled_pro_path": None,
        "refilled_pro_sha256": None,
        "refilled_dru_path": None,
        "refilled_dru_sha256": None,
        "drc_json_path": None,
        "drc_json_sha256": None,
    }

    try:
        work_pcb = work_dir / pcb_p.name
        shutil.copy2(pcb_p, work_pcb)

        if pro_exists:
            try:
                work_pro = work_pcb.with_suffix(".kicad_pro")
                shutil.copy2(pro_src, work_pro)
                if not work_pro.is_file() or sha256_file(work_pro) != input_pro_sha:
                    raise OSError("copied .kicad_pro hash mismatch")
                record["pro_copied"] = True
            except Exception as exc:
                raise KiCadDrcExecutionError(f"failed_to_copy_kicad_pro: {exc}", record) from exc

        if dru_exists:
            try:
                work_dru = work_pcb.with_suffix(".kicad_dru")
                shutil.copy2(dru_src, work_dru)
                if not work_dru.is_file() or sha256_file(work_dru) != input_dru_sha:
                    raise OSError("copied .kicad_dru hash mismatch")
                record["dru_copied"] = True
            except Exception as exc:
                raise KiCadDrcExecutionError(f"failed_to_copy_kicad_dru: {exc}", record) from exc

        # Fresh per-attempt DRC JSON path guaranteed not to exist prior to invocation
        fresh_json = work_dir / f"{pcb_p.stem}.fresh.drc.json"
        assert not fresh_json.exists()

        cmd: List[str] = [
            kicad_bin,
            "pcb",
            "drc",
            "--refill-zones",
            "--format",
            "json",
            "--severity-all",
        ]
        if exit_code_violations:
            cmd.append("--exit-code-violations")
        cmd.extend(["--save-board", "-o", str(fresh_json), str(work_pcb)])
        record["command"] = list(cmd)
        record["cmd"] = list(cmd)

        try:
            proc = subprocess.run(
                cmd,
                cwd=str(exec_cwd),
                capture_output=True,
                text=True,
                timeout=max(0.1, float(timeout_s)),
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            record["timed_out"] = True
            record["returncode"] = -1
            record["stdout"] = (
                exc.stdout.decode("utf-8", errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
            )
            record["stderr"] = (
                exc.stderr.decode("utf-8", errors="replace") if isinstance(exc.stderr, bytes) else (exc.stderr or "")
            )
            raise KiCadDrcExecutionError(
                f"kicad-cli timed out after {float(timeout_s):.2f}s for {pcb_p.name}",
                record,
            ) from exc

        record["returncode"] = int(proc.returncode)
        record["stdout"] = proc.stdout or ""
        record["stderr"] = proc.stderr or ""

        allowed_rcs = (0, 5) if exit_code_violations else (0,)
        if proc.returncode not in allowed_rcs:
            raise KiCadDrcExecutionError(
                f"kicad-cli abnormal exit code rc={proc.returncode} (allowed={allowed_rcs}): "
                f"{(proc.stderr or '').strip()[:300]}",
                record,
            )

        if not fresh_json.is_file() or fresh_json.stat().st_size == 0:
            raise KiCadDrcExecutionError(
                f"kicad-cli produced missing or empty DRC JSON (rc={proc.returncode})",
                record,
            )

        try:
            parsed_drc = json.loads(fresh_json.read_text(encoding="utf-8"))
        except Exception as exc:
            raise KiCadDrcExecutionError(f"kicad-cli produced corrupt DRC JSON: {exc}", record) from exc

        schema_errs = validate_drc_report(parsed_drc, "local_drc")
        if schema_errs:
            raise KiCadDrcExecutionError(
                f"kicad-cli produced schema-invalid DRC JSON: {schema_errs}",
                record,
            )

        if not record["kicad_cli_version"] and isinstance(parsed_drc.get("kicad_version"), str):
            record["kicad_cli_version"] = parsed_drc["kicad_version"]

        if not work_pcb.is_file() or work_pcb.stat().st_size == 0:
            raise KiCadDrcExecutionError("kicad-cli --save-board did not leave a valid refilled PCB", record)

        # Persist refilled PCB (and matching sidecars) as durable artifact
        if refilled_pcb_out is not None:
            refilled_target = pathlib.Path(refilled_pcb_out).resolve()
        elif attempt_root is not None:
            refilled_target = work_dir / f"{pcb_p.stem}_refilled.kicad_pcb"
        elif out_json is not None:
            refilled_target = pathlib.Path(out_json).resolve().parent / f"{pcb_p.stem}_refilled.kicad_pcb"
        else:
            refilled_target = work_dir / f"{pcb_p.stem}_refilled.kicad_pcb"

        if work_pcb.resolve() != refilled_target:
            atomic_copy_file(work_pcb, refilled_target)
        ref_pro_target = refilled_target.with_suffix(".kicad_pro")
        ref_dru_target = refilled_target.with_suffix(".kicad_dru")
        if pro_exists:
            atomic_copy_file(work_pro, ref_pro_target)
            record["refilled_pro_path"] = str(ref_pro_target)
            record["refilled_pro_sha256"] = sha256_file(ref_pro_target)
            if record["refilled_pro_sha256"] != record["input_pro_sha256"]:
                raise KiCadDrcExecutionError(
                    "refilled_pro_sha256 mismatch against input_pro_sha256 after kicad-cli run",
                    record,
                )
        else:
            if ref_pro_target.exists():
                ref_pro_target.unlink()
            record["refilled_pro_path"] = None
            record["refilled_pro_sha256"] = None
        if dru_exists:
            atomic_copy_file(work_dru, ref_dru_target)
            record["refilled_dru_path"] = str(ref_dru_target)
            record["refilled_dru_sha256"] = sha256_file(ref_dru_target)
            if record["refilled_dru_sha256"] != record["input_dru_sha256"]:
                raise KiCadDrcExecutionError(
                    "refilled_dru_sha256 mismatch against input_dru_sha256 after kicad-cli run",
                    record,
                )
        else:
            if ref_dru_target.exists():
                ref_dru_target.unlink()
            record["refilled_dru_path"] = None
            record["refilled_dru_sha256"] = None

        # Persist fresh DRC JSON to requested out_json (atomically)
        if out_json is not None:
            json_target = pathlib.Path(out_json).resolve()
            if fresh_json.resolve() != json_target:
                atomic_copy_file(fresh_json, json_target)
        else:
            json_target = fresh_json

        record["execution_log"] = (record["stdout"] + ("\n" if record["stdout"] and record["stderr"] else "") + record["stderr"]).strip()
        record["refilled_pcb_path"] = str(refilled_target)
        record["refilled_pcb_sha256"] = sha256_file(refilled_target)
        record["drc_json_path"] = str(json_target)
        record["drc_json_sha256"] = sha256_file(json_target)
        return record
    finally:
        if cleanup_work and work_dir.exists():
            shutil.rmtree(work_dir, ignore_errors=True)


def _relativize_record_paths(rec: Dict[str, Any], base_dir: Optional[pathlib.Path]) -> Dict[str, Any]:
    out = dict(rec)
    if "execution_log" not in out:
        so = str(out.get("stdout") or "")
        se = str(out.get("stderr") or "")
        out["execution_log"] = (so + ("\n" if so and se else "") + se).strip()
    if base_dir is not None:
        bdir = pathlib.Path(base_dir).resolve()
        for pk in (
            "input_pcb_path",
            "input_pro_path",
            "input_dru_path",
            "refilled_pcb_path",
            "refilled_pro_path",
            "refilled_dru_path",
            "drc_json_path",
        ):
            v = out.get(pk)
            if isinstance(v, str) and v.strip():
                try:
                    out[pk] = os.path.relpath(pathlib.Path(v).resolve(), bdir)
                except Exception:
                    pass
    return out


def build_drc_provenance_manifest(
    *,
    run_id: str,
    baseline_record: Dict[str, Any],
    after_record: Dict[str, Any],
    board_id: Optional[str] = None,
    attempt_id: Optional[str] = None,
    source_lock_path: Optional[pathlib.Path] = DEFAULT_SOURCE_LOCK,
    manifest_dir: Optional[pathlib.Path] = None,
) -> Dict[str, Any]:
    """Build hash-bound DRC provenance manifest binding PCBs, sidecars, refilled PCBs, and DRC JSONs."""
    sl_sha: Optional[str] = None
    if source_lock_path is not None:
        sl_p = pathlib.Path(source_lock_path).resolve()
        if sl_p.is_file():
            sl_sha = sha256_file(sl_p)
    kicad_ver = after_record.get("kicad_cli_version") or baseline_record.get("kicad_cli_version")
    resolved_board_id = (
        board_id
        or after_record.get("board_id")
        or baseline_record.get("board_id")
        or (pathlib.Path(str(after_record.get("input_pcb_path") or "")).stem or "unknown_board")
    )
    resolved_attempt_id = (
        attempt_id
        or after_record.get("attempt_id")
        or baseline_record.get("attempt_id")
        or f"{run_id}_attempt"
    )
    return {
        "schema_version": SCHEMA_VERSION,
        "provenance_kind": "kicad_drc_provenance",
        "run_id": str(run_id),
        "attempt_id": str(resolved_attempt_id),
        "board_id": str(resolved_board_id),
        "source_lock_sha256": sl_sha or after_record.get("source_lock_sha256") or baseline_record.get("source_lock_sha256"),
        "kicad_cli_version": kicad_ver,
        "baseline": _relativize_record_paths(baseline_record, manifest_dir),
        "after": _relativize_record_paths(after_record, manifest_dir),
    }


def _detect_swapped_baseline_after(
    base_report: Dict[str, Any],
    after_report: Dict[str, Any],
    *,
    unrouted_pcb: Optional[pathlib.Path],
    routed_pcb: pathlib.Path,
    base_drc_sha: str,
    after_drc_sha: str,
    unrouted_pcb_sha: Optional[str],
    routed_pcb_sha: str,
) -> List[str]:
    """Detect swapped baseline/after DRC JSONs via filenames/roles and distinct PCB hash check."""
    errs: List[str] = []
    b_src = pathlib.Path(str(base_report.get("source") or "")).name.lower()
    a_src = pathlib.Path(str(after_report.get("source") or "")).name.lower()
    r_name = routed_pcb.name.lower()
    u_name = unrouted_pcb.name.lower() if unrouted_pcb is not None else ""

    if u_name and r_name and u_name != r_name:
        if b_src == r_name and a_src == u_name:
            errs.append(f"swapped_baseline_after_drc: baseline.source={b_src} matches routed_pcb, after.source={a_src} matches unrouted_pcb")
    elif r_name and b_src == r_name and a_src and a_src != r_name:
        errs.append(f"swapped_baseline_after_drc: baseline.source={b_src} matches routed_pcb while after.source={a_src} does not")

    b_looks_routed = b_src.startswith("routed_") or bool(re.search(r"_(?:s|seed)\d+\.kicad_pcb$", b_src))
    a_looks_unrouted = "_unrouted" in a_src or a_src.startswith("unrouted_")
    if b_looks_routed and a_looks_unrouted:
        errs.append(f"swapped_baseline_after_drc: baseline.source={b_src} appears routed while after.source={a_src} appears unrouted")

    if unrouted_pcb_sha and unrouted_pcb_sha != routed_pcb_sha and base_drc_sha == after_drc_sha:
        errs.append("swapped_or_duplicate_baseline_after_drc: identical baseline and after DRC JSON for distinct PCBs")
    return errs


def _resolve_relocatable_path(
    raw_path: str,
    *,
    manifest_dir: Optional[pathlib.Path] = None,
    fallback_dir: Optional[pathlib.Path] = None,
) -> pathlib.Path:
    """Resolve a path from a provenance manifest supporting directory relocation."""
    p = pathlib.Path(raw_path)
    if p.is_absolute():
        if p.is_file():
            return p.resolve()
        # Allow relocated lookup by basename inside manifest_dir or fallback_dir (hash check still enforces identity)
        for cand_dir in (manifest_dir, fallback_dir):
            if cand_dir is not None:
                c = pathlib.Path(cand_dir).resolve() / p.name
                if c.is_file():
                    return c.resolve()
        return p
    for cand_dir in (manifest_dir, fallback_dir, pathlib.Path.cwd()):
        if cand_dir is not None:
            c = (pathlib.Path(cand_dir).resolve() / p).resolve()
            if c.is_file():
                return c
    if manifest_dir is not None:
        return (pathlib.Path(manifest_dir).resolve() / p).resolve()
    return p.resolve()


def _verify_sidecar_pair(
    pcb_file: pathlib.Path,
    *,
    expected_pro_sha: Optional[str],
    expected_dru_sha: Optional[str],
    role: str,
) -> List[str]:
    """Verify exact presence/absence and SHA-256 of .kicad_pro and .kicad_dru sidecars next to `pcb_file`."""
    errs: List[str] = []
    for suffix, exp_raw in ((".kicad_pro", expected_pro_sha), (".kicad_dru", expected_dru_sha)):
        sc_path = pcb_file.with_suffix(suffix)
        exp_norm = str(exp_raw).lower() if isinstance(exp_raw, str) and exp_raw.strip() else None
        if sc_path.is_file():
            act_sha = sha256_file(sc_path).lower()
            if exp_norm is None:
                errs.append(f"drc_provenance_{role}_{suffix.lstrip('.')}_unbound: on_disk={act_sha}, manifest=null")
            elif act_sha != exp_norm:
                errs.append(f"drc_provenance_{role}_{suffix.lstrip('.')}_hash_mismatch: manifest={exp_norm}, actual={act_sha}")
        elif exp_norm is not None:
            errs.append(f"drc_provenance_{role}_{suffix.lstrip('.')}_missing_on_disk: manifest={exp_norm}")
    return errs


def normalize_official_drc_callback_result(
    raw: Any,
    *,
    expected_candidate_pcb_sha256: Optional[str] = None,
    expected_candidate_pro_sha256: Optional[str] = None,
    expected_candidate_dru_sha256: Optional[str] = None,
    check_candidate_sidecars: bool = False,
    expected_board_id: Optional[str] = None,
    expected_run_id: Optional[str] = None,
    expected_attempt_id: Optional[str] = None,
    expected_baseline_pcb_sha256: Optional[str] = None,
    expected_baseline_drc_sha256: Optional[str] = None,
    expected_kicad_version: Optional[str] = None,
    source_lock_path: Optional[pathlib.Path] = DEFAULT_SOURCE_LOCK,
) -> Dict[str, Any]:
    """Unified fail-closed normalization & verification contract for official KiCad DRC callbacks (R4 G1).

    Verifies candidate PCB/PRO/DRU hash binding, baseline binding, on-disk DRC JSON & refilled PCB
    existence + SHA-256, refilled sidecar (.kicad_pro/.kicad_dru) presence/absence & hashes,
    explicit returncode in (0, 5), schema_version, board_id, run_id, attempt_id, kicad_cli_version,
    and source_lock_sha256.
    """
    if not isinstance(raw, dict):
        return {
            "closed_pass": False,
            "status": "BLOCKED",
            "new_errors": None,
            "unconnected": None,
            "reason": "callback_result_not_dict",
        }
    st = str(raw.get("status") or "").upper()
    if st in ("TIMEOUT", "BLOCKED"):
        return {
            "closed_pass": False,
            "status": st,
            "new_errors": raw.get("new_errors"),
            "unconnected": raw.get("unconnected"),
            "reason": str(raw.get("reason") or f"official_drc_{st.lower()}"),
            "raw": raw,
        }
    new_e = raw.get("new_errors")
    unconn = raw.get("unconnected")
    if not isinstance(new_e, int) or isinstance(new_e, bool) or new_e < 0:
        return {
            "closed_pass": False,
            "status": "BLOCKED",
            "new_errors": None,
            "unconnected": unconn,
            "reason": f"incomplete_callback_new_errors: {new_e!r}",
        }
    if not isinstance(unconn, int) or isinstance(unconn, bool) or unconn < 0:
        return {
            "closed_pass": False,
            "status": "BLOCKED",
            "new_errors": new_e,
            "unconnected": None,
            "reason": f"incomplete_callback_unconnected: {unconn!r}",
        }

    # Resolve expected candidate hashes from explicit args or embedded _expected_* annotations
    exp_cand_pcb = expected_candidate_pcb_sha256 or raw.get("_expected_candidate_pcb_sha256")
    if not check_candidate_sidecars and "_expected_candidate_pro_sha256" in raw:
        check_candidate_sidecars = True
        expected_candidate_pro_sha256 = raw.get("_expected_candidate_pro_sha256")
        expected_candidate_dru_sha256 = raw.get("_expected_candidate_dru_sha256")
    exp_bid = expected_board_id or raw.get("_expected_board_id")

    claimed_pass = bool(raw.get("closed_pass"))
    if claimed_pass:
        if st != "PASS" or new_e != 0 or unconn != 0:
            return {
                "closed_pass": False,
                "status": "BLOCKED",
                "new_errors": new_e,
                "unconnected": unconn,
                "reason": f"inconsistent_callback_pass: status={st!r}, new_errors={new_e}, unconnected={unconn}",
            }

        errs: List[str] = []
        # 1. Explicit returncode (NEVER default missing returncode to 0!)
        rc_val = raw.get("returncode")
        if not isinstance(rc_val, int) or isinstance(rc_val, bool) or rc_val not in (0, 5):
            errs.append(f"invalid_or_missing_returncode: {rc_val!r}")

        # 2. Schema / identity / version / source-lock checks (ALL required; omission is fail-closed)
        schema_v = raw.get("schema_version")
        if schema_v is None or isinstance(schema_v, bool) or str(schema_v) != str(SCHEMA_VERSION):
            errs.append(f"missing_or_unsupported_schema_version: {schema_v!r}")
        if exp_bid:
            got_bid = raw.get("board_id")
            if not isinstance(got_bid, str) or not got_bid.strip():
                errs.append(f"callback_missing_board_id: expected={exp_bid}")
            elif str(got_bid) != str(exp_bid):
                errs.append(f"callback_board_id_mismatch: expected={exp_bid}, got={got_bid}")
        if expected_run_id and str(raw.get("run_id") or "") != str(expected_run_id):
            errs.append(f"callback_run_id_mismatch: expected={expected_run_id}, got={raw.get('run_id')}")
        if expected_attempt_id and str(raw.get("attempt_id") or "") != str(expected_attempt_id):
            errs.append(f"callback_attempt_id_mismatch: expected={expected_attempt_id}, got={raw.get('attempt_id')}")
        if expected_kicad_version and str(raw.get("kicad_cli_version") or "") != str(expected_kicad_version):
            errs.append(f"callback_kicad_version_mismatch: expected={expected_kicad_version}, got={raw.get('kicad_cli_version')}")
        if expected_baseline_pcb_sha256:
            got_bpcb = str(raw.get("baseline_pcb_sha256") or "").lower()
            if got_bpcb != expected_baseline_pcb_sha256.lower():
                errs.append(f"callback_baseline_pcb_hash_mismatch: expected={expected_baseline_pcb_sha256}, got={got_bpcb}")
        if expected_baseline_drc_sha256:
            got_bdrc = str(raw.get("baseline_drc_sha256") or "").lower()
            if got_bdrc != expected_baseline_drc_sha256.lower():
                errs.append(f"callback_baseline_drc_hash_mismatch: expected={expected_baseline_drc_sha256}, got={got_bdrc}")

        cb_sl = raw.get("source_lock_sha256")
        if source_lock_path is not None:
            sl_p = pathlib.Path(source_lock_path).resolve()
            if not isinstance(cb_sl, str) or not cb_sl.strip():
                errs.append("callback_missing_source_lock_sha256")
            elif not sl_p.is_file() or sha256_file(sl_p).lower() != str(cb_sl).lower():
                errs.append("callback_source_lock_hash_mismatch")

        # 3. G1-A: Bind current candidate PCB/PRO/DRU hashes so candidate A's DRC cannot pass candidate B!
        if exp_cand_pcb:
            got_in_pcb = str(raw.get("input_pcb_sha256") or "").lower()
            if not got_in_pcb:
                errs.append("callback_missing_input_pcb_sha256_candidate_binding")
            elif got_in_pcb != str(exp_cand_pcb).lower():
                errs.append(f"callback_candidate_pcb_hash_mismatch: expected={exp_cand_pcb}, got={got_in_pcb}")
        if check_candidate_sidecars:
            for key, exp_sc in (
                ("input_pro_sha256", expected_candidate_pro_sha256),
                ("input_dru_sha256", expected_candidate_dru_sha256),
            ):
                if key not in raw:
                    errs.append(f"callback_missing_explicit_{key}_binding")
                else:
                    got_sc = str(raw.get(key)).lower() if isinstance(raw.get(key), str) and raw.get(key) else None
                    exp_norm = str(exp_sc).lower() if isinstance(exp_sc, str) and exp_sc else None
                    if got_sc != exp_norm:
                        errs.append(f"callback_candidate_{key}_mismatch: expected={exp_norm}, got={got_sc}")

        # 4. Verify DRC JSON and refilled PCB exist on disk, match SHA-256, and parse/validate DRC JSON content
        drc_p_raw = raw.get("drc_json_path")
        drc_sha_decl = str(raw.get("drc_json_sha256") or "").lower()
        ref_p_raw = raw.get("refilled_pcb_path")
        ref_sha_decl = str(raw.get("refilled_pcb_sha256") or "").lower()

        if not isinstance(drc_p_raw, str) or not drc_p_raw.strip():
            errs.append("callback_missing_drc_json_path")
        if not drc_sha_decl:
            errs.append("callback_missing_drc_json_sha256")
        if not isinstance(ref_p_raw, str) or not ref_p_raw.strip():
            errs.append("callback_missing_refilled_pcb_path")
        if not ref_sha_decl:
            errs.append("callback_missing_refilled_pcb_sha256")

        if isinstance(drc_p_raw, str) and drc_p_raw.strip() and drc_sha_decl:
            drc_fp = pathlib.Path(drc_p_raw)
            if not drc_fp.is_file():
                errs.append(f"callback_drc_json_missing_on_disk: {drc_p_raw}")
            elif sha256_file(drc_fp).lower() != drc_sha_decl:
                errs.append("callback_drc_json_sha256_mismatch")
            else:
                try:
                    drc_obj = json.loads(drc_fp.read_text(encoding="utf-8"))
                except Exception as exc:
                    drc_obj = None
                    errs.append(f"callback_drc_json_corrupt: {exc}")
                if drc_obj is not None:
                    from drc_individual_diff import canonical_board_id, diff_drc_files, validate_drc_report
                    d_errs = validate_drc_report(drc_obj, "callback_drc")
                    if d_errs:
                        errs.append(f"callback_drc_json_schema_invalid: {d_errs}")
                    else:
                        if exp_bid:
                            src_bid = canonical_board_id(str(drc_obj.get("source") or ""))
                            exp_canon = canonical_board_id(str(exp_bid))
                            if src_bid != exp_canon:
                                errs.append(
                                    f"callback_drc_json_source_board_mismatch: expected={exp_bid}, source_board={src_bid}"
                                )
                        unconn_items = drc_obj.get("unconnected_items") or []
                        if len(unconn_items) > 0:
                            errs.append(f"callback_drc_json_has_unconnected: count={len(unconn_items)}")
                        b_drc_raw = raw.get("baseline_drc_json_path")
                        if isinstance(b_drc_raw, str) and b_drc_raw.strip():
                            b_drc_fp = pathlib.Path(b_drc_raw)
                            if not b_drc_fp.is_file():
                                errs.append(f"callback_baseline_drc_missing_on_disk: {b_drc_raw}")
                            else:
                                b_drc_sha_actual = sha256_file(b_drc_fp).lower()
                                b_drc_sha_decl = str(raw.get("baseline_drc_sha256") or "").strip().lower()
                                b_pcb_sha_decl = str(raw.get("baseline_pcb_sha256") or "").strip().lower()
                                cand_pcb_sha_decl = str(raw.get("input_pcb_sha256") or "").strip().lower()
                                if not b_drc_sha_decl:
                                    errs.append("callback_missing_baseline_drc_sha256")
                                elif b_drc_sha_actual != b_drc_sha_decl:
                                    errs.append("callback_baseline_drc_sha256_mismatch")
                                if b_drc_fp.resolve() == drc_fp.resolve():
                                    errs.append("callback_baseline_after_drc_same_path_self_diff")
                                elif b_drc_sha_actual == drc_sha_decl and (
                                    not b_pcb_sha_decl or b_pcb_sha_decl != cand_pcb_sha_decl
                                ):
                                    errs.append("callback_baseline_after_drc_identical_hash_self_diff")
                                try:
                                    b_drc_obj = json.loads(b_drc_fp.read_text(encoding="utf-8"))
                                    b_src_name = pathlib.Path(str(b_drc_obj.get("source") or "")).name.lower()
                                    a_src_name = pathlib.Path(str(drc_obj.get("source") or "")).name.lower()
                                    if b_src_name and a_src_name and b_src_name == a_src_name and (
                                        not b_pcb_sha_decl or b_pcb_sha_decl != cand_pcb_sha_decl
                                    ):
                                        errs.append(f"callback_baseline_after_drc_same_source_self_diff: {b_src_name}")
                                    if b_src_name.startswith("routed_") or bool(re.search(r"_(?:s|seed)\d+(?:_refilled)?\.kicad_pcb$", b_src_name)):
                                        errs.append(f"callback_baseline_drc_source_looks_routed: {b_src_name}")
                                    routed_hint = pathlib.Path(str(raw.get("refilled_pcb_path") or a_src_name or "routed.kicad_pcb"))
                                    unrouted_hint = pathlib.Path(b_src_name) if b_src_name else None
                                    swap_errs = _detect_swapped_baseline_after(
                                        b_drc_obj,
                                        drc_obj,
                                        unrouted_pcb=unrouted_hint,
                                        routed_pcb=routed_hint,
                                        base_drc_sha=b_drc_sha_actual,
                                        after_drc_sha=drc_sha_decl,
                                        unrouted_pcb_sha=b_pcb_sha_decl or None,
                                        routed_pcb_sha=cand_pcb_sha_decl,
                                    )
                                    for se in swap_errs:
                                        errs.append(f"callback_baseline_after_drc_swapped: {se}")
                                except Exception as exc:
                                    errs.append(f"callback_baseline_drc_json_corrupt: {exc}")
                                d_res = diff_drc_files(
                                    b_drc_fp,
                                    drc_fp,
                                    severities=("error",),
                                    expected_board_id=exp_bid,
                                )
                                if not d_res.get("schema_valid") or d_res.get("verdict") != "PASS" or int(d_res.get("new", 0) or 0) != 0 or int(d_res.get("unconnected", 0) or 0) != 0:
                                    errs.append(
                                        f"callback_drc_diff_not_pass: verdict={d_res.get('verdict')}, new={d_res.get('new')}, unconnected={d_res.get('unconnected')}, reasons={d_res.get('fail_reasons')}"
                                    )
                        else:
                            err_viols = [
                                v for v in (drc_obj.get("violations") or [])
                                if isinstance(v, dict) and str(v.get("severity") or "").lower() == "error"
                            ]
                            if err_viols:
                                errs.append(
                                    f"callback_drc_json_has_errors_without_baseline: count={len(err_viols)}"
                                )

        if isinstance(ref_p_raw, str) and ref_p_raw.strip() and ref_sha_decl:
            ref_fp = pathlib.Path(ref_p_raw)
            if not ref_fp.is_file():
                errs.append(f"callback_refilled_pcb_missing_on_disk: {ref_p_raw}")
            elif sha256_file(ref_fp).lower() != ref_sha_decl:
                errs.append("callback_refilled_pcb_sha256_mismatch")
            else:
                # G1-B: Verify refilled PCB sidecars (.kicad_pro and .kicad_dru) strictly match expected input sidecars
                has_ref_sc_decl = (
                    "refilled_pro_sha256" in raw
                    or "refilled_dru_sha256" in raw
                    or "input_pro_sha256" in raw
                    or "input_dru_sha256" in raw
                    or check_candidate_sidecars
                )
                if has_ref_sc_decl:
                    def _nsha(v: Any) -> Optional[str]:
                        return str(v).lower() if isinstance(v, str) and v.strip() else None

                    exp_in_pro = _nsha(expected_candidate_pro_sha256) if check_candidate_sidecars else _nsha(raw.get("input_pro_sha256"))
                    exp_in_dru = _nsha(expected_candidate_dru_sha256) if check_candidate_sidecars else _nsha(raw.get("input_dru_sha256"))
                    if "refilled_pro_sha256" in raw and _nsha(raw.get("refilled_pro_sha256")) != exp_in_pro:
                        errs.append(
                            f"callback_refilled_pro_input_mismatch: expected={exp_in_pro}, refilled={_nsha(raw.get('refilled_pro_sha256'))}"
                        )
                    if "refilled_dru_sha256" in raw and _nsha(raw.get("refilled_dru_sha256")) != exp_in_dru:
                        errs.append(
                            f"callback_refilled_dru_input_mismatch: expected={exp_in_dru}, refilled={_nsha(raw.get('refilled_dru_sha256'))}"
                        )
                    errs.extend(
                        _verify_sidecar_pair(
                            ref_fp,
                            expected_pro_sha=exp_in_pro,
                            expected_dru_sha=exp_in_dru,
                            role="callback_refilled",
                        )
                    )

        if errs:
            return {
                "closed_pass": False,
                "status": "BLOCKED",
                "new_errors": new_e,
                "unconnected": unconn,
                "reason": "; ".join(errs),
            }
        return {
            **raw,
            "closed_pass": True,
            "status": "PASS",
            "new_errors": 0,
            "unconnected": 0,
        }
    return {
        **raw,
        "closed_pass": False,
        "status": "GATE_FAIL" if st in ("", "GATE_FAIL", "FAIL") else st,
        "new_errors": new_e,
        "unconnected": unconn,
    }


def validate_drc_provenance_manifest(
    manifest_data: Any,
    *,
    routed_pcb: pathlib.Path,
    routed_pcb_sha: str,
    unrouted_pcb: Optional[pathlib.Path],
    unrouted_pcb_sha: Optional[str],
    baseline_drc_sha: str,
    after_drc_sha: str,
    source_lock_path: Optional[pathlib.Path] = DEFAULT_SOURCE_LOCK,
    manifest_dir: Optional[pathlib.Path] = None,
    expected_board_id: Optional[str] = None,
    expected_run_id: Optional[str] = None,
    expected_attempt_id: Optional[str] = None,
    expected_kicad_version: Optional[str] = None,
    supported_schema_versions: Sequence[str] = (SCHEMA_VERSION,),
) -> Tuple[bool, List[str], Optional[pathlib.Path]]:
    """Strictly verify hash-bound DRC provenance manifest against actual on-disk artifacts (R4 G1).

    Supports directory relocation via `manifest_dir`, verifies both input and refilled sidecars
    (.kicad_pro / .kicad_dru presence/absence and SHA-256), schema version allow-list,
    board_id / run_id / attempt_id / kicad_cli_version binding, execution log parity, and source-lock.
    """
    errs: List[str] = []
    verified_refilled: Optional[pathlib.Path] = None

    if not isinstance(manifest_data, dict):
        return False, ["invalid_drc_provenance_manifest: not a JSON object"], None

    # G1-A: Strict schema_version allow-list
    sv = manifest_data.get("schema_version")
    if isinstance(sv, bool) or sv not in (tuple(supported_schema_versions) + tuple(str(x) for x in supported_schema_versions)):
        errs.append(f"drc_provenance_unsupported_schema_version: {sv!r}")

    for req_top in ("run_id", "attempt_id", "board_id", "kicad_cli_version", "source_lock_sha256"):
        val = manifest_data.get(req_top)
        if not isinstance(val, str) or not val.strip():
            errs.append(f"drc_provenance_missing_{req_top}")

    if expected_board_id and str(manifest_data.get("board_id") or "") != str(expected_board_id):
        errs.append(f"drc_provenance_board_id_mismatch: expected={expected_board_id}, manifest={manifest_data.get('board_id')}")
    if expected_run_id and str(manifest_data.get("run_id") or "") != str(expected_run_id):
        errs.append(f"drc_provenance_run_id_mismatch: expected={expected_run_id}, manifest={manifest_data.get('run_id')}")
    if expected_attempt_id and str(manifest_data.get("attempt_id") or "") != str(expected_attempt_id):
        errs.append(f"drc_provenance_attempt_id_mismatch: expected={expected_attempt_id}, manifest={manifest_data.get('attempt_id')}")
    if expected_kicad_version and str(manifest_data.get("kicad_cli_version") or "") != str(expected_kicad_version):
        errs.append(f"drc_provenance_kicad_version_mismatch: expected={expected_kicad_version}, manifest={manifest_data.get('kicad_cli_version')}")

    b_rec = manifest_data.get("baseline")
    a_rec = manifest_data.get("after")
    if not isinstance(b_rec, dict) or not isinstance(a_rec, dict):
        return False, errs + ["invalid_drc_provenance_manifest: missing 'baseline' or 'after' record"], None

    top_kv = str(manifest_data.get("kicad_cli_version") or "").strip()
    for role, rec in (("baseline", b_rec), ("after", a_rec)):
        for opt_key in ("input_pro_sha256", "input_dru_sha256"):
            if opt_key not in rec:
                errs.append(f"drc_provenance_{role}_missing_explicit_{opt_key}_field")
        cmd = rec.get("command")
        if not isinstance(cmd, list) or not cmd or not all(isinstance(x, str) for x in cmd):
            errs.append(f"drc_provenance_{role}_missing_command")
        else:
            if "--refill-zones" not in cmd or "--save-board" not in cmd:
                errs.append(f"drc_provenance_{role}_command_missing_refill_or_save_board")
        # G1-C: Unified execution log check (accepts stdout/stderr produced by _run_local_kicad_drc as well as execution_log/*_tail)
        has_log = any(
            isinstance(rec.get(lk), str)
            for lk in ("execution_log", "stdout", "stderr", "stderr_tail", "stdout_tail", "log_path")
        )
        if not has_log:
            errs.append(f"drc_provenance_{role}_missing_execution_log")
        rec_kv = rec.get("kicad_cli_version")
        if isinstance(rec_kv, str) and rec_kv.strip() and top_kv and rec_kv.strip() != top_kv:
            errs.append(f"drc_provenance_{role}_kicad_version_mismatch: top={top_kv}, {role}={rec_kv}")

    # 1. Verify DRC JSON hashes
    exp_b_drc = str(b_rec.get("drc_json_sha256") or "").lower()
    exp_a_drc = str(a_rec.get("drc_json_sha256") or "").lower()
    if not exp_b_drc:
        errs.append("drc_provenance_missing_baseline_drc_sha256")
    elif exp_b_drc != baseline_drc_sha.lower():
        errs.append(f"drc_provenance_baseline_drc_hash_mismatch: manifest={exp_b_drc}, actual={baseline_drc_sha}")

    if not exp_a_drc:
        errs.append("drc_provenance_missing_after_drc_sha256")
    elif exp_a_drc != after_drc_sha.lower():
        errs.append(f"drc_provenance_after_drc_hash_mismatch: manifest={exp_a_drc}, actual={after_drc_sha}")

    # 2. Verify routed PCB hash
    exp_r_in = str(a_rec.get("input_pcb_sha256") or "").lower()
    exp_r_ref = str(a_rec.get("refilled_pcb_sha256") or "").lower()
    if not exp_r_in:
        errs.append("drc_provenance_missing_after_input_pcb_sha256")
    elif routed_pcb_sha.lower() not in {x for x in (exp_r_in, exp_r_ref) if x}:
        errs.append(f"drc_provenance_routed_pcb_hash_mismatch: manifest={exp_r_in}, actual={routed_pcb_sha}")

    # 3. Verify unrouted PCB hash
    exp_u_in = str(b_rec.get("input_pcb_sha256") or "").lower()
    if not exp_u_in:
        errs.append("drc_provenance_missing_baseline_input_pcb_sha256")
    elif unrouted_pcb_sha is not None:
        exp_u_ref = str(b_rec.get("refilled_pcb_sha256") or "").lower()
        if unrouted_pcb_sha.lower() not in {x for x in (exp_u_in, exp_u_ref) if x}:
            errs.append(f"drc_provenance_unrouted_pcb_hash_mismatch: manifest={exp_u_in}, actual={unrouted_pcb_sha}")

    # 4. Verify input sidecars (.kicad_pro and .kicad_dru)
    errs.extend(
        _verify_sidecar_pair(
            routed_pcb,
            expected_pro_sha=a_rec.get("input_pro_sha256"),
            expected_dru_sha=a_rec.get("input_dru_sha256"),
            role="after",
        )
    )
    if unrouted_pcb is not None and unrouted_pcb.is_file():
        errs.extend(
            _verify_sidecar_pair(
                unrouted_pcb,
                expected_pro_sha=b_rec.get("input_pro_sha256"),
                expected_dru_sha=b_rec.get("input_dru_sha256"),
                role="baseline",
            )
        )

    # 5. Verify return codes and non-timeout
    for role, rec in (("baseline", b_rec), ("after", a_rec)):
        rc_val = rec.get("returncode")
        if not isinstance(rc_val, int) or isinstance(rc_val, bool) or rc_val not in (0, 5):
            errs.append(f"drc_provenance_{role}_invalid_returncode: {rc_val!r}")
        if rec.get("timed_out"):
            errs.append(f"drc_provenance_{role}_timed_out")

    # 6. Verify source-lock SHA-256 (fail closed if source_lock_path missing)
    exp_sl = manifest_data.get("source_lock_sha256")
    if isinstance(exp_sl, str) and exp_sl and source_lock_path is not None:
        sl_p = pathlib.Path(source_lock_path).resolve()
        if not sl_p.is_file():
            errs.append(f"drc_provenance_source_lock_missing: {sl_p}")
        else:
            act_sl = sha256_file(sl_p).lower()
            if act_sl != exp_sl.lower():
                errs.append(f"drc_provenance_source_lock_hash_mismatch: manifest={exp_sl}, actual={act_sl}")

    # 7. G1-B: refilled_pcb_path + refilled_pcb_sha256 + refilled sidecars (.kicad_pro & .kicad_dru)
    ref_p_raw = a_rec.get("refilled_pcb_path")
    if not isinstance(ref_p_raw, str) or not ref_p_raw.strip():
        errs.append("drc_provenance_missing_after_refilled_pcb_path")
    if not exp_r_ref:
        errs.append("drc_provenance_missing_after_refilled_pcb_sha256")
    if isinstance(ref_p_raw, str) and ref_p_raw.strip() and exp_r_ref:
        ref_p = _resolve_relocatable_path(
            ref_p_raw,
            manifest_dir=manifest_dir,
            fallback_dir=routed_pcb.parent,
        )
        if not ref_p.is_file():
            errs.append(f"drc_provenance_refilled_pcb_missing_on_disk: {ref_p_raw}")
        else:
            act_ref_sha = sha256_file(ref_p).lower()
            if act_ref_sha != exp_r_ref:
                errs.append(f"drc_provenance_refilled_pcb_hash_mismatch: manifest={exp_r_ref}, actual={act_ref_sha}")
            else:
                verified_refilled = ref_p.resolve()
                def _norm_s(v: Any) -> Optional[str]:
                    return str(v).lower() if isinstance(v, str) and v.strip() else None

                in_a_pro = _norm_s(a_rec.get("input_pro_sha256"))
                in_a_dru = _norm_s(a_rec.get("input_dru_sha256"))
                if "refilled_pro_sha256" in a_rec and _norm_s(a_rec.get("refilled_pro_sha256")) != in_a_pro:
                    errs.append(
                        f"drc_provenance_after_refilled_pro_input_mismatch: input={in_a_pro}, refilled={_norm_s(a_rec.get('refilled_pro_sha256'))}"
                    )
                if "refilled_dru_sha256" in a_rec and _norm_s(a_rec.get("refilled_dru_sha256")) != in_a_dru:
                    errs.append(
                        f"drc_provenance_after_refilled_dru_input_mismatch: input={in_a_dru}, refilled={_norm_s(a_rec.get('refilled_dru_sha256'))}"
                    )
                errs.extend(
                    _verify_sidecar_pair(
                        ref_p,
                        expected_pro_sha=in_a_pro,
                        expected_dru_sha=in_a_dru,
                        role="after_refilled",
                    )
                )

    # Also verify baseline refilled sidecars when baseline refilled PCB is recorded
    b_ref_raw = b_rec.get("refilled_pcb_path")
    if isinstance(b_ref_raw, str) and b_ref_raw.strip():
        b_ref_p = _resolve_relocatable_path(
            b_ref_raw,
            manifest_dir=manifest_dir,
            fallback_dir=unrouted_pcb.parent if unrouted_pcb is not None else routed_pcb.parent,
        )
        if b_ref_p.is_file():
            def _norm_sb(v: Any) -> Optional[str]:
                return str(v).lower() if isinstance(v, str) and v.strip() else None

            in_b_pro = _norm_sb(b_rec.get("input_pro_sha256"))
            in_b_dru = _norm_sb(b_rec.get("input_dru_sha256"))
            if "refilled_pro_sha256" in b_rec and _norm_sb(b_rec.get("refilled_pro_sha256")) != in_b_pro:
                errs.append(
                    f"drc_provenance_baseline_refilled_pro_input_mismatch: input={in_b_pro}, refilled={_norm_sb(b_rec.get('refilled_pro_sha256'))}"
                )
            if "refilled_dru_sha256" in b_rec and _norm_sb(b_rec.get("refilled_dru_sha256")) != in_b_dru:
                errs.append(
                    f"drc_provenance_baseline_refilled_dru_input_mismatch: input={in_b_dru}, refilled={_norm_sb(b_rec.get('refilled_dru_sha256'))}"
                )
            errs.extend(
                _verify_sidecar_pair(
                    b_ref_p,
                    expected_pro_sha=in_b_pro,
                    expected_dru_sha=in_b_dru,
                    role="baseline_refilled",
                )
            )

    return len(errs) == 0, errs, verified_refilled

def _invoke_optional_p13(
    *,
    routed_pcb: pathlib.Path,
    schematic_path: Optional[pathlib.Path],
    constraints_doc: Optional[Dict[str, Any]],
    constraints_path: Optional[pathlib.Path],
    rail_specs: Optional[Dict[str, Dict[str, Any]]] = None,
    pdn_config_path: Optional[pathlib.Path] = None,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
) -> Dict[str, Any]:
    """Dynamically invoke `p13_electrical_engine.analyze_pcb_electrical` if present."""
    mod = _try_import_p13()
    if mod is None:
        return {
            "available": False,
            "status": "NOT_INSTALLED_OPTIONAL",
            "verification_tier": "MODEL_LUMPED_PROXY",
        }
    fn = getattr(mod, "analyze_pcb_electrical")
    sig = inspect.signature(fn)
    params = sig.parameters
    kwargs: Dict[str, Any] = {}
    if "pcb_path" in params:
        kwargs["pcb_path"] = routed_pcb
    if "schematic_path" in params and schematic_path is not None:
        kwargs["schematic_path"] = schematic_path
    if "constraints_dict" in params and constraints_doc is not None:
        kwargs["constraints_dict"] = constraints_doc
    elif "constraints_doc" in params and constraints_doc is not None:
        kwargs["constraints_doc"] = constraints_doc
    elif "constraints" in params and constraints_doc is not None:
        kwargs["constraints"] = constraints_doc
    if "constraints_path" in params and constraints_path is not None:
        kwargs["constraints_path"] = constraints_path
    if "rail_specs" in params and rail_specs is not None:
        kwargs["rail_specs"] = rail_specs
    if "pdn_config_path" in params and pdn_config_path is not None:
        kwargs["pdn_config_path"] = pdn_config_path
    if "kicad_happy_dir" in params:
        kwargs["kicad_happy_dir"] = kicad_happy_dir
    pro_p = routed_pcb.with_suffix(".kicad_pro")
    if "pro_path" in params and pro_p.is_file():
        kwargs["pro_path"] = pro_p

    if "pcb_path" in kwargs:
        res = fn(**kwargs)
    else:
        res = fn(routed_pcb, **kwargs)

    if not isinstance(res, dict):
        raise ValueError(f"p13 analyze_pcb_electrical must return dict, got {type(res).__name__}")
    tier = str(res.get("verification_tier") or "")
    if "MODEL" not in tier:
        raise ValueError(f"Phase 13 schema guard failed: missing MODEL verification_tier (got {tier!r})")
    sum_obj = res.get("summary") or {}
    return {
        "available": True,
        "verification_tier": tier,
        "status": res.get("status") or sum_obj.get("overall_status") or "UNKNOWN",
        "spice_status": sum_obj.get("spice_status") or (res.get("spice_model") or {}).get("status"),
        "pdn_status": sum_obj.get("pdn_status") or (res.get("pdn_model") or {}).get("status"),
        "rp_status": sum_obj.get("rp_status") or (res.get("rp_model") or {}).get("status"),
        "loop_l_status": sum_obj.get("loop_l_status") or (res.get("loop_l_model") or {}).get("status"),
        "si_skew_status": sum_obj.get("si_skew_status") or (res.get("si_skew_model") or {}).get("status"),
        "has_signoff_unknown": bool(sum_obj.get("has_signoff_unknown", False)),
        "unknown_count": int(sum_obj.get("unknown_count") or 0),
        "model_statuses": sum_obj.get("model_statuses") or {},
        "summary": sum_obj,
        "deterministic_sha256": res.get("deterministic_sha256"),
    }


def _evaluate_electrical_model_status(
    *,
    skip_p9: bool,
    skip_p13: bool,
    model_summary: Dict[str, Any],
    strict_model: bool,
) -> Tuple[str, List[str], List[str]]:
    """Classify electrical_model domain status and derive strict_model gate_fail / blocked reasons."""
    m_blocked: List[str] = []
    m_gate_fail: List[str] = []

    if skip_p9 and skip_p13:
        if strict_model:
            m_blocked.append("strict_model_blocked: both P9 and P13 were skipped")
            return "BLOCKED", m_blocked, m_gate_fail
        return "SKIPPED", m_blocked, m_gate_fail

    p9_info = model_summary.get("p9_adapter")
    p13_info = model_summary.get("p13_electrical")

    any_blocked = False
    any_fail = False
    any_unknown = False

    _PASS_OR_NONCRIT_WARN = {"PASS", "WARN", "NOT_APPLICABLE"}
    _HARD_FAIL_TOKENS = {
        "FAIL",
        "GATE_FAIL",
        "HARD_DEFECT",
        "ERROR",
        "SIMULATION_FAILED",
        "SIMULATION_TIMEOUT",
        "PARSE_ERROR",
        "MISMATCH_EXCEEDS_THRESHOLD",
        "VERIFICATION_FAILED",
        "INVALID_STATUS",
    }

    if not skip_p9:
        if not isinstance(p9_info, dict):
            any_blocked = True
            m_blocked.append("p9_adapter_missing_result")
        else:
            p9_st = str(p9_info.get("overall_status") or "").upper()
            if p9_st == "BLOCKED":
                any_blocked = True
            elif p9_st in _HARD_FAIL_TOKENS:
                any_fail = True
                if strict_model:
                    m_gate_fail.append(f"strict_model_p9_fail: overall_status={p9_st}")
            elif p9_st not in _PASS_OR_NONCRIT_WARN:
                any_unknown = True
                if strict_model:
                    m_blocked.append(f"strict_model_p9_unknown: overall_status={p9_st or 'MISSING'}")
    elif strict_model:
        any_unknown = True
        m_blocked.append("strict_model_blocked: P9 skipped while strict_model enabled")

    if not skip_p13:
        if not isinstance(p13_info, dict):
            any_blocked = True
            m_blocked.append("p13_electrical_missing_result")
        else:
            p13_sum = p13_info.get("summary") or {}
            p13_st = str(p13_info.get("status") or p13_sum.get("overall_status") or "").upper()
            spice_st = str(p13_info.get("spice_status") or p13_sum.get("spice_status") or "").upper()
            pdn_st = str(p13_info.get("pdn_status") or p13_sum.get("pdn_status") or "").upper()
            loop_st = str(p13_info.get("loop_l_status") or p13_sum.get("loop_l_status") or "").upper()
            rp_st = str(p13_info.get("rp_status") or p13_sum.get("rp_status") or "").upper()
            si_st = str(p13_info.get("si_skew_status") or p13_sum.get("si_skew_status") or "").upper()
            has_unk = bool(p13_info.get("has_signoff_unknown", p13_sum.get("has_signoff_unknown", False)))

            sub_map = {
                "spice_status": spice_st,
                "pdn_status": pdn_st,
                "loop_l_status": loop_st,
                "rp_status": rp_st,
                "si_skew_status": si_st,
            }

            if p13_st == "BLOCKED" or pdn_st == "BLOCKED":
                any_blocked = True
                if strict_model:
                    m_blocked.append(f"strict_model_p13_blocked: status={p13_st}, pdn_status={pdn_st}")
            elif p13_st in _HARD_FAIL_TOKENS or any(v in _HARD_FAIL_TOKENS for v in sub_map.values() if v):
                any_fail = True
                if strict_model:
                    m_gate_fail.append(
                        f"strict_model_p13_fail: status={p13_st}, spice={spice_st}, pdn={pdn_st}, loop={loop_st}"
                    )
            else:
                # Mandatory SPICE must be PASS or justified NOT_APPLICABLE (never SKIPPED_NO_SIMULATOR/DECK_EMITTED_ONLY/etc.)
                if spice_st and spice_st not in ("PASS", "NOT_APPLICABLE"):
                    any_unknown = True
                    if strict_model:
                        m_blocked.append(f"strict_model_p13_spice_unverified: spice_status={spice_st}")
                # All other populated sub-models must be PASS/WARN/NOT_APPLICABLE
                for sk, sv in sub_map.items():
                    if sk == "spice_status" or not sv:
                        continue
                    if sv not in _PASS_OR_NONCRIT_WARN:
                        any_unknown = True
                        if strict_model:
                            m_blocked.append(f"strict_model_p13_submodel_unverified: {sk}={sv}")
                if p13_st not in _PASS_OR_NONCRIT_WARN or has_unk:
                    any_unknown = True
                    if strict_model:
                        m_blocked.append(f"strict_model_p13_unknown: status={p13_st or 'MISSING'}")
    elif strict_model:
        any_unknown = True
        m_blocked.append("strict_model_blocked: P13 skipped while strict_model enabled")

    if any_blocked:
        return "BLOCKED", m_blocked, m_gate_fail
    if any_fail:
        return "GATE_FAIL", m_blocked, m_gate_fail
    if any_unknown:
        return "UNKNOWN", m_blocked, m_gate_fail
    return "PASS", m_blocked, m_gate_fail


def run_verify(
    *,
    routed_pcb: pathlib.Path,
    unrouted_pcb: Optional[pathlib.Path] = None,
    schematic_path: Optional[pathlib.Path] = None,
    board_id: Optional[str] = None,
    baseline_drc_json: Optional[pathlib.Path] = None,
    after_drc_json: Optional[pathlib.Path] = None,
    drc_provenance_manifest: Optional[pathlib.Path] = None,
    run_local_drc: bool = False,
    expected_routed_pcb_sha256: Optional[str] = None,
    expected_unrouted_pcb_sha256: Optional[str] = None,
    expected_after_drc_sha256: Optional[str] = None,
    expected_baseline_drc_sha256: Optional[str] = None,
    expected_pro_sha256: Optional[str] = None,
    expected_dru_sha256: Optional[str] = None,
    constraints_path: Optional[pathlib.Path] = None,
    pdn_config_path: Optional[pathlib.Path] = None,
    claim_scope: str = "general",
    strict_constraints: bool = False,
    strict_model: bool = False,
    all_severities: bool = False,
    max_drc_age_s: Optional[float] = None,
    skip_p9: bool = False,
    skip_p13: bool = False,
    out_dir: Optional[pathlib.Path] = None,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    source_lock_path: pathlib.Path = DEFAULT_SOURCE_LOCK,
    local_drc_timeout_s: float = 90.0,
) -> Tuple[int, Dict[str, Any]]:
    """Verify routed PCB via hash-bound official KiCad DRC diff + Phase 9 + optional Phase 13 MODEL checks."""
    t0 = time.perf_counter()
    blocked_reasons: List[str] = []
    gate_fail_reasons: List[str] = []
    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}
    summaries: Dict[str, Any] = {}
    stage_timings: Dict[str, float] = {
        "verify_drc_ms": 0.0,
        "verify_p9_ms": 0.0,
        "verify_p13_ms": 0.0,
    }

    rp = pathlib.Path(routed_pcb).resolve()
    if not rp.is_file():
        blocked_reasons.append(f"missing_routed_pcb: {rp}")
        total_ms = (time.perf_counter() - t0) * 1000.0
        stage_timings["total_ms"] = total_ms
        return (
            RC_BLOCKED,
            build_run_manifest(
                command="verify",
                exit_code=RC_BLOCKED,
                reasons=blocked_reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms=stage_timings,
                summaries=summaries,
                status_domains={
                    "routing_legality": "BLOCKED",
                    "constraint_authority": "NOT_RUN",
                    "electrical_model": "NOT_RUN",
                    "integration_status": "BLOCKED",
                },
                kicad_happy_dir=kicad_happy_dir,
            ),
        )

    rp_sha = sha256_file(rp)
    inputs["routed_pcb"] = _file_record(rp, sha256=rp_sha)
    if expected_routed_pcb_sha256 and rp_sha.lower() != expected_routed_pcb_sha256.lower():
        blocked_reasons.append(
            f"routed_pcb_hash_mismatch: expected={expected_routed_pcb_sha256}, actual={rp_sha}"
        )

    rp_pro = rp.with_suffix(".kicad_pro")
    if rp_pro.is_file():
        rp_pro_sha = sha256_file(rp_pro)
        inputs["routed_pro"] = _file_record(rp_pro, sha256=rp_pro_sha)
        if expected_pro_sha256 and rp_pro_sha.lower() != expected_pro_sha256.lower():
            blocked_reasons.append(
                f"routed_pro_hash_mismatch: expected={expected_pro_sha256}, actual={rp_pro_sha}"
            )
    elif expected_pro_sha256:
        blocked_reasons.append(f"missing_routed_pro: expected_sha256={expected_pro_sha256}")

    rp_dru = rp.with_suffix(".kicad_dru")
    if rp_dru.is_file():
        rp_dru_sha = sha256_file(rp_dru)
        inputs["routed_dru"] = _file_record(rp_dru, sha256=rp_dru_sha)
        if expected_dru_sha256 and rp_dru_sha.lower() != expected_dru_sha256.lower():
            blocked_reasons.append(
                f"routed_dru_hash_mismatch: expected={expected_dru_sha256}, actual={rp_dru_sha}"
            )
    elif expected_dru_sha256:
        blocked_reasons.append(f"missing_routed_dru: expected_sha256={expected_dru_sha256}")

    up: Optional[pathlib.Path] = pathlib.Path(unrouted_pcb).resolve() if unrouted_pcb is not None else None
    up_sha: Optional[str] = None
    if up is not None:
        if not up.is_file():
            blocked_reasons.append(f"missing_unrouted_pcb: {up}")
        else:
            up_sha = sha256_file(up)
            inputs["unrouted_pcb"] = _file_record(up, sha256=up_sha)
            if expected_unrouted_pcb_sha256 and up_sha.lower() != expected_unrouted_pcb_sha256.lower():
                blocked_reasons.append(
                    f"unrouted_pcb_hash_mismatch: expected={expected_unrouted_pcb_sha256}, actual={up_sha}"
                )
            up_pro = up.with_suffix(".kicad_pro")
            if up_pro.is_file():
                inputs["unrouted_pro"] = _file_record(up_pro)
            up_dru = up.with_suffix(".kicad_dru")
            if up_dru.is_file():
                inputs["unrouted_dru"] = _file_record(up_dru)

    sch_p: Optional[pathlib.Path] = pathlib.Path(schematic_path).resolve() if schematic_path is not None else None
    if sch_p is not None:
        if not sch_p.is_file():
            blocked_reasons.append(f"missing_schematic: {sch_p}")
        else:
            inputs["schematic"] = _file_record(sch_p)

    # Optional constraints authority gate
    constraints_doc: Optional[Dict[str, Any]] = None
    cp_resolved: Optional[pathlib.Path] = None
    constraint_domain_status = "NOT_RUN"
    if constraints_path is not None:
        cp_resolved = pathlib.Path(constraints_path).resolve()
        if not cp_resolved.is_file():
            blocked_reasons.append(f"missing_constraints_json: {cp_resolved}")
            constraint_domain_status = "BLOCKED"
        else:
            try:
                from pcb.engine import p11_constraint_gen as p11

                constraints_doc = json.loads(cp_resolved.read_text(encoding="utf-8"))
                gate_eval = p11.evaluate_signoff_gate(constraints_doc, claim_scope=claim_scope)
                inputs["constraints_json"] = _file_record(cp_resolved)
                summaries["constraints"] = _summarize_constraints_doc(constraints_doc, gate_eval)
                if gate_eval["status"] != "READY" and (strict_constraints or claim_scope != "general"):
                    blocked_reasons.append(
                        f"missing_authority_signoff_blocked: scope={claim_scope}, "
                        f"blocking_unknowns={gate_eval['blocking_count']}"
                    )
                    constraint_domain_status = "BLOCKED"
                elif gate_eval["status"] == "READY":
                    constraint_domain_status = "PASS"
                else:
                    constraint_domain_status = "ADVISORY_UNKNOWN"
            except Exception as exc:
                blocked_reasons.append(f"invalid_constraints_json: {exc}")
                constraint_domain_status = "BLOCKED"

    # 1. Official KiCad DRC + frozen drc_individual_diff.py (strictly fail-closed, hash-bound)
    t_drc0 = time.perf_counter()
    b_drc_p = pathlib.Path(baseline_drc_json).resolve() if baseline_drc_json is not None else None
    a_drc_p = pathlib.Path(after_drc_json).resolve() if after_drc_json is not None else None
    drc_authority_mode = "external_drc_json"
    local_drc_failed = False
    local_drc_executions: Dict[str, Any] = {}
    effective_routed_pcb: pathlib.Path = rp
    provenance_verified = False

    if (b_drc_p is None or a_drc_p is None) and run_local_drc:
        if not shutil.which("kicad-cli"):
            blocked_reasons.append("missing_kicad_cli_for_local_drc")
            local_drc_failed = True
            drc_authority_mode = "LOCAL_KICAD_CLI_MISSING"
        elif up is None or not up.is_file():
            blocked_reasons.append("missing_unrouted_pcb_for_local_drc")
            local_drc_failed = True
            drc_authority_mode = "LOCAL_KICAD_CLI_MISSING_INPUT"
        else:
            drc_out_root = pathlib.Path(out_dir).resolve() if out_dir is not None else rp.parent
            run_id = f"drc_run_{uuid.uuid4().hex[:12]}"
            run_drc_dir = drc_out_root / run_id
            run_drc_dir.mkdir(parents=True, exist_ok=False)

            cand_b_drc = run_drc_dir / f"drc_baseline_{up.stem}.json"
            cand_a_drc = run_drc_dir / f"drc_after_{rp.stem}.json"
            refilled_b_pcb = run_drc_dir / f"{up.stem}_refilled.kicad_pcb"
            refilled_a_pcb = run_drc_dir / f"{rp.stem}_refilled.kicad_pcb"

            try:
                base_exec = _run_local_kicad_drc(
                    up,
                    cand_b_drc,
                    timeout_s=local_drc_timeout_s,
                    attempt_root=run_drc_dir,
                    refilled_pcb_out=refilled_b_pcb,
                    source_lock_path=source_lock_path,
                )
                local_drc_executions["baseline"] = base_exec
                after_exec = _run_local_kicad_drc(
                    rp,
                    cand_a_drc,
                    timeout_s=local_drc_timeout_s,
                    attempt_root=run_drc_dir,
                    refilled_pcb_out=refilled_a_pcb,
                    source_lock_path=source_lock_path,
                )
                local_drc_executions["after"] = after_exec

                prov_doc = build_drc_provenance_manifest(
                    run_id=run_id,
                    baseline_record=base_exec,
                    after_record=after_exec,
                    board_id=board_id,
                    source_lock_path=source_lock_path,
                    manifest_dir=run_drc_dir,
                )
                prov_path = run_drc_dir / "drc_provenance.json"
                atomic_write_text(prov_path, serialize_deterministic_json(prov_doc))

                b_drc_p = cand_b_drc
                a_drc_p = cand_a_drc
                drc_authority_mode = "local_kicad_cli"
                provenance_verified = True
                effective_routed_pcb = pathlib.Path(after_exec["refilled_pcb_path"]).resolve()

                outputs["baseline_drc_json"] = _file_record(b_drc_p)
                outputs["after_drc_json"] = _file_record(a_drc_p)
                outputs["refilled_unrouted_pcb"] = _file_record(pathlib.Path(base_exec["refilled_pcb_path"]))
                outputs["refilled_routed_pcb"] = _file_record(effective_routed_pcb)
                outputs["drc_provenance_manifest"] = _file_record(prov_path)
            except KiCadDrcExecutionError as exc:
                local_drc_failed = True
                drc_authority_mode = "LOCAL_KICAD_CLI_FAILED"
                if exc.record:
                    role_k = "after" if "baseline" in local_drc_executions else "baseline"
                    local_drc_executions[role_k] = exc.record
                blocked_reasons.append(f"local_kicad_drc_failed: {exc}")
                b_drc_p = None
                a_drc_p = None
            except Exception as exc:
                local_drc_failed = True
                drc_authority_mode = "LOCAL_KICAD_CLI_FAILED"
                blocked_reasons.append(f"local_kicad_drc_failed: {exc}")
                b_drc_p = None
                a_drc_p = None

    routing_legality_status = "BLOCKED"
    if b_drc_p is None or a_drc_p is None:
        if not local_drc_failed:
            blocked_reasons.append("missing_official_kicad_drc: baseline and after DRC JSONs required")
        summaries["drc_diff"] = {
            "authority_mode": drc_authority_mode if local_drc_failed else "MISSING",
            "schema_valid": False,
            "freshness_ok": False,
            "provenance_verified": False,
            "verdict": "BLOCKED",
            "local_drc_executions": local_drc_executions or None,
        }
    else:
        if not b_drc_p.is_file():
            blocked_reasons.append(f"missing_baseline_drc_json: {b_drc_p}")
        if not a_drc_p.is_file():
            blocked_reasons.append(f"missing_after_drc_json: {a_drc_p}")

        if b_drc_p.is_file() and a_drc_p.is_file():
            b_sha = sha256_file(b_drc_p)
            a_sha = sha256_file(a_drc_p)
            inputs["baseline_drc_json"] = _file_record(b_drc_p, sha256=b_sha)
            inputs["after_drc_json"] = _file_record(a_drc_p, sha256=a_sha)

            if expected_baseline_drc_sha256 and b_sha.lower() != expected_baseline_drc_sha256.lower():
                blocked_reasons.append(
                    f"baseline_drc_hash_mismatch: expected={expected_baseline_drc_sha256}, actual={b_sha}"
                )
            if expected_after_drc_sha256 and a_sha.lower() != expected_after_drc_sha256.lower():
                blocked_reasons.append(
                    f"after_drc_hash_mismatch: expected={expected_after_drc_sha256}, actual={a_sha}"
                )

            freshness_ok = True
            # Verify hash-bound provenance for external DRC JSONs (NEVER accept solely on filename + mtime!)
            if drc_authority_mode != "local_kicad_cli":
                if drc_provenance_manifest is not None:
                    prov_p = pathlib.Path(drc_provenance_manifest).resolve()
                    if not prov_p.is_file():
                        freshness_ok = False
                        blocked_reasons.append(f"missing_drc_provenance_manifest: {prov_p}")
                    else:
                        inputs["drc_provenance_manifest"] = _file_record(prov_p)
                        try:
                            prov_obj = json.loads(prov_p.read_text(encoding="utf-8"))
                        except Exception as exc:
                            prov_obj = None
                            freshness_ok = False
                            blocked_reasons.append(f"corrupt_drc_provenance_manifest: {exc}")
                        if prov_obj is not None:
                            p_ok, p_errs, ref_from_prov = validate_drc_provenance_manifest(
                                prov_obj,
                                routed_pcb=rp,
                                routed_pcb_sha=rp_sha,
                                unrouted_pcb=up,
                                unrouted_pcb_sha=up_sha,
                                baseline_drc_sha=b_sha,
                                after_drc_sha=a_sha,
                                source_lock_path=source_lock_path,
                                manifest_dir=prov_p.parent,
                                expected_board_id=board_id,
                            )
                            if p_ok:
                                provenance_verified = True
                                drc_authority_mode = "external_drc_provenance_verified"
                                if ref_from_prov is not None:
                                    effective_routed_pcb = ref_from_prov
                            else:
                                freshness_ok = False
                                blocked_reasons.extend(p_errs)
                else:
                    # G1-A: 2-hash bypass removed. External DRC JSON ALWAYS requires a complete,
                    # verified --drc-provenance-manifest; --expected-*-sha256 are pin assertions only.
                    freshness_ok = False
                    blocked_reasons.append(
                        "missing_drc_provenance_manifest: external DRC JSON requires a complete "
                        "--drc-provenance-manifest (2-hash bypass is disabled)"
                    )

            # Diagnostic/guard mtime staleness check (after DRC JSON must NOT predate routed PCB)
            rp_mtime = rp.stat().st_mtime
            a_mtime = a_drc_p.stat().st_mtime
            if drc_authority_mode != "local_kicad_cli":
                if a_mtime + 1e-6 < rp_mtime:
                    freshness_ok = False
                    blocked_reasons.append(
                        f"stale_drc_json: after_drc_json mtime ({a_mtime:.3f}) < routed_pcb mtime ({rp_mtime:.3f})"
                    )
                if max_drc_age_s is not None:
                    age_s = time.time() - a_mtime
                    if age_s > float(max_drc_age_s):
                        freshness_ok = False
                        blocked_reasons.append(
                            f"stale_drc_json_age: age={age_s:.1f}s > max_drc_age_s={float(max_drc_age_s):.1f}s"
                        )

            # Parse raw JSONs for embedded PCB SHA check + swapped baseline/after check
            raw_base_drc: Optional[Dict[str, Any]] = None
            raw_after_drc: Optional[Dict[str, Any]] = None
            try:
                raw_base_obj = json.loads(b_drc_p.read_text(encoding="utf-8"))
                if isinstance(raw_base_obj, dict):
                    raw_base_drc = raw_base_obj
            except Exception:
                pass
            try:
                raw_after_obj = json.loads(a_drc_p.read_text(encoding="utf-8"))
                if isinstance(raw_after_obj, dict):
                    raw_after_drc = raw_after_obj
                    embedded_sha = raw_after_drc.get("routed_pcb_sha256")
                    if isinstance(embedded_sha, str) and embedded_sha and embedded_sha.lower() != rp_sha.lower():
                        freshness_ok = False
                        blocked_reasons.append(
                            f"stale_drc_json_pcb_sha_mismatch: drc={embedded_sha}, routed_pcb={rp_sha}"
                        )
            except Exception:
                pass  # diff_drc_files below reports exact JSON parse error

            if raw_base_drc is not None and raw_after_drc is not None:
                swap_errs = _detect_swapped_baseline_after(
                    raw_base_drc,
                    raw_after_drc,
                    unrouted_pcb=up,
                    routed_pcb=rp,
                    base_drc_sha=b_sha,
                    after_drc_sha=a_sha,
                    unrouted_pcb_sha=up_sha,
                    routed_pcb_sha=rp_sha,
                )
                if swap_errs:
                    freshness_ok = False
                    blocked_reasons.extend(swap_errs)

            from drc_individual_diff import diff_drc_files

            sevs = None if all_severities else ("error",)
            diff_res = diff_drc_files(b_drc_p, a_drc_p, severities=sevs, expected_board_id=board_id)
            summaries["drc_diff"] = {
                "authority_mode": drc_authority_mode,
                "provenance_verified": provenance_verified,
                "kicad_version": diff_res.get("kicad_version"),
                "schema_valid": bool(diff_res.get("schema_valid")),
                "baseline_board_id": diff_res.get("baseline_board_id"),
                "after_board_id": diff_res.get("after_board_id"),
                "baseline_total": diff_res.get("baseline_total"),
                "after_total": diff_res.get("after_total"),
                "existing": diff_res.get("existing"),
                "resolved": diff_res.get("resolved"),
                "new_errors": diff_res.get("new"),
                "unconnected": diff_res.get("unconnected"),
                "all_severities_new": diff_res.get("all_severities_new"),
                "verdict": diff_res.get("verdict") if (provenance_verified and freshness_ok) else "BLOCKED",
                "raw_diff_verdict": diff_res.get("verdict"),
                "fail_reasons": diff_res.get("fail_reasons", []),
                "freshness_ok": freshness_ok,
                "baseline_drc_sha256": b_sha,
                "after_drc_sha256": a_sha,
                "refilled_routed_pcb": _rel_or_name(effective_routed_pcb),
                "refilled_routed_pcb_sha256": sha256_file(effective_routed_pcb),
                "local_drc_executions": local_drc_executions or None,
            }

            if not diff_res.get("schema_valid"):
                blocked_reasons.append(f"invalid_drc_json_schema: {diff_res.get('fail_reasons')}")
                routing_legality_status = "BLOCKED"
            else:
                f_reasons = diff_res.get("fail_reasons") or []
                is_board_mismatch = any(
                    r.startswith(("board_mismatch", "expected_board_mismatch", "coordinate_units_mismatch"))
                    for r in f_reasons
                )
                if is_board_mismatch:
                    blocked_reasons.extend(f_reasons)
                    routing_legality_status = "BLOCKED"
                elif not provenance_verified or not freshness_ok or blocked_reasons:
                    routing_legality_status = "BLOCKED"
                elif diff_res.get("verdict") != "PASS":
                    gate_fail_reasons.extend(f"drc_gate_fail: {r}" for r in f_reasons)
                    routing_legality_status = "GATE_FAIL"
                else:
                    routing_legality_status = "PASS"
        else:
            summaries["drc_diff"] = {
                "authority_mode": drc_authority_mode,
                "provenance_verified": False,
                "schema_valid": False,
                "freshness_ok": False,
                "verdict": "BLOCKED",
            }
            routing_legality_status = "BLOCKED"
    stage_timings["verify_drc_ms"] = (time.perf_counter() - t_drc0) * 1000.0

    # 2. Phase 9 kicad-happy adapter (MODEL / diagnostic, runs on exact refilled PCB bytes when available)
    effective_pcb_sha = sha256_file(effective_routed_pcb)
    model_summary: Dict[str, Any] = {
        "verification_tier": "MODEL_LUMPED_PROXY",
        "disclaimer": "Analytical/model proxy only; never physical SI/PI/EMI or fabrication sign-off.",
        "analyzed_routed_pcb": _file_record(effective_routed_pcb, sha256=effective_pcb_sha),
        "strict_model": bool(strict_model),
    }
    if not skip_p9:
        t_p9 = time.perf_counter()
        try:
            from pcb.engine import p9_kicad_happy_adapter as p9

            p9_rep = p9.analyze_design(
                pcb_path=effective_routed_pcb,
                schematic_path=sch_p if (sch_p is not None and sch_p.is_file()) else None,
                kicad_happy_dir=kicad_happy_dir,
            )
            p9_s = p9_rep.get("summary") or {}
            model_summary["p9_adapter"] = {
                "verification_tier": p9_rep.get("verification_tier"),
                "overall_status": p9_s.get("overall_status"),
                "deterministic_sha256": p9_rep.get("deterministic_sha256"),
                "finding_counts_by_severity": p9_s.get("finding_counts_by_severity"),
                "unknown_count": p9_s.get("unknown_count"),
                "rule_ids": p9_s.get("rule_ids"),
            }
            if p9_s.get("overall_status") == "BLOCKED":
                blocked_reasons.append("p9_adapter_blocked")
        except Exception as exc:
            model_summary["p9_adapter"] = {"error": str(exc), "overall_status": "BLOCKED"}
            blocked_reasons.append(f"p9_adapter_error: {exc}")
        stage_timings["verify_p9_ms"] = (time.perf_counter() - t_p9) * 1000.0

    # Load optional PDN rail_specs config (fail-closed if explicitly provided but missing/invalid)
    rail_specs_doc: Optional[Dict[str, Dict[str, Any]]] = None
    pdn_cfg_resolved: Optional[pathlib.Path] = None
    if pdn_config_path is not None:
        pdp = pathlib.Path(pdn_config_path).resolve()
        if not pdp.is_file():
            blocked_reasons.append(f"missing_pdn_config: {pdp}")
        else:
            pdn_cfg_resolved = pdp
            inputs["pdn_config"] = {"path": str(pdp), "sha256": sha256_file(pdp)}
            try:
                raw_pdn = json.loads(pdp.read_text(encoding="utf-8"))
                p13_mod = _try_import_p13()
                if p13_mod is not None and hasattr(p13_mod, "validate_pdn_config"):
                    validated_pdn = p13_mod.validate_pdn_config(raw_pdn)
                    rail_specs_doc = validated_pdn["rail_specs"]
                else:
                    if not isinstance(raw_pdn, dict):
                        raise ValueError("pdn_config JSON root must be an object")
                    rs_obj = raw_pdn.get("rail_specs", raw_pdn)
                    if not isinstance(rs_obj, dict) or not rs_obj:
                        raise ValueError("pdn_config must contain a non-empty rail_specs mapping")
                    rail_specs_doc = rs_obj
            except Exception as exc:
                blocked_reasons.append(f"invalid_pdn_config: {exc}")

    # 3. Optional Phase 13 electrical engine (`MODEL`-scoped SI/PI/SPICE on exact refilled PCB bytes)
    if not skip_p13:
        t_p13 = time.perf_counter()
        try:
            p13_res = _invoke_optional_p13(
                routed_pcb=effective_routed_pcb,
                schematic_path=sch_p if (sch_p is not None and sch_p.is_file()) else None,
                constraints_doc=constraints_doc,
                constraints_path=cp_resolved,
                rail_specs=rail_specs_doc,
                pdn_config_path=pdn_cfg_resolved if rail_specs_doc is not None else None,
                kicad_happy_dir=kicad_happy_dir,
            )
            model_summary["p13_electrical"] = p13_res
        except Exception as exc:
            model_summary["p13_electrical"] = {
                "available": True,
                "status": "BLOCKED",
                "error": str(exc),
                "verification_tier": "MODEL_LUMPED_PROXY",
            }
            blocked_reasons.append(f"p13_electrical_error: {exc}")
        stage_timings["verify_p13_ms"] = (time.perf_counter() - t_p13) * 1000.0

    electrical_domain_status, m_blocked, m_gate_fail = _evaluate_electrical_model_status(
        skip_p9=skip_p9,
        skip_p13=skip_p13,
        model_summary=model_summary,
        strict_model=strict_model,
    )
    blocked_reasons.extend(m_blocked)
    gate_fail_reasons.extend(m_gate_fail)
    summaries["model"] = model_summary

    if blocked_reasons:
        exit_code = RC_BLOCKED
        reasons = blocked_reasons + gate_fail_reasons
    elif gate_fail_reasons:
        exit_code = RC_GATE_FAIL
        reasons = gate_fail_reasons
    else:
        exit_code = RC_PASS
        reasons = []

    if exit_code == RC_BLOCKED:
        integration_status = "BLOCKED"
    elif exit_code == RC_GATE_FAIL:
        integration_status = "GATE_FAIL"
    elif routing_legality_status == "PASS" and electrical_domain_status == "PASS" and constraint_domain_status == "PASS":
        integration_status = "INTEGRATED_PASS"
    else:
        integration_status = "DRC_ONLY_PASS"

    status_domains = {
        "routing_legality": routing_legality_status,
        "constraint_authority": constraint_domain_status,
        "electrical_model": electrical_domain_status,
        "integration_status": integration_status,
    }

    stage_timings["total_ms"] = (time.perf_counter() - t0) * 1000.0
    manifest = build_run_manifest(
        command="verify",
        exit_code=exit_code,
        reasons=reasons,
        inputs=inputs,
        outputs=outputs,
        stage_timings_ms=stage_timings,
        summaries=summaries,
        status_domains=status_domains,
        kicad_happy_dir=kicad_happy_dir,
    )
    return exit_code, manifest


# =============================================================================
# Stage 6: Run (End-to-End Pipeline: preflight -> [constraints] -> route -> verify)
# =============================================================================


def _make_local_official_drc_validator(
    *,
    unrouted_pcb: pathlib.Path,
    board_id: Optional[str],
    attempt_root: pathlib.Path,
    source_lock_path: pathlib.Path,
) -> Callable[[pathlib.Path, pathlib.Path, float], Dict[str, Any]]:
    """Create a fail-closed official KiCad DRC validator callback for P10 candidate selection."""
    from drc_individual_diff import canonical_board_id, diff_drc_files

    baseline_state: Dict[str, Any] = {"drc_json": None, "exec_record": None, "error": None}
    attempt_root.mkdir(parents=True, exist_ok=True)
    sl_sha_cached = (
        sha256_file(pathlib.Path(source_lock_path).resolve())
        if source_lock_path is not None and pathlib.Path(source_lock_path).is_file()
        else None
    )

    def _validate(cand_pcb: pathlib.Path, _cand_pro: pathlib.Path, remaining_s: float) -> Dict[str, Any]:
        if remaining_s <= 0.5:
            return {"closed_pass": False, "status": "TIMEOUT", "new_errors": None, "unconnected": None, "reason": "deadline_exhausted"}
        t0 = time.monotonic()
        if baseline_state["drc_json"] is None and baseline_state["error"] is None:
            try:
                b_json = attempt_root / f"baseline_{unrouted_pcb.stem}_{uuid.uuid4().hex[:8]}.drc.json"
                base_exec = _run_local_kicad_drc(
                    unrouted_pcb,
                    b_json,
                    timeout_s=remaining_s,
                    attempt_root=attempt_root,
                    source_lock_path=source_lock_path,
                )
                baseline_state["drc_json"] = b_json
                baseline_state["exec_record"] = base_exec
            except Exception as exc:
                baseline_state["error"] = str(exc)
        if baseline_state["error"] is not None or baseline_state["drc_json"] is None:
            return {
                "closed_pass": False,
                "status": "BLOCKED",
                "new_errors": None,
                "unconnected": None,
                "reason": f"baseline_drc_failed: {baseline_state['error']}",
            }
        rem_after = remaining_s - (time.monotonic() - t0)
        if rem_after <= 0.5:
            return {"closed_pass": False, "status": "TIMEOUT", "new_errors": None, "unconnected": None, "reason": "deadline_exhausted"}
        try:
            a_json = attempt_root / f"cand_{cand_pcb.stem}_{uuid.uuid4().hex[:8]}.drc.json"
            exec_rec = _run_local_kicad_drc(
                cand_pcb,
                a_json,
                timeout_s=rem_after,
                attempt_root=attempt_root,
                source_lock_path=source_lock_path,
            )
            diff_res = diff_drc_files(
                baseline_state["drc_json"],
                a_json,
                severities=("error",),
                expected_board_id=board_id,
            )
            if not diff_res.get("schema_valid"):
                return {
                    "closed_pass": False,
                    "status": "BLOCKED",
                    "new_errors": None,
                    "unconnected": None,
                    "reason": f"invalid_drc_schema: {diff_res.get('fail_reasons')}",
                }
            new_e = int(diff_res.get("new", 0) or 0)
            unconn = int(diff_res.get("unconnected", 0) or 0)
            passed = (diff_res.get("verdict") == "PASS") and (new_e == 0) and (unconn == 0)
            base_rec = baseline_state.get("exec_record") or {}
            return {
                "schema_version": SCHEMA_VERSION,
                "board_id": board_id or canonical_board_id(cand_pcb.name),
                "source_lock_sha256": exec_rec.get("source_lock_sha256") or sl_sha_cached,
                "closed_pass": passed,
                "status": "PASS" if passed else "GATE_FAIL",
                "new_errors": new_e,
                "unconnected": unconn,
                "fail_reasons": diff_res.get("fail_reasons", []),
                "returncode": exec_rec.get("returncode"),
                "kicad_cli_version": exec_rec.get("kicad_cli_version"),
                "command": exec_rec.get("command"),
                "stderr_tail": exec_rec.get("stderr_tail", ""),
                "execution_log": exec_rec.get("execution_log", ""),
                "input_pcb_sha256": exec_rec.get("input_pcb_sha256"),
                "input_pro_sha256": exec_rec.get("input_pro_sha256"),
                "input_dru_sha256": exec_rec.get("input_dru_sha256"),
                "refilled_pcb_path": exec_rec.get("refilled_pcb_path"),
                "refilled_pcb_sha256": exec_rec.get("refilled_pcb_sha256"),
                "refilled_pro_sha256": exec_rec.get("refilled_pro_sha256"),
                "refilled_dru_sha256": exec_rec.get("refilled_dru_sha256"),
                "drc_json_path": str(a_json),
                "drc_json_sha256": exec_rec.get("drc_json_sha256"),
                "baseline_pcb_sha256": base_rec.get("input_pcb_sha256"),
                "baseline_drc_sha256": base_rec.get("drc_json_sha256"),
                "baseline_drc_json_path": str(baseline_state["drc_json"]),
                "exec_record": exec_rec,
            }
        except KiCadDrcExecutionError as exc:
            st = "TIMEOUT" if exc.record.get("timed_out") else "BLOCKED"
            return {"closed_pass": False, "status": st, "new_errors": None, "unconnected": None, "reason": str(exc)}
        except Exception as exc:
            return {"closed_pass": False, "status": "BLOCKED", "new_errors": None, "unconnected": None, "reason": str(exc)}

    return _validate


def run_pipeline(
    *,
    out_dir: pathlib.Path,
    board_id: Optional[str] = None,
    pcb_path: Optional[pathlib.Path] = None,
    pro_path: Optional[pathlib.Path] = None,
    schematic_path: Optional[pathlib.Path] = None,
    dru_path: Optional[pathlib.Path] = None,
    datasheet_cache_dir: Optional[pathlib.Path] = None,
    human_rules: Optional[pathlib.Path] = None,
    method: str = "adaptive_photon_none",
    seed: int = 42,
    wall_budget_s: float = 120.0,
    cpsat_time_limit_s: float = 10.0,
    baseline_drc_json: Optional[pathlib.Path] = None,
    after_drc_json: Optional[pathlib.Path] = None,
    drc_provenance_manifest: Optional[pathlib.Path] = None,
    run_local_drc: bool = False,
    claim_scope: str = "general",
    pdn_config_path: Optional[pathlib.Path] = None,
    strict_constraints: bool = False,
    strict_model: bool = False,
    source_lock_path: pathlib.Path = DEFAULT_SOURCE_LOCK,
    workspace_root: pathlib.Path = WORKSPACE_ROOT,
    kicad_happy_dir: pathlib.Path = DEFAULT_KICAD_HAPPY_DIR,
    strict_all_blobs: bool = False,
    allow_writable_refs: bool = False,
    skip_p9: bool = False,
    skip_p13: bool = False,
    local_drc_timeout_s: float = 90.0,
) -> Tuple[int, Dict[str, Any]]:
    """Execute end-to-end Phase 14 pipeline with non-overlapping stage timings and domain-separated verdicts."""
    t_all0 = time.perf_counter()
    wall_deadline = time.monotonic() + float(wall_budget_s)
    out_root = pathlib.Path(out_dir).resolve()
    out_root.mkdir(parents=True, exist_ok=True)

    inputs: Dict[str, Dict[str, Any]] = {}
    outputs: Dict[str, Dict[str, Any]] = {}
    summaries: Dict[str, Any] = {}
    stage_timings: Dict[str, float] = {}
    blocked_reasons: List[str] = []
    gate_fail_reasons: List[str] = []
    status_domains: Dict[str, str] = {
        "routing_legality": "NOT_RUN",
        "constraint_authority": "NOT_RUN",
        "electrical_model": "NOT_RUN",
        "integration_status": "BLOCKED",
    }

    def _finish(rc: int) -> Tuple[int, Dict[str, Any]]:
        stage_timings["total_ms"] = (time.perf_counter() - t_all0) * 1000.0
        reasons = (blocked_reasons + gate_fail_reasons) if rc == RC_BLOCKED else gate_fail_reasons
        if rc == RC_BLOCKED:
            status_domains["integration_status"] = "BLOCKED"
        elif rc == RC_GATE_FAIL:
            status_domains["integration_status"] = "GATE_FAIL"
        elif (
            status_domains["routing_legality"] == "PASS"
            and status_domains["electrical_model"] == "PASS"
            and status_domains["constraint_authority"] == "PASS"
        ):
            status_domains["integration_status"] = "INTEGRATED_PASS"
        else:
            status_domains["integration_status"] = "DRC_ONLY_PASS"
        return (
            rc,
            build_run_manifest(
                command="run",
                exit_code=rc,
                reasons=reasons,
                inputs=inputs,
                outputs=outputs,
                stage_timings_ms=stage_timings,
                summaries=summaries,
                status_domains=status_domains,
                kicad_happy_dir=kicad_happy_dir,
                workspace_root=workspace_root,
            ),
        )

    # 1. Preflight
    pre_rc, pre_m = run_preflight(
        source_lock_path=source_lock_path,
        workspace_root=workspace_root,
        kicad_happy_dir=kicad_happy_dir,
        strict_all_blobs=strict_all_blobs,
        allow_writable_refs=allow_writable_refs,
    )
    inputs.update(pre_m["inputs"])
    summaries.update(pre_m["summaries"])
    stage_timings["preflight_ms"] = pre_m["stage_timings_ms"].get("preflight_ms", 0.0)
    if pre_rc != RC_PASS:
        blocked_reasons.extend(pre_m["reasons"])
        return _finish(RC_BLOCKED)

    # 2. Optional Constraints (when schematic provided)
    constraints_out_path: Optional[pathlib.Path] = None
    if schematic_path is not None:
        constraints_out_path = out_root / "constraints.json"
        c_rc, c_m, _cdoc = run_constraints(
            schematic_path=schematic_path,
            pcb_path=pcb_path,
            pro_path=pro_path,
            dru_path=dru_path,
            datasheet_cache_dir=datasheet_cache_dir,
            human_rules=human_rules,
            kicad_happy_dir=kicad_happy_dir,
            claim_scope=claim_scope,
            strict=strict_constraints,
            output_path=constraints_out_path,
        )
        inputs.update(c_m["inputs"])
        outputs.update(c_m["outputs"])
        summaries.update(c_m["summaries"])
        stage_timings["constraints_ms"] = c_m["stage_timings_ms"].get("constraints_ms", 0.0)
        status_domains["constraint_authority"] = c_m["status_domains"]["constraint_authority"]
        if c_rc != RC_PASS:
            blocked_reasons.extend(c_m["reasons"])
            return _finish(RC_BLOCKED)

    # Resolve unrouted PCB for official DRC validator & verify stage
    from pcb.engine import p10_router as p10

    unrouted_pcb_for_v: Optional[pathlib.Path] = pathlib.Path(pcb_path).resolve() if pcb_path is not None else None
    if unrouted_pcb_for_v is None and board_id is not None:
        try:
            unrouted_pcb_for_v, _ = p10.resolve_board_inputs(board_id)
        except Exception:
            unrouted_pcb_for_v = None

    official_validator = None
    if run_local_drc and shutil.which("kicad-cli") and unrouted_pcb_for_v is not None and unrouted_pcb_for_v.is_file():
        cand_drc_dir = out_root / f"route_drc_attempts_{uuid.uuid4().hex[:10]}"
        official_validator = _make_local_official_drc_validator(
            unrouted_pcb=unrouted_pcb_for_v,
            board_id=board_id,
            attempt_root=cand_drc_dir,
            source_lock_path=source_lock_path,
        )

    # 3. Route (Phase 10 fixed-placement with HARD constraints + common monotonic deadline)
    r_rc, r_m, routed_pcb_out = run_route(
        out_dir=out_root,
        board_id=board_id,
        pcb_path=pcb_path,
        pro_path=pro_path,
        method=method,
        seed=seed,
        wall_budget_s=wall_budget_s,
        cpsat_time_limit_s=cpsat_time_limit_s,
        constraints_path=constraints_out_path,
        official_drc_validator=official_validator,
        wall_deadline=wall_deadline,
    )
    inputs.update(r_m["inputs"])
    outputs.update(r_m["outputs"])
    summaries.update(r_m["summaries"])
    stage_timings["route_ms"] = r_m["stage_timings_ms"].get("route_ms", 0.0)
    stage_timings["py_drc_ms"] = r_m["stage_timings_ms"].get("py_drc_ms", 0.0)
    stage_timings["fallback_ms"] = r_m["stage_timings_ms"].get("fallback_ms", 0.0)
    if r_rc == RC_BLOCKED or routed_pcb_out is None:
        status_domains["routing_legality"] = "BLOCKED"
        if r_m["status_domains"].get("constraint_authority") == "BLOCKED":
            status_domains["constraint_authority"] = "BLOCKED"
        blocked_reasons.extend(r_m["reasons"])
        return _finish(RC_BLOCKED)
    if r_rc == RC_GATE_FAIL:
        gate_fail_reasons.extend(r_m["reasons"])

    # 4. Verify (Official KiCad DRC + P9 + optional P13 MODEL on exact refilled PCB)
    rem_before_v = wall_deadline - time.monotonic()
    if run_local_drc and rem_before_v <= 0.5:
        status_domains["routing_legality"] = "BLOCKED"
        blocked_reasons.append(
            f"e2e_wall_budget_exhausted_before_verify: remaining={rem_before_v:.2f}s"
        )
        return _finish(RC_BLOCKED)
    rem_for_drc = max(0.5, min(float(local_drc_timeout_s), rem_before_v)) if rem_before_v > 0.5 else 0.5
    v_rc, v_m = run_verify(
        routed_pcb=routed_pcb_out,
        unrouted_pcb=unrouted_pcb_for_v,
        schematic_path=schematic_path,
        board_id=board_id,
        baseline_drc_json=baseline_drc_json,
        after_drc_json=after_drc_json,
        drc_provenance_manifest=drc_provenance_manifest,
        run_local_drc=run_local_drc,
        constraints_path=constraints_out_path,
        pdn_config_path=pdn_config_path,
        claim_scope=claim_scope,
        strict_constraints=strict_constraints,
        strict_model=strict_model,
        skip_p9=skip_p9,
        skip_p13=skip_p13,
        out_dir=out_root,
        kicad_happy_dir=kicad_happy_dir,
        source_lock_path=source_lock_path,
        local_drc_timeout_s=rem_for_drc,
    )
    inputs.update(v_m["inputs"])
    outputs.update(v_m["outputs"])
    summaries.update(v_m["summaries"])
    stage_timings["verify_drc_ms"] = v_m["stage_timings_ms"].get("verify_drc_ms", 0.0)
    stage_timings["verify_p9_ms"] = v_m["stage_timings_ms"].get("verify_p9_ms", 0.0)
    stage_timings["verify_p13_ms"] = v_m["stage_timings_ms"].get("verify_p13_ms", 0.0)

    v_dom = v_m.get("status_domains") or {}
    status_domains["routing_legality"] = v_dom.get("routing_legality", "BLOCKED")
    if v_dom.get("constraint_authority") and v_dom.get("constraint_authority") != "NOT_RUN":
        status_domains["constraint_authority"] = v_dom["constraint_authority"]
    status_domains["electrical_model"] = v_dom.get("electrical_model", "NOT_RUN")

    if v_rc == RC_BLOCKED:
        blocked_reasons.extend(v_m["reasons"])
    elif v_rc == RC_GATE_FAIL:
        gate_fail_reasons.extend(v_m["reasons"])

    # G6: Unified selected-attempt summary binding route attempt ID, PCB/refill/DRC hashes, and exact DRC counts
    r_sum = summaries.get("route") or {}
    d_sum = summaries.get("drc_diff") or {}
    summaries["selected_attempt"] = {
        "selected_attempt_id": r_sum.get("selected_attempt_id") or r_sum.get("selected_attempt"),
        "selected_mode": r_sum.get("selected_attempt") or method,
        "fallback_triggered": r_sum.get("fallback_triggered"),
        "routed_pcb_sha256": (outputs.get("routed_pcb") or {}).get("sha256"),
        "refilled_routed_pcb_sha256": d_sum.get("refilled_routed_pcb_sha256"),
        "after_drc_sha256": d_sum.get("after_drc_sha256"),
        "baseline_drc_sha256": d_sum.get("baseline_drc_sha256"),
        "new_errors": d_sum.get("new_errors"),
        "unconnected": d_sum.get("unconnected"),
        "routing_legality": status_domains["routing_legality"],
        "drc_authority_mode": d_sum.get("authority_mode"),
    }

    total_e2e_s = time.perf_counter() - t_all0
    if total_e2e_s > float(wall_budget_s):
        gate_fail_reasons.append(f"e2e_wall_budget_exceeded: {total_e2e_s:.2f}s > {wall_budget_s:.2f}s")

    if blocked_reasons:
        return _finish(RC_BLOCKED)
    if gate_fail_reasons:
        return _finish(RC_GATE_FAIL)
    return _finish(RC_PASS)


# =============================================================================
# Argparse CLI Construction & Entrypoint
# =============================================================================


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python3 -m pcb.engine.cli",
        description="Unified PCB Design Engine CLI (Phases 9-14). Exit codes: 0=PASS, 1=GATE_FAIL, 2=BLOCKED.",
    )
    sub = parser.add_subparsers(dest="subcommand", required=True)

    # --- preflight ---
    p_pre = sub.add_parser("preflight", help="Verify source-lock, read-only refs, pin, hygiene, and tools")
    p_pre.add_argument("--source-lock", default=str(DEFAULT_SOURCE_LOCK))
    p_pre.add_argument("--workspace-root", default=str(WORKSPACE_ROOT))
    p_pre.add_argument("--kicad-happy-dir", default=str(DEFAULT_KICAD_HAPPY_DIR))
    p_pre.add_argument("--scan-dir", default=str(LAB_ROOT / "pcb"))
    p_pre.add_argument("--restricted-patterns", default=None)
    p_pre.add_argument("--strict-all-blobs", action="store_true")
    p_pre.add_argument("--allow-writable-refs", action="store_true")
    p_pre.add_argument("--manifest", "-o", default=None)
    p_pre.add_argument("--compact", action="store_true")

    # --- constraints ---
    p_con = sub.add_parser("constraints", help="Phase 11 deterministic HARD/SOFT/UNKNOWN constraint compiler")
    p_con.add_argument("--schematic", required=True)
    p_con.add_argument("--pcb", default=None)
    p_con.add_argument("--pro", default=None)
    p_con.add_argument("--dru", default=None)
    p_con.add_argument("--datasheet-cache", default=None)
    p_con.add_argument("--human-rules", default=None)
    p_con.add_argument("--mcu-table", default=None)
    p_con.add_argument("--kicad-happy-dir", default=str(DEFAULT_KICAD_HAPPY_DIR))
    p_con.add_argument("--wave3-ref-dir", default=str(WAVE3_REF_DIR))
    p_con.add_argument(
        "--claim-scope",
        default="general",
        choices=("general", "high_speed", "ethernet", "layer_reduction", "impedance"),
    )
    p_con.add_argument("--strict", action="store_true", help="Return rc=2 if sign-off gate is BLOCKED")
    p_con.add_argument("--out-dir", default=None, help="Directory to write constraints.json and run_manifest.json")
    p_con.add_argument("--output", "-o", default=None, help="Explicit output path for constraints.json")
    p_con.add_argument("--manifest", default=None, help="Explicit output path for run_manifest.json")
    p_con.add_argument("--compact", action="store_true")

    # --- route ---
    p_rt = sub.add_parser("route", help="Phase 10 fixed-placement router")
    p_rt.add_argument("--board", default=None, help="Pinned board ID (e.g. sparkfun_lis3dh_micro)")
    p_rt.add_argument("--pcb", default=None, help="Explicit unrouted .kicad_pcb path")
    p_rt.add_argument("--pro", default=None, help="Explicit matching .kicad_pro path")
    p_rt.add_argument(
        "--method",
        default="adaptive_photon_none",
        choices=("none", "cold_sparse", "photon", "adaptive_photon_none", "adaptive_none_photon", "adaptive_auto"),
    )
    p_rt.add_argument("--seed", type=int, default=42)
    p_rt.add_argument("--out-dir", required=True, help="Output directory root")
    p_rt.add_argument("--wall-budget-s", type=float, default=120.0)
    p_rt.add_argument("--cpsat-time-limit-s", type=float, default=10.0)
    p_rt.add_argument("--expected-input-pcb-sha256", default=None)
    p_rt.add_argument("--expected-input-pro-sha256", default=None)
    p_rt.add_argument("--constraints", default=None)
    p_rt.add_argument("--manifest", default=None)
    p_rt.add_argument("--compact", action="store_true")

    # --- codesign ---
    p_cs = sub.add_parser("codesign", help="Phase 12 A-E co-design ablation (separate output namespace)")
    p_cs.add_argument("--out-dir", required=True, help="Separate co-design output root")
    p_cs.add_argument("--arms", default="all", help="Comma-separated arm IDs or 'all'")
    p_cs.add_argument("--seeds", default="7,42,73", help="Comma-separated seeds")
    p_cs.add_argument("--wall-budget-s", type=float, default=120.0)
    p_cs.add_argument("--cpsat-time-limit-s", type=float, default=10.0)
    p_cs.add_argument("--require-toolchain", action="store_true")
    p_cs.add_argument("--manifest", default=None)
    p_cs.add_argument("--compact", action="store_true")

    # --- verify ---
    p_ver = sub.add_parser("verify", help="Fail-closed official KiCad DRC diff + Phase 9 + optional Phase 13 MODEL")
    p_ver.add_argument("--routed-pcb", required=True)
    p_ver.add_argument("--unrouted-pcb", default=None)
    p_ver.add_argument("--schematic", default=None)
    p_ver.add_argument("--board", default=None)
    p_ver.add_argument("--baseline-drc-json", default=None)
    p_ver.add_argument("--after-drc-json", default=None)
    p_ver.add_argument("--drc-provenance-manifest", default=None)
    p_ver.add_argument("--run-local-drc", action="store_true")
    p_ver.add_argument("--expected-routed-pcb-sha256", default=None)
    p_ver.add_argument("--expected-unrouted-pcb-sha256", default=None)
    p_ver.add_argument("--expected-after-drc-sha256", default=None)
    p_ver.add_argument("--expected-baseline-drc-sha256", default=None)
    p_ver.add_argument("--expected-pro-sha256", default=None)
    p_ver.add_argument("--expected-dru-sha256", default=None)
    p_ver.add_argument("--constraints", default=None)
    p_ver.add_argument("--pdn-config", default=None)
    p_ver.add_argument(
        "--claim-scope",
        default="general",
        choices=("general", "high_speed", "ethernet", "layer_reduction", "impedance"),
    )
    p_ver.add_argument("--strict-constraints", action="store_true")
    p_ver.add_argument("--strict-model", action="store_true")
    p_ver.add_argument("--all-severities", action="store_true")
    p_ver.add_argument("--max-drc-age-s", type=float, default=None)
    p_ver.add_argument("--skip-p9", action="store_true")
    p_ver.add_argument("--skip-p13", action="store_true")
    p_ver.add_argument("--out-dir", default=None)
    p_ver.add_argument("--kicad-happy-dir", default=str(DEFAULT_KICAD_HAPPY_DIR))
    p_ver.add_argument("--source-lock", default=str(DEFAULT_SOURCE_LOCK))
    p_ver.add_argument("--local-drc-timeout-s", type=float, default=90.0)
    p_ver.add_argument("--manifest", "-o", default=None)
    p_ver.add_argument("--compact", action="store_true")

    # --- run ---
    p_run = sub.add_parser("run", help="End-to-end pipeline: preflight -> [constraints] -> route -> verify")
    p_run.add_argument("--board", default=None)
    p_run.add_argument("--pcb", default=None)
    p_run.add_argument("--pro", default=None)
    p_run.add_argument("--schematic", default=None)
    p_run.add_argument("--dru", default=None)
    p_run.add_argument("--datasheet-cache", default=None)
    p_run.add_argument("--human-rules", default=None)
    p_run.add_argument("--pdn-config", default=None)
    p_run.add_argument(
        "--method",
        default="adaptive_photon_none",
        choices=("none", "cold_sparse", "photon", "adaptive_photon_none", "adaptive_none_photon", "adaptive_auto"),
    )
    p_run.add_argument("--seed", type=int, default=42)
    p_run.add_argument("--out-dir", required=True)
    p_run.add_argument("--wall-budget-s", type=float, default=120.0)
    p_run.add_argument("--cpsat-time-limit-s", type=float, default=10.0)
    p_run.add_argument("--baseline-drc-json", default=None)
    p_run.add_argument("--after-drc-json", default=None)
    p_run.add_argument("--drc-provenance-manifest", default=None)
    p_run.add_argument("--run-local-drc", action="store_true")
    p_run.add_argument(
        "--claim-scope",
        default="general",
        choices=("general", "high_speed", "ethernet", "layer_reduction", "impedance"),
    )
    p_run.add_argument("--strict-constraints", action="store_true")
    p_run.add_argument("--strict-model", action="store_true")
    p_run.add_argument("--source-lock", default=str(DEFAULT_SOURCE_LOCK))
    p_run.add_argument("--workspace-root", default=str(WORKSPACE_ROOT))
    p_run.add_argument("--kicad-happy-dir", default=str(DEFAULT_KICAD_HAPPY_DIR))
    p_run.add_argument("--strict-all-blobs", action="store_true")
    p_run.add_argument("--allow-writable-refs", action="store_true")
    p_run.add_argument("--skip-p9", action="store_true")
    p_run.add_argument("--skip-p13", action="store_true")
    p_run.add_argument("--local-drc-timeout-s", type=float, default=90.0)
    p_run.add_argument("--manifest", default=None)
    p_run.add_argument("--compact", action="store_true")

    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    cmd = args.subcommand

    if cmd == "preflight":
        rc, manifest = run_preflight(
            source_lock_path=pathlib.Path(args.source_lock),
            workspace_root=pathlib.Path(args.workspace_root),
            kicad_happy_dir=pathlib.Path(args.kicad_happy_dir),
            scan_dir=pathlib.Path(args.scan_dir),
            strict_all_blobs=args.strict_all_blobs,
            allow_writable_refs=args.allow_writable_refs,
            restricted_patterns_file=pathlib.Path(args.restricted_patterns) if args.restricted_patterns else None,
        )
        mpath = pathlib.Path(args.manifest) if args.manifest else None
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    if cmd == "constraints":
        out_dir_p = pathlib.Path(args.out_dir) if args.out_dir else None
        out_json = (
            pathlib.Path(args.output)
            if args.output
            else (out_dir_p / "constraints.json" if out_dir_p is not None else None)
        )
        mpath = (
            pathlib.Path(args.manifest)
            if args.manifest
            else (out_dir_p / "run_manifest.json" if out_dir_p is not None else None)
        )
        rc, manifest, _doc = run_constraints(
            schematic_path=pathlib.Path(args.schematic),
            pcb_path=pathlib.Path(args.pcb) if args.pcb else None,
            pro_path=pathlib.Path(args.pro) if args.pro else None,
            dru_path=pathlib.Path(args.dru) if args.dru else None,
            datasheet_cache_dir=pathlib.Path(args.datasheet_cache) if args.datasheet_cache else None,
            human_rules=pathlib.Path(args.human_rules) if args.human_rules else None,
            mcu_tables=pathlib.Path(args.mcu_table) if args.mcu_table else None,
            kicad_happy_dir=pathlib.Path(args.kicad_happy_dir),
            wave3_ref_dir=pathlib.Path(args.wave3_ref_dir),
            claim_scope=args.claim_scope,
            strict=args.strict,
            output_path=out_json,
        )
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    if cmd == "route":
        out_dir_p = pathlib.Path(args.out_dir)
        mpath = pathlib.Path(args.manifest) if args.manifest else (out_dir_p / "run_manifest.json")
        rc, manifest, _rp = run_route(
            out_dir=out_dir_p,
            board_id=args.board,
            pcb_path=pathlib.Path(args.pcb) if args.pcb else None,
            pro_path=pathlib.Path(args.pro) if args.pro else None,
            method=args.method,
            seed=args.seed,
            wall_budget_s=args.wall_budget_s,
            cpsat_time_limit_s=args.cpsat_time_limit_s,
            expected_input_pcb_sha256=args.expected_input_pcb_sha256,
            expected_input_pro_sha256=args.expected_input_pro_sha256,
            constraints_path=pathlib.Path(args.constraints) if args.constraints else None,
        )
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    if cmd == "codesign":
        out_dir_p = pathlib.Path(args.out_dir)
        mpath = pathlib.Path(args.manifest) if args.manifest else (out_dir_p / "run_manifest.json")
        arm_list = None if args.arms.strip().lower() == "all" else [a.strip() for a in args.arms.split(",") if a.strip()]
        seed_list = [int(s.strip()) for s in args.seeds.split(",") if s.strip()]
        rc, manifest = run_codesign(
            out_dir=out_dir_p,
            arms=arm_list,
            seeds=seed_list,
            wall_budget_s=args.wall_budget_s,
            cpsat_time_limit_s=args.cpsat_time_limit_s,
            require_toolchain=args.require_toolchain,
        )
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    if cmd == "verify":
        out_dir_p = pathlib.Path(args.out_dir) if args.out_dir else None
        mpath = (
            pathlib.Path(args.manifest)
            if args.manifest
            else (out_dir_p / "run_manifest.json" if out_dir_p is not None else None)
        )
        rc, manifest = run_verify(
            routed_pcb=pathlib.Path(args.routed_pcb),
            unrouted_pcb=pathlib.Path(args.unrouted_pcb) if args.unrouted_pcb else None,
            schematic_path=pathlib.Path(args.schematic) if args.schematic else None,
            board_id=args.board,
            baseline_drc_json=pathlib.Path(args.baseline_drc_json) if args.baseline_drc_json else None,
            after_drc_json=pathlib.Path(args.after_drc_json) if args.after_drc_json else None,
            drc_provenance_manifest=pathlib.Path(args.drc_provenance_manifest) if args.drc_provenance_manifest else None,
            run_local_drc=args.run_local_drc,
            expected_routed_pcb_sha256=args.expected_routed_pcb_sha256,
            expected_unrouted_pcb_sha256=args.expected_unrouted_pcb_sha256,
            expected_after_drc_sha256=args.expected_after_drc_sha256,
            expected_baseline_drc_sha256=args.expected_baseline_drc_sha256,
            expected_pro_sha256=args.expected_pro_sha256,
            expected_dru_sha256=args.expected_dru_sha256,
            constraints_path=pathlib.Path(args.constraints) if args.constraints else None,
            pdn_config_path=pathlib.Path(args.pdn_config) if args.pdn_config else None,
            claim_scope=args.claim_scope,
            strict_constraints=args.strict_constraints,
            strict_model=args.strict_model,
            all_severities=args.all_severities,
            max_drc_age_s=args.max_drc_age_s,
            skip_p9=args.skip_p9,
            skip_p13=args.skip_p13,
            out_dir=out_dir_p,
            kicad_happy_dir=pathlib.Path(args.kicad_happy_dir),
            source_lock_path=pathlib.Path(args.source_lock),
            local_drc_timeout_s=args.local_drc_timeout_s,
        )
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    if cmd == "run":
        out_dir_p = pathlib.Path(args.out_dir)
        mpath = pathlib.Path(args.manifest) if args.manifest else (out_dir_p / "run_manifest.json")
        rc, manifest = run_pipeline(
            out_dir=out_dir_p,
            board_id=args.board,
            pcb_path=pathlib.Path(args.pcb) if args.pcb else None,
            pro_path=pathlib.Path(args.pro) if args.pro else None,
            schematic_path=pathlib.Path(args.schematic) if args.schematic else None,
            dru_path=pathlib.Path(args.dru) if args.dru else None,
            datasheet_cache_dir=pathlib.Path(args.datasheet_cache) if args.datasheet_cache else None,
            human_rules=pathlib.Path(args.human_rules) if args.human_rules else None,
            method=args.method,
            seed=args.seed,
            wall_budget_s=args.wall_budget_s,
            cpsat_time_limit_s=args.cpsat_time_limit_s,
            baseline_drc_json=pathlib.Path(args.baseline_drc_json) if args.baseline_drc_json else None,
            after_drc_json=pathlib.Path(args.after_drc_json) if args.after_drc_json else None,
            drc_provenance_manifest=pathlib.Path(args.drc_provenance_manifest) if args.drc_provenance_manifest else None,
            run_local_drc=args.run_local_drc,
            claim_scope=args.claim_scope,
            pdn_config_path=pathlib.Path(args.pdn_config) if args.pdn_config else None,
            strict_constraints=args.strict_constraints,
            strict_model=args.strict_model,
            source_lock_path=pathlib.Path(args.source_lock),
            workspace_root=pathlib.Path(args.workspace_root),
            kicad_happy_dir=pathlib.Path(args.kicad_happy_dir),
            strict_all_blobs=args.strict_all_blobs,
            allow_writable_refs=args.allow_writable_refs,
            skip_p9=args.skip_p9,
            skip_p13=args.skip_p13,
            local_drc_timeout_s=args.local_drc_timeout_s,
        )
        _emit_manifest(manifest, mpath, compact=args.compact)
        sys.stdout.write(serialize_deterministic_json(manifest, compact=args.compact))
        return rc

    return RC_BLOCKED


if __name__ == "__main__":
    sys.exit(main())
