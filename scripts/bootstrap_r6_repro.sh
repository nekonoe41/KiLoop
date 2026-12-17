#!/usr/bin/env bash
set -euo pipefail

# One-command reproduction helper for KiLoop (Round 6 + Round 7).
# Usage:
#   bash scripts/bootstrap_r6_repro.sh [--clone-upstream] [--tier1] [--check]
#
# Tiers:
#   Tier-1 (zero private deps; runs anywhere with public kicad-happy-ref):
#     test_r6_p0_gates.py (9 tests) + test_p13_electrical_engine.py (11 tests) = 20 tests
#   Tier-2 (full suite; auto-enabled when sibling ../pcb-phase7-ref is present):
#     adds test_r6_g4_carrier.py, test_r6_g5_router.py, test_cli.py (+27 tests = 47 total)

CLONE_UPSTREAM=0
CHECK_ONLY=0
TIER1_ONLY=0
for arg in "$@"; do
  case "$arg" in
    --clone-upstream) CLONE_UPSTREAM=1 ;;
    --check) CHECK_ONLY=1 ;;
    --tier1) TIER1_ONLY=1 ;;
    -h|--help)
      echo "Usage: bash scripts/bootstrap_r6_repro.sh [--clone-upstream] [--tier1] [--check]"
      echo "  --clone-upstream  Clone pinned kicad-happy-ref if missing in parent dir"
      echo "  --tier1           Run only Tier-1 standalone P0+P13 suite (20 tests, no pcb-phase7-ref needed)"
      echo "  --check           Verify workspace layout and upstream pins only"
      exit 0
      ;;
    *)
      echo "Unknown argument: $arg" >&2
      exit 2
      ;;
  esac
done

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_PARENT="$(dirname "$REPO_ROOT")"
KH_DIR="$WS_PARENT/kicad-happy-ref"
P7_DIR="$WS_PARENT/pcb-phase7-ref"
KH_URL="https://github.com/aklofas/kicad-happy.git"
KH_PIN="6b9767e19979cdef91631573753b1547efdbeab9"

echo "[bootstrap] Repo root : $REPO_ROOT"
echo "[bootstrap] Workspace : $WS_PARENT"

if [ ! -d "$KH_DIR" ]; then
  if [ "$CLONE_UPSTREAM" -eq 1 ]; then
    echo "[bootstrap] Cloning kicad-happy-ref at pinned commit $KH_PIN ..."
    git clone "$KH_URL" "$KH_DIR"
    git -C "$KH_DIR" checkout "$KH_PIN"
  else
    echo "[ERROR] Missing sibling directory: $KH_DIR" >&2
    echo "        Run with --clone-upstream or clone $KH_URL at commit $KH_PIN" >&2
    exit 1
  fi
fi

ACTUAL_KH_PIN="$(git -C "$KH_DIR" rev-parse HEAD 2>/dev/null || true)"
if [ "$ACTUAL_KH_PIN" != "$KH_PIN" ]; then
  echo "[ERROR] kicad-happy-ref HEAD mismatch: got '$ACTUAL_KH_PIN', expected '$KH_PIN'" >&2
  exit 1
fi
echo "[OK] kicad-happy-ref verified at pinned commit $KH_PIN"

HAS_P7=0
if [ -d "$P7_DIR" ]; then
  HAS_P7=1
  echo "[OK] pcb-phase7-ref present (Tier-2 full carrier/router/CLI suite available)"
else
  echo "[INFO] pcb-phase7-ref not found (running Tier-1 standalone fail-closed electrical suite)"
fi

for required in \
  "$REPO_ROOT/pcb/engine/test_r6_p0_gates.py" \
  "$REPO_ROOT/pcb/engine/test_p13_electrical_engine.py"; do
  if [ ! -f "$required" ]; then
    echo "[ERROR] Missing engine test file: $required" >&2
    echo "        Ensure you are in the KiLoop repository root." >&2
    exit 1
  fi
done
echo "[OK] Tier-1 engine test files present"

if [ "$CHECK_ONLY" -eq 1 ]; then
  echo "[bootstrap] Preflight checks passed (--check)."
  exit 0
fi

cd "$REPO_ROOT"
echo "[bootstrap] Running Tier-1 Fail-Closed P0 + P13 suite (20 tests)..."
python3 -m unittest \
  pcb/engine/test_r6_p0_gates.py \
  pcb/engine/test_p13_electrical_engine.py -v

if [ "$TIER1_ONLY" -eq 0 ] && [ "$HAS_P7" -eq 1 ]; then
  echo "[bootstrap] Running Tier-2 Carrier + Router + CLI suite..."
  python3 -m unittest \
    pcb/engine/test_r6_g4_carrier.py \
    pcb/engine/test_r6_g5_router.py \
    pcb/engine/test_cli.py -v
fi

echo "[bootstrap] ALL REQUESTED REPRO SUITES PASSED."
