#!/usr/bin/env bash
# The one gate command for agents and humans. Runs the whole suite in the
# FOREGROUND (a backgrounded run that gets killed leaves an agent waiting
# forever), then prints a fixed-format summary computed by the tested
# tools/golden.mojo instead of an ad-hoc grep, and compares against the
# golden output file section by file section.
#
#   scripts/agent_gate.sh                  gate: suite + summary + golden compare
#   scripts/agent_gate.sh --update-golden  gate, then record this run as golden
#   scripts/agent_gate.sh --selftest       test the gate's own tools first
#   scripts/agent_gate.sh --shard i/N | --merge DIR   (CI, below)
set -uo pipefail
cd "$(dirname "$0")/.." || exit 1
# One golden, recorded on linux x86-64 (ROADMAP 17.76, 2026-12-12): x86-64
# compares it bit for bit; any other OS / architecture (linux-aarch64,
# darwin-arm64: FMA contraction changes the last bits) compares it by
# tolerance with scripts/golden_tol.py, lines in tests/platform_lines.txt by
# text only. `--update-golden` records only on linux x86-64.
# LUDENS_GATE_PLATFORM names the platform of the logs when `--merge` runs on
# another one (CI joins the macOS shards on a Linux runner).
PLAT="${LUDENS_GATE_PLATFORM:-$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m)}"
GOLDEN=tests/golden/test_stdout.txt
LOG=build/agent_gate.log
mkdir -p build
golden_compare() {
  if [ "$PLAT" = "linux-x86_64" ]; then
    bash scripts/golden.sh compare "$GOLDEN" "$LOG"
  else
    bash scripts/golden.sh normalize "$LOG" > build/agent_gate.norm.txt || return 1
    python3 scripts/golden_tol.py compare "$GOLDEN" build/agent_gate.norm.txt
  fi
}

# A suite that ran out of time printed nothing: in parallel mode run_tests.sh
# prints the files' outputs after the last one. Say how far it got, so that a
# hang (few files running, long ago started) and a slow runner (many files not
# started) can be told apart (issue #417).
timeout_report() {
  local out="${1:-build/test_out}" f name
  local running=()
  [ -d "$out" ] || { echo "SUITE  no file had started"; return; }
  for f in "$out"/*.out; do
    [ -f "$f" ] || continue
    if [ ! -f "$f.rc" ]; then name="$(basename "$f" .out)"; running+=("$name"); fi
  done
  echo "SUITE  $(find "$out" -name '*.out.rc' | wc -l | tr -d ' ') of $(find tests -maxdepth 1 -name 'test_*.mojo' | wc -l | tr -d ' ') files finished; running when it stopped: ${running[*]:-none}"
  for name in "${running[@]+"${running[@]}"}"; do
    echo "SUITE  last lines of $name:"; tail -3 "$out/$name.out"
  done
  echo "SUITE  slowest files (ms):"
  cat "$out"/*.ms 2>/dev/null | sort -k2,2nr | head -15
}

if [ "${1:-}" = "--timeout-report" ]; then timeout_report "${2:-}"; exit 0; fi

if [ "${1:-}" = "--selftest" ]; then
  bash scripts/golden.sh selftest && bash scripts/arch.sh selftest && pixi run doclint -- --selftest \
    && pixi run orphans -- --selftest && pixi run perf -- selftest && pixi run symcov -- --selftest \
    && python3 scripts/gen_bindings.py --selftest && python3 scripts/flag_policy.py --selftest \
    && python3 scripts/shard_plan.py --selftest && python3 scripts/test_cache.py --selftest \
    && python3 scripts/golden_tol.py --selftest
  exit $?
fi

# CI splits the suite over N runners (.github/workflows/ci.yml, ROADMAP 17.81):
#   scripts/agent_gate.sh --shard i/N   build, then every N-th test file from i;
#                                       log in build/agent_gate.shard-i.log
#   scripts/agent_gate.sh --merge DIR   join DIR/*.log, check that every file
#                                       of the suite ran once, then summary
#                                       and golden compare as below
SUITE_TIERS="unit component integration system"
if [ "${1:-}" = "--shard" ]; then
  i="${2%/*}"
  SHARD_LOG="build/agent_gate.shard-$i.log"
  GATE_TIMEOUT="${GATE_TIMEOUT:-3600}"
  # shellcheck disable=SC2086  # SUITE_TIERS is a word list on purpose
  # The build's output goes to its own file: the shard logs are joined end to
  # end, so a line before the first `--- tests/... ---` header would land in
  # the previous shard's last section.
  BUILD_LOG="build/agent_gate.shard-$i.build.log"
  if ! bash scripts/build_engine.sh > "$BUILD_LOG" 2>&1; then
    tail -60 "$BUILD_LOG"; echo "SHARD  $2 build failed (log: $BUILD_LOG)"; exit 1
  fi
  timeout "$GATE_TIMEOUT" bash -c "LUDENS_TEST_SHARD='$2' bash scripts/run_tests.sh $SUITE_TIERS" > "$SHARD_LOG" 2>&1
  rc=$?
  # each file's wall time (run_tests.sh writes build/test_out/*.ms): CI keeps them
  # and balances the next run's shards by them (scripts/shard_plan.py)
  cat build/test_out/*.ms > "build/agent_gate.shard-$i.times" 2>/dev/null || true
  [ $rc -eq 124 ] && { echo "SHARD  TIMEOUT after $GATE_TIMEOUT s"; timeout_report; }
  echo "SHARD  $2 exit $rc, $(grep -c '^--- tests/' "$SHARD_LOG") files (log: $SHARD_LOG)"
  [ -f build/test_out/cache.txt ] && echo "SHARD  $(cat build/test_out/cache.txt)"
  [ $rc -ne 0 ] && tail -120 "$SHARD_LOG"
  exit $rc
fi
if [ "${1:-}" = "--merge" ]; then
  [ -d "${2:-}" ] || { echo "usage: agent_gate.sh --merge DIR" >&2; exit 2; }
  cat "$2"/*.log > "$LOG"
  # shellcheck disable=SC2086
  want="$(LUDENS_TEST_LIST=1 bash scripts/run_tests.sh $SUITE_TIERS | sort)"
  got="$(grep '^--- tests/.* ---$' "$LOG" | sed 's/^--- \(.*\) ---$/\1/' | sort)"
  if [ "$want" != "$got" ]; then
    echo "MERGE  the shard logs do not hold every suite file exactly once:"
    diff <(echo "$want") <(echo "$got") | head -40
    echo "GATE   FAIL  (log: $LOG)"; exit 1
  fi
  # CI: the next run's reusable outputs (ROADMAP 17.81): for every current key,
  # the output a shard stored now, else the one restored from the cache.
  if [ -n "${LUDENS_TEST_CACHE:-}" ]; then
    next="$LUDENS_TEST_CACHE.next"; mkdir -p "$next" "$LUDENS_TEST_CACHE"
    # shellcheck disable=SC2086
    LUDENS_TEST_KEYS=1 bash scripts/run_tests.sh $SUITE_TIERS | while read -r _ k; do
      [ "$k" = "-" ] && continue
      if [ -f "$2/test_cache_new/$k.out" ]; then cp "$2/test_cache_new/$k.out" "$next/"
      elif [ -f "$LUDENS_TEST_CACHE/$k.out" ]; then cp "$LUDENS_TEST_CACHE/$k.out" "$next/"; fi
    done
    rm -rf "$LUDENS_TEST_CACHE" && mv "$next" "$LUDENS_TEST_CACHE"
    echo "MERGE  $(find "$LUDENS_TEST_CACHE" -name '*.out' | wc -l) reusable outputs kept for the next run"
  fi
  echo "MERGE  $(echo "$got" | wc -l) files from $(find "$2" -maxdepth 1 -name "*.log" | wc -l) shard logs"
  bash scripts/golden.sh summary "$LOG"; srow=$?
  golden_compare; grow=$?
  if [ $srow -eq 0 ] && [ $grow -eq 0 ]; then
    echo "GATE   PASS  (log: $LOG)"; exit 0
  fi
  echo "GATE   FAIL  (log: $LOG)"; exit 1
fi

# Suite budget: ~1800 s was exceeded once the suite passed ~190 files (2026-10-12).
GATE_TIMEOUT="${GATE_TIMEOUT:-3600}"
timeout "$GATE_TIMEOUT" pixi run test > "$LOG" 2>&1
rc=$?
if [ $rc -eq 124 ]; then
  echo "SUITE  TIMEOUT after $GATE_TIMEOUT s (log: $LOG)"
  timeout_report
  # no golden compare: every file would be reported as missing
  echo "GATE   FAIL  (suite exit $rc; log: $LOG)"; exit 1
fi
bash scripts/golden.sh summary "$LOG"; srow=$?
if [ "${1:-}" = "--update-golden" ] && [ "$PLAT" != "linux-x86_64" ]; then
  echo "GOLDEN is recorded on linux x86-64 only ($PLAT compares it by tolerance)"; grow=1
elif [ "${1:-}" = "--update-golden" ] && [ $rc -eq 0 ] && [ $srow -eq 0 ]; then
  bash scripts/golden.sh normalize "$LOG" > "$GOLDEN"
  echo "GOLDEN updated ($(wc -l < "$GOLDEN") lines)"; grow=0
else
  golden_compare; grow=$?
fi
if [ $rc -eq 0 ] && [ $srow -eq 0 ] && [ $grow -eq 0 ]; then
  echo "GATE   PASS  (log: $LOG)"; exit 0
fi
echo "GATE   FAIL  (suite exit $rc; log: $LOG)"; exit 1
