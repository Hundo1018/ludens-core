#!/usr/bin/env bash
# Run test files against the precompiled packages, optionally filtered by
# tier (docs/design/17.0b-test-tiers.md; docs/ARCHITECTURE.md S3). Each
# test's Suite.finish() exits non-zero on failure, so `set -e` stops the
# run at the first failing file.
#
# Usage: run_tests.sh [tier ...]
#   no args          -- every tests/test_*.mojo file, alphabetical
#   tier [tier ...]  -- only files declaring one of the given tiers, one
#                        tier at a time IN THE ORDER GIVEN (so
#                        `run_tests.sh unit component` runs every unit
#                        file, alphabetical, then every component file)
#
# Every file's header is validated up front -- regardless of which tiers
# this invocation will actually run -- so a file with no/invalid
# `# tier: <tier>` first line fails the run instead of silently vanishing
# from a filtered subset.
#
# `-D ASSERT=all` turns on std `debug_assert` (off by default -- see
# `diag/invariant.mojo`), so the suite runs with every invariant live: a real
# bug behind a `debug_assert` fails loudly here instead of silently passing
# in a build that never checks it.
#
# Every test compiles for one fixed CPU, `x86-64` (the baseline: no FMA; 17.89 / #75),
# unless LUDENS_TARGET_CPU says otherwise. The golden holds floats whose last
# digits depend on what the compiler targets: compiled for the host, an
# AVX-512 Xeon prints `Y-tree energy drift: 0.011868272829287659` where the
# machine that recorded the golden prints 0.011869547291799025. The CPU model
# matters, not just the ISA level: `x86-64-v3` and `haswell` still change
# test_mpm's last digits, `skylake` and `alderlake` reproduce every section.
# `skylake` runs on any AVX2 host (ROADMAP 17.81 cross-machine probe).
set -euo pipefail
cd "$(dirname "$0")/.."
# x86-64 pins x86-64 (above). linux-aarch64 pins neoverse-n1 (ARMv8.2): the
# GitHub arm runners are not all the same CPU model, and compiling for the
# host gave one runner 560 where the golden says 558 (test_predicates) and a
# different fft_ocean velocity. neoverse-n1 runs on N1 and N2 hosts alike.
# osx-arm64 still compiles for the host. Each platform keeps its own golden
# file (scripts/agent_gate.sh picks it per platform).
if [ -n "${LUDENS_TARGET_CPU:-}" ]; then
    TARGET_CPU="$LUDENS_TARGET_CPU"
elif [ "$(uname -m)" = "x86_64" ]; then
    TARGET_CPU=x86-64
elif [ "$(uname -s)-$(uname -m)" = "Linux-aarch64" ]; then
    TARGET_CPU=neoverse-n1
else
    TARGET_CPU=""
fi
TARGET_FLAGS=()
[ -n "$TARGET_CPU" ] && TARGET_FLAGS=(--target-cpu "$TARGET_CPU")
# LUDENS_TEST_FLAGS adds compiler flags. The weekly run on Mojo's development version (.github/workflows/mojo-dev.yml)
# turns warnings off with it: a new compiler's new warnings are in its build step, and here they would hide the output.
read -ra MORE_FLAGS <<< "${LUDENS_TEST_FLAGS:-}"
TARGET_FLAGS+=("${MORE_FLAGS[@]+"${MORE_FLAGS[@]}"}")

VALID_TIERS="unit component integration system stress"

is_valid_tier() {
    case " $VALID_TIERS " in
        *" $1 "*) return 0 ;;
        *) return 1 ;;
    esac
}

# The declared tier word from a file's first line (override annotation, if
# any, is ignored), or empty if there is no `# tier: ...` first line at all.
tier_of() {
    local first
    first=$(head -n1 "$1")
    if [[ "$first" != "# tier: "* ]]; then
        return
    fi
    local rest="${first#\# tier: }"
    local tier
    read -r tier _ <<< "$rest"
    printf '%s' "$tier"
}

for t in "$@"; do
    if ! is_valid_tier "$t"; then
        echo "usage: run_tests.sh [unit|component|integration|system|stress ...]" >&2
        exit 1
    fi
done

declare -A TIER_OF
for t in tests/test_*.mojo; do
    tier=$(tier_of "$t")
    if [ -z "$tier" ] || ! is_valid_tier "$tier"; then
        echo "FAIL: $t has no valid '# tier: <tier>' first line (got: '${tier:-<none>}')" >&2
        exit 1
    fi
    TIER_OF["$t"]="$tier"
done

run_one() {
    echo "--- $1 ---"
    mojo run "${TARGET_FLAGS[@]}" -D ASSERT=all -I build "$1"
}

# The files to run, in order.
FILES=()
if [ "$#" -eq 0 ]; then
    FILES=(tests/test_*.mojo)
else
    for want in "$@"; do
        for t in tests/test_*.mojo; do
            if [ "${TIER_OF[$t]}" = "$want" ]; then
                FILES+=("$t")
            fi
        done
    done
fi

# CI reuses outputs (ROADMAP 17.81; parallel mode only): with
# LUDENS_TEST_CACHE=<dir>, a file whose key (scripts/test_cache.py: toolchain,
# runner, flags, the test and every package it reaches) has <dir>/<key>.out is
# not run; that output is printed instead. With LUDENS_TEST_CACHE_NEW=<dir>,
# each file that ran and passed is stored there under its key.
declare -A KEY HIT
CACHED=()
if [ -n "${LUDENS_TEST_CACHE:-}${LUDENS_TEST_CACHE_NEW:-}${LUDENS_TEST_KEYS:-}" ]; then
    while read -r t k; do
        KEY["$t"]="$k"
    done < <(printf '%s\n' "${FILES[@]}" | python3 scripts/test_cache.py keys --flags "${TARGET_FLAGS[*]:-}")
    # LUDENS_TEST_KEYS=1 prints `<file> <key>` for the whole list and runs nothing
    if [ -n "${LUDENS_TEST_KEYS:-}" ]; then
        for t in "${FILES[@]}"; do
            echo "$t ${KEY[$t]}"
        done
        exit 0
    fi
    if [ -n "${LUDENS_TEST_CACHE:-}" ]; then
        for t in "${FILES[@]}"; do
            k="${KEY[$t]}"
            if [ "$k" != "-" ] && [ -f "$LUDENS_TEST_CACHE/$k.out" ]; then
                HIT["$t"]=1
                CACHED+=("$t")
            fi
        done
    fi
fi

# LUDENS_TEST_SHARD=i/N keeps shard i (1-based) of N of the list above, so N CI
# runners split one suite (.github/workflows/ci.yml); the
# outputs are joined and compared by `scripts/agent_gate.sh --merge`.
# LUDENS_TEST_LIST=1 prints the selected files and runs nothing.
if [ -n "${LUDENS_TEST_SHARD:-}" ]; then
    SHARD_I="${LUDENS_TEST_SHARD%/*}"
    SHARD_N="${LUDENS_TEST_SHARD#*/}"
    if ! [[ "$SHARD_I" =~ ^[0-9]+$ && "$SHARD_N" =~ ^[0-9]+$ ]] || [ "$SHARD_I" -lt 1 ] || [ "$SHARD_I" -gt "$SHARD_N" ]; then
        echo "LUDENS_TEST_SHARD must be i/N with 1 <= i <= N (got '$LUDENS_TEST_SHARD')" >&2
        exit 1
    fi
    # LUDENS_TEST_TIMES=<file> (`<test> <ms>` lines from an earlier run) balances
    # the shards by time (scripts/shard_plan.py); without it, every N-th file.
    SEL=()
    while IFS= read -r t; do
        SEL+=("$t")
    done < <(printf '%s\n' "${FILES[@]}" | python3 scripts/shard_plan.py --shard "$LUDENS_TEST_SHARD" --times "${LUDENS_TEST_TIMES:-}" \
        --cached <(printf '%s\n' "${CACHED[@]+"${CACHED[@]}"}"))
    FILES=("${SEL[@]+"${SEL[@]}"}")
fi
if [ -n "${LUDENS_TEST_LIST:-}" ]; then
    printf '%s\n' "${FILES[@]+"${FILES[@]}"}"
    exit 0
fi

# LUDENS_TEST_JOBS=N (default 1) runs N files at once. Each file's output
# goes to its own buffer and the buffers are printed in the order above, so
# stdout is byte-identical to the sequential run; the first failing file in
# that order stops the printout with its exit code, as `set -e` does below.
# With LUDENS_TEST_KEEP_GOING=1 the others are printed too, and the exit code
# is still the first failing file's.
# Most of a file's wall time is the `mojo run` compile, which is single-
# threaded, so N up to the core count cuts the suite time (17.81 CI budget).
# A file whose second line is `# run: alone` measures wall time (17.83):
# it runs after the parallel batch, one at a time, so the other jobs do
# not skew it (test_bench_ab failed once under 4 jobs plus a build).
JOBS="${LUDENS_TEST_JOBS:-1}"
if [ "$JOBS" -le 1 ]; then
    for t in "${FILES[@]}"; do
        run_one "$t"
    done
else
    OUT=build/test_out
    rm -rf "$OUT"
    mkdir -p "$OUT"
    export TARGET_FLAGS_STR="${TARGET_FLAGS[*]:-}"
    PAR=()
    ALONE=()
    reused=0
    for t in "${FILES[@]}"; do
        if [ -n "${HIT[$t]:-}" ]; then
            cp "$LUDENS_TEST_CACHE/${KEY[$t]}.out" "$OUT/$(basename "$t").out"
            echo 0 > "$OUT/$(basename "$t").out.rc"
            reused=$((reused + 1))
        elif [ "$(sed -n 2p "$t")" = "# run: alone" ]; then
            ALONE+=("$t")
        else
            PAR+=("$t")
        fi
    done
    # shellcheck disable=SC2016  # single quotes on purpose: this is the body `bash -c` runs per file
    ONE='f="$1"; o="$2/$(basename "$f").out"
        set +e
        echo "--- $f ---" > "$o"
        t0="${EPOCHREALTIME/[.,]/}"
        mojo run $TARGET_FLAGS_STR -D ASSERT=all -I build "$f" >> "$o" 2>&1
        echo $? > "$o.rc"
        t1="${EPOCHREALTIME/[.,]/}"
        [ -n "$t0" ] && echo "$f $(( (t1 - t0) / 1000 ))" > "$o.ms"
        exit 0'
    if [ "${#PAR[@]}" -gt 0 ]; then
        printf '%s\n' "${PAR[@]}" | xargs -P "$JOBS" -I{} bash -c "$ONE" _ {} "$OUT"
    fi
    for t in "${ALONE[@]}"; do
        bash -c "$ONE" _ "$t" "$OUT"
    done
    stored=0
    if [ -n "${LUDENS_TEST_CACHE_NEW:-}" ]; then
        mkdir -p "$LUDENS_TEST_CACHE_NEW"
        for t in "${PAR[@]}" "${ALONE[@]}"; do
            o="$OUT/$(basename "$t").out"
            if [ "${KEY[$t]:--}" != "-" ] && [ "$(cat "$o.rc")" = 0 ]; then
                cp "$o" "$LUDENS_TEST_CACHE_NEW/${KEY[$t]}.out"
                stored=$((stored + 1))
            fi
        done
    fi
    # not on stdout: the log is compared section by section
    echo "test cache: ${#FILES[@]} files, $reused reused, $stored stored" > "$OUT/cache.txt"
    first_bad=0
    for t in "${FILES[@]}"; do
        o="$OUT/$(basename "$t").out"
        cat "$o"
        rc=$(cat "$o.rc")
        [ "$rc" -ne 0 ] && [ "$first_bad" -eq 0 ] && first_bad="$rc"
        [ "$first_bad" -ne 0 ] && [ -z "${LUDENS_TEST_KEEP_GOING:-}" ] && break
    done
    [ "$first_bad" -ne 0 ] && exit "$first_bad"
fi
echo "all tests passed"
