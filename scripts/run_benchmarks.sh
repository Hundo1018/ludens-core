#!/usr/bin/env bash
# Run every benchmark program against the precompiled packages and assemble
# BENCHMARK_REPORT.md. Bench files are plain programs (no bench CLI on this
# toolchain), run with `mojo run -I build`.
#
# The report's PROSE lives in `scripts/benchmark_report.md.in`, not in this
# script. The template is copied through verbatim except for lines of the form
#
#     @bench benchmarks/bench_foo.mojo
#
# which are replaced by that program's stdout. Keeping the prose in a markdown
# file means it can be reviewed as markdown and edited without shell escaping;
# this script stays responsible only for running things.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT=BENCHMARK_REPORT.md
TEMPLATE=scripts/benchmark_report.md.in

# The bench_ga teardown crash was ROOT-CAUSED on 2026-07-13: bare width-3 SIMD
# lists (List[Vec3]) captured across separate closures in one program crashed
# the runtime at teardown (libAsyncRT). Width 3 was never a supported SIMD
# width; Vec3 is four lanes now and the wrapper that mitigated it is gone.
# The separate GPU hang (multiple DeviceContexts per process) was fixed the
# same day via shared-context drivers (*_run_ctx). This retry is now just a
# thin SAFETY NET against residual teardown flakiness, not a known-bug workaround.
# Every bench's output is cached in build/bench_out/<file>.md. With
# ONLY="bench_a.mojo bench_b.mojo" only those are run; the others come from
# the cache of an earlier full run (a missing cache entry is run anyway), so
# adding one bench section does not cost a full regeneration.
CACHE=build/bench_out
mkdir -p "$CACHE"
ONLY="${ONLY:-}"

run_bench() {
    local name
    name=$(basename "$1")
    if [ -n "$ONLY" ] && [[ " $ONLY " != *" $name "* ]] && [ -f "$CACHE/$name.md" ]; then
        cat "$CACHE/$name.md"
        return 0
    fi
    # stdout goes to a temp FILE, not the report pipe, so a crashed attempt
    # never leaves partial output in the report.
    # A `# bench-defines: -D NAME ...` line in the bench passes those defines
    # to `mojo run` (bench_trace.mojo needs -D LUDENS_TRACE: one compiled
    # binary only sees one value of a comptime switch).
    local defs=()
    local hdr
    hdr=$(grep -m1 '^# bench-defines:' "$1" || true)
    if [ -n "$hdr" ]; then
        read -r -a defs <<< "${hdr#\# bench-defines:}"
    fi
    local tmp
    tmp=$(mktemp)
    for _ in 1 2; do
        if mojo run -I build ${defs[@]+"${defs[@]}"} "$1" > "$tmp" 2>/dev/null; then
            cat "$tmp"
            cp "$tmp" "$CACHE/$name.md"
            rm -f "$tmp"
            return 0
        fi
        echo "(retrying $1 after a teardown crash)" >&2
    done
    rm -f "$tmp"
    echo "ERROR: $1 kept crashing" >&2
    return 1
}

# `@host` is replaced by a fingerprint of the machine that produced the
# numbers (CPU model, logical cores, accelerator device nodes). Without it a
# report regenerated on another host reads as if it came from the old one.
host_block() {
    local cpu accel
    cpu=$(grep -m1 "model name" /proc/cpuinfo | cut -d: -f2- | sed 's/^ *//')
    if ls /dev/nvidia* >/dev/null 2>&1; then accel="present"; else accel="none detected"; fi
    echo "Host: CPU \"$cpu\", $(nproc) logical cores, accelerator $accel (generated $(date -u +%Y-%m-%d) by scripts/run_benchmarks.sh). Absolute numbers and the parallel-scaling curves depend on these; rows from a host with a different fingerprint are not comparable."
    echo
}

render() {
    local line
    while IFS= read -r line || [ -n "$line" ]; do
        case "$line" in
            "@host") host_block ;;
            "@bench "*) run_bench "${line#@bench }" ;;
            *) printf '%s\n' "$line" ;;
        esac
    done < "$TEMPLATE"
}

render | tee "$OUT"

echo "benchmark: wrote $OUT"
