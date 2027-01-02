#!/usr/bin/env python3
"""The code generation flags of every build whose numbers are compared or shipped: tests, the C-ABI library, the wheel.

    python3 scripts/target_flags.py            # e.g. `--target-cpu x86-64 --fp-mode contract=off`
    from target_flags import target_flags      # the same as a list, for `mojo run` and `mojo build`

`--fp-mode contract=off`: the compiler does not fuse `a * b + c` into one operation on its own, so x86-64, arm64 and wasm
round alike and give the same bits (ROADMAP 17.96). A fused multiply-add the code asks for (`std.math.fma`) stays one.
`--target-cpu`: the machines of one platform differ in CPU model, and a program compiled for the host may use what
another host lacks. x86-64 takes the baseline, linux-aarch64 `neoverse-n1` (ARMv8.2: the CI runners are N1 and N2);
osx-arm64 compiles for the host. LUDENS_TARGET_CPU overrides it.
"""

import os
import platform

FP_MODE = ["--fp-mode", "contract=off"]
CPU = {("Linux", "x86_64"): "x86-64", ("Linux", "aarch64"): "neoverse-n1"}


def target_cpu() -> str:
    """"" compiles for the host."""
    return os.environ.get("LUDENS_TARGET_CPU") or CPU.get((platform.system(), platform.machine()), "")


def target_flags(cpu: str | None = None) -> list[str]:
    cpu = target_cpu() if cpu is None else cpu
    return (["--target-cpu", cpu] if cpu else []) + FP_MODE


if __name__ == "__main__":
    print(*target_flags())
