"""What the machine the tests are built for does to the last bit of a number."""

from std.sys import CompilationTarget

# Whether a product and a sum may be rounded once instead of twice. `CompilationTarget.has_fma` asks for the x86 feature
# and says no on arm, where every CPU has the instruction and the compiler uses it.
comptime FUSED_PRODUCTS = CompilationTarget.has_fma() or not CompilationTarget.is_x86()
