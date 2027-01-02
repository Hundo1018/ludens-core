"""Trigonometry that gives the same bits on every target (ROADMAP 17.89 / #75, 17.96).

`std.math`'s `sin` / `cos` call the platform's libm, and glibc, musl, Apple's and a browser's
`Math.sin` round differently, so a wasm module, a Linux build and a macOS build would drift apart.
This module is a line-by-line port of musl's `sinf` / `cosf` (`__sindf`, `__cosdf`, medium-size
`__rem_pio2f`) and `sin` / `cos` (`__sin`, `__cos`, medium-size `__rem_pio2`), with no libm call.
Compiled from the same source for native and wasm64 (no FMA contraction, `scripts/target_flags.py`),
all produce the same bits; `scripts/trig_parity.py` checks the port against musl's own object code.

The engine packages, tests, examples and tools import `sin`, `cos`, `acos` and `asin` from here, not from
`std.math` (`arch check` enforces it). `std.math` also calls libm for `acos` / `asin` of a Float64, so those two go
through its `atan2`; its other functions are written in Mojo and need nothing here.

Where musl switches to a multi-precision reduction (`__rem_pio2_large`) the port does not follow it:
- f32, |x| >= ~2^28 * pi/2: a float that large has an ulp above 2 pi, so the angle carries no
  information. It is reduced in double precision.
- f64, |x| >= 2^20 * pi/2: reduced with pi/2 in two doubles and `fma`, which is exact on every target.
Past 1e15 both return sin 0 / cos 1: deterministic, finite, and not musl's value there.
"""

from std.math import acos as _std_acos, asin as _std_asin, atan2, fma, sqrt

comptime _PIO2 = 1.5707963267948966  # 0x3FF921FB54442D18
comptime _S1PIO2 = 1.0 * _PIO2
comptime _S2PIO2 = 2.0 * _PIO2
comptime _S3PIO2 = 3.0 * _PIO2
comptime _S4PIO2 = 4.0 * _PIO2

# __sindf / __cosdf minimax coefficients: integer mantissa over a power of two, both exact in f64.
comptime _S1 = -Float64(0x15555554CBAC77) / 36028797018963968.0  # 2^55
comptime _S2 = Float64(0x111110896EFBB2) / 576460752303423488.0  # 2^59
comptime _S3 = -Float64(0x1A00F9E2CAE774) / 36893488147419103232.0  # 2^65
comptime _S4 = Float64(0x16CD878C3B46A7) / 2361183241434822606848.0  # 2^71
comptime _C0 = -Float64(0x1FFFFFFD0C5E81) / 18014398509481984.0  # 2^54
comptime _C1 = Float64(0x155553E1053A42) / 144115188075855872.0  # 2^57
comptime _C2 = -Float64(0x16C087E80F1E27) / 4611686018427387904.0  # 2^62
comptime _C3 = Float64(0x199342E0EE5069) / 295147905179352825856.0  # 2^68

# __rem_pio2f, medium size
comptime _TOINT = 6755399441055744.0  # 1.5 / DBL_EPSILON
comptime _PIO4 = 0.785398185253143310546875  # 0x1.921fb6p-1
comptime _INVPIO2 = 6.36619772367581382433e-01
comptime _PIO2_1 = 1.57079631090164184570e00
comptime _PIO2_1T = 1.58932547735281966916e-08
comptime _TWO_PI = 6.283185307179586
comptime _INV_TWO_PI = 0.15915494309189535


def _bits(x: Float32) -> UInt32:
    return UInt32(x.to_bits())


def _sindf(x: Float64) -> Float32:
    var z = x * x
    var w = z * z
    var r = _S3 + z * _S4
    var s = z * x
    return Float32((x + s * (_S1 + z * _S2)) + s * w * r)


def _cosdf(x: Float64) -> Float32:
    var z = x * x
    var w = z * z
    var r = _C2 + z * _C3
    return Float32(((1.0 + z * _C0) + w * _C1) + (w * z) * r)


def _rem_pio2f(x: Float32, mut y: Float64) -> Int:
    """(quadrant, remainder) for |x| < 2^28 * pi/2; the remainder lands in `y`."""
    var xd = Float64(x)
    var fq = xd * _INVPIO2 + _TOINT - _TOINT
    var n = Int(fq)
    y = xd - fq * _PIO2_1 - fq * _PIO2_1T
    if y < -_PIO4:
        n -= 1
        fq -= 1.0
        y = xd - fq * _PIO2_1 - fq * _PIO2_1T
    elif y > _PIO4:
        n += 1
        fq += 1.0
        y = xd - fq * _PIO2_1 - fq * _PIO2_1T
    return n


def _huge_arg(x: Float32) -> Float32:
    """|x| >= 2^28 * pi/2, finite: fold into [-pi, pi] in double precision (see the module doc)."""
    var xd = Float64(x)
    var a = xd if xd >= 0 else -xd
    if a >= 1e15:
        return 0.0
    var k = xd * _INV_TWO_PI + _TOINT - _TOINT
    return Float32(xd - k * _TWO_PI)


def sinf(x: Float32) -> Float32:
    var hx = _bits(x)
    var sign = (hx >> 31) != 0
    var ix = hx & 0x7FFFFFFF
    if ix <= 0x3F490FDA:  # |x| ~<= pi/4
        if ix < 0x39800000:  # |x| < 2**-12
            return x
        return _sindf(Float64(x))
    if ix <= 0x407B53D1:  # |x| ~<= 5*pi/4
        if ix <= 0x4016CBE3:  # |x| ~<= 3pi/4
            if sign:
                return -_cosdf(Float64(x) + _S1PIO2)
            return _cosdf(Float64(x) - _S1PIO2)
        return _sindf(-(Float64(x) + _S2PIO2) if sign else -(Float64(x) - _S2PIO2))
    if ix <= 0x40E231D5:  # |x| ~<= 9*pi/4
        if ix <= 0x40AFEDDF:  # |x| ~<= 7*pi/4
            if sign:
                return _cosdf(Float64(x) + _S3PIO2)
            return -_cosdf(Float64(x) - _S3PIO2)
        return _sindf(Float64(x) + _S4PIO2 if sign else Float64(x) - _S4PIO2)
    if ix >= 0x7F800000:  # Inf or NaN
        return x - x
    if ix >= 0x4DC90FDB:
        return sinf(_huge_arg(x))
    var y = Float64(0)
    var n = _rem_pio2f(x, y)
    var q = n & 3
    if q == 0:
        return _sindf(y)
    if q == 1:
        return _cosdf(y)
    if q == 2:
        return _sindf(-y)
    return -_cosdf(y)


def cosf(x: Float32) -> Float32:
    var hx = _bits(x)
    var sign = (hx >> 31) != 0
    var ix = hx & 0x7FFFFFFF
    if ix <= 0x3F490FDA:  # |x| ~<= pi/4
        if ix < 0x39800000:  # |x| < 2**-12
            return 1.0
        return _cosdf(Float64(x))
    if ix <= 0x407B53D1:  # |x| ~<= 5*pi/4
        if ix > 0x4016CBE3:  # |x| ~> 3*pi/4
            return -_cosdf(Float64(x) + _S2PIO2 if sign else Float64(x) - _S2PIO2)
        if sign:
            return _sindf(Float64(x) + _S1PIO2)
        return _sindf(_S1PIO2 - Float64(x))
    if ix <= 0x40E231D5:  # |x| ~<= 9*pi/4
        if ix > 0x40AFEDDF:  # |x| ~> 7*pi/4
            return _cosdf(Float64(x) + _S4PIO2 if sign else Float64(x) - _S4PIO2)
        if sign:
            return _sindf(-Float64(x) - _S3PIO2)
        return _sindf(Float64(x) - _S3PIO2)
    if ix >= 0x7F800000:  # Inf or NaN
        return x - x
    if ix >= 0x4DC90FDB:
        return cosf(_huge_arg(x))
    var y = Float64(0)
    var n = _rem_pio2f(x, y)
    var q = n & 3
    if q == 0:
        return _cosdf(y)
    if q == 1:
        return _sindf(-y)
    if q == 2:
        return -_cosdf(y)
    return _sindf(y)


# ------------------------------------------------------------------ Float64

# __sin / __cos minimax coefficients
comptime _DS1 = -1.66666666666666324348e-01
comptime _DS2 = 8.33333333332248946124e-03
comptime _DS3 = -1.98412698298579493134e-04
comptime _DS4 = 2.75573137070700676789e-06
comptime _DS5 = -2.50507602534068634195e-08
comptime _DS6 = 1.58969099521155010221e-10
comptime _DC1 = 4.16666666666666019037e-02
comptime _DC2 = -1.38888888888741095749e-03
comptime _DC3 = 2.48015872894767294178e-05
comptime _DC4 = -2.75573143513906633035e-07
comptime _DC5 = 2.08757232129817482790e-09
comptime _DC6 = -1.13596475577881948265e-11

# __rem_pio2: pi/2 in pieces of 33 bits, and what each leaves over
comptime _DPIO2_1 = 1.57079632673412561417e00
comptime _DPIO2_1T = 6.07710050650619224932e-11
comptime _DPIO2_2 = 6.07710050630396597660e-11
comptime _DPIO2_2T = 2.02226624879595063154e-21
comptime _DPIO2_3 = 2.02226624871116645580e-21
comptime _DPIO2_3T = 8.47842766036889956997e-32
comptime _DPIO4 = 0.78539816339744830962
comptime _DPIO2_LO = 6.123233995736766036e-17  # pi/2 - _PIO2


def _high(x: Float64) -> Int:
    """The upper 32 bits without the sign."""
    return Int(x.to_bits() >> 32) & 0x7FFFFFFF


def _sin_kernel(x: Float64, y: Float64) -> Float64:
    """sin(x + y) for |x| <= pi/4; `y` is the part of the angle that `x` has no bits for."""
    var z = x * x
    var w = z * z
    var r = _DS2 + z * (_DS3 + z * _DS4) + z * w * (_DS5 + z * _DS6)
    var v = z * x
    return x - ((z * (0.5 * y - v * r) - y) - v * _DS1)


def _cos_kernel(x: Float64, y: Float64) -> Float64:
    var z = x * x
    var w = z * z
    var r = z * (_DC1 + z * (_DC2 + z * _DC3)) + w * w * (_DC4 + z * (_DC5 + z * _DC6))
    var hz = 0.5 * z
    w = 1.0 - hz
    return w + (((1.0 - w) - hz) + (z * r - x * y))


def _rem_pio2(x: Float64, mut y: Float64, mut tail: Float64) -> Int:
    """Quadrant and remainder `y + tail` of a finite |x| > pi/4."""
    var ix = _high(x)
    # up to 9 pi / 4 and not next to a multiple of pi / 2, one subtraction is enough
    if ix <= 0x401C463B and (ix & 0xFFFFF) != 0x921FB and ix != 0x4012D97C:
        var k = 1.0 if ix <= 0x4002D97C else (2.0 if ix <= 0x400F6A7A else (3.0 if ix <= 0x4015FDBC else 4.0))
        if x < 0:
            k = -k
        var z = x - k * _DPIO2_1
        y = z - k * _DPIO2_1T
        tail = (z - y) - k * _DPIO2_1T
        return Int(k)
    if ix >= 0x413921FB:  # |x| >= 2^20 * pi/2
        if abs(x) >= 1e15:
            y = 0.0
            tail = 0.0
            return 0
        var k = x * _INVPIO2 + _TOINT - _TOINT
        var z = fma(-k, _PIO2, x)
        y = fma(-k, _DPIO2_LO, z)
        tail = fma(-k, _DPIO2_LO, z - y)
        return Int(k)
    var fq = x * _INVPIO2 + _TOINT - _TOINT
    var r = x - fq * _DPIO2_1
    var w = fq * _DPIO2_1T
    if abs(r - w) > _DPIO4:  # the quotient was rounded to the wrong side
        fq += 1.0 if r > w else -1.0
        r = x - fq * _DPIO2_1
        w = fq * _DPIO2_1T
    y = r - w
    if (ix >> 20) - (_high(y) >> 20) > 16:  # many leading bits cancelled: take more of pi/2
        var t = r
        w = fq * _DPIO2_2
        r = t - w
        w = fq * _DPIO2_2T - ((t - r) - w)
        y = r - w
        if (ix >> 20) - (_high(y) >> 20) > 49:
            t = r
            w = fq * _DPIO2_3
            r = t - w
            w = fq * _DPIO2_3T - ((t - r) - w)
            y = r - w
    tail = (r - y) - w
    return Int(fq)


def sind(x: Float64) -> Float64:
    var ix = _high(x)
    if ix <= 0x3FE921FB:  # |x| ~<= pi/4
        if ix < 0x3E500000:  # |x| < 2**-26
            return x
        var z = x * x
        var w = z * z
        var r = _DS2 + z * (_DS3 + z * _DS4) + z * w * (_DS5 + z * _DS6)
        return x + z * x * (_DS1 + z * r)
    if ix >= 0x7FF00000:  # Inf or NaN
        return x - x
    var y = Float64(0)
    var tail = Float64(0)
    var q = _rem_pio2(x, y, tail) & 3
    var v = _sin_kernel(y, tail) if q & 1 == 0 else _cos_kernel(y, tail)
    return v if q < 2 else -v


def cosd(x: Float64) -> Float64:
    var ix = _high(x)
    if ix <= 0x3FE921FB:  # |x| ~<= pi/4
        if ix < 0x3E46A09E:  # |x| < 2**-27 * sqrt(2)
            return 1.0
        return _cos_kernel(x, 0.0)
    if ix >= 0x7FF00000:  # Inf or NaN
        return x - x
    var y = Float64(0)
    var tail = Float64(0)
    var q = _rem_pio2(x, y, tail) & 3
    var v = _cos_kernel(y, tail) if q & 1 == 0 else _sin_kernel(y, tail)
    return v if q == 0 or q == 3 else -v


# ------------------------------------------------------------------ any width


def _each[
    dtype: DType, width: SIMDLength, //, f32: def(Float32) thin -> Float32, f64: def(Float64) thin -> Float64
](x: SIMD[dtype, width]) -> SIMD[dtype, width]:
    """`f32` or `f64` of each number; a narrower float goes through `f32`."""
    var r = SIMD[dtype, width]()
    comptime for i in range(width):
        comptime if dtype == DType.float64:
            r[i] = rebind[Scalar[dtype]](f64(rebind[Float64](x[i])))
        else:
            r[i] = f32(x[i].cast[DType.float32]()).cast[dtype]()
    return r


def sin[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point():
    return _each[sinf, sind](x)


def cos[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point():
    return _each[cosf, cosd](x)


def sincos[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> Tuple[SIMD[dtype, width], SIMD[dtype, width]] where dtype.is_floating_point():
    return (sin(x), cos(x))


def acos[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point():
    """Of a Float64 within 2 ulp of glibc's (200,236 arguments over [-1, 1])."""
    comptime if dtype == DType.float64:
        return atan2(sqrt((1 - x) * (1 + x)), x)
    else:
        return _std_acos(x)


def asin[dtype: DType, width: SIMDLength, //](x: SIMD[dtype, width]) -> SIMD[dtype, width] where dtype.is_floating_point():
    comptime if dtype == DType.float64:
        return atan2(x, sqrt((1 - x) * (1 + x)))
    else:
        return _std_asin(x)
