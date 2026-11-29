/* arm_math.h -- host shim for logue SDK units (amyx-dsp logue_unit adapter).
 *
 * The logue SDK's utils/cortexm.h includes CMSIS "arm_math.h" and aliases the Cortex-M
 * intrinsics. On the host (x86_64/aarch64 Linux) this file replaces CMSIS with portable C
 * implementations of the scalar and SIMD intrinsics cortexm.h names, plus the CMSIS-DSP
 * scalar types. Semantics follow the ARMv7E-M reference (saturating/halving/packed ops);
 * exclusive/barrier/system instructions are no-ops or plain loads/stores.
 * SPDX-License-Identifier: MIT */
#ifndef AMYX_LOGUE_ARM_MATH_SHIM_H
#define AMYX_LOGUE_ARM_MATH_SHIM_H
#include <stdint.h>
#include <math.h>

typedef int8_t q7_t;
typedef int16_t q15_t;
typedef int32_t q31_t;
typedef int64_t q63_t;
typedef float float32_t;
typedef double float64_t;
#ifndef PI
#define PI 3.14159265358979f
#endif

#define __SIMD32_TYPE int32_t
#define __SIMD32(addr) (*(__SIMD32_TYPE **)&(addr))

#define __ALWAYS_INLINE_SHIM static inline __attribute__((always_inline))

/* ---- system / barriers / exclusive access: host no-ops ---- */
#define __BKPT(v) ((void)0)
#define __CLREX() ((void)0)
#define __DMB() __sync_synchronize()
#define __DSB() __sync_synchronize()
#define __ISB() ((void)0)
#define __NOP() ((void)0)
#define __SEV() ((void)0)
#define __WFE() ((void)0)
#define __WFI() ((void)0)
#define __LDA(p) (*(volatile uint32_t *)(p))
#define __LDAB(p) (*(volatile uint8_t *)(p))
#define __LDAH(p) (*(volatile uint16_t *)(p))
#define __LDAEX(p) (*(volatile uint32_t *)(p))
#define __LDAEXB(p) (*(volatile uint8_t *)(p))
#define __LDAEXH(p) (*(volatile uint16_t *)(p))
#define __LDREXB(p) (*(volatile uint8_t *)(p))
#define __LDREXH(p) (*(volatile uint16_t *)(p))
#define __LDREXW(p) (*(volatile uint32_t *)(p))
#define __LDRBT(p) (*(volatile uint8_t *)(p))
#define __LDRHT(p) (*(volatile uint16_t *)(p))
#define __LDRT(p) (*(volatile uint32_t *)(p))
#define __STL(v, p) (*(volatile uint32_t *)(p) = (v))
#define __STLB(v, p) (*(volatile uint8_t *)(p) = (v))
#define __STLH(v, p) (*(volatile uint16_t *)(p) = (v))
#define __STLEX(v, p) ((*(volatile uint32_t *)(p) = (v)), 0)
#define __STLEXB(v, p) ((*(volatile uint8_t *)(p) = (v)), 0)
#define __STLEXH(v, p) ((*(volatile uint16_t *)(p) = (v)), 0)
#define __STREXB(v, p) ((*(volatile uint8_t *)(p) = (v)), 0)
#define __STREXH(v, p) ((*(volatile uint16_t *)(p) = (v)), 0)
#define __STREXW(v, p) ((*(volatile uint32_t *)(p) = (v)), 0)
#define __STRBT(v, p) (*(volatile uint8_t *)(p) = (v))
#define __STRHT(v, p) (*(volatile uint16_t *)(p) = (v))
#define __STRT(v, p) (*(volatile uint32_t *)(p) = (v))
#define __get_APSR() 0u

/* ---- scalar ---- */
__ALWAYS_INLINE_SHIM uint32_t __CLZ(uint32_t x) { return x ? (uint32_t)__builtin_clz(x) : 32u; }
__ALWAYS_INLINE_SHIM uint32_t __RBIT(uint32_t x)
{
    uint32_t r = 0;
    for (int i = 0; i < 32; i++) { r = (r << 1) | (x & 1u); x >>= 1; }
    return r;
}
__ALWAYS_INLINE_SHIM uint32_t __REV(uint32_t x) { return __builtin_bswap32(x); }
__ALWAYS_INLINE_SHIM uint32_t __REV16(uint32_t x) { return ((x & 0x00FF00FFu) << 8) | ((x & 0xFF00FF00u) >> 8); }
__ALWAYS_INLINE_SHIM int32_t __REVSH(int32_t x) { return (int16_t)(((x & 0xFF) << 8) | ((x >> 8) & 0xFF)); }
__ALWAYS_INLINE_SHIM uint32_t __ROR(uint32_t x, uint32_t n) { n &= 31u; return n ? (x >> n) | (x << (32u - n)) : x; }
__ALWAYS_INLINE_SHIM uint32_t __RRX(uint32_t x) { return x >> 1; }   /* carry assumed 0 */
__ALWAYS_INLINE_SHIM int32_t __SSAT(int32_t x, uint32_t bits)
{
    int32_t mx = (int32_t)((1u << (bits - 1)) - 1u), mn = -mx - 1;
    return x > mx ? mx : x < mn ? mn : x;
}
__ALWAYS_INLINE_SHIM uint32_t __USAT(int32_t x, uint32_t bits)
{
    int32_t mx = (int32_t)((1u << bits) - 1u);
    return (uint32_t)(x > mx ? mx : x < 0 ? 0 : x);
}
__ALWAYS_INLINE_SHIM int32_t __sat32(int64_t v) { return v > INT32_MAX ? INT32_MAX : v < INT32_MIN ? INT32_MIN : (int32_t)v; }
__ALWAYS_INLINE_SHIM int32_t __QADD(int32_t a, int32_t b) { return __sat32((int64_t)a + b); }
__ALWAYS_INLINE_SHIM int32_t __QSUB(int32_t a, int32_t b) { return __sat32((int64_t)a - b); }
__ALWAYS_INLINE_SHIM int32_t __SMMLA(int32_t a, int32_t b, int32_t acc) { return (int32_t)((((int64_t)acc << 32) + (int64_t)a * b) >> 32); }
__ALWAYS_INLINE_SHIM int32_t __SMMUL(int32_t a, int32_t b) { return (int32_t)(((int64_t)a * b) >> 32); }
__ALWAYS_INLINE_SHIM int32_t __SMMULR(int32_t a, int32_t b) { return (int32_t)((((int64_t)a * b) + 0x80000000LL) >> 32); }
__ALWAYS_INLINE_SHIM uint32_t __PKHBT(uint32_t a, uint32_t b, uint32_t sh) { return (a & 0xFFFFu) | ((b << sh) & 0xFFFF0000u); }
__ALWAYS_INLINE_SHIM uint32_t __PKHTB(uint32_t a, uint32_t b, uint32_t sh) { return (a & 0xFFFF0000u) | (((uint32_t)((int32_t)b >> sh)) & 0xFFFFu); }

/* ---- packed SIMD helpers: lanes of 8 or 16 bits ---- */
#define __LANE8(x, i) ((int32_t)(int8_t)((x) >> (8 * (i))))
#define __ULANE8(x, i) ((int32_t)(uint8_t)((x) >> (8 * (i))))
#define __LANE16(x, i) ((int32_t)(int16_t)((x) >> (16 * (i))))
#define __ULANE16(x, i) ((int32_t)(uint16_t)((x) >> (16 * (i))))
__ALWAYS_INLINE_SHIM int32_t __clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

#define __SIMD8_OP(NAME, LANE, EXPR)                                                    \
    __ALWAYS_INLINE_SHIM uint32_t NAME(uint32_t a, uint32_t b)                          \
    {                                                                                   \
        uint32_t r = 0;                                                                 \
        for (int i = 0; i < 4; i++) {                                                   \
            int32_t x = LANE(a, i), y = LANE(b, i);                                     \
            int32_t v = (EXPR);                                                         \
            r |= ((uint32_t)v & 0xFFu) << (8 * i);                                      \
        }                                                                               \
        return r;                                                                       \
    }
#define __SIMD16_OP(NAME, LANE, EXPR)                                                   \
    __ALWAYS_INLINE_SHIM uint32_t NAME(uint32_t a, uint32_t b)                          \
    {                                                                                   \
        uint32_t r = 0;                                                                 \
        for (int i = 0; i < 2; i++) {                                                   \
            int32_t x = LANE(a, i), y = LANE(b, i);                                     \
            int32_t v = (EXPR);                                                         \
            r |= ((uint32_t)v & 0xFFFFu) << (16 * i);                                   \
        }                                                                               \
        return r;                                                                       \
    }
__SIMD8_OP(__SADD8, __LANE8, x + y)
__SIMD8_OP(__QADD8, __LANE8, __clampi(x + y, -128, 127))
__SIMD8_OP(__SHADD8, __LANE8, (x + y) >> 1)
__SIMD8_OP(__UADD8, __ULANE8, x + y)
__SIMD8_OP(__UQADD8, __ULANE8, __clampi(x + y, 0, 255))
__SIMD8_OP(__UHADD8, __ULANE8, (x + y) >> 1)
__SIMD8_OP(__SSUB8, __LANE8, x - y)
__SIMD8_OP(__QSUB8, __LANE8, __clampi(x - y, -128, 127))
__SIMD8_OP(__SHSUB8, __LANE8, (x - y) >> 1)
__SIMD8_OP(__USUB8, __ULANE8, x - y)
__SIMD8_OP(__UQSUB8, __ULANE8, __clampi(x - y, 0, 255))
__SIMD8_OP(__UHSUB8, __ULANE8, (x - y) >> 1)
__SIMD16_OP(__SADD16, __LANE16, x + y)
__SIMD16_OP(__QADD16, __LANE16, __clampi(x + y, -32768, 32767))
__SIMD16_OP(__SHADD16, __LANE16, (x + y) >> 1)
__SIMD16_OP(__UADD16, __ULANE16, x + y)
__SIMD16_OP(__UQADD16, __ULANE16, __clampi(x + y, 0, 65535))
__SIMD16_OP(__UHADD16, __ULANE16, (x + y) >> 1)
__SIMD16_OP(__SSUB16, __LANE16, x - y)
__SIMD16_OP(__QSUB16, __LANE16, __clampi(x - y, -32768, 32767))
__SIMD16_OP(__SHSUB16, __LANE16, (x - y) >> 1)
__SIMD16_OP(__USUB16, __ULANE16, x - y)
__SIMD16_OP(__UQSUB16, __ULANE16, __clampi(x - y, 0, 65535))
__SIMD16_OP(__UHSUB16, __ULANE16, (x - y) >> 1)

/* exchange variants: lane0 = a0 op1 b1, lane1 = a1 op2 b0 */
#define __XOP16(NAME, LANE, E0, E1, LO, HI)                                             \
    __ALWAYS_INLINE_SHIM uint32_t NAME(uint32_t a, uint32_t b)                          \
    {                                                                                   \
        int32_t a0 = LANE(a, 0), a1 = LANE(a, 1), b0 = LANE(b, 0), b1 = LANE(b, 1);     \
        int32_t r0 = __clampi((E0), LO, HI), r1 = __clampi((E1), LO, HI);               \
        (void)a0; (void)a1; (void)b0; (void)b1;                                         \
        return ((uint32_t)r0 & 0xFFFFu) | (((uint32_t)r1 & 0xFFFFu) << 16);             \
    }
__XOP16(__SASX, __LANE16, a0 - b1, a1 + b0, INT32_MIN, INT32_MAX)
__XOP16(__QASX, __LANE16, a0 - b1, a1 + b0, -32768, 32767)
__XOP16(__SHASX, __LANE16, (a0 - b1) >> 1, (a1 + b0) >> 1, INT32_MIN, INT32_MAX)
__XOP16(__UASX, __ULANE16, a0 - b1, a1 + b0, INT32_MIN, INT32_MAX)
__XOP16(__UQASX, __ULANE16, a0 - b1, a1 + b0, 0, 65535)
__XOP16(__UHASX, __ULANE16, (a0 - b1) >> 1, (a1 + b0) >> 1, INT32_MIN, INT32_MAX)
__XOP16(__SSAX, __LANE16, a0 + b1, a1 - b0, INT32_MIN, INT32_MAX)
__XOP16(__QSAX, __LANE16, a0 + b1, a1 - b0, -32768, 32767)
__XOP16(__SHSAX, __LANE16, (a0 + b1) >> 1, (a1 - b0) >> 1, INT32_MIN, INT32_MAX)
__XOP16(__USAX, __ULANE16, a0 + b1, a1 - b0, INT32_MIN, INT32_MAX)
__XOP16(__UQSAX, __ULANE16, a0 + b1, a1 - b0, 0, 65535)
__XOP16(__UHSAX, __ULANE16, (a0 + b1) >> 1, (a1 - b0) >> 1, INT32_MIN, INT32_MAX)

__ALWAYS_INLINE_SHIM uint32_t __USAD8(uint32_t a, uint32_t b)
{
    uint32_t s = 0;
    for (int i = 0; i < 4; i++) {
        int32_t d = __ULANE8(a, i) - __ULANE8(b, i);
        s += (uint32_t)(d < 0 ? -d : d);
    }
    return s;
}
__ALWAYS_INLINE_SHIM uint32_t __USADA8(uint32_t a, uint32_t b, uint32_t c) { return __USAD8(a, b) + c; }
__ALWAYS_INLINE_SHIM uint32_t __SSAT16(int32_t x, uint32_t bits)
{
    int32_t mx = (int32_t)((1u << (bits - 1)) - 1u), mn = -mx - 1;
    return ((uint32_t)__clampi(__LANE16(x, 0), mn, mx) & 0xFFFFu) | ((uint32_t)__clampi(__LANE16(x, 1), mn, mx) << 16);
}
__ALWAYS_INLINE_SHIM uint32_t __USAT16(int32_t x, uint32_t bits)
{
    int32_t mx = (int32_t)((1u << bits) - 1u);
    return ((uint32_t)__clampi(__LANE16(x, 0), 0, mx) & 0xFFFFu) | ((uint32_t)__clampi(__LANE16(x, 1), 0, mx) << 16);
}
__ALWAYS_INLINE_SHIM uint32_t __SXTB16(uint32_t x) { return ((uint32_t)__LANE8(x, 0) & 0xFFFFu) | (((uint32_t)__LANE8(x, 2) & 0xFFFFu) << 16); }
__ALWAYS_INLINE_SHIM uint32_t __UXTB16(uint32_t x) { return (x & 0xFFu) | (x & 0xFF0000u); }
__ALWAYS_INLINE_SHIM uint32_t __SXTAB16(uint32_t a, uint32_t b) { return __SADD16(a, __SXTB16(b)); }
__ALWAYS_INLINE_SHIM uint32_t __UXTAB16(uint32_t a, uint32_t b) { return __UADD16(a, __UXTB16(b)); }
__ALWAYS_INLINE_SHIM uint32_t __SEL(uint32_t a, uint32_t b) { (void)b; return a; }   /* GE flags not modelled */

/* dual 16-bit multiply-accumulate */
__ALWAYS_INLINE_SHIM int32_t __SMUAD(uint32_t a, uint32_t b) { return __LANE16(a, 0) * __LANE16(b, 0) + __LANE16(a, 1) * __LANE16(b, 1); }
__ALWAYS_INLINE_SHIM int32_t __SMUADX(uint32_t a, uint32_t b) { return __LANE16(a, 0) * __LANE16(b, 1) + __LANE16(a, 1) * __LANE16(b, 0); }
__ALWAYS_INLINE_SHIM int32_t __SMUSD(uint32_t a, uint32_t b) { return __LANE16(a, 0) * __LANE16(b, 0) - __LANE16(a, 1) * __LANE16(b, 1); }
__ALWAYS_INLINE_SHIM int32_t __SMUSDX(uint32_t a, uint32_t b) { return __LANE16(a, 0) * __LANE16(b, 1) - __LANE16(a, 1) * __LANE16(b, 0); }
__ALWAYS_INLINE_SHIM int32_t __SMLAD(uint32_t a, uint32_t b, int32_t c) { return __SMUAD(a, b) + c; }
__ALWAYS_INLINE_SHIM int32_t __SMLADX(uint32_t a, uint32_t b, int32_t c) { return __SMUADX(a, b) + c; }
__ALWAYS_INLINE_SHIM int32_t __SMLSD(uint32_t a, uint32_t b, int32_t c) { return __SMUSD(a, b) + c; }
__ALWAYS_INLINE_SHIM int32_t __SMLSDX(uint32_t a, uint32_t b, int32_t c) { return __SMUSDX(a, b) + c; }
__ALWAYS_INLINE_SHIM int64_t __SMLALD(uint32_t a, uint32_t b, int64_t c) { return (int64_t)__SMUAD(a, b) + c; }
__ALWAYS_INLINE_SHIM int64_t __SMLALDX(uint32_t a, uint32_t b, int64_t c) { return (int64_t)__SMUADX(a, b) + c; }
__ALWAYS_INLINE_SHIM int64_t __SMLSLD(uint32_t a, uint32_t b, int64_t c) { return (int64_t)__SMUSD(a, b) + c; }
__ALWAYS_INLINE_SHIM int64_t __SMLSLDX(uint32_t a, uint32_t b, int64_t c) { return (int64_t)__SMUSDX(a, b) + c; }

#endif
