// iqsim CUDA kernels (contracts §1, §2, §5.2–§5.6, §23).
//
// Every function here is a line-by-line port of the CPU reference in iqsim-core,
// iqsim-render and iqsim-receiver. The rules that make the two bit-identical:
//
// - Built with nvcc --fmad=false -ftz=false -prec-div=true -prec-sqrt=true and never
//   --use_fast_math (build.rs). Every float operation below is a separate IEEE
//   round-to-nearest-even operation, written in the CPU's source order. No __f*
//   intrinsics.
// - Wrapping 128-bit arithmetic uses explicit 64-bit primitives (__umul64hi, *, carry
//   compares) exactly as iqsim_core::wide.
// - Accumulation is i64 with an overflow check on every add. A thread owns a chunk of
//   output samples outright, so there are no atomics anywhere.
// - Float constants are given as bit patterns, so no literal is parsed differently
//   from Rust. The host checks every pattern against the Rust constant (tests).
//
// Struct layouts mirror the #[repr(C)] work-list types of iqsim-worklist; the static
// asserts and a host test pin them.

typedef unsigned long long u64;
typedef long long i64;
typedef unsigned int u32;
typedef int i32;

// ---------------------------------------------------------------------------------
// Work-list layout (iqsim-worklist, contracts §5.2)
// ---------------------------------------------------------------------------------

struct F2 {
    float x;
    float y;
};

struct D2 {
    double x;
    double y;
};

struct PolyRegisters {
    u64 words[8];  // D0.lo, D0.hi, D1.lo, D1.hi, D2.lo, D2.hi, D3.lo, D3.hi
};

struct AmplitudePoly {
    float c[4];
    float inv_len;
};

struct EmissionRef {
    u32 kind;
    u32 index;
};

struct PathSegment {
    PolyRegisters delay;
    PolyRegisters coord;
    PolyRegisters phase;
    u64 block;
    AmplitudePoly amplitude;
    u32 target;
    u32 coord_units;
    u32 coord_source;
    EmissionRef emission;
    u32 first;
    u32 len;
};

struct Pulse {
    i64 start;
    i64 fall_start;
    float amplitude;
    u32 rise_table;
    u32 fall_table;
    u32 pad;
};

struct PulseTrain {
    u32 first_pulse;
    u32 pulse_count;
};

struct CwEmission {
    float envelope[2];
};

struct ContinuousEmission {
    u32 window;
    u32 pad;
};

struct EdgeTableHeader {
    i64 u_lo;
    u32 first;
    u32 len;
    u32 log2_res;
    u32 pad;
    float plateau[2];
    float peak;
    u32 pad2;
};

struct SourceWindowHeader {
    u32 first;
    u32 len;
    u32 log2_up;
    u32 form;
    float peak;
    u32 pad2;
};

struct ChipWindow {
    double scale;
    u32 first_word;
    u32 chips;
    u32 newest;
    u32 branch;
    u32 kernel;
    u32 pad;
};

// A resident iqsim_core::chips::ChipTables, one per kernel of the work list.
struct ChipKernel {
    const D2* sums;  // [group][pattern][branch]
    u32 groups;
    u32 log2_up;
};

static_assert(sizeof(F2) == 8, "F2");
static_assert(sizeof(PolyRegisters) == 64, "PolyRegisters");
static_assert(sizeof(PathSegment) == 248, "PathSegment");
static_assert(sizeof(Pulse) == 32, "Pulse");
static_assert(sizeof(PulseTrain) == 8, "PulseTrain");
static_assert(sizeof(CwEmission) == 8, "CwEmission");
static_assert(sizeof(ContinuousEmission) == 8, "ContinuousEmission");
static_assert(sizeof(EdgeTableHeader) == 40, "EdgeTableHeader");
static_assert(sizeof(SourceWindowHeader) == 24, "SourceWindowHeader");
static_assert(sizeof(ChipWindow) == 32, "ChipWindow");
static_assert(sizeof(ChipKernel) == 16, "ChipKernel");

#define WINDOW_CHIPS 1u
#define CHIP_PATTERNS 128u

#define EMISSION_CW 1u
#define EMISSION_PULSE_TRAIN 2u
#define EMISSION_CONTINUOUS 3u
#define FARROW_BEFORE 2u

// Render error kinds (iqsim_render::RenderError), encoded per thread as
// (kind << 32) | k; 0 means no error.
#define ERR_CONTRIBUTION 1ull
#define ERR_OVERFLOW 2ull

// Finalizer error kinds.
#define FIN_NON_FINITE 1u
#define FIN_CLIP 2u

// ---------------------------------------------------------------------------------
// Constants (bit patterns of the Rust constants; checked by the host tests)
// ---------------------------------------------------------------------------------

// iqsim_core::SIN_TABLE, uploaded by the host from the Rust table.
__constant__ float SIN_TABLE[1024];
// iqsim_render::FARROW, uploaded by the host from the Rust table.
__constant__ float FARROW[6][6];

#define SIN_TABLE_BITS 10
#define TABLE_LEN 1024
#define QUARTER 256
#define REMAINDER_BITS 24

__device__ __forceinline__ float f32_bits(u32 b) { return __uint_as_float(b); }

// TWO_PI_F32 / 2^34 (exact power-of-two scaling of 6.2831855f32).
#define DELTA_SCALE_BITS 0x2fc90fdbu
// 1.0f32 / 6.0
#define INV6_BITS 0x3e2aaaabu
// 1 / 2^24
#define INV_2_24_BITS 0x33800000u

// ln constants (iqsim_core::log).
#define TWO_POW_23_BITS 0x4b000000u
#define SQRT2_BITS 0x3fb504f3u
#define LN2_HI_BITS 0x3f317000u
#define LN2_LO_BITS 0x3805fdf4u
#define R1_BITS 0x3f2aaaabu
#define R2_BITS 0x3ecccccdu
#define R3_BITS 0x3e924925u
#define R4_BITS 0x3e638e39u

// ---------------------------------------------------------------------------------
// 128-bit wrapping arithmetic (iqsim_core::wide)
// ---------------------------------------------------------------------------------

struct U128 {
    u64 hi;
    u64 lo;
};

__device__ __forceinline__ U128 u128(u64 hi, u64 lo) {
    U128 r;
    r.hi = hi;
    r.lo = lo;
    return r;
}

// add_with_carry / wrapping_add.
__device__ __forceinline__ U128 wadd(U128 a, U128 b) {
    u64 s = a.lo + b.lo;
    u64 c = (s < a.lo) ? 1ull : 0ull;
    u64 h = a.hi + b.hi;
    h = h + c;
    return u128(h, s);
}

// wrapping_mul_u64: lo = a.lo·m, hi = a.hi·m + mul_hi(a.lo, m).
__device__ __forceinline__ U128 wmul(U128 a, u64 m) {
    u64 lo = a.lo * m;
    u64 carry = __umul64hi(a.lo, m);
    u64 hi = a.hi * m + carry;
    return u128(hi, lo);
}

// iqsim_core::poly::binomials: C(k,1), C(k,2), C(k,3), every division exact.
__device__ __forceinline__ void binomials(u64 k, u64* c1, u64* c2, u64* c3) {
    *c1 = k;
    *c2 = (k < 2) ? 0ull : k * (k - 1) / 2;
    if (k < 3) {
        *c3 = 0;
    } else {
        u64 m = k - 2;
        if (m % 3 == 0) {
            *c3 = *c2 * (m / 3);
        } else {
            *c3 = (*c2 / 3) * m;
        }
    }
}

__device__ __forceinline__ U128 reg(const PolyRegisters& r, int j) {
    return u128(r.words[2 * j + 1], r.words[2 * j]);
}

// BlockPoly::jump.
__device__ __forceinline__ U128 poly_jump(const PolyRegisters& r, u64 k) {
    u64 c1, c2, c3;
    binomials(k, &c1, &c2, &c3);
    U128 p = reg(r, 0);
    p = wadd(p, wmul(reg(r, 1), c1));
    p = wadd(p, wmul(reg(r, 2), c2));
    p = wadd(p, wmul(reg(r, 3), c3));
    return p;
}

// PolyCursor: (p, Δ1, Δ2, D3) at k, then p += Δ1; Δ1 += Δ2; Δ2 += D3 per step.
struct Cursor {
    U128 p;
    U128 d1;
    U128 d2;
    U128 d3;
};

__device__ __forceinline__ Cursor poly_cursor(const PolyRegisters& r, u64 k) {
    Cursor c;
    c.p = poly_jump(r, k);
    u64 c1, c2, c3;
    binomials(k, &c1, &c2, &c3);
    U128 d1 = reg(r, 1), d2 = reg(r, 2), d3 = reg(r, 3);
    c.d1 = wadd(wadd(d1, wmul(d2, c1)), wmul(d3, c2));
    c.d2 = wadd(d2, wmul(d3, c1));
    c.d3 = d3;
    return c;
}

__device__ __forceinline__ void cursor_step(Cursor* c) {
    c->p = wadd(c->p, c->d1);
    c->d1 = wadd(c->d1, c->d2);
    c->d2 = wadd(c->d2, c->d3);
}

// ---------------------------------------------------------------------------------
// sin/cos (iqsim_core::trig::sincos)
// ---------------------------------------------------------------------------------

__device__ __forceinline__ void iq_sincos(u64 b, float* sin_out, float* cos_out) {
    u32 i = (u32)(b >> (64 - SIN_TABLE_BITS));
    u32 r = (u32)((b >> (64 - SIN_TABLE_BITS - REMAINDER_BITS)) & ((1ull << REMAINDER_BITS) - 1));
    float s = SIN_TABLE[i];
    float c = SIN_TABLE[(i + QUARTER) & (TABLE_LEN - 1)];

    float d = __uint2float_rn(r) * f32_bits(DELTA_SCALE_BITS);
    float d2 = d * d;
    float t = d2 * f32_bits(INV6_BITS);
    float d3_6 = d * t;
    float sd = d - d3_6;
    float h = d2 * 0.5f;

    float cs = c * sd;
    float sh = s * h;
    float sn = cs - sh;
    sn = s + sn;
    float ss = s * sd;
    float ch = c * h;
    float cn = ss + ch;
    cn = c - cn;
    *sin_out = sn;
    *cos_out = cn;
}

// ---------------------------------------------------------------------------------
// ln (iqsim_core::log::ln_positive), x > 0 and finite
// ---------------------------------------------------------------------------------

__device__ float iq_ln_positive(float x) {
    u32 bits = __float_as_uint(x);
    i32 e = 0;
    if (bits < 0x00800000u) {
        float y = x * f32_bits(TWO_POW_23_BITS);
        bits = __float_as_uint(y);
        e = -23;
    }
    e += ((i32)(bits >> 23)) - 127;
    u32 mbits = (bits & 0x007FFFFFu) | 0x3F800000u;
    if (mbits > SQRT2_BITS) {
        mbits -= 1u << 23;
        e += 1;
    }
    float m = __uint_as_float(mbits);

    float f = m - 1.0f;
    float den = 2.0f + f;
    float s = f / den;
    float z = s * s;
    float ff = f * f;
    float hfsq = 0.5f * ff;
    float r4z = f32_bits(R4_BITS) * z;
    float r = f32_bits(R3_BITS) + r4z;
    r = r * z;
    r = f32_bits(R2_BITS) + r;
    r = r * z;
    r = f32_bits(R1_BITS) + r;
    r = r * z;

    float ef = __int2float_rn(e);
    float hi = ef * f32_bits(LN2_HI_BITS);
    float lo = ef * f32_bits(LN2_LO_BITS);
    float t = hfsq + r;
    t = s * t;
    t = t + lo;
    t = hfsq - t;
    t = t - f;
    return hi - t;
}

// ---------------------------------------------------------------------------------
// Philox4x32-10 and Gaussian noise (iqsim_core::philox, iqsim_core::noise)
// ---------------------------------------------------------------------------------

#define PH_M0 0xD2511F53u
#define PH_M1 0xCD9E8D57u
#define PH_W0 0x9E3779B9u
#define PH_W1 0xBB67AE85u

__device__ __forceinline__ void philox_round(u32 c[4], u32 k0, u32 k1) {
    u32 hi0 = __umulhi(PH_M0, c[0]);
    u32 lo0 = PH_M0 * c[0];
    u32 hi1 = __umulhi(PH_M1, c[2]);
    u32 lo1 = PH_M1 * c[2];
    u32 n0 = hi1 ^ c[1] ^ k0;
    u32 n1 = lo1;
    u32 n2 = hi0 ^ c[3] ^ k1;
    u32 n3 = lo0;
    c[0] = n0;
    c[1] = n1;
    c[2] = n2;
    c[3] = n3;
}

__device__ __forceinline__ void philox4x32_10(u32 c[4], u32 k0, u32 k1) {
    philox_round(c, k0, k1);
    for (int r = 1; r < 10; r++) {
        k0 += PH_W0;
        k1 += PH_W1;
        philox_round(c, k0, k1);
    }
}

// noise::radius_uniform
__device__ __forceinline__ float radius_uniform(u64 x) {
    if (x == 0) {
        return __uint_as_float(62u << 23);
    }
    u32 lz = (u32)__clzll((i64)x);
    u32 m24 = (u32)((x << lz) >> 40);
    return __uint_as_float(((126u - lz) << 23) | (m24 & 0x007FFFFFu));
}

// NoiseStream::sample: counter (n, NOISE_SUB_INDEX = 0).
__device__ __forceinline__ F2 noise_sample(u32 k0, u32 k1, u64 n) {
    u32 c[4];
    c[0] = (u32)n;
    c[1] = (u32)(n >> 32);
    c[2] = 0;
    c[3] = 0;
    philox4x32_10(c, k0, k1);
    u64 x = ((u64)c[1] << 32) | (u64)c[0];
    float neg_ln = -iq_ln_positive(radius_uniform(x));
    float r = sqrtf(neg_ln);
    float s, co;
    iq_sincos(((u64)c[2]) << 32, &s, &co);
    F2 out;
    out.x = r * co;
    out.y = r * s;
    return out;
}

// ---------------------------------------------------------------------------------
// Float → integer (iqsim_core::f32_to_i64_ties_even)
// ---------------------------------------------------------------------------------

// Ties-to-even, then the range check [−2⁶³, 2⁶³); false for non-finite or out of range.
__device__ __forceinline__ bool f32_to_i64(float x, i64* out) {
    if (!isfinite(x)) {
        return false;
    }
    float r = rintf(x);
    if (r >= -9223372036854775808.0f && r < 9223372036854775808.0f) {
        *out = __float2ll_rn(r);
        return true;
    }
    return false;
}

// Checked i64 add: false on overflow (contracts §2: overflow is an error, never a wrap).
__device__ __forceinline__ bool checked_add(i64 a, i64 v, i64* out) {
    i64 s = (i64)((u64)a + (u64)v);
    if (((a ^ s) & (v ^ s)) < 0) {
        return false;
    }
    *out = s;
    return true;
}

// ---------------------------------------------------------------------------------
// Render kernel (iqsim_render::render_chunk)
// ---------------------------------------------------------------------------------

__device__ __forceinline__ float amplitude_eval(const AmplitudePoly& a, u64 k) {
    float x = __ull2float_rn(k) * a.inv_len;
    float t = a.c[3] * x;
    t = a.c[2] + t;
    t = t * x;
    t = a.c[1] + t;
    t = t * x;
    return a.c[0] + t;
}

__device__ __forceinline__ i64 saturating_sub(i64 a, i64 b) {
    i64 d = (i64)((u64)a - (u64)b);
    // Overflow iff a and b have different signs and the result's sign differs from a.
    if (((a ^ b) & (a ^ d)) < 0) {
        return (a < 0) ? (i64)0x8000000000000000ull : (i64)0x7FFFFFFFFFFFFFFFull;
    }
    return d;
}

// iqsim_render::edge_value
__device__ __forceinline__ F2 edge_value(const EdgeTableHeader* headers, const F2* points,
                                         u32 table, i64 u) {
    const EdgeTableHeader h = headers[table];
    i64 d = saturating_sub(u, h.u_lo);
    F2 out;
    if (d < 0) {
        out.x = 0.0f;
        out.y = 0.0f;
        return out;
    }
    u32 frac_bits = 32 - h.log2_res;
    u64 pos = (u64)(d >> frac_bits);
    if (pos >= (u64)h.len - 1) {
        out.x = h.plateau[0];
        out.y = h.plateau[1];
        return out;
    }
    u64 frac = ((u64)d) & ((1ull << frac_bits) - 1);
    float w;
    if (frac_bits > 24) {
        w = __ull2float_rn(frac >> (frac_bits - 24)) * f32_bits(INV_2_24_BITS);
    } else {
        float scale = 1.0f / __ull2float_rn(1ull << frac_bits);
        w = __ull2float_rn(frac) * scale;
    }
    u64 i = (u64)h.first + pos;
    F2 g0 = points[i];
    F2 g1 = points[i + 1];
    float dr = g1.x - g0.x;
    float di = g1.y - g0.y;
    float tr = dr * w;
    float ti = di * w;
    out.x = g0.x + tr;
    out.y = g0.y + ti;
    return out;
}

// EdgeTableArena::u_hi
__device__ __forceinline__ i64 table_u_hi(const EdgeTableHeader* headers, u32 table) {
    const EdgeTableHeader h = headers[table];
    return h.u_lo + (((i64)h.len - 1) << (32 - h.log2_res));
}

// Six consecutive points of a window of chips, from point `first` (contracts §5.6):
// iqsim_worklist::SourceWindowArena::chip_point for each. All six are summed together,
// group by group, because they read the same table row until the newest chip changes.
__device__ __forceinline__ void chip_points(const ChipWindow& w, const ChipKernel& kernel,
                                            const u32* words, u64 first, F2* out) {
    double x[6], y[6];
    for (int i = 0; i < 6; i++) {
        x[i] = 0.0;
        y[i] = 0.0;
    }
    u32 at = w.branch + (u32)first;
    u32 mask = (1u << kernel.log2_up) - 1u;
    for (u32 g = 0; g < kernel.groups; g++) {
        u32 chip = 0xFFFFFFFFu;
        const D2* row = 0;
        double sign = 1.0;
        for (u32 i = 0; i < 6; i++) {
            u32 c = (at + i) >> kernel.log2_up;
            if (c != chip) {
                chip = c;
                // Bit b of `signs` is the chip of the group's tap b.
                u32 bit = w.chips - 1u - (w.newest + c) + 8u * g;
                u32 shift = bit & 31u;
                const u32* word = words + w.first_word + (bit >> 5);
                u32 signs = word[0] >> shift;
                if (shift > 24u) {
                    signs |= word[1] << (32u - shift);
                }
                signs &= 255u;
                bool negate = signs >= CHIP_PATTERNS;
                u32 pattern = negate ? 255u - signs : signs;
                sign = negate ? -1.0 : 1.0;
                row = kernel.sums + ((u64)(g * CHIP_PATTERNS + pattern) << kernel.log2_up);
            }
            D2 t = row[(at + i) & mask];
            double tx = sign * t.x;
            double ty = sign * t.y;
            x[i] = x[i] + tx;
            y[i] = y[i] + ty;
        }
    }
    for (int i = 0; i < 6; i++) {
        double sx = x[i] * w.scale;
        double sy = y[i] * w.scale;
        out[i].x = (float)sx;
        out[i].y = (float)sy;
    }
}

// iqsim_render::farrow_value
__device__ __forceinline__ F2 farrow_value(const SourceWindowHeader* headers, const F2* samples,
                                           const ChipWindow* chips, const u32* chip_words,
                                           const ChipKernel* kernels, u32 window, i64 w) {
    const SourceWindowHeader h = headers[window];
    i64 u = (i64)((u64)w << h.log2_up);
    u64 m = (u64)(u >> 32);
    float mu = __ull2float_rn((((u64)u) & 0xFFFFFFFFull) >> 8) * f32_bits(INV_2_24_BITS);
    u64 base = m - FARROW_BEFORE;
    F2 z[6];
    if (h.form == WINDOW_CHIPS) {
        const ChipWindow& c = chips[h.first];
        chip_points(c, kernels[c.kernel], chip_words, base, z);
    } else {
        for (int i = 0; i < 6; i++) {
            z[i] = samples[(u64)h.first + base + (u64)i];
        }
    }
    F2 out;
    for (int part = 0; part < 2; part++) {
        float c[6];
        c[0] = 0.0f;
        for (int j = 1; j < 6; j++) {
            float zi = part == 0 ? z[0].x : z[0].y;
            float acc = FARROW[j][0] * zi;
            for (int i = 1; i < 6; i++) {
                float zv = part == 0 ? z[i].x : z[i].y;
                float p = FARROW[j][i] * zv;
                acc = acc + p;
            }
            c[j] = acc;
        }
        float y = c[5];
        for (int j = 4; j >= 1; j--) {
            float t = mu * y;
            y = c[j] + t;
        }
        float z2 = part == 0 ? z[2].x : z[2].y;
        float t = mu * y;
        float o = z2 + t;
        if (part == 0) {
            out.x = o;
        } else {
            out.y = o;
        }
    }
    return out;
}

__device__ __forceinline__ void pulse_extent(const EdgeTableHeader* headers, const Pulse& p,
                                             i64* on, i64* off) {
    i64 a = p.start + headers[p.rise_table].u_lo;
    i64 b = p.fall_start + headers[p.fall_table].u_lo;
    *on = a < b ? a : b;
    i64 c = p.start + table_u_hi(headers, p.rise_table);
    i64 d = p.fall_start + table_u_hi(headers, p.fall_table);
    *off = c > d ? c : d;
}

// Each thread owns the block samples [tid·chunk, min((tid + 1)·chunk, len)): it zeroes
// them, adds every path segment's contributions in path order with checked i64 adds,
// and records its first error. Per segment it jumps the coordinate and phase
// polynomials once to where the chunk enters the segment and then steps, as the CPU
// kernel does; jump and step agree bit for bit, and every other quantity depends only
// on k and w, so the output does not depend on the chunk length. A pulse train keeps
// only the pulses whose extent meets the chunk's coordinate range, the CPU filter
// (a pulse outside its extent contributes exact zeros, so the filter never changes
// a finite sum).
extern "C" __global__ void iq_render(const PathSegment* __restrict__ paths, u32 npaths,
                                     const CwEmission* __restrict__ cw,
                                     const PulseTrain* __restrict__ trains,
                                     const Pulse* __restrict__ pulses,
                                     const ContinuousEmission* __restrict__ continuous,
                                     const EdgeTableHeader* __restrict__ theaders,
                                     const F2* __restrict__ tpoints,
                                     const SourceWindowHeader* __restrict__ wheaders,
                                     const F2* __restrict__ wsamples,
                                     const ChipWindow* __restrict__ chips,
                                     const u32* __restrict__ chip_words,
                                     const ChipKernel* __restrict__ kernels, u64 len, u64 chunk,
                                     float lsb_per_volt, u32 accumulate,
                                     i64* __restrict__ acc, u64* __restrict__ err) {
    u64 tid = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    // Threads past the last chunk leave before any multiplication: tid·chunk could
    // wrap for a huge chunk length (review fix). chunk ≥ 1 (host).
    u64 nthreads = len / chunk + (len % chunk != 0 ? 1 : 0);
    if (tid >= nthreads) {
        return;
    }
    u64 k0 = tid * chunk;
    // k0 < len here, so k0 + min(chunk, len − k0) cannot wrap.
    u64 k1 = len - k0 < chunk ? len : k0 + chunk;
    // accumulate = 0: raw sums from zero; 1: add in path order onto the uploaded
    // accumulator, exactly as the CPU backend adds into the caller's (review fix).
    if (!accumulate) {
        for (u64 k = k0; k < k1; k++) {
            acc[2 * k] = 0;
            acc[2 * k + 1] = 0;
        }
    }
    err[tid] = 0;
    for (u32 pi = 0; pi < npaths; pi++) {
        const PathSegment& path = paths[pi];
        u64 first = path.first;
        u64 seg_len = path.len;
        u64 s0 = k0 > first ? k0 : first;
        u64 s1 = k1 < first + seg_len ? k1 : first + seg_len;
        if (s0 >= s1) {
            continue;
        }
        u64 j0 = s0 - first;
        u64 j1 = s1 - first;
        u32 kind = path.emission.kind;
        F2 cwv;
        cwv.x = 0.0f;
        cwv.y = 0.0f;
        u32 window = 0;
        u32 p_lo = 0, p_hi = 0;  // pulses [p_lo, p_hi) of the train
        i64 w_lo = 0, w_hi = 0;
        if (kind == EMISSION_CW) {
            cwv.x = cw[path.emission.index].envelope[0];
            cwv.y = cw[path.emission.index].envelope[1];
        } else if (kind == EMISSION_CONTINUOUS) {
            window = continuous[path.emission.index].window;
        } else {
            w_lo = (i64)poly_jump(path.coord, j0).hi;
            w_hi = (i64)poly_jump(path.coord, j1 - 1).hi;
            PulseTrain train = trains[path.emission.index];
            p_lo = train.first_pulse;
            p_hi = train.first_pulse + train.pulse_count;
            // Narrow to the first and last pulse that meets the chunk; pulses between
            // them are rechecked per sample.
            u32 a = p_hi, b = p_lo;
            for (u32 q = p_lo; q < p_hi; q++) {
                i64 on, off;
                pulse_extent(theaders, pulses[q], &on, &off);
                if (on <= w_hi && off >= w_lo) {
                    if (a == p_hi) {
                        a = q;
                    }
                    b = q + 1;
                }
            }
            if (a == p_hi) {
                continue;
            }
            p_lo = a;
            p_hi = b;
        }
        Cursor coord = poly_cursor(path.coord, j0);
        Cursor phase = poly_cursor(path.phase, j0);
        for (u64 j = j0; j < j1; j++) {
            u64 k = first + j;
            float a = amplitude_eval(path.amplitude, j);
            F2 env;
            if (kind == EMISSION_CW) {
                env = cwv;
            } else if (kind == EMISSION_CONTINUOUS) {
                env = farrow_value(wheaders, wsamples, chips, chip_words, kernels, window,
                                   (i64)coord.p.hi);
            } else {
                i64 w = (i64)coord.p.hi;
                env.x = 0.0f;
                env.y = 0.0f;
                for (u32 q = p_lo; q < p_hi; q++) {
                    const Pulse p = pulses[q];
                    i64 on, off;
                    pulse_extent(theaders, p, &on, &off);
                    if (!(on <= w_hi && off >= w_lo)) {
                        continue;
                    }
                    F2 r = edge_value(theaders, tpoints, p.rise_table, w - p.start);
                    F2 f = edge_value(theaders, tpoints, p.fall_table, w - p.fall_start);
                    float dr = r.x - f.x;
                    float di = r.y - f.y;
                    float tr = p.amplitude * dr;
                    float ti = p.amplitude * di;
                    env.x = env.x + tr;
                    env.y = env.y + ti;
                }
            }
            float s, c;
            iq_sincos(phase.p.hi, &s, &c);
            float t1 = env.x * c;
            float t2 = env.y * s;
            float pr = t1 - t2;
            float t3 = env.x * s;
            float t4 = env.y * c;
            float pim = t3 + t4;
            float m = a * lsb_per_volt;
            float fi = pr * m;
            float fq = pim * m;
            i64 vi, vq;
            if (!f32_to_i64(fi, &vi) || !f32_to_i64(fq, &vq)) {
                err[tid] = (ERR_CONTRIBUTION << 32) | k;
                return;
            }
            i64 si, sq;
            if (!checked_add(acc[2 * k], vi, &si) || !checked_add(acc[2 * k + 1], vq, &sq)) {
                err[tid] = (ERR_OVERFLOW << 32) | k;
                return;
            }
            acc[2 * k] = si;
            acc[2 * k + 1] = sq;
            cursor_step(&coord);
            cursor_step(&phase);
        }
    }
}

// ---------------------------------------------------------------------------------
// Receiver chain (iqsim_receiver::chain, contracts §5.4) and antenna port (§5.5)
// ---------------------------------------------------------------------------------

// White noise w[j] = noise(first + j) for j in [0, count).
extern "C" __global__ void iq_noise(u32 k0, u32 k1, u64 first, u64 count, F2* __restrict__ out) {
    u64 j = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (j >= count) {
        return;
    }
    out[j] = noise_sample(k0, k1, first + j);
}

// Stages 0–4 for every sample: volts, gain, shaped noise, LO rotation, IQ imbalance
// and DC. Each flag selects a stage; a disabled stage's arguments are ignored.
extern "C" __global__ void iq_front(const i64* __restrict__ acc, u64 n, float lsb_per_volt,
                                    u32 use_gain, float gain, u32 use_noise,
                                    const F2* __restrict__ white, const float* __restrict__ taps,
                                    u32 ntaps, u32 use_lo, const u64* __restrict__ lo_phase,
                                    u32 use_iq, float ac, float as_, float dci, float dcq,
                                    F2* __restrict__ x) {
    u64 k = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (k >= n) {
        return;
    }
    float v0 = __ll2float_rn(acc[2 * k]) / lsb_per_volt;
    float v1 = __ll2float_rn(acc[2 * k + 1]) / lsb_per_volt;
    if (use_gain) {
        v0 = v0 * gain;
        v1 = v1 * gain;
    }
    if (use_noise) {
        float s0 = 0.0f, s1 = 0.0f;
        for (u32 m = 0; m < ntaps; m++) {
            float t = taps[m];
            F2 w = white[k + m];
            float p0 = t * w.x;
            float p1 = t * w.y;
            s0 = s0 + p0;
            s1 = s1 + p1;
        }
        v0 = v0 + s0;
        v1 = v1 + s1;
    }
    if (use_lo) {
        float s, c;
        iq_sincos(lo_phase[k], &s, &c);
        float a = v0 * c;
        float b = v1 * s;
        float re = a - b;
        float d = v0 * s;
        float e = v1 * c;
        float im = d + e;
        v0 = re;
        v1 = im;
    }
    if (use_iq) {
        float a = v1 * ac;
        float b = v0 * as_;
        float q = a - b;
        v0 = v0 + dci;
        v1 = q + dcq;
    }
    F2 o;
    o.x = v0;
    o.y = v1;
    x[k] = o;
}

// Stage 5: output j (input index idx = (first_out + j)·M) is Σ_k taps[k]·buf[pos − k]
// in increasing k, where buf = history (h inputs) followed by x and
// pos = h + idx − first. Causal, with the history the channel's owner carried.
extern "C" __global__ void iq_decimate(const F2* __restrict__ hist, u64 h,
                                       const F2* __restrict__ x, const float* __restrict__ taps,
                                       u32 ntaps, u64 m, u64 first, u64 first_out, u64 nout,
                                       F2* __restrict__ out) {
    u64 j = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (j >= nout) {
        return;
    }
    u64 idx = (first_out + j) * m;
    u64 pos = h + (idx - first);
    float si = 0.0f, sq = 0.0f;
    for (u32 k = 0; k < ntaps; k++) {
        u64 at = pos - k;
        F2 s = at < h ? hist[at] : x[at - h];
        float t = taps[k];
        float pi = t * s.x;
        float pq = t * s.y;
        si = si + pi;
        sq = sq + pq;
    }
    F2 o;
    o.x = si;
    o.y = sq;
    out[j] = o;
}

// Stage 6, sequential by definition: one thread runs the AGC recurrence over the block.
// state = [gain, power] in and out.
extern "C" __global__ void iq_agc(F2* __restrict__ x, u64 n, float t2, float alpha, float beta,
                                  float gmin, float gmax, float* __restrict__ state) {
    if (blockIdx.x != 0 || threadIdx.x != 0) {
        return;
    }
    float g = state[0];
    float pw = state[1];
    for (u64 k = 0; k < n; k++) {
        F2 v = x[k];
        float yi = v.x * g;
        float yq = v.y * g;
        float a = yi * yi;
        float b = yq * yq;
        float e = a + b;
        float d = e - pw;
        float t = alpha * d;
        pw = pw + t;
        float u = t2 - pw;
        float corr = beta * u;
        float gc = g * corr;
        g = g + gc;
        if (g < gmin) {
            g = gmin;
        }
        if (g > gmax) {
            g = gmax;
        }
        F2 o;
        o.x = yi;
        o.y = yq;
        x[k] = o;
    }
    state[0] = g;
    state[1] = pw;
}

// Stage 7 with the ADC on: per component, code = clamp(round_ties_even(x·scale)) left-
// justified in sc16; the clipped components of each thread's chunk are counted in
// clips[tid]. Output sc16 codes (cf32 = 0) or code / 32768 (cf32 = 1). A non-finite
// input sets flags[tid] = FIN_NON_FINITE | (component index + 1) << 8.
extern "C" __global__ void iq_adc(const F2* __restrict__ x, u64 n, u64 chunk, u32 bits,
                                  float scale, u32 cf32, short* __restrict__ out16,
                                  float* __restrict__ out32, u64* __restrict__ clips,
                                  u64* __restrict__ flags) {
    u64 tid = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    u64 k0 = tid * chunk;
    if (k0 >= n) {
        return;
    }
    u64 k1 = k0 + chunk < n ? k0 + chunk : n;
    i64 hi = (1ll << (bits - 1)) - 1;
    i64 lo = -(1ll << (bits - 1));
    u32 shift = 16 - bits;
    float fmin = __ll2float_rn(lo - 1);
    float fmax = __ll2float_rn(hi + 1);
    u64 clipped = 0;
    flags[tid] = 0;
    for (u64 k = k0; k < k1; k++) {
        F2 v = x[k];
        for (int part = 0; part < 2; part++) {
            float c = part == 0 ? v.x : v.y;
            u64 comp = 2 * k + part;
            if (!isfinite(c)) {
                flags[tid] = (u64)FIN_NON_FINITE | ((comp + 1) << 8);
                clips[tid] = clipped;
                return;
            }
            float y = c * scale;
            if (y < fmin) {
                y = fmin;
            }
            if (y > fmax) {
                y = fmax;
            }
            i64 q;
            f32_to_i64(y, &q);
            if (q > hi) {
                clipped++;
                q = hi;
            } else if (q < lo) {
                clipped++;
                q = lo;
            }
            // q·2^shift, not q << shift: shifting a negative value left is undefined
            // in C++17. |q| ≤ 2^(bits−1), so the product fits and equals Rust's shift.
            short code = (short)(q * ((i64)1 << shift));
            if (cf32) {
                out32[comp] = __int2float_rn((i32)code) * f32_bits(0x38000000u);
            } else {
                out16[comp] = code;
            }
        }
    }
    clips[tid] = clipped;
}

// Stage 7 with the ADC off (cf32 only): x / V_adc, every result finite.
extern "C" __global__ void iq_unquantized(const F2* __restrict__ x, u64 n, u64 chunk,
                                          float inv_fs, float* __restrict__ out32,
                                          u64* __restrict__ flags) {
    u64 tid = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    u64 k0 = tid * chunk;
    if (k0 >= n) {
        return;
    }
    u64 k1 = k0 + chunk < n ? k0 + chunk : n;
    flags[tid] = 0;
    for (u64 k = k0; k < k1; k++) {
        F2 v = x[k];
        for (int part = 0; part < 2; part++) {
            float c = part == 0 ? v.x : v.y;
            u64 comp = 2 * k + part;
            float y = c * inv_fs;
            if (!isfinite(y)) {
                flags[tid] = (u64)FIN_NON_FINITE | ((comp + 1) << 8);
                return;
            }
            out32[comp] = y;
        }
    }
}

// Antenna port (iqsim_receiver::PortConverter): sc16 code = round_ties_even(acc / 2²⁵)
// in integers, a code outside the sc16 range sets flags[tid] = FIN_CLIP | (k + 1) << 8
// (k the complex sample); cf32 = f32(acc)·2⁻⁴⁰.
extern "C" __global__ void iq_port(const i64* __restrict__ acc, u64 n, u64 chunk, u32 cf32,
                                   short* __restrict__ out16, float* __restrict__ out32,
                                   u64* __restrict__ flags) {
    u64 tid = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    u64 k0 = tid * chunk;
    if (k0 >= n) {
        return;
    }
    u64 k1 = k0 + chunk < n ? k0 + chunk : n;
    flags[tid] = 0;
    const u32 shift = 25;
    for (u64 k = k0; k < k1; k++) {
        for (int part = 0; part < 2; part++) {
            u64 comp = 2 * k + part;
            i64 a = acc[comp];
            if (cf32) {
                out32[comp] = __ll2float_rn(a) * f32_bits(0x2b800000u);
                continue;
            }
            i64 q = a >> shift;
            i64 r = a & ((1ll << shift) - 1);
            i64 half = 1ll << (shift - 1);
            if (r > half || (r == half && (q & 1) == 1)) {
                q = q + 1;
            }
            if (q < -32768 || q > 32767) {
                flags[tid] = (u64)FIN_CLIP | ((k + 1) << 8);
                return;
            }
            out16[comp] = (short)q;
        }
    }
}

// ---------------------------------------------------------------------------------
// Primitive test kernels (used only by the GPU tests to localize a mismatch)
// ---------------------------------------------------------------------------------

extern "C" __global__ void iq_test_sincos(const u64* __restrict__ phase, u64 n,
                                          F2* __restrict__ out) {
    u64 i = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (i >= n) {
        return;
    }
    float s, c;
    iq_sincos(phase[i], &s, &c);
    F2 o;
    o.x = s;
    o.y = c;
    out[i] = o;
}

extern "C" __global__ void iq_test_ln(const float* __restrict__ x, u64 n, float* __restrict__ out) {
    u64 i = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (i >= n) {
        return;
    }
    out[i] = iq_ln_positive(x[i]);
}

// Polynomial value at k by jump and by stepping from k0 (both returned).
extern "C" __global__ void iq_test_poly(const PolyRegisters* __restrict__ r, const u64* __restrict__ k,
                                        const u64* __restrict__ k_from, u64 n,
                                        u64* __restrict__ out) {
    u64 i = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (i >= n) {
        return;
    }
    U128 j = poly_jump(r[i], k[i]);
    Cursor c = poly_cursor(r[i], k_from[i]);
    for (u64 s = k_from[i]; s < k[i]; s++) {
        cursor_step(&c);
    }
    out[4 * i] = j.lo;
    out[4 * i + 1] = j.hi;
    out[4 * i + 2] = c.p.lo;
    out[4 * i + 3] = c.p.hi;
}

// f32 → i64 ties-even with the range check: out = value, ok = 1 or 0.
extern "C" __global__ void iq_test_round(const float* __restrict__ x, u64 n, i64* __restrict__ out,
                                         u32* __restrict__ ok) {
    u64 i = (u64)blockIdx.x * (u64)blockDim.x + (u64)threadIdx.x;
    if (i >= n) {
        return;
    }
    i64 v = 0;
    ok[i] = f32_to_i64(x[i], &v) ? 1u : 0u;
    out[i] = v;
}
