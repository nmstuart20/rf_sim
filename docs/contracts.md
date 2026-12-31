# iqsim contracts

Shared contracts every crate and backend must honor. They come from `project_plan.md` ("Time, numerics and determinism", "Receiver model", "Compute backends and scaling", "Interfaces", "Validation strategy").

**Status:** numeric contract version **0 (proposed)**. Values marked *proposed* are starting points. Phase 1 (prompts 1–4) fixes them before any render code lands, and each change is recorded here and in `docs/progress.md`. The version becomes 1 when §10 is fully settled. After that, any change that can alter output bits increments it, and the version is written into every run manifest.

Contents:

1. Numeric representation and operation rules
2. Amplitude normalization, accumulation and overflow policy
3. Clocks: ClockMap, timestamp clock, LO model
4. Exclusive commit boundary
5. Tap points: responses and state ownership
6. Run manifest and replay
7. Transport choice, framing and delivery guarantees
8. Resource budgeting
9. Crate placement and dependency graph
10. Proposed tolerances and decisions phase 1 must settle
11. Scenario quantities and files
12. Frames, geodesy and altitude
13. Trajectories and attitude
14. Light time and per-block polynomial fitting
15. Antennas, mounts and airframe blockage
16. Behavior engine, lookahead and the truth log
17. SSR interrogator and Mode A/C transponder
18. Reference scenario, exports and the independent checks
19. Bounded pipeline and pacing
20. Libraries and templates
21. Lint advisories and the dry run
22. Packaging and replay bundles
23. CUDA backend
24. Multi-device partitioning and benchmarks
25. Terrain data
26. Propagation paths
27. Open-loop SDR transmission
28. Timed SDR input
29. Waveform expansion
30. Satellite trajectories, relays and DVB-S2 carriers
31. Offline editor and browser control

---

## 1. Numeric representation and operation rules

### 1.1 Integer quantities

| Quantity | Type | Unit / scale | Range | Overflow |
| --- | --- | --- | --- | --- |
| Truth time `TruthTime` | i64 | picoseconds from scenario epoch | ±2⁶³ ps ≈ ±106.7 days | checked; error |
| Sub-ps fraction (`AcqInstant.frac`) | u64 | 2⁻⁶⁴ ps, floor of the exact instant (§3.1) | [0, 1) ps | n/a |
| Exact index-time remainder (`ExactTime.rem`) | u64 over the reduced rate numerator | fraction of 1 ps | [0, 1) ps | n/a |
| Sample index `SampleIndex` | u64 | samples, per receiver channel, from channel epoch | 2⁶⁴ | checked; error |
| Sample rate `SampleRate` | (u64 num, u64 den), reduced, nonzero | samples per second = num/den | den ≤ 2³², num ≤ 2⁴⁸, num/den ≤ 10⁹ | rejected at construction |
| Path delay (output) `Delay` | i64 Q32.32 | output samples | ±2³¹ samples (2.1 s at 1 GS/s) | range-checked at fit time |
| Carrier phase (output) `Phase` | u64 | 2⁻⁶⁴ cycle | one cycle | **wraps by design** |
| Carrier-offset frequency `OffsetFrequency` | i64 | 2⁻³² Hz | ±2³¹ Hz ≈ ±2.1 GHz | checked at construction; error |
| Delay/phase polynomial coefficients | 128-bit, Newton forward differences D0..D3 | output scale + 64 extra fractional bits | n/a | **wraps by design** (§1.3) |
| Accumulator | i64 per I and Q | per-target LSB voltage (§2) | ±(2⁶³−1) | **forbidden**; error |

Wrapping is allowed only for carrier phase and the Newton-form polynomial registers, where arithmetic mod 2¹²⁸ (or mod 2⁶⁴ for phase) is the definition. Every other integer operation on time, index, delay output or accumulators is checked, and overflow returns an error. It never wraps or saturates silently. Release builds keep `overflow-checks = true`.

The split is visible in the code (settled, prompt 2):

- Intentional wrapping lives only in `iqsim_core::wide` (`U128`, every method named `wrapping_*`), in `BlockPoly`/`PolyCursor`, in `Phase::wrapping_add`/`wrapping_sub`, and in `OffsetFrequency::phase_at`'s final reduction mod 2⁶⁴.
- `Delay` has no arithmetic operators. Converting to it is range-checked (`NumericError::OutOfRange`).
- Accumulators use plain i64 with `overflow-checks = true` on CPU, and the headroom proof of §2 on every backend. A wrapping op on an accumulator is a contract violation.

### 1.2 Time and index conversions

- Ideal map: `t(n) = channel_epoch + n · den / num` seconds, evaluated in ps as `n · den · 10¹² / num` with u128 intermediates. The quotient is the integer ps, and the remainder `(n · den · 10¹²) mod num` over `num` is the exact sub-ps fraction.
- Time → index: floor (`ChannelTimebase::index_at_or_before`: largest n with exact t(n) ≤ t; a time before the epoch is `BeforeEpoch`). A ceiling companion (`index_at_or_after`) returns the smallest n with t(n) ≥ t, and 0 for times before the epoch.
- Index → time (`ChannelTimebase::index_to_time`): returns `ExactTime { floor, rem, rem_den = num }`, exact for every index. It is an integer ps time when `rem = 0`. Converting to an `AcqInstant` floors `rem / num` onto the 2⁻⁶⁴ ps grid. The fraction is never dropped on the geometry path.
- **Rate bounds (settled, prompt 1):** after reduction, `den ≤ 2³²`, `num ≤ 2⁴⁸` and `num/den ≤ 10⁹` (1 GS/s). `SampleRate::from_ratio` rejects anything else, and zero numerators or denominators.
- **No-overflow proof (prompt 1).** Let `M = den · 10¹² < 2⁷²`.
  - Index → time: `n · den < 2⁹⁶` always. The product with 10¹² is checked. For runs ≤ 100 days at ≤ 1 GS/s, `n ≤ 8.64·10¹⁵ < 2⁵³`, so it is `< 2¹²⁵` and never overflows. If it does overflow (far larger n), the product is ≥ 2¹²⁸ and the quotient ≥ 2¹²⁸ / 2⁴⁸ = 2⁸⁰, which is not a valid i64 ps time anyway. So the check never rejects a representable result, and the error is `TimeOverflow` either way. The epoch is added in i128 and range-checked into i64.
  - Time → index: `d = t − epoch` is computed in i128, `|d| < 2⁶⁴`. `d · num < 2¹¹²`. The quotient is ≤ d / 1000 < 2⁵⁴, so it always fits in u64.
  - Remainder → fraction: `rem < num ≤ 2⁴⁸`, so `rem · 2⁶⁴ < 2¹¹²`.
  - A property test checks that `index_to_time` fails exactly when the true time does not fit in i64, for arbitrary u64 indices, epochs and accepted rates.

### 1.3 Block polynomials (delay and phase)

- Order ≤ 3 in local sample index k ∈ [0, block_len). Stored as Newton forward differences with 64 fractional bits beyond the output format: delay coefficients are Q32.96, phase coefficients are 0.128 cycle fractions (`DelayPoly`, `PhasePoly` = `BlockPoly<Delay>`, `BlockPoly<Phase>`).
- Jump: `p(k) = D0 + C(k,1)·D1 + C(k,2)·D2 + C(k,3)·D3` mod 2¹²⁸, with `U128 × u64` wrapping multiplies. Step: the cursor holds `(p, Δ1, Δ2, D3)` with `Δ1(k) = D1 + C(k,1)·D2 + C(k,2)·D3` and `Δ2(k) = D2 + C(k,1)·D3`, and a step is `p += Δ1; Δ1 += Δ2; Δ2 += D3`, in that order. Jump and step agree bit for bit at every k.
- **Binomials (settled, prompt 2):** `C(k,1) = k`, `C(k,2) = k(k−1)/2`, and `C(k,3) = C(k,2)·((k−2)/3)` if 3 | k−2, otherwise `(C(k,2)/3)·(k−2)`. Every division is exact and no intermediate exceeds C(k,3), so all of it is u64 arithmetic.
- Output extraction keeps the top 64 bits with an arithmetic shift (floor toward −∞). It does not round.
- **Maximum block length (settled, prompt 2):** `MAX_BLOCK_LEN = 4 801 281`. The largest local index is 4 801 280, the largest k with C(k,3) < 2⁶⁴. That is 4.8 ms at 1 GS/s and 19.2 ms at 250 MS/s. `BlockPoly` rejects longer blocks. `BlockSpec` itself stays unbounded, and the render configuration must choose `block_len ≤ MAX_BLOCK_LEN`.
- **Coefficient quantization bound (settled, prompt 2):** rounding each Dj to the nearest register value errs by ≤ ½ register unit (2⁻⁶⁵ output LSB). At index k the register error is ≤ ½·(1 + C(k,1) + C(k,2) + C(k,3)) units. That is < 2⁶³ + 2⁴³ units, i.e. ½ + 2⁻²¹ output LSB, for every k < `MAX_BLOCK_LEN`. Floor extraction adds < 1 LSB, so the output is within 1.5 + 2⁻²¹ LSB (under 2 LSB) of the exact polynomial:
  - delay: < 2·2⁻³² ≈ 4.7·10⁻¹⁰ samples (budget 10⁻³)
  - phase: < 2·2⁻⁶⁴ cycle ≈ 6.9·10⁻¹⁹ rad (budget 10⁻²)
  - For a 1 ms block at 500 MS/s, C(k,3) < 2⁵⁵, so the register error is < 2⁻⁹ LSB.

  Quantization therefore uses none of the §10 delay or phase budgets in practice. All of the budget goes to the geometry fit (phase 3). A realistic 61.44 MS/s delay polynomial measures 1.0 LSB worst case, including the floor.
- `BlockPoly::from_f64_differences` rounds each Dj ties-to-even: Q32.96 with a range check for delay, and mod one cycle for phase (exact, because C(k,j) is an integer).
- The 128-bit arithmetic is written with explicit 64-bit primitives (`mul_hi_u64` from four 32 × 32 products, wrapping mul, `add_with_carry`, `sub_with_borrow`) in `iqsim_core::wide`, so the CUDA C port mirrors it line by line (`__umul64hi`, `*`, carry compares). It is tested against native u128/i128.
- **Delay range margin (settled, prompt 2):** the geometry engine checks that the delay polynomial's true range over the block stays inside [−2³¹ + m, 2³¹ − m) samples, with m = `DELAY_RANGE_MARGIN_LSB` = 2 Q32.32 LSB. The margin matters because quantization (< 2 LSB) can push a true delay that is just inside the range across −2³¹, and the wrapped output then reads as nearly `i64::MAX`. Leaving the margin is a fit error.

### 1.4 Floating point

Floating point is allowed only where its rounding is fixed by construction.

- **Render path:** f32 only, for amplitude polynomials, sin/cos results, waveform samples and per-path complex products. Never f64, which runs at 1:32 of FP32 or less on the GPUs in use, except stage 1 of chip sources (§5.6, prompt 30b). Never time, delay or carrier phase.
- **Control plane:** f64 for geometry, fitting, link budgets and attitude. It produces integer or f32 coefficients for the work list. Transcendentals come from the `libm` crate, never std (clippy enforces this). Results must be identical on x86-64 (RHEL 9 target) and aarch64 (development). Only IEEE basic operations plus libm are allowed. No x87, no `target-cpu=native`.
- **Operation order:** the source order is the order. No reassociation, no fast-math, no FMA contraction. `mul_add` is banned. CUDA kernels build with `--fmad=false`.
- **Rounding mode:** IEEE 754 round-to-nearest-even for all arithmetic.
- **Division and sqrt:** correctly rounded IEEE on both backends. CUDA uses `-prec-div=true -prec-sqrt=true`.
- **Subnormals (settled, prompt 2):** preserved (IEEE gradual underflow) on both backends. Nothing ever flushes. CPU code never sets FTZ/DAZ (Rust's default floating-point environment), and CUDA uses `-ftz=false`. The cost is negligible because render-path values stay far from the subnormal range: `sincos` cannot produce one (smallest nonzero intermediate ≈ 5·10⁻²⁹), and amplitudes in volts at −200 dBm are ≈ 2·10⁻¹¹. Preserving is also the only choice that needs no mode bit to match between backends. If a later kernel can produce subnormals on a hot path, it must measure the cost and propose a change here.
- **Float → integer (settled, prompt 2):** ties-to-even, never a bare Rust `as` (which truncates and saturates). The rule is `round_ties_even()`, then a range check, then `as`, which is exact at that point. On CUDA, the equivalents are `__float2ll_rn`/`__double2ll_rn` plus the same range check. Out-of-range is an error. Implementations: `f64_to_i64_ties_even`, `f32_to_i64_ties_even` (the f32 → f64 widening is exact), `Delay::from_samples_f64`, `Phase::from_cycles_f64` and `BlockPoly::from_f64_differences`. Scaling by 2ⁿ (0 ≤ n ≤ 128) before rounding is an exact multiply, because scaling up never discards significand bits, even for subnormal inputs or products. An overflow to ±Inf is rejected. Wrapping (cycle) quantities remove whole cycles first with `x − trunc(x)`, which is exact.
- **Integer → float:** round to nearest even (Rust `as`; CUDA `__ll2float_rn`/`__ull2float_rn` or a plain C cast). Render code converts only values with ≤ 24 significant bits to f32, so these conversions are exact. Example: the 24-bit sincos remainder.
- **Non-finite values:** NaN and ±Inf are rejected at every input validation and at every float → integer boundary (`require_finite_f64`/`require_finite_f32`, `NumericError::NonFinite`). A non-finite value never reaches an accumulator.
- **Compiler settings (settled, prompt 2):**
  - CPU: the toolchain is pinned (`rust-toolchain.toml`), with no nightly features. Rust never contracts a·b + c into an FMA, even when the target has FMA, and stable Rust has no fast-math flag. `mul_add` is banned by clippy. `-C target-cpu=native` is banned, and the release target is plain `x86_64-unknown-linux-gnu`.
  - CUDA: `nvcc --fmad=false -ftz=false -prec-div=true -prec-sqrt=true`, never `--use_fast_math`, and no `__f*` fast intrinsics (`__sinf`, `__fdividef`, …). Fatbins are built offline for sm_75 and sm_86 with these flags, and their hashes go in the run manifest. Implemented in prompt 20 (§23.1): the fatbin also carries compute_86 PTX, and its SHA-256 is `build.cuda.fatbin_sha256`.

### 1.5 sin/cos, ln, Gaussian

- `sincos(phase: Phase) -> (f32, f32)` (settled, prompt 2). The full method is in `iqsim-core/src/trig.rs`.
  - The top 10 phase bits index `SIN_TABLE` (1024 f32 entries; cos uses the entry a quarter cycle ahead). The next 24 bits form δ = r·(2π_f32·2⁻³⁴), which is exact in f32. The low 30 bits are dropped, an angle error < 3.7·10⁻¹⁰ rad.
  - Correction, with every operation separate and in source order: `sd = δ − δ·(δ²·(1/6))`, `h = δ²·0.5`, `sin = s + (c·sd − s·h)`, `cos = c − (s·sd + c·h)`.
  - Table construction runs at compile time and uses only integers, no float library. sin((π/2)·j/256) for j = 0..256 comes from an integer Taylor series in Q2.62 starting at ⌊(π/2)·2⁶²⌋ = `0x6487ED5110B4611A`. Each value is rounded to f32 ties-to-even by bit manipulation, and quarter-wave symmetry fills the table, with zero always +0.0. A test checks that every entry is correctly rounded and that none is within 2⁸ Q2.62 units of a rounding tie.
  - Measured max absolute error over all 2²⁴ values of the top 24 bits, with random low bits: 5.98·10⁻⁸ (sin) and 5.97·10⁻⁸ (cos), about 1 ulp. The target is ≤ 3·10⁻⁷.
  - Golden hashes: the table bytes (`core/sincos_table`) and 10⁶ evaluations (`core/sincos_1e6`).
- `ln(x: f32) -> Result<f32, NumericError>` (settled, prompt 3). It uses no std or libm call, so the GPU port matches. The full method is in `iqsim-core/src/log.rs`.
  - Range reduction on the bit pattern, with integer operations only. A subnormal is first scaled by 2²³ (exact). `x = 2ᵉ·m`, and m is halved when its bit pattern is above `0x3FB504F3`, so m ∈ [0.7071068, 1.4142135].
  - `f = m − 1` (exact), `s = f/(2 + f)`, `z = s²`, `hfsq = 0.5·f²`, `R = z·(2/3 + z·(2/5 + z·(2/7 + z·2/9)))` (Taylor coefficients rounded to f32, Horner form, every operation separate).
  - `ln x = e·LN2_HI − ((hfsq − (s·(hfsq + R) + e·LN2_LO)) − f)`. `LN2_HI` is ln 2 rounded to f32 with the low 12 mantissa bits cleared, so `e·LN2_HI` is exact for every exponent. `LN2_LO = (ln 2 − LN2_HI)` rounded to f32.
  - Error, measured against an f64 reference over every f32 in 13 binades plus a sample of subnormals: **≤ 0.86 ulp** (asserted ≤ 1 ulp, and ≤ 1 ulp in a property test over random positive finite f32). On [2⁻⁶⁵, 1], the Box-Muller range, the absolute error is ≤ 1.932·10⁻⁶, asserted ≤ 2·10⁻⁶ (half an ulp of |ln 2⁻⁶⁵| ≈ 45). `ln(1) = +0`. Zero, negative and non-finite inputs are errors.
  - Golden: 10⁶ evaluations (`core/ln_1e6`).
- **Philox (settled, prompt 3).** Philox4x32-10 exactly as in Random123 (`iqsim-core/src/philox.rs`): multipliers `0xD2511F53`, `0xCD9E8D57`, Weyl key bumps `0x9E3779B9`, `0xBB67AE85`, ten rounds and nine bumps. It passes the six philox4x32 known-answer vectors (7 and 10 rounds) of Random123's `tests/kat_vectors`, which are checked in verbatim with their provenance. The 32 × 32 → 64-bit products are plain u64 multiplies (CUDA: `__umulhi` and `*`).
- **Stream key (settled, prompt 3).** `mix(z)` is the SplitMix64 finalizer (`z ^= z>>30; z *= 0xBF58476D1CE4E5B9; z ^= z>>27; z *= 0x94D049BB133111EB; z ^= z>>31`, mod 2⁶⁴), a bijection on u64. With `KEY_DOMAIN = 0x697173696D2D7031` (ASCII `iqsim-p1`):
  - `k = mix(mix(seed ⊕ KEY_DOMAIN) ⊕ (entity << 32 | stream))`, and the key is `(k mod 2³², k >> 32)`.
  - For a fixed seed the map (entity, stream) → key is injective, so no two streams of one scenario share a key. A property test checks this through an explicit inverse of `mix`.
- **Counter (settled, prompt 3).** `(c0, c1, c2, c3) = (index_lo, index_hi, sub_lo, sub_hi)`: the u64 sample index at the rate where the draw happens, then a u64 sub-index. Each model documents which sub-indices it uses.
- **Stream-id registry (settled, prompt 3).** `StreamId = kind << 16 | instance`, where `StreamKind` is a u16 code. `StreamId` can only be built from a registered kind, so two models never share a stream. Codes are part of this contract: new kinds are appended, and no code is ever renumbered or reused, because that would change output bits. Code 0 is reserved. Registered so far:

  | Code | Kind | Instance | Entity | Sub-indices |
  | --- | --- | --- | --- | --- |
  | 1 | `ReceiverThermalNoise` | channel index | receiver | 0 (`NOISE_SUB_INDEX`) |
  | 2 | `Behavior` (prompt 11) | chosen by the behavior | behavior entity | chosen by the behavior (documented with it) |
  | 3 | `SurveyError` (prompt 13) | 0 | interrogator emitter | 0; samples 0 (east, north) and 1 (up, I only) (§18.2) |
  | 4 | `ReceiverClock` (prompt 15) | 0 | receiver | 0; sample k = clock update k: I·√2 the PPS measurement noise, Q·√2 the frequency random-walk step (§3.1) |
  | 5 | `InjectedNoise` (prompt 16) | 0 | emitter | 0, native source sample index |
  | 6 | `RelayNoise` (prompt 27) | 0 | relay emitter | 0, native white sample index |
  | 7 | `DvbPayload` (prompt 27) | 0 | emitter | 0, payload symbol index in period |
  | 8 | `SatelliteClockError` (prompt 30) | 0 | satellite emitter | 0; sample 0: I·√2 the constant clock error (§33.3) |

- **Entity ids (prompt 6).** A receiver's entity id is the first four bytes, little-endian, of SHA-256(`"iqsim.entity.v1\0"` ‖ name). It does not depend on file order, so reordering a scenario keeps every noise stream. Two receivers whose ids collide are rejected at resolution. Since prompt 11 emitters get ids the same way (the behavior entity id, §16.1); two emitters whose ids collide are rejected at resolution. An emitter and a receiver may share an id: their streams have different kinds.
- **Gaussian noise (settled, prompt 3).** `noise(seed, entity, stream, n) -> (f32, f32)` (or `NoiseStream::sample`) is circularly symmetric complex Gaussian with **unit complex power**: `E[I²] = E[Q²] = ½`, `E[I·Q] = 0`, `E|z|² = 1`. Scale it by the RMS voltage of the wanted noise power (§2). Sample n uses one block at counter (n, 0):
  1. `x = w1·2³² + w0`. The radius uniform `u` is `x·2⁻⁶⁴` truncated to 24 significant bits, built as f32 from the bit pattern (leading-zero count, shift, exponent field). `x = 0` gives `u = 2⁻⁶⁵`. So `u ∈ [2⁻⁶⁵, 1 − 2⁻²⁴]`.
  2. `r = sqrt(−ln u)` (IEEE sqrt). `r ≤ sqrt(65·ln 2) ≈ 6.71`, about 9.5 σ per component. The injected-noise pre-filter culling bound uses **6.72**, rounded up to cover the largest radius and f32 rounding.
  3. `(s, c) = sincos(Phase(w2 << 32))`: the angle is w2 as a u32 phase.
  4. Output `(r·c, r·s)`. Word w3 is unused.

  Quantization of u and θ and the ln and sincos errors bias the variance by under 10⁻⁶ relative. Tests over fixed seeds:
  - 10⁷ samples: means, variances, I/Q correlation, skewness and excess kurtosis all within 6 standard errors.
  - Anderson-Darling A² against the 1 % critical value 3.857: I 1.153, Q 0.282 (scaled to N(0, 1)) and |z|² 0.390 (against Exp(1)).
  - Complex cross-correlation at lags −2..2, and power correlation, for adjacent channels, entities and seeds, and for the same stream at lags 1..5. All are within 6 standard errors over 10⁶ samples.
  - Golden: 10⁶ samples (`core/noise_1e6`).

### 1.6 Carrier-offset phase

Offset phase `φ(t) = frac(Δf · t)` comes from exact time with modular arithmetic. Nothing ever computes a large floating-point `f · t` and discards its integer cycles.

**Settled (prompt 2).**

- Δf is `OffsetFrequency`, an i64 in units of 2⁻³² Hz: range ±2³¹ Hz, resolution 2.3·10⁻¹⁰ Hz. It is built from whole Hz (exact), from integer µHz (`from_uhz`: `uhz·2³²/10⁶` rounded ties-to-even in integers, the required path for scenario frequencies, prompt 5), or from f64 Hz (ties-to-even, range-checked). Going µHz → f64 Hz → `OffsetFrequency` adds a rounding that can reach 0.04 rad over 100 days at 7 MHz, so the f64 path is only for values that are already f64.
- t is the Q64.64 ps `AcqInstant` T. The result is `φ = ⌊F·T / (2⁴⁴·5¹²)⌋ mod 2⁶⁴`, in units of 2⁻⁶⁴ cycle, floored toward −∞. It is exact for every i64 frequency and every instant, with error in [0, 1) unit.
- `OffsetFrequency::phase_at` uses 64-bit primitives only, so the CUDA port can mirror it:
  1. a 192-bit product |F|·|T|
  2. a shift right by 44
  3. schoolbook division by 5¹² over 32-bit digits (each partial dividend is < 2⁶⁰)
  4. for a negative product, `−⌈A/D⌉` mod 2⁶⁴
- Tests:
  - an independent bit-serial big-integer reference
  - additivity in t and in Δf to within one floor unit, with t up to ±104 days
  - for every whole-Hz offset, φ(100 days + δ) equals φ(δ) exactly
  - a golden over 10⁶ evaluations (`core/offset_phase_1e6`)

## 2. Amplitude normalization, accumulation and overflow policy

**Physical normalization (settled, prompt 2).** A sample value is the complex-envelope voltage at a reference impedance R₀ = 50 Ω, using the RMS convention `P = |v|² / R₀`. A CW tone of power P has `|v| = √(P·R₀)`. Path amplitude polynomials carry path loss, antenna gains, polarization mismatch and the selected tap response. They are in volts at the render target's reference plane.

**Per-target integer scale.** Each render target (one tap of one channel) declares:

- reference plane: antenna port of the receiver, or the virtual ADC input
- full-scale voltage `V_fs`
- LSB voltage `q = V_fs / 2^S`, with S = 40 (settled, prompt 2). One LSB is −240 dBFS, so the f32 contribution's 24-bit precision, not the integer grid, limits small signals.

Contribution component value = `round_ties_even(component_volts / q)` as i64 (`f32_to_i64_ties_even` after the f32 scaling, §1.4). The antenna-port scale is independent of any virtual ADC full scale.

**Scale factor (settled, prompt 5).** `TargetScale::new(V_fs)` computes `lsb_per_volt = f32(2⁴⁰ / V_fs)` (one f64 division, one rounding to f32) and requires it to be a normal f32. **The f32 factor defines the scale**: q is exactly `1 / lsb_per_volt`, and every backend multiplies by that same f32. Each target (antenna port, virtual receiver) declares its own V_fs. Implementation: `iqsim_core::amplitude`.

**Continuous sources (prompt 6a).** The envelope peak of a continuous path is `FARROW_LEBESGUE·max|z|` over its block's stage-1 window, plus a 10⁻⁵ allowance for the f32 Farrow evaluation (§5.6). It is not a declared crest factor. For a source of chips the window's peak is Σ|K| times the level factor (prompt 30b), known before any point is computed.

**Supported peak overlap (settled, prompt 5).** `FULL_SCALE_PATHS = 2⁶² / 2⁴⁰ = 2²²` simultaneous full-scale contributions per sample. A path's bound is `max|a_p|·max|s_p|·lsb_per_volt`:
- `max|a_p|`: Σ|c_j| of the f32 amplitude cubic in x ∈ [0, 1], widened by 2⁻²⁰ relative for the f32 Horner evaluation.
- `max|s_p|`: taken as at least 1, so the proof also bounds the kernel's intermediate `m = a·lsb_per_volt` (a tiny pulse amplitude on a strong path could otherwise pass while m overflows f32). 1 for CW. Pulse amplitudes are limited to |A| ≤ `MAX_PULSE_AMPLITUDE` = 10⁶, which keeps the envelope sums finite. For a pulse train, the largest sum of `A_i·(peak_rise + peak_fall)` over the pulses whose extents overlap one point. A pulse's extent runs from the earlier of its two shifted table starts to the **later** of its two table ends (`EdgeTableArena::pulse_extent`), because a long rise can outlast the fall's table. The peak of a table also bounds every interpolated value, because linear interpolation is a convex combination.

**Culling (settled, prompt 5).** A path is dropped from a block's work list when its peak contribution is below the target's cull threshold, in LSB. The default `LOSSLESS_CULL_LSB = ¼` is **lossless**: every computed component is then below ¼·(1 + 2⁻²⁰) < ½ LSB, which rounds to 0, so output bits are identical with and without culling. A test checks this. A larger threshold may be configured, and it is then an approximation of at most that many LSB per culled path. Narrowband paths far outside the band (|H(f_off)| ≈ 0) are culled this way.

**Headroom proof.** Before rendering, and again whenever the path set or amplitude bounds change, the control plane computes, per target and block:

```
Σ_paths  ceil(max|a_p| · max|s_e| / q)  ≤  L = 2⁶²
```

`max|a_p|` comes from the block's amplitude polynomial bound. `max|s_e|` is the waveform's declared peak (pulses: edge-table peak; continuous: declared crest factor). **Guard (settled, prompt 2):** the limit is L = 2⁶², one full guard bit below the i64 range. That slack absorbs the f32 rounding of each contribution (relative ≤ 2⁻²³ per operation, a few operations per path) and any looseness in the amplitude bound, with a factor of 2 to spare. With S = 40 and contributions bounded by full scale, 2²² full-scale paths fit per sample. A configuration that fails the proof is rejected (`sim lint` and run start). Within the bound, integer addition is associative, so partitioning and thread order cannot change the sum. The CPU backend also uses checked adds, so a proof bug fails loudly instead of wrapping.

**Reduction and finalization.** Emitter partitions return raw i64 I/Q sums. The host, or one designated device, reduces them exactly. Receiver effects and output conversion run once on the complete sum (§5).

**Output conversion (settled, prompt 6).** sc16 or cf32 per sink.

- **Antenna port** (`iqsim_receiver::PortConverter`), integers only: sc16 `code = round_ties_even(acc / 2²⁵)`, so code 32768 is 2⁴⁰ LSB, the **effective full scale** `2⁴⁰ / lsb_per_volt` (`TargetScale::full_scale_effective_volts`, within 2⁻²⁴ relative of the declared V_fs, and reported in the truth record). A code outside [−32768, 32767] is an error (`PortError::Clip`): clipping would corrupt the hardware drive. cf32 is `f32(acc)·2⁻⁴⁰` (volts / effective full scale), whose only rounding is the i64 → f32 conversion.
- **Virtual receiver:** the ADC stage of the chain (§5.4). Clipping there is a reported receiver effect, counted per stream in the manifest (`adc_clipped_components`).

**Amplitude tolerance and null floor (settled, prompt 2, with the user).** Each link has a reference voltage `V_ref`, its nominal main-beam amplitude. For a block, `V_ref` is the amplitude the link's direct path would have at the block-start range, at the target's reference plane, with:

- both antennas at their peak gain
- matched polarization
- no blockage or diffraction loss
- the tap response's passband peak

It is computed once per block on the control plane and logged with the fit residuals. Since prompt 10 it is `V_ref = √(P·R₀)·λ/(4π·c·τ) · √(G_tx,peak·G_rx,peak)` at the block's first sample (`LinkAntennas::reference_gain`, §15.4), and the truth record logs its range per path (`geometry_fit.v_ref_volts`). Tolerances:

- Where `|a| ≥ floor`, the amplitude error must be ≤ 0.01 dB relative (|Δa| ≤ (10^(0.01/20) − 1)·|a| ≈ 1.152·10⁻³·|a|). The floor is `V_ref · 10⁻²`, i.e. −40 dB.
- Below the floor, the absolute complex-gain error must be ≤ `10⁻⁵ · V_ref`.
- The two bounds are continuous: at the floor the relative bound is 1.152·10⁻⁵·V_ref, so the tolerance never loosens as |a| crosses the floor downward. The originally proposed 10⁻³·V_ref was rejected because it is 100× looser just below the floor than just above it.
- Phase is tested only above the floor.

## 3. Clocks: ClockMap, timestamp clock, LO model

Three distinct models. No code may use one as a stand-in for another.

### 3.1 ClockMap (sampling oscillator)

A ClockMap maps a sample index to the actual truth-time acquisition instant. Geometry, propagation delay and carrier phase are evaluated at these instants.

```text
trait ClockMap {
    /// Actual acquisition instant of sample n. Strictly increasing in n.
    fn instant(&self, n: SampleIndex) -> Result<AcqInstant>;
    /// Smallest n with instant(n) >= t (and the companion "largest n with instant(n) <= t").
    fn index_at_or_after(&self, t: AcqInstant) -> Result<SampleIndex>;
    /// Stable identity (content hash of the model + parameters) for cache keys and manifests.
    fn id(&self) -> ClockMapId;
}
AcqInstant = { ps: TruthTime, frac: u64 }   // ps + frac·2⁻⁶⁴ ps, i.e. signed Q64.64 ps (settled, prompt 1)
```

- **Ideal map:** the exact rational map of §1.2, floored onto the 2⁻⁶⁴ ps grid (`IdealClockMap`). This is the v1 implementation, and the first render code uses the trait, not a shortcut. Its identity is SHA-256 of `"iqsim.clockmap.ideal.v1\0" ‖ epoch_ps (i64 LE) ‖ num (u64 LE) ‖ den (u64 LE)`.
- **AcqInstant representation (settled, prompt 1):** `ps + frac · 2⁻⁶⁴` picoseconds, floor of the exact instant. A fixed binary grid works the same for the ideal and perturbed maps, and it is a plain 128-bit integer for the GPU port. The quantization error is < 2⁻⁶⁴ ps ≈ 5.4·10⁻²⁰ ps. At 12 GHz that is < 5·10⁻²¹ rad of carrier phase, so it uses none of the §10 phase or delay budget. Rounding keeps the map strictly increasing, because samples are ≥ 1000 ps apart.
- **Inverse:** `index_at_or_after(t)` returns the smallest n with `instant(n) ≥ t`, and `index_at_or_before(t)` the largest n with `instant(n) ≤ t` (`None` before sample 0). Both compare against the floored instants, so `index_at_or_after(instant(n)) = index_at_or_before(instant(n)) = n` exactly. The inverse returns only the index. A caller that needs the sub-sample offset computes `t − instant(n)` exactly in Q64.64. When no representable sample is at or after t, `index_at_or_after` is `TimeOverflow`.
- **Perturbed maps (settled, prompt 15; `iqsim_core::oscillator`).** A receiver's sampling oscillator has oscillator time θ (Q64.64 ps). The truth acquisition instant is `t(θ) = offset + θ − e(θ)`, where `e(θ) = ∫₀^θ y` is the time the oscillator has gained and y its fractional frequency error, `|y| < 2⁻⁹` (1953 ppm), so `dt/dθ = 1 − y > 0` and the map is strictly monotone.
  - **Deterministic model** (no random walk, no GPSDO): `y(θ) = y₀ + D·θ` (frequency offset and aging), `e = y₀·θ + ½·D·θ²` in closed form with exact integer arithmetic. `y₀` is in 2⁻⁶⁴ units, D in 2⁻¹⁰⁴ per ps (from ppm and ppb/day; contracts §11 fields). It is evaluated as `f = y₀ + ⌊D·θ/2⁶⁵⌋` (2⁻¹⁰⁴ units, from the full Q64.64 θ) and `e = ⌊f·θ/2¹⁰⁴⌋`, with 256-bit intermediates; the inner floor moves e by under 2⁻¹⁰⁴·θ, far below one 2⁻⁶⁴ ps unit for any run span.
  - **Stochastic model** (random walk and/or GPSDO): a piecewise-linear table with knots every update interval h (default 100 ms, 1 µs to 1 s, at most 2²² knots), precomputed at plan time for the whole run span. Behavior runs to the latest horizon of any stream and records arrivals at every receiver up to it, so every receiver's table covers the same span: `B + B/256 + 1 s` with `B` = duration + 2 blocks + the largest receiver clock offset + the largest channel `fixed_offset` of any receiver (the B/256 term bounds any oscillator's lag, |y| < 2⁻⁹). Segment k has the constant frequency `y_k = y₀ + D·(k + ½)h + w_k + s_k` (rounded to 2⁻⁶⁴), and `e_{k+1} = e_k + y_k·h` exactly in i128. The random walk is `w_{k+1} = w_k + σ_rw·√h·g_k`, with σ_rw in 1/√s. The optional **GPSDO** is a second-order type-2 loop: measurement `m_k = e_k + σ_pps·g'_k` (seconds), integral `I_k = I_{k−1} + m_k·h`, steering `s_k = −(K_p·m_k + K_i·I_k)` with `K_p = 2ζ/τ`, `K_i = 1/τ²` and ζ = 1/√2. It requires τ ≥ 20h and starts locked (`I₋₁ = y₀/K_i`). g and g' are Philox `ReceiverClock` draws (§1.5). The table's floating-point recurrence is basic operations only, in a fixed order, so it is bit-identical on every machine. The frozen table makes evaluation independent of partitioning, block size and device.
  - **Evaluation.** `instant(n)` for channel grid θ_n = o_c + n/F_c (exact, §1.2) is `offset + θ_n − e(θ_n)`, floored to the 2⁻⁶⁴ grid. The inverse is a monotone integer search, with `index_at_or_after(instant(n)) = n` exactly. Its first guess θ ≈ t − offset is clamped to the table's last knot (a slow oscillator's guess can lie past the table while its inverse does not). `ClockMap::oscillator_time_error(n)` returns `e(θ_n)` (zero for ideal maps) for LO coupling (§3.3).
  - **Identity.** `ClockMapId` is SHA-256 over a versioned tag, every oscillator parameter and the channel grid. A stochastic table is a deterministic function of those parameters plus (seed, receiver entity).
  - Phase noise is not modeled yet. `PhaseNoise::None` stays in the chain.
- **Coherent channels (settled, prompt 15):** the channels of one receiver share one `Oscillator` (one `Arc` per receiver profile). Each channel's grid maps to θ and then through the shared e(θ), so channels at different rates sample the same error process at the same physical times (tested at 16 and 10 MS/s: equal to 4·10⁻⁵ cycles at common instants on an error that departs 0.85 cycles from a line).
- **Defaults.** A receiver without `clock`, `timestamp` and `lo` tables keeps the ideal map, the ideal timestamp clock and an uncoupled LO, bit for bit as before (every earlier golden is unchanged).
- **Antenna-port tap:** uses the declared output-device timebase, which is the ideal map at the device's nominal rate. It bypasses every virtual clock impairment.

### 3.2 Timestamp clock

Maps an acquisition instant to the time reported to the consumer (stream headers, VITA-49 timestamps, SigMF `core:datetime`). It has its own offset and drift. It relabels only and never moves sampling instants. Truth exports record the truth instant, the reported timestamp and the sample index together.

**Models (settled, prompt 15; `iqsim_core::ReportedClock`, scenario `timestamp`):**

- `ideal`: reports the acquisition instant t. This is the default; with a nonzero offset it becomes `independent` with y = 0.
- `independent`: `t + offset + y_ts·t`, where y_ts (2⁻⁶⁴ units, floored) comes from its own `frequency_error_ppm`. It shares nothing with the sampling oscillator.
- `sample_counter`: reports oscillator time, `θ(t) + offset`: the receiver counts its own samples. It is coupled to the sampling oscillator by construction. A label of a known sample n of that oscillator (`ReportedClock::label_sample`, used for every stream label) is `θ_n + offset` exactly, with no inverse, so a label is never a picosecond early after flooring.

Every consumer-visible label uses it: SigMF `core:datetime` (first sample), framed-IQ DATA timestamps of each block's first sample, and VITA-49 timestamps of each data and context packet's own first sample (evaluated at that sample's index, not by nominal spacing within the block). Output sample j labels the acquisition instant of render index j·M (M the decimation factor). The truth record keeps `first_sample_acquisition` and `first_sample_reported` per stream. The arrivals table (§18.1) gains `render_sample_acquisition_ps` and `render_sample_reported_ps`.

### 3.3 LO model

Controls mixing phase and frequency error, i.e. the `e^{j2π(f_c − f_LO,r)t}` term and phase noise, evaluated with §1.6 modular arithmetic at actual acquisition instants. Coupling to the sampling oscillator (common reference) is explicit in the receiver profile. It is never implied.

**Coupling (settled, prompt 15; scenario `lo.coupling`):**

- `oscillator` (default when the receiver has a perturbed clock): the LO runs at f_c·(1 + y), so its phase is f_c·(t + e) cycles. Stage 3 (§5.4) adds the excess phase `f_c·e(θ_n)` to the channel's fixed LO offset, as `carrier_phase(f_c, e)`: `⌊f_c[µHz]·e[Q64.64 ps]/10¹⁸⌋ mod 2⁶⁴`, exact for any carrier (with f_c·⌊e⌋ = Q·10¹⁸ + R, the whole cycles Q vanish and the rest fits in u128). `OffsetFrequency` would limit f_c to 2³¹ Hz. A tone at f_e then reaches baseband with phase `(f_e − f_c)·t − f_c·e − f_e·τ`: every frequency scales by (1 + y) together (tested: CW within 5·10⁻⁵ cycles of this over 1.09 cycles of drift).
- `independent`: the LO has its own constant fractional error from `frequency_error_ppm`, added to the channel's LO offset as `round(f_c·y_LO)` µHz. It is not tied to e(θ).

Antenna ports have no LO, clock or timestamp impairment (§5.5): they keep the ideal map at the device rate.

## 4. Exclusive commit boundary

- **Horizons.** Render progress R (per channel, in sample indices) and the commit boundary C (truth time) are distinct. Telemetry reports R, C and command latency separately.
- **Meaning of C.** C is exclusive. Every truth-time dependency before C is immutable. C covers everything already consumed by behavior (including lookahead), geometry, work-list construction, receiver processing and filter lookahead.
- **Reservation.** A stage reserves its dependency interval `[start, end)` before advancing. Advancing C rounds fractional endpoints upward to the event-time grid (1 ps grid).
- **Serialization.** Command admission and stage advancement are serialized. In v1 this is one commit actor, with no rollback.
- **Admission.** A command with requested time `t_req` gets effective time `t_eff = max(t_req, C)`. The actor appends the outcome, inserts any accepted change and caches the ack with `t_eff` and the ingress sequence. It syncs the event log before releasing the actor, so the sync also precedes any stage advancing across `t_eff`. Requests already queued together may share one lock hold and one sync (group commit, prompt 16 review). The transport sends each cached outcome only after that sync and after admission releases the actor. Every command pending at a boundary is ordered before the advance.
- **Ordering (settled, prompt 11).** Events are ordered by `(truth time, lane, id, sequence)`: at equal times operator commands (lane 0, ordered by ingress sequence) precede entity events (lane 1, ordered by entity id, then by the per-entity scheduling sequence). §16.1 has the details.
- **Latency.** Behavior lookahead counts toward the same latency budget as pipeline depth. The default allows one block (normally 1 ms), clock skew, filter support and 100 ms of additional buffering. §19 defines the common window for every queue.
- **Implementation (prompts 11 and 14).** `iqsim_core::CommitBoundary` holds C (`reserve`, `reserve_ceil`, `effective`). The runtime's `Pipeline` is the v1 commit actor: it owns the boundary and the behavior engine, so admission and advancement are serialized by `&mut`. The concurrent scheduler takes the actor lock for admission and for each reservation, then hands immutable inputs to the downstream stages (§19). A controlled run holds that lock through final validation, append, insertion, caching and the hold's single journal sync. The reply callback runs after releasing both the lock and the reservation priority gate. Ordered render and delivery progress use a separate lock so that already reserved jobs can finish during admission. Failure to sync poisons the run. A lost reply leaves the admission intact.
- **In-flight signals.** A signal already emitted keeps its emission-time parameters. A command changes future emissions only.
- **Log records.** Start, stop, accepted, rejected (with reason), duplicate (returns the original outcome) and pending-at-stop each have an explicit record. Each request records its command, requested time, effective time, ingress sequence, client session, request id, outcome and count of preceding block reservations. Pending records refer to the original ingress sequence. Stop may drain committed output and reports the final output boundary per channel.
- **Replay.** Replay applies logged effective times and ingress order directly. It never recomputes them from replay speed or wall clock.

## 5. Tap points: responses and state ownership

Every receiver channel has two taps.

| | Antenna-port tap | Virtual-receiver tap |
| --- | --- | --- |
| Purpose | Drive real hardware (HIL TX) | Feed software consumers |
| Pre-sampling response | B_out(f), output band selection for the DAC/output channel | H_rx(f), analog front end + anti-alias |
| Timebase | output-device timebase (ideal) | receiver ClockMap (§3.1) |
| Receiver effects | none | chain 1–7: gain/NF, kTBF noise, LO offset + phase noise, IQ imbalance + DC, decimation, AGC, ADC quantization/clip |
| Scale | its own `V_fs` (calibrated output) | virtual ADC full scale |

- **Response identity.** `TapResponseId` = content hash of (tap kind, response definition, output rate, center frequency). Work lists, edge tables and narrowband response samples are keyed by it. Changing any virtual-receiver setting cannot change an antenna-port key. This is the tap-isolation check.
- **Separate scenes.** Antenna-port and virtual-receiver work lists are separate whenever their response, clock map, rate, center or scale differ. Sharing is an optimization, allowed only when all of those are identical.
- **Response application.** Narrowband emitters: the response at the emitter offset folds into the amplitude and phase polynomials, and paths below the in-band threshold are culled. Analytic pulses: complex band-limited edge tables (edge ⊛ response, shifted to the offset), built deterministically before their effective boundary. Wideband emitters: filtered inside the resampler before the fractional delay.
- **Stateless kernels.** Render kernels see only the work list and immutable tables. They own no state across blocks.
- **Stateful processes.** Decimation filter history, AGC, phase noise, clock processes and resampler source history live in one owner per channel (`ReceiverChannelState`, or the waveform source on the control plane). They are handed off in block order: block b+1 starts from the state after block b. Parallel or multi-GPU rendering never resets or duplicates that state. Finalization of a channel happens on exactly one owner.
- **Noise.** Thermal noise is added once, after the complete path sum. Its Philox stream is keyed by (seed, receiver entity, `StreamId::receiver_thermal_noise(channel)`), with counter = sample index at the rate where noise is injected (§1.5).
- **Truth.** Truth and consumer-knowledge exports leave from the control plane. They never enter IQ samples, IQ headers or context packets.

### 5.1 Tap response family (settled, prompt 5)

`iqsim_core::TapResponse`. A linear-phase lowpass at complex baseband, f relative to the channel centre, with a Gaussian transition:

```text
|H(f)| = ½·[erf((f + f_c)/(√2σ)) − erf((f − f_c)/(√2σ))]      f_c = (f_p + f_s)/2
H(f)   = |H(f)|·exp(−j2π·f·τ_g)
h(t)   = 2f_c·sinc(2f_c(t − τ_g))·exp(−2π²σ²(t − τ_g)²)
```

- **Definition** (integers, so the identity hash is exact): passband edge f_p (µHz), stopband edge f_s (µHz), stopband attenuation A (milli-dB) and group delay τ_g (ps).
- **σ:** solved so that the passband droop at f_p, ½·erfc(z) + ½·erfc((f_p + f_c)/(√2σ)) with z = (f_s − f_c)/(√2σ), equals 10^(−A/20), by 200 fixed bisection steps on libm `erfc`. Both Gaussian tails count. The far one matters only for very narrow passbands (review fix: f_p = 1 Hz, f_s = 1 kHz, A = 20 dB had given |H(f_p)| = 0.80).
- **Stopband:** |H| ≤ 10^(−A/20) at and beyond f_s, decreasing monotonically. A is a minimum attenuation, not a flat floor.
- **Passband:** droop ≤ 10^(−A/20) at f_p, with no ripple.
- **Transition:** f_p < |f| < f_s, with |H(f_c)| = ½·erf(2f_c/(√2σ)), which is ½ to within the far tail.
- **Group delay:** τ_g at every frequency.
- **Validation:** `0 < f_p < f_s ≤ F_s/2` (anti-alias, compared exactly), 20 ≤ A ≤ 200 dB and 0 ≤ τ_g ≤ 1 ms.
- **Evaluation:** inside f_c, |H| uses the sum of two erf terms. Outside f_c it uses a difference of erfc terms, so the far stopband does not cancel to zero.
- **Truncation:** h is used on |t − τ_g| ≤ T_h = √(13/(2π²σ²)). Because |2f_c·sinc(2f_c t)| ≤ 1/(π|t|), the discarded tail has ∫|h| ≤ e⁻¹³/(13π) < 10⁻⁷. A unit test checks the numerical Fourier transform of the truncated h against H(f) to 2·10⁻⁷.
- **Why this family:** a raised-cosine transition's impulse response decays only as 1/t³. For a 1 MHz transition and 10⁻⁵ accuracy it needs ≈ 100 µs of support, while the Gaussian transition needs ≈ 4 µs.
- **Identity:** `TapResponseId` = SHA-256 of `"iqsim.tap-response.gauss-lowpass.v1\0" ‖ tap kind (u32) ‖ f_p ‖ f_s (i64) ‖ A (u32) ‖ τ_g (i64) ‖ rate num ‖ den (u64) ‖ centre µHz (i64)`, all little-endian. Tap kind codes: 1 antenna port, 2 virtual receiver, 3 source reconstruction (φ of a sampled source, §5.6; not a tap). The same definition on two kinds has different identities.
- **Narrowband fold:** a CW path's amplitude is multiplied by |H(f_off)|, and −f_off·τ_g cycles are added to its phase D0.

**Operator switching approximation (v1, prompt 16).** CW and continuous sources (including injected noise and IQ files) use the response of their own tap and carrier within each emission interval. At add, inject, enable, disable, power change, retune or removal, the first acquisition sample whose retarded emission time reaches the boundary selects the new interval. The switch itself is an ideal step applied to those filtered segments. This omits the tap's transient, including any pre-response, group delay of the step and ringing. It can introduce broadband energy and aliasing. The steady-state stopband and amplitude tolerances do not cover that transient. Use scheduled pulses with edge tables for measurements that require a band-limited switching edge. Scheduled pulse trains retain their emission-time parameters through their entire response.

### 5.2 Work list and CPU kernel (settled, prompt 5)

`iqsim_worklist::BlockWorkList` is one render target and one block. Element types are `#[repr(C)]` with explicit padding, contain no pointers, and use `u32` indices only. Sizes are pinned by a test:

| Type | Bytes | Fields |
| --- | --- | --- |
| `PolyRegisters` | 64 | D0..D3 as `[lo, hi]` u64 pairs |
| `PathSegment` | 248 | delay, coord and phase registers; block u64; `AmplitudePoly` (4 × f32 + `inv_len`); target, coord units and coord source u32; `EmissionRef` (kind, index); `first`, `len` u32 (since prompt 9) |
| `Pulse` | 32 | start and fall_start (Q32.32 target samples, relative to the emission time); amplitude f32; rise and fall table u32; pad |
| `PulseTrain` | 8 | first pulse, count (sorted by start) |
| `CwEmission` | 8 | constant complex envelope |
| `EdgeTableHeader` | 40 | u_lo (Q32.32); first, len, log2_res; plateau (2 × f32); peak f32; pads |
| `SourceWindowHeader` | 24 | first, len, log2_up; peak f32; form (points or chips); pad |
| `ChipWindow` | 32 | level factor f64; first word, chips, newest chip, branch, kernel; pad (§5.6) |

- **Waveform coordinate** `w(k) = F_s·(t_acq(k) − τ(k) − t_ref)`, Q32.32 target samples. `t_acq` comes from the ClockMap, so clock error moves pulse timing. `t_ref` is the origin of the source segment (for a pulse train, its emission time).
- **Rebasing:** |w| and |pulse offsets| < 2³⁰ samples (`MAX_COORD_SAMPLES`). A long-running source gets a later origin, so `w − offset` never overflows i64.
- **Segments (prompt 9):** a `PathSegment` covers the block samples `[first, first + len)` (`len ≥ 1`, `first + len ≤` block length), and its delay, coordinate, phase and amplitude polynomials are in the segment-local index j = k − first over `len` samples (amplitude x = f32(j)·f32(1/len)). A path is one segment per knot-free, budget-meeting interval (§14); segments of one path never overlap. The work-list hash is `iqsim.worklist.v2` and covers `first` and `len`.
- **Coordinate shape (prompt 9):** cubic coordinates are accepted when they are non-decreasing and wrap-free over the segment (`coordinate_is_monotone`): the exact value `D0 + j·D1 + C(j,2)·D2 + C(j,3)·D3` fits i128 at both ends, and the step `Δ1(j) = D1 + j·D2 + C(j,2)·D3` is ≥ 0 at j = 0, at j = len − 2 and, when D3 > 0, at the two integers around the vertex `j* = ½ − D2/D3`, all in checked i128 (overflow rejects). A wrap-free, monotone value between in-range endpoints never leaves the range, so the endpoint checks bound the interior. (v1 accepted only linear coordinates; endpoint checks alone would miss an interior wrap of a curved polynomial.)
- **Kernel:** each worker takes a contiguous chunk and, per segment, the part of the chunk inside `[first, first + len)`; it jumps the coordinate and phase polynomials to where the chunk enters the segment (j = max(k0, first) − first), then steps. Per sample, in this order with separate f32 operations:
  1. `a = c0 + x(c1 + x(c2 + x·c3))`, x = f32(k)·inv_len, from scratch
  2. the envelope: CW constant, or `Σ A_i·(G_rise(w − start_i) − G_fall(w − fall_i))`
  3. `sincos(phase)`
  4. the complex product
  5. `m = a·lsb_per_volt`
  6. `I, Q = (pr·m, pi·m)`, ties-even to i64, checked add
- **Determinism:** every contribution depends only on k and w, never on the chunk, so output is independent of thread count, chunk size and path order. Errors are reported for the lowest failing chunk. Output is identical across 1, 2, 8 threads and chunk lengths 1 and 777 (golden `render/static_scene`).
- **Table lookup:** `d = sat_sub(u, u_lo)`. Below 0 the value is 0. At or past the last point it is the plateau. Otherwise linear interpolation, with the weight taken from the top ≤ 24 fraction bits, which is exact in f32.

### 5.3 Pulse edge tables (settled, prompt 5)

`iqsim_waveform::edge`. For a linear ramp edge e of duration T_r (0 = step), response h and carrier offset f_off:

```text
G(τ) = ∫ e(τ − x)·h(x)·e^{−j2π f_off x} dx
```

The renderer multiplies G by the path's carrier rotation, which equals filtering the RF pulse by H.

- **Construction:** f64 and libm in a fixed order.
  - 8-point Gauss–Legendre on equal panels per grid cell gives ∫g and ∫(x − τ_g)g, followed by prefix sums. Each cell has enough panels that none spans more than half a cycle of |f_off| + 2f_c, so a large carrier offset is never undersampled.
  - `G_i = S(τ_i − T_r) + (1/T_r)·∫_{τ_i−T_r}^{τ_i}(τ_i − x)g dx`, from prefix-sum differences plus one partial Gauss–Legendre cell.
- **Grid:** 1/R target samples with R = 2^log2_res. Every resolution shares the origin `u_lo = ⌊(τ_g − T_h)·F_s·64⌋/64`.
- **Plateau:** the analytic H(f_off), rounded to f32. It is stored as the last point of every table with the same (response, offset), so a finished pulse cancels exactly. The quadrature's own end value must match it to 10⁻⁶ (`PLATEAU_ERROR_BOUND`), which also checks that the quadrature converged; otherwise R is doubled and, at the limit, the build fails (`EdgeError::Quadrature`). (Review fix: taking the plateau from an undersampled base grid gave 0.355 instead of ≈ 0 for a 512 MHz offset at 1 MS/s.)
- **Resolution:** start at R = 64. Build at 2R and measure the linear-interpolation error at every cell midpoint. Double R until the error is ≤ 5·10⁻⁶ of the unit edge height, up to R = 2¹², and fail otherwise.
- **Error budget:** truncation < 10⁻⁷, interpolation ≤ 5·10⁻⁶ (measured, not proven between midpoints) and f32 storage < 6·10⁻⁸. The total is below 10⁻⁵·V_ref, which is §2's below-floor bound.
- **Measured:** the 16 MS/s reference responses need R = 128 for both in-band and −60 MHz offsets (16 691 points). A pulse matches an untabulated Simpson reference to 3.4·10⁻⁶·V in band and 4.3·10⁻⁶·V at −60 MHz.
- **Key:** `EdgeTableKey = (TapResponseId, EdgeShape, offset µHz)`. The output rate and tap are part of the response id.
- **Cache preparation:** tables are immutable. A runtime frequency or response change creates a new key, whose table is built while the work list for the change's effective block is constructed, before that block can render. Blocks already built keep their tables. Eviction is the runtime's job (phase 5).

### 5.4 Virtual-receiver chain (settled, prompt 6)

`iqsim_receiver::chain`. It runs once per channel on the complete reduced i64 sum of the channel's virtual-receiver target. H_rx is already applied to every path before sampling, so the chain never filters the signal by H_rx again. Each stage is switched on by an `Option` in `ChainConfig`. Every stage is f32 with each operation separate and in source order; constants come from f64 + libm on the control plane, rounded once to f32.

| # | Stage | Definition |
| --- | --- | --- |
| 0 | volts | `x = f32(acc) / lsb_per_volt` at the receiver input |
| 1 | front end | `x ·= g`, `g = 10^(G/20)`. The noise figure F feeds stage 2. Off: G = 0 dB, F = 0 dB |
| 2 | thermal noise | `x += Σ_m t_m·w[n + m]`, w = unit-power Philox noise of `ReceiverThermalNoise(channel)` at the channel sample index. `t_m = σ_w·T·h(τ_g + (m − c)T)`, m = 0..L, `L = 2⌈T_h/T⌉ + 1`, c = (L − 1)/2, `σ_w = √(N₀·F_s·R₀)`, `N₀ = k·T₀·F·g²` (k = 1.380649·10⁻²³ J/K, T₀ = 290 K). Output power is N₀·B_n with B_n = ∫\|H_rx\|² df |
| 3 | LO offset | `x ·= e^{−j2π·φ(n)}` with `φ(n) = phase_at(Δf, ClockMap.instant(n))` plus, for an oscillator-coupled LO (§3.3, prompt 15), `carrier_phase(f_c, e(θ_n))`; exact modular phase (§1.6). Phase noise: stub (`PhaseNoise::None`) |
| 4 | IQ, DC | `I' = I + dc_i`, `Q' = a·(Q·cos φ − I·sin φ) + dc_q`, a = 10^(ε/20), \|φ\| < 45° |
| 5 | decimation | FIR from the §5.1 family at the input rate (τ_g = 0, f_s ≤ output Nyquist), sampled as in stage 2 with unit scale. Output j = Σ_m t_m·x[jM − m] (causal, zero history at start), so it adds (L − 1)/2 input samples of delay. Output rate F_s/M |
| 6 | AGC | per output sample: `y = g·x`, `p += α(\|y\|² − p)`, `g += β·g·(T² − p)/T²`, clamp. Starts at g = 1, p = T². Off by default |
| 7 | ADC | `code = clamp(round_ties_even(x·2^(b−1)/V_adc))`, 2 ≤ b ≤ 16, left-justified (`code << (16 − b)`) in sc16; clips counted. cf32 output is code/32768, or with the ADC off the unquantized `x / V_adc` |

- **Full scales.** V_adc is the per-component clip voltage: a CW tone of power V_adc²/R₀ just reaches it (scenario `adc.full_scale`, a power). The virtual target's accumulator full scale is V_adc/g, so accumulator and ADC share headroom.
- **State ownership and handoff.** One `ReceiverChannelState` per channel owns the decimation history (L − 1 inputs) and phase, and the AGC gain and power. `process(block, first, acc, clock)` requires block b+1 after block b and contiguous sample indices, and rejects anything else (`OutOfOrder`, `Gap`) without changing state; it never resets. Noise carries no state: it is a correlation over counter-indexed white noise, so each block draws its own L − 1 sample lookahead from the counter. The LO phase comes from each sample's acquisition instant. The output is therefore identical for any block split (tested with splits down to 1 sample and with every stage on).
- **Determinism note for the CUDA port.** The chain runs on the host after the global reduction in v1. A device port must keep the f32 operation order above, including the noise and FIR sums in increasing m.

### 5.5 Antenna-port output (settled, prompt 6)

The antenna-port target renders through B_out with its own V_fs (scenario `full_scale`, a power: code 32768 ↔ a CW tone of that power) and the ideal output-device timebase (epoch 0, nominal rate). Its accumulator goes straight to `PortConverter` (§2): no gain, noise, LO, IQ, decimation, AGC or ADC, and no state. A test changes H_rx, gain, NF, noise, seed, clock, LO, ADC, IQ, decimation and AGC one at a time: the antenna-port hash never changes, and the virtual-receiver hash always does.

### 5.6 Continuous sources and the two-stage resampler (settled, prompt 6a)

`iqsim_waveform::continuous` (stage 1), `iqsim_render::farrow_value` (stage 2), `iqsim_runtime::scene` (coordinates and windows; `static_scene` until prompt 9), `iqsim_io::iq_input` (SigMF IQ files).

**Model.** A source is N complex samples x[n] at native rate F_n, normalized so |x| = 1 is full scale (ci16: i/32768; cf32 as stored). Sample n is emitted at `start + n/F_n` on the emitter carrier f_e. The continuous envelope is `x(t) = Σ x[n]·φ(t − n)` (t in native samples), with φ the **source reconstruction response**: the §5.1 family with tap kind `SourceReconstruction` (code 3), zero group delay, default passband 0.8·F_n and stopband F_n (full widths), 80 dB. Its stopband edge ≤ F_n/2 puts every image of the native spectrum at least A dB down. For a target with response H and Δf = f_e − f_c, a path delivers `a·z(w)·e^{jφ(k)}` with

```text
z(w) = Σ_n x[n]·K(w − n),   K(t) = ∫ Φ(ν·F_n)·H(ν·F_n + Δf)·e^{j2πνt} dν
w(k) = F_n·(t_acq(k) − τ − start)          (retarded native coordinate, ClockMap instants)
```

K is φ convolved with h shifted to the offset, exactly as an edge table is the edge convolved with it (§5.3), and it includes H's group delay. The carrier rotation `f_off·t_acq − f_e·τ` is the path's ordinary phase polynomial, so **frequency translation happens at the target rate**, never on native samples: a low native rate can sit anywhere in a wider channel without aliasing.

**Kernel construction** (`ResampleKernel::build`, f64 + libm, fixed order). The frequency integral runs over the band where both responses exceed erfc(8)/2, with 8-point Gauss–Legendre on equal panels (half a cycle of e^{j2πνt} at the largest |t| and at least 8 per σ). Panels double until no tap moves by more than 10⁻⁹ of the largest (`KERNEL_QUADRATURE_BOUND`), up to six doublings, else `Quadrature`. K is truncated to supp φ + supp h, which costs at most ~10⁻⁷·(‖φ‖₁ + ‖h‖₁). Key: `ResampleKey = (φ id, H id, offset µHz)`; ids cover rates, tap kind and centre.

**Stage 1** (`read_window` and `filter_points`, on the host, per source × target × block). z is evaluated on a grid of U = 2^log2_up points per native sample: `z[m] = Σ_i x[⌊m/U⌋ − i]·K((m mod U)/U + i)`, summed in f64 over increasing i (complex products as `xr·kr − xi·ki`, `xr·ki + xi·kr`), each point multiplied by the source's level factor (1, or 1/RMS) and rounded once to f32, so z is near unit scale whatever the recording's raw level. U is the smallest power of two ≤ 256 (32 before prompt 30; only sources of chips, §33.4, exceed 16) with `lagrange6_error(ν_max) ≤ 2·10⁻⁶` (`FARROW_ERROR_BOUND`), `ν_max = min(f_s,φ, |Δf| + f_s,H)/(U·F_n)`; `lagrange6_error` is the worst |interpolated − 1| of a unit tone over 513 values of μ. U = 16 suffices for any content up to native Nyquist (2.8·10⁻⁷).
- **History and halos.** Each z[m] is a pure function of m and the source, so windows of different block splits are bit-identical where they overlap. No filter state is carried: each window reads its own halo (`source_span`) from the immutable source.
- **Boundary padding** (`SourceTimeline`): zeros before sample 0 for every policy (the onset is band-limited by K). After sample N − 1: zeros (`stop`, `zero_pad`) or `x[n mod N]` (`loop`, the seam is sample N − 1 followed directly by sample 0, no gap or crossfade, band-limited by K). `stop` is strict: a block whose retarded coordinate passes N − 1 (`w_max > (N − 1)·2³²`) over the samples the run keeps fails with `SourceExhausted` (the builder's `with_sample_limit` excludes the discarded tail of a final partial block); its filter halo past the end still reads zeros.
- **Pieces (prompt 30a).** A source is locked only while a window's native samples are copied (`read_window`). The points are then computed without it, in any number of pieces and in any order, with the same bits.
- **Points no path reads (prompt 30a).** For chip sources (§33.4) with at least 12 grid points per output sample, only the points that stage 2 reads are computed: m − 2 … m + 3 for every sample of every path on the window, found by stepping the same integer coordinate polynomials as the kernel. The other points are stored as zero, and no path may read them. The window's length and layout do not change. Every other window is computed in full.
- **Windows of chips (prompt 30b).** For a stream that only GPUs render, a window whose native samples all read ±1 goes into the work list as its inputs (`WINDOW_CHIPS`): the chips, one bit each, and the kernel's eight-tap sums (`iqsim_core::ChipTables`, 256 patterns × U branches × groups of eight taps). The device computes `f32(scale · Σ_g sums[g][pattern][branch])` in f64, in the host's group order, so every point has the host's bits. `SourceWindowArena::chip_point` defines a point, and the CPU backend uses it. A stream with a part on the CPU, and a window that reads zeros before the signal starts, keep their points (`WINDOW_POINTS`). `validate()` checks that every chip and table a point reads is there. Work-list hashes cover the form, so they differ between hosts and GPUs. Sample hashes do not.
- **Peak of a chip window.** In both forms it is `scale · max_j Σ_i |K(j/U + i)|`, rounded up to f32. That bounds every point, so headroom, cull and errors do not depend on who filters. The median ratio to the largest point is 1.0008.
- **Group delay.** The target's τ_g only (φ is zero-phase); stage 2 adds none.
- **Lookahead.** A z point reads `i ∈ tap_range()` native samples around it (supp φ + supp h), plus 3 cells of Farrow lookahead. For a recorded file this is known in advance. A live or generated source must count it as filter lookahead for the commit boundary (§4).

**Stage 2** (render kernel, f32). Work-list emission kind `EMISSION_CONTINUOUS` (3) points to a `ContinuousEmission { window }`; windows live in the block's `SourceWindowArena` (`SourceWindowHeader { first, len, log2_up, peak, form }`, 24 bytes, ≤ 2²⁶ points, log2_up ≤ 8). The path coordinate uses `COORD_NATIVE_SAMPLES`: Q32.32 native samples relative to the window's z[0]. Per sample, every operation separate, per component:
1. `u = w << log2_up`, `m = u >> 32`, `μ = f32((u mod 2³²) >> 8)·2⁻²⁴` (exact).
2. For j = 1..5: `c_j = FARROW[j][0]·z[m−2] + FARROW[j][1]·z[m−1] + … + FARROW[j][5]·z[m+3]`, accumulated left to right from the first product.
3. `y = c5`; then `y = c_j + μ·y` for j = 4, 3, 2, 1; then `out = z[m] + μ·y`.

`FARROW` is the power-basis matrix of the 6-point Lagrange interpolator on nodes −2..3, each exact rational rounded to f32 (`iqsim_render::FARROW`). The CUDA port (prompt 20) must use this table, this order, `--fmad=false`, and the same μ extraction. Stage 1 of sampled sources stays on the host in f64. The device port for chips keeps the f64 sum order (groups of eight taps, §33.4), and a port for sampled sources would have to keep the order above.
- `validate()` requires native units for continuous paths (and target units for the others), that `D0 + (len − 1)·D1` of every linear coordinate does not leave i128 (no wrap mod 2¹²⁸, so the endpoints bound the interior), and, from the endpoints, `2 ≤ ⌊w·U⌋` and `⌊w·U⌋ + 4 ≤ len`, so every tap is inside the window.

**Coordinates and rebasing.** At k = 0 the builder computes `F_n·(t_acq(0) − start)` exactly from the Q64.64 instant and the rational rate in i128 (`q64_interval_to_q32`, within one Q32.32 unit), subtracts `F_n·τ` rounded once to Q32.32, and sets that as D0 of a slope-only polynomial. A group of links that share a source, kernel, start, timeline (length and end policy) and level factor gets one window covering all their coordinates plus the Farrow taps and one cell of margin. Each coordinate is then rebased to that window's z[0]. A window above 2²⁶ points is rejected (`WindowTooLong`) before anything is allocated or read. Coordinates stay below a block's worth of samples, so neither 100-day runs nor many loops can overflow.

**Level, headroom and culling.** Path amplitude = Friis volts; the normalization factor (1 for `full_scale`; 1/√(mean |x|²) for `rms`) is applied in stage 1. The envelope bound is `FARROW_LEBESGUE·max|z|·(1 + 10⁻⁵)` from the window itself (for a source of chips its bound above; otherwise max|z| over the computed points, which include every point a path reads, in f64 and rounded up to f32), with `FARROW_LEBESGUE` = 1.3911 ≥ max_μ Σ|ℓ_i(μ)| and 10⁻⁵ for the f32 evaluation; it enters the §2 proof like any envelope peak. Culling is lossless as in §2. A path is dropped before stage 1 when even `Λ·max_n Σ|K|·factor·max|x|` cannot reach ¼ LSB, or when its window's whole source span is padding zeros.

**Error budget** (relative to a component's amplitude): K truncation ~10⁻⁷, quadrature 10⁻⁹, f32 storage 6·10⁻⁸, Farrow ≤ 2·10⁻⁶ at ν_max. **Measured** (`crates/iqsim-runtime/tests/iq_file.rs`, both taps): tone level within 4·10⁻⁷ dB of Friis·|Φ(f_t)|·|H(Δf + f_t)|; frequency within 3·10⁻¹⁰ Hz; native-rate images ≤ 1.6·10⁻⁸; chirp against an independent direct sum with a time-domain Simpson kernel ≤ 2.2·10⁻⁷ of peak; envelope delay ≤ 7.8·10⁻⁷ samples; block splits of 16 000, 4000 and 1777 samples bit-identical.

**IQ files** (`iqsim_io::iq_input`). `.sigmf-meta`: `core:datatype` exactly `ci16_le` or `cf32_le`; `core:sample_rate` finite and > 0, made exact as the shortest round-trip decimal parsed by `iqsim_units` (a scenario `sample_rate` must equal it); `core:version` present; `core:num_channels` 1 if present; `core:sha512` checked if present; captures are objects with non-decreasing `core:sample_start` < N. `.sigmf-data`: one streaming pass in 1 MiB pages (non-empty, a whole number of samples, otherwise "truncated"; cf32 finite) computes SHA-256, per-page SHA-256, peak |x| and Σ|x|² (f64, file order). Rendering reads through an LRU cache of at most 64 pages, and each page is re-hashed when loaded, so a file changed mid-run is an error, never different samples.

### 5.7 Generated periodic sources (prompt 26 step 1)

Resolver 15 adds `waveform = "multitone"` for `always_on`. The required `multitone` table contains a native `sample_rate`, a period N = `period_samples` in 1…2²⁰, and `bins`, an ordered list of 1…64 distinct signed integers with 2·|b| < N. Optional `start` is nonnegative and defaults to truth zero. DC is valid. Each bin has offset b·F_n/N. As with IQ files, choose |b| ≤ 0.4·N for the reconstruction passband. Higher bins approach the stopband and are attenuated even when the output tap is wide.

`MemorySource::generate` materializes one period in increasing n once per emitter in the run plan (16·N bytes). For each multitone bin, reduce (n·b) modulo N to a nonnegative residue r and use phase ⌊2⁶⁴·r/N⌋ with §1.5 sincos. Add (cos, sin) in list order in f64, then divide each component by the bin count. All phases start at zero. Configured power is the full-scale power at that coherent peak before filtering. Use scale 1 and a conservative 1.000001 peak for pre-filter culling.

All paths and streams clone the same `SharedSource`. §5.6 loop padding applies, including zeros before onset, with the default φ and no reset at a block or period boundary. Stage 1 shares windows for compatible paths within a target, retaining the separate reflected groups of §26.9. Each tap filters at its own Doppler-adjusted offset before §5.6 Farrow interpolation and carrier rotation at acquisition instants. There is no native-rate carrier translation.

The §28.1 source lead (reconstruction half-width plus eight native samples rounded up to ps) is the maximum over all generated periods and timed SDR sources. Include it once in the pipeline latency minimum and once when reserving the exclusive dependency endpoint, ahead of survey rounding. Behavior processing still ends at the ordinary target horizon. The resolved scenario records synthesis order, rate, period, start, normalization and response. Replay regenerates the period without a file asset. Private link truth records timing under the generator waveform name. Consumer formats are unchanged.

## 6. Run manifest and replay

A versioned document written alongside every run. It is never part of consumer-visible output.

**Fields.** The initial list is below; what prompt 6 implements is under *Implemented*.

- `manifest_schema_version`, `numeric_contract_version`.
- **build:** package version, git commit and dirty flag, rustc version, target triple, profile, enabled features, `Cargo.lock` SHA-256, CUDA toolkit version and fatbin SHA-256s when the GPU is used.
- **scenario:** the resolved configuration in canonical serialization with its SHA-256, plus the source file paths and their SHA-256s. Canonical form: *proposed* RFC 8785 JSON canonicalization, decided when the manifest is implemented (prompt 9 or 10).
- `seed`, run mode (offline or real time), block length and pipeline depth.
- **backend and partitioning:** recorded for diagnostics. By contract they cannot change sample or truth hashes.
- **event log:** path, SHA-256, record count, first and last ingress sequence, final C.
- **assets:** one entry per external input: `{kind, logical name, resolved path, byte length, SHA-256, format/version}`. Kinds: library item, terrain tile, ground table, geoid grid, antenna pattern, IQ input, calibration table, live recording, live timing/gap record. Live recordings and their timing/gap records become assets when finalized.
- **outputs:** per stream: stream id, tap, sample format, first and last sample index, sample count, SHA-256 of the sample bytes, finalization status. Also the canonical truth-record SHA-256.
- **nondeterministic section** (excluded from every deterministic hash): wall-clock start and end, host, telemetry summary, performance counters, container-file metadata.

**Implemented (settled, prompt 6).** `iqsim_contracts::RunManifest`, schema version 1, unknown fields rejected:

- `numeric_contract_version` (`iqsim_core::NUMERIC_CONTRACT_VERSION`, still 0).
- `build`: package version, rustc release (from `rustc -vV` in `iqsim-runtime/build.rs`), target triple, profile, features (none yet), the SHA-256 of the workspace `Cargo.lock` compiled into the binary, and a **source fingerprint** (SHA-256 over the root `Cargo.toml`, `rust-toolchain.toml`, every crate's `Cargo.toml`, `build.rs` and `src/` files including `third_party/sgp4`, plus the embedded `examples/reference_modeac.toml` and `schema/scenario.schema.json` since prompt 28, by sorted relative path, with lengths). Any source edit, committed or not, is a different build. No git commit is recorded: the fingerprint covers what it would, without git at build time. Replay requires every field to match.
- `scenario`: absolute source path and file SHA-256, the resolved scenario (every default filled in, `iqsim_runtime::ResolvedScenario`) and its canonical SHA-256.
- `seed`, `run_mode`, `block_ps`, `duration_ps`, `assets` (`AssetRegistry`: kind, logical name, path, length, SHA-256, format, metadata SHA-256). Since prompt 6a, each IQ-file emitter registers `<emitter>.data` (kind `iq_input`, format `sigmf/<datatype>`, metadata = the canonical JSON of the datatype, exact rate, N, start, end policy, normalization and factor, reconstruction response and meta SHA-256) and `<emitter>.meta` (format `sigmf-meta`). Large files are hashed in a streaming pass (`register_digest`) and verified the same way (`verify_digests`), `event_log` (always absent until prompt 16), `outputs` (stream, sink, tap, format, output rate, centre, first index, count, SHA-256 of the sample bytes, path, finalized, ADC clip count) and `truth` (path and SHA-256 of the canonical truth record). The truth record (schema 1) has per stream the render and output rates and counts, the output → render index factor, the decimation delay in render samples, the first sample's acquisition instant (ClockMap) and reported label (timestamp clock), and the effective full scale; and per (stream, emitter) link the range, delay (s and render samples), carrier offset, response gain and power at the target plane.
- **Since prompt 7 (manifest schema 2, resolver version 2):** `warnings` (deterministic resolution warnings, e.g. the zero-geoid fallback; replay requires them to match), replay also requires the asset list to equal the one the re-resolved scenario produces (no omitted, extra or edited records), the resolved scenario's `world` (geoid model and file identity, pressure offset), and the `geoid` asset when a grid is configured (§12.5).
- **Since prompt 9 (resolver version 3, truth schema 2; manifest schema unchanged):** the resolved scenario has `platforms` (name, trajectory kind, span, knot count and `trajectory_sha256`, §14.5), and emitters and streams name their `platform` (`position_ecef_m` is the platform's position at truth time 0, or at its trajectory start if later). The built trajectories travel with the resolved scenario but are not serialized; replay re-resolves them from the verified scenario and requires the same fingerprints. The truth record's links are evaluated by light time at the stream's first sample (`range_m` = c·τ, `range_rate_m_s`, `doppler_hz`, `emission_time`, delay, response gain at the Doppler-shifted offset, power) and carry `geometry_fit` (blocks, segments, worst residuals and every split).
- **Since prompt 10 (resolver version 4, truth schema 3; manifest schema unchanged):** the resolved scenario has `antennas` (name and SI model, §15.2; a grid records its file identity) and each platform's `mounts` (antenna, lever arm in m, orientation in degrees) and `airframe` (file identity, cylinders, plates, shadow loss); emitters and streams name their `mount`. Pattern grids and airframe files are assets (kinds `antenna_pattern` and `airframe`, the latter new in `AssetKind`). Truth links gain `antennas` and `geometry_fit.v_ref_volts` (§15.6).
- **Since prompt 11 (resolver version 5, truth schema 4; manifest schema unchanged):** emitters record `behavior`, `entity_id` and, for pulsed behaviors, `pulse` (width, rise, fall in ps), `periodic` (interval, start) or `responder` (source, delay, sensitivity); the resolved scenario has `truth_state_interval_ps`. The truth record gains `behavior` (§16.5). Old truth records are unchanged apart from that section and the schema number: removing it and setting the version back to 3 reproduces the prompt 10 golden digests byte for byte.
- **Since prompt 12 (resolver version 6; truth and manifest schemas unchanged):** emitters may record `ssr_interrogator` (control antenna, control power, scan period, start azimuth, PRI, stagger, jitter, interlace, start, rise, fall) or `mode_ac_transponder` (interrogators, squawk, altitude reporting, MTL, reply delay and jitter, nominal carrier, spread, the drawn `carrier_offset_uhz`, dead time, suppression, ident windows, rise, fall); a transponder's `carrier_uhz` is nominal + offset (§17.4). Both keys are omitted when absent, so earlier resolved scenarios serialize unchanged. In truth, an emission on a non-primary channel carries `channel` (absent for channel 0), and an interrogator's control channel appears as its own link named `<emitter>.control` (§17.3). Every earlier truth and sample golden is unchanged.
- **Since prompt 13 (manifest schema 3, resolver version 7; truth schema unchanged):** `exports` after `truth`: one record per export file `{name, path, format, consumer_visible, sha256}` (unknown fields rejected), sorted by name: `truth.<table>` (`run/truth/<table>.parquet`, format `parquet`, not consumer-visible) for the eight truth tables and `consumer_knowledge` (`consumer/knowledge.json`, format `json`, consumer-visible) (§18). Replay regenerates every export from the re-rendered run and requires the same records (`export "<name>" differs`). The resolved scenario may record `consumer_knowledge` (`survey_error_m` and the drawn `survey_offsets`, ENU metres per interrogator); omitted without `[consumer_knowledge] survey_error`, so earlier resolved scenarios serialize unchanged. Every earlier truth and sample golden is unchanged.
- **Since prompt 15 (resolver 9; manifest, truth schemas unchanged).** The resolved scenario may record `receiver_clocks` (per receiver: entity id, offset, frequency error, drift, random walk, update interval, GPSDO, span, timestamp and LO models), per chain `lo_coupled_uhz` (the coupled LO's f_c), and `network_sinks` (kind, format, endpoint and every transport setting with its default applied). All are omitted when absent, so earlier resolved scenarios serialize unchanged. Output records of network sinks have `path = <configured endpoint>#<stream id>`, the count and SHA-256 that were confirmed (framed: by END_ACK) or sent (VITA-49). Replay re-hashes the same streams. The preview is not an output record. The truth arrivals table gains `render_sample_acquisition_ps` and `render_sample_reported_ps`. Every earlier sample, truth and behavior golden is unchanged.
- **Since prompt 14 (resolver 8).** The resolved scenario includes `latency_budget_ps` (null selects automatic sizing) and `delivery_timeout_ps`. The actual mode is `offline` or `realtime`. Replay verifies either mode through the unpaced pipeline. The effective queue capacity and wall measurements are in `run/telemetry.json` (§19), outside the manifest, consumer files and deterministic hashes.
- **Since prompt 17 (resolver 10; manifest and truth schemas unchanged).** Every library item a scenario uses is an asset of kind `library_item`, logical name `<kind dir>/<name>` (e.g. `platforms/generic_transport`), format `iqsim-library/1`, no metadata (§20). The resolved scenario may record `library`: `items` (kind directory, name, byte length, SHA-256, sorted by directory and name; **not** the path, so a bundle with the same bytes resolves to the same scenario) and `expanded_sha256`, the SHA-256 of the canonical JSON of the expanded scenario. It is omitted when no item is used, so other resolved scenarios change only in `resolver_version`. A run that uses the library also writes `run/expanded_scenario.json` (that canonical JSON) and `run/library/<kind dir>/<name>.toml`, a byte copy of every item laid out as a library root. Both are privileged. Every earlier sample, truth and behavior golden is unchanged, and the converted reference scenario keeps its hashes.
- **Since prompt 22 (resolver 11; manifest and truth schemas unchanged).** The resolved scenario's `world` gains `terrain`: `{model: "smooth_earth"}` without `[terrain]` (and the warning `no terrain loaded: smooth Earth …` in `warnings`), or `{model: "tiles", path, bounds, default_vertical_datum, cache_mib, formats, resolution_m, tiles}` with, per selected tile, its relative and absolute path, format, length, SHA-256, post extent, spacing, shape, vertical datum and its source, and horizontal CRS. Each selected tile is an asset of kind `terrain_tile`, logical name `terrain/<relative path>`, format `dted0`/`dted1`/`dted2`/`geotiff`, metadata = the canonical JSON of its format, extent, spacing, shape, datums and (for MSL tiles) the run's geoid identity (§25.3). Replay verifies every tile's bytes before rendering, re-scans the directory and requires the same selection, so a changed, removed or newly selected tile is rejected; every load during the run re-verifies the hash (§25.4).
- **Since prompt 23f (resolver 12).** The optional resolved `propagation` record holds the effective k, reflection settings and material identity (§26.5). A built-in preset records the P.527 edition and preset name. An external table registers one `ground_table` asset with canonical format and coverage metadata. This appends an asset kind as in prompt 10 and extends the resolved JSON. Manifest schema 3, truth schema 4, scenario schema version 1 and numeric contract 0 remain unchanged. Older scenarios omit the new record and change only in resolver version within the resolved JSON.
- **Since prompt 23k (truth schema 5).** Per-ray fits and propagation diagnostics are privileged (§26.10). Listener receptions include obstruction and applied loss. Manifest and resolver versions are unchanged.
- **Since prompt 29 (resolver 18; truth schema 6 only with an atmosphere).** The optional resolved `atmosphere` record holds the GPS − UTC offset, the troposphere model with its mapping and surface weather, the ionosphere model and the broadcast coefficients (§32). An IONEX file is one `ionex_map` asset (logical name `atmosphere.ionosphere.ionex`, format `ionex/1`). This appends an asset kind as in prompt 10. Manifest schema 3, scenario schema version 1 and numeric contract 0 are unchanged. A scenario without `[atmosphere]` changes only in resolver version and keeps truth schema 5 byte for byte.
- **Since prompt 30 (resolver 19; truth schema 7 only with a constellation).** The optional resolved `gnss` record holds the file version, GPS − UTC offset, power, mask, message coefficients and each satellite's data sets and clock error (§33). The RINEX file is one `gnss_navigation` asset (logical name `gnss.navigation`). This appends an asset kind. A scenario without `[gnss]` changes only in resolver version.
- **Since prompt 31 (truth schema 8 only with a constellation; resolver and manifest schema unchanged).** `gnss.streams` in the truth gains the antenna's track and each satellite's level over time (§33.8). Without `[gnss]` the truth stays byte for byte the same.
- **Since prompt 20 (manifest schema unchanged).** `build.features` is `["cuda"]` and `build.cuda` is `{toolkit, fatbin_sha256, architectures}` when the binary was built with the CUDA backend, whichever backend the run used. `backend.name` may be `cuda`, and `backend` may hold `device` and `fallback` (§23.6). Every new field is omitted when absent, so default-build manifests are unchanged.
- `backend` (name, threads, device, fallback) and `nondeterministic` (wall-clock start/end, host, render seconds) are excluded from `deterministic_sha256`.
- **Canonical JSON (decided, prompt 6):** "iqsim canonical JSON v1": no whitespace, object keys sorted by UTF-8 bytes, serde_json string escaping, decimal integers and serde_json's shortest round-trip floats (`float_roundtrip` is enabled so parsing gives the same bits back). It is RFC 8785 except for float formatting outside 10⁻⁶..10²¹; exact quantities are integers, so they never reach that difference.
- **Run directory:** `consumer/<sink>/<stream>.sigmf-{data,meta}` and (since prompt 13) `consumer/knowledge.json` for consumers; `run/manifest.json`, `run/truth.json` and `run/truth/<table>.parquet` are privileged and never under `consumer/`.

**Replay rules.** `sim replay <manifest>` verifies the build, numeric contract version, resolved scenario, event log and every asset hash before rendering anything. Missing or changed content is rejected. Replay checks the manifest schema, numeric contract version, build identity, scenario file hash, recorded resolved scenario hash, all asset identities and bytes, and the configuration resolved by this build including seed, block and duration. A controlled run also requires journal verification below. It then re-renders into hashing sinks and requires every output record and the truth hash to match. Different builds are not replay. They are compared against stored golden outputs with stated tolerances. Hash algorithm everywhere: SHA-256.

**Library items (prompt 17).** Replay never picks a changed search-path item. The default replay verifies every asset at its recorded path (content), then re-expands the scenario on its own `[library] paths` and requires the same asset list, so a new file earlier on the search path (even with the same bytes) or a removed one is rejected before rendering. `sim replay <manifest> --library-bundle <dir>` (`replay_with`) instead takes library items only from `<dir>`: each recorded item must be `<dir>/<logical name>.toml` with the recorded length and SHA-256 (a logical name must be `<kind dir>/<identifier>`), no item may resolve (through a link) outside `<dir>`, the scenario's paths are ignored, the other assets are verified at their paths, and the asset lists must agree apart from library items' paths. The run's own `run/library` is such a bundle. The run writes it with `create_new`, so two item names that the output filesystem folds together (`Blade`, `blade`) fail the run before rendering.

**Controlled runs (prompt 16).** With `--control`, the privileged journal is `run/events.jsonl` beside the manifest. Each compact Serde JSON record ends with LF. The actor creates the file exclusively, syncs its directory entry, and calls `sync_all` after each append. The manifest's existing `event_log` records the SHA-256 over all bytes, line count, first and last unique ingress numbers, path and final C. Uncontrolled runs have no journal.

- A `request` contains `block`, `client_session_id`, `id`, `command`, `ack` and `duplicate`. Start and stop are ordinary time-tagged actions. Numbering begins at 1, including semantic rejections. A duplicate must match the original decoded command including requested time. It carries the cached ack and consumes no new number. Replay rejects a duplicate with different content. Arrival wall times, transport errors and telemetry stay outside the journal.
- Start requires a waiting run and requested time 0. Stop closes new admissions. A retry or status query still works during draining. The shortest whole-block prefix whose commitment reaches the stop time is delivered, bounded by scenario length and including every reserved block and at least block zero. The stop ack predicts exclusive output indices after decimation. Success requires delivery and sink finalization. The manifest keeps the configured duration, and canonical truth and output counts reflect the drained prefix.
- For both natural completion and operator stop, commands strictly before final C are processed. Each accepted change at or beyond final C gets one `pending` line in ingress order and stays unapplied. The last record is `end` with block count, final C and exclusive sample indices per active stream. A journal without a success manifest is incomplete.
- Replay reads verified bytes once, checks framing and record order, then preflights admissions and behavior without rendering. It verifies outcomes, duplicates, pending records, final boundaries and the regenerated log identity. Both passes restore commands at the recorded reservation count using the logged ingress and effective time directly. This also reproduces trajectory revisions used by earlier jobs. Canonical truth gains `control` with one command and ack per unique request. Session identifiers, retry traffic and wall measurements are excluded. The behavior section and Parquet admissions describe the scheduled-entity subset.

- **Since prompt 24 (resolver 13).** Hardware runs use run mode `hil`. The optional resolved mapping and calibration identities participate in deterministic replay. The separate hardware report is excluded (§27). Manifest schema 3 and truth schema 5 remain current.

## 7. Transport choice, framing and delivery guarantees

Handlers and framing are independent of transport adapters (§9). The adapters are thin, so an alternative transport can be added later without touching handlers.

**Decision for v1 and alternatives** (from the design's transport table):

| Use | v1 choice | Guarantee | Alternatives kept open |
| --- | --- | --- | --- |
| Commands and status | ZMQ ROUTER (sim) / DEALER (clients) | acknowledged, deduplicated, logged | HTTP/WebSocket (§31, same handlers); gRPC if a consumer requires it |
| Operator telemetry | ZMQ PUB | best effort, sequence-numbered, snapshot resync | — |
| Strict software IQ | framed ZMQ ROUTER/DEALER over TCP or IPC | end-to-end acknowledged or the run fails | plain framed TCP, shared memory, DDS: revisit for a concrete integration or measured bottleneck |
| Receiver-interop IQ | VITA-49.2 over UDP | paced production; the consumer detects discontinuities | — |
| Preview | raw ZMQ PUB, sc16/fc32 (GNU Radio ZMQ SUB compatible) | best effort, no header, losses uncounted | — |
| Recording | SigMF files | checked writes, finalized count and hash | — |

This is a design choice to validate with the real consumer and target host, not a throughput claim.

**Control envelope (v1, prompt 16).** One JSON frame with exactly `{schema_version, msg_type, client_session_id, id, payload}`. The published [control schema](control.schema.json) comes from `iqsim_contracts::control` through `cargo xtask schema`. [Client examples](transport.md#operator-control) show the message shapes.

- The ROUTER binds with `ROUTER_MANDATORY`, receive and send HWM 64, 65,536 byte frame limit and 10 ms send timeout. Each poll drains up to 16 requests already queued (`iqsim_control::MAX_BATCH`) and passes them to `CommandHandler::handle_batch`, without waiting for more. Delivery failures are reported. Invalid syntax, envelope or payload returns `error`. A valid command returns `ack` after durable append. Its `rejection` is null on success or contains a reason. The other fields are `effective_ps`, `ingress` and `final_output`.
- Deduplicate on `(client_session_id, id)` for the run, regardless of connection identity. A retry of the same decoded command returns the original outcome. Reuse for a different action, parameter or requested time returns a protocol `error` without a journal entry, ingress number or change to the original result. A `status` query with `command_id` recovers that session's ack. The `snapshot` also carries the latest operator sequence, run state, entity values, recent reception powers, C, behavior progress, ordered sample progress, command delay, delivery progress, margins and failure counts.
- **Group commit and duty cap (prompt 16 review).** The runtime admits a batch in lock holds. A hold stops taking requests once it has lasted 2 ms, then makes one `sync_all` for every record it appended, then releases the lock. Replies follow. The next operator hold starts no earlier than the previous hold's duration after its end, so operator admission occupies at most half of wall time and block reservations take the lock freely in between. A command flood therefore delays acknowledgements and grows batches, but cannot starve the block producer. A synchronous client that waits for each ack is limited to about one command per two hold durations (measured about 85 per second on the development Mac, where `sync_all` is a full device flush). The initial pulse tables are built before the control socket is polled, so the first command after Start does not build them under the lock.
- Operator PUB uses HWM 4, nonblocking sends and monotonically numbered full snapshots, nominally every 25 ms while polling. A gap calls for a status query. Operator endpoints are separate from every consumer IQ endpoint.

**Runtime changes.** The actor validates the prospective timeline in (effective time, ingress) order. A new request that would invalidate an accepted future change is rejected. Frequency and noise commands can warm response caches outside the lock. Admission checks the latest C and timeline again under lock. Scene revisions share immutable table contents keyed by response, shape and offset, and kernels keyed by source response, target response and offset. Nominal and initial Doppler pulse tables are prepared before acceptance. As in §19, a different fitted Doppler offset selects its own table before rendering.

- Operator-supplied powers (set, add and inject) must be in [0, 1,000,000] W. Turn bank magnitude must be in [0.01°, 60°]. These admission limits reduce the risk of accumulator overflow and excessive trajectory refinement. The §2 proof and §14.4 checks still run on each actual block. Admission cannot guarantee future geometry, aggregate headroom or antenna-port clip margins.
- A maneuver appends a speed, straight or turn-to-heading primitive to an existing flight (§13.8). No teleport occurs. Geometry snapshots already handed off are immutable.
- An added entity is a named isotropic CW source on an existing platform. Injection adds a tone or, given a native rate, Philox Gaussian IQ with a source passband edge at 0.4 of native rate, stop edge at Nyquist and 80 dB attenuation. Power is referenced to unit complex power before reconstruction. Entity names and ids cannot be reused. Disable preserves the schedule. Removal retires timers and listening as well.
- Changes to power (primary channel), carrier (all channels), or Mode A squawk (four octal digits) affect future emissions. Scheduled emissions select the half-open parameter interval by emission time, including the entire pulse train. CW and continuous-source intervals use emission-side splits mapped by light time (§14). Empty intervals, including [`i64::MAX`, `i64::MAX`), contribute no path. Each segment uses the target response for its own carrier, subject to the §5.1 switching approximation.

**Strict framed IQ.**

- Session per configured receiver-channel stream, with a dedicated queue per consumer. Fan-out is explicit.
- Handshake: consumer READY.
- Binary message header (versioned): stream/session id, block sequence, first sample index, sample count, datatype and byte order, receiver-reported first-sample timestamp (§3.2), context version. Context carries RF reference frequency, sample rate, bandwidth and gain. No truth fields and no manifest.
- Consumers send cumulative acknowledgements of contiguous blocks. The window is bounded in outstanding bytes and blocks. End-of-stream is an acknowledged final boundary.
- Queueing a message is not delivery.
- Real time: a disconnect, a missing ack, or backpressure past the configured deadline fails the sink and the run. Reconnect never silently resumes a stream as successful.
- Offline: the sender may wait up to its configured operation timeout.
- A reference receiver and a GNU Radio adapter are supplied.
- **Settled (prompt 15).** Protocol `IQSF` version 1 (`iqsim_contracts::iqframe`; wire tables in `docs/transport.md`). One session per configured consumer (routing id = consumer name), covering every stream attached to the sink. The sink binds before rendering and waits `startup_timeout` for every READY. Each block enters a consumer's window (`window_blocks`, `window_bytes`; a block larger than `window_bytes` is an error) only while there is room. In real time, the block's delivery deadline (release + `delivery_timeout`, §19.3) bounds both admission and its acknowledgement. An acknowledgement counts only if the sender handles it by that deadline (it handles messages at every block, every window wait and while finishing); one handled later fails the sink like a missing one. Offline, both bounds are `operation_timeout`. Each consumer's ACKs are checked against what that consumer was sent. END carries per-stream block and sample counts. END_ACK carries the consumer's counts and the SHA-256 of the sample bytes it received, is valid only after END, once, and must equal what was sent. The sink then returns success, within its own `operation_timeout`. A second READY, a disconnect (`ROUTER_MANDATORY` send failure, ZMTP heartbeat 1 s/3 s), an ERROR from a consumer, a stale-session or impossible ACK, an early, repeated or mismatched END_ACK fails the sink permanently. Every connection must send READY, a reconnect included: the sender counts successful ZMTP handshakes (socket monitor, `HANDSHAKE_SUCCEEDED`) against READY messages from any peer. Before ACCEPT only `startup_timeout` bounds a consumer's READY, and connections still silent at ACCEPT are tolerated. After ACCEPT a new connection unannounced for 2 s fails the sink (`finish` waits it out), as does a READY from an accepted consumer. The check compares totals (a ROUTER cannot attribute messages to connections), so it can miss a silent reconnect but never fails a compliant run. A session therefore never resumes over a new connection, even when libzmq reconnects transparently. The reference consumer also ends its session when its connection drops after ACCEPT. It sends ERROR 4 to accepted consumers and never resumes. CLI exit 4.

**VITA-49 over UDP.** *Settled (prompt 15): profile `iqsim-vita49-v1` (`iqsim_contracts::vita49`, `docs/transport.md`): big-endian, data packet type 1 with stream id, TSI = UTC, TSF = real-time picoseconds, five-word header, no class id or trailer, `sc16` one word per sample or `cf32` two; context type 4 with CIF0 bits 31, 29, 27, 23, 21, 15 (change, bandwidth, RF reference, gain, sample rate, data format); MTU 576–9000 (default 1500 → 363 `sc16` samples per packet); context at start, every `context_interval` and on change; separate modulo-16 counts per packet type; stream id = first 4 bytes of SHA-256(`"iqsim.vita49.stream.v1\0"` ‖ stream id).* The interoperability profile is pinned when implemented (phase 5): VITA 49.2 signal data packets with stream id, 4-bit packet count, integer and fractional timestamps (units pinned with the profile, *proposed* UTC seconds + picoseconds), and payload sample count. Context packets carry RF reference frequency, sample rate, gain and bandwidth at a pinned cadence and on every change. MTU is pinned (*proposed* 1500 bytes, jumbo optional). UDP send success proves nothing about delivery. The supplied receiver checks continuity from packet count, timestamp and payload count together, handling count wrap. It reports loss, reordering and duplicates, and fails strict consumption on any gap. *Settled (prompt 15):* a packet is in order within half a sample plus 2⁻⁸ of the predicted spacing (clock error, §3), and the first data packet is checked against the initial context's label and count 0.

**SigMF.** `iqsim_io::sigmf` (prompt 6). Data goes to `<stem>.sigmf-data` (never overwritten), and `<stem>.sigmf-meta` is written only by a successful `finish`, after flush, `sync_all` and a check that the file length equals count × sample size. The meta holds only `core:datatype`, `core:sample_rate`, `core:version` (1.2.0), `core:num_channels`, `core:recorder`, `core:description` (the stream id; since prompt 13 without the scenario name, which is author text and could carry truth) and per capture `core:sample_start`, `core:frequency` and `core:datetime`; the API has no extension fields. `core:datetime` is the timestamp clock's label of the first sample's acquisition instant (§3.2; ideal until prompt 15), as UTC with 12 fractional digits, floored to the picosecond. Sequential writes with every error checked. The sample count and SHA-256 are finalized at close. Truth annotations go to a separate sidecar file, never into the consumer's `.sigmf-meta`. In real time, recording shares the sink deadline and resource budget. Offline recording is unpaced.

**Preview (settled, prompt 15).** One PUB socket per channel (a `zmq_preview` sink is attached to one stream), raw little-endian samples per block, no header, `SNDHWM = queue_blocks`, never blocking. It is fed by the scheduler's bounded `try_send` on its own thread. Drops at the hand-off (`preview_drops`) and at the PUB high-water mark (`preview_publisher_drops`) are counted in telemetry. Per-subscriber drops inside ZMQ are not observable.

**Failure classes** (kept distinct in status, logs and exit codes):

1. Producer underrun: hard error.
2. Strict-sink deadline or delivery failure: hard error.
3. Preview loss: allowed and never blocks required sinks.
4. UDP loss detected by the consumer: reported by the consumer.

## 8. Resource budgeting

- Every sink and device declares resource identities (NIC, disk, USB controller, PCIe link/root) with measured capacities.
- `sim lint` and `sim dry-run` sum concurrent traffic along every shared resource: payload, packet/framing/ack overhead, fan-out copies, and i64 emitter-partition transfers (16 B per complex sample per partition).
- Each resource gets a configured headroom allowance.
- Rough payload limits: sc16 about 30 MS/s per 1 GbE and 300 MS/s per 10 GbE. fc32 halves both.
- Two 20 MS/s sc16 sinks on one 1 GbE link need 1.28 Gb/s before overhead, so they fail the real-time check even though each fits alone.
- Unknown capacity is reported as *unverified*, never as passing.

**Traffic model (settled, prompt 18; `iqsim_scenario::budget`).** Rates are those of real-time pacing. An offline run produces the same bytes more slowly. Bytes are counted block by block, as the sinks send them, over one second of blocks (at least one block, at most 10⁶), and divided by that time. A decimated stream's block b carries output samples ⌈bL/M⌉ to ⌈(b+1)L/M⌉ (L render samples per block, factor M; output j is render sample j·M), so counts alternate where L/M is not whole.

| Sink | Counted per block and stream |
| --- | --- |
| all | payload = output rate (render rate / decimation) × 4 B (`ci16_le`) or 8 B (`cf32_le`) per complex sample, exactly |
| `sigmf` | the payload, written to disk; nothing else |
| `zmq_framed` | per consumer (fan-out copies): one DATA message (72-byte IQSF header frame + payload frame, each with its ZMTP frame header: 2 B up to 255 B, else 9 B) out, and one IQSF ACK message (≈26 B + ZMTP) in, in its own TCP segment |
| `vita49` | packets as the packetizer cuts them: a new packet at each block's first sample and at each context boundary (a multiple of the context cadence ⌊interval × rate⌋, at least 1), and after samples-per-packet at the sink's MTU (§7); each 20 B VRT + 8 B UDP + 20 B IPv4 + 38 B Ethernet; one 60-byte context packet (`vita49::CONTEXT_PACKET_BYTES`) per context interval the samples touch. IPv4 only (lint rejects an IPv6 endpoint or bind address: the sender binds IPv4) |
| `zmq_preview` | one PUB message per block to one subscriber (the publisher cannot know about more) |
| UHD TX | sc16 plus the radio-specific packet estimate in §27. Each mapped port contributes even if it also has a software sink. |
| device transfers | §24.4: per GPU and stream, raw sums (16 B, two i64, per complex sample per emitter partition, device to host), whole-stream output and LO phases, and sums sent for finalization, on every PCIe link the `[[devices]]` entry names and every resource on its `via` chain; empty on the CPU backend. An undeclared resource or a GPU without a known route produces an unverified warning with the transfer rate |

- **TCP** endpoints (`tcp://`): each message (DATA, preview block) is cut into ⌈len / 1448⌉ segments of its own (MSS = MTU 1500 − IPv4 20 − TCP 32 with timestamps). Nothing guarantees that consecutive messages share a segment (a one-block window cannot), so this is exact without coalescing and an upper bound with it. Each segment adds 90 bytes on the wire (TCP + IP + 38 B Ethernet: preamble/SFD 8, MAC 14, FCS 4, inter-frame gap 12). The receiver acknowledges every second segment of a message (rounded up) with a bare 90-byte segment in the reverse direction. **IPC** (`ipc://`) counts only the ZMTP bytes.
- **Directions.** A NIC or PCIe link is full duplex: the larger direction is checked. A disk or USB controller is checked on the sum of both directions.
- **Headroom.** `[[resources]] headroom` is a fraction from 0 to 0.9 (default 0.1). The usable rate is `capacity × (1 − headroom)`. Needing exactly the usable rate fits: the comparison allows 10⁻⁹ relative for f64 rounding.
- **Outcomes.** A resource is *ok* (needed ≤ usable), *over*, *unverified* (no capacity, with traffic) or *unused*. A sink that names no resource is unverified. An unverified resource or sink is a warning, with a measurement step for its kind: `iperf3` for a NIC, `fio` for a disk, the radio vendor's streaming benchmark for USB, `lspci -vv` link width/speed or a CUDA bandwidth test for PCIe.
- **Pacing.** Over budget is a lint **error** in real time and a **warning** offline. The offline warning gives the slow-down (needed / usable × real time) and names any UDP or PUB sinks on the resource: those cannot slow the sender down, so an offline run may still lose data at their consumer. Pacing comes from the file's `run_mode`, overridden by `--realtime`/`--offline` on `sim lint` and `sim dry-run`.
- **Topology (prompt 21).** `[[resources]] via` puts a resource behind a shared one (a GPU link behind its root port): traffic through it also loads the whole `via` chain, sinks' traffic included (§24.4).
- **Refusal.** `sim run --realtime` refuses a scenario whose budget has an error before it opens a sink, creates the output directory or binds a `--control` endpoint (`RunError::Budget`, exit 1). The CLI uses `prepare_run` and records with the same admitted plan. It prints host budget warnings to stderr in both modes. Resource and device declarations are excluded from the resolved scenario and output hashes. Editing the source file changes its SHA-256 and therefore the deterministic manifest hash (§6).

## 9. Crate placement and dependency graph

Shared contracts sit low in the graph, so no runtime ↔ control cycle can form:

```text
iqsim-core ─┬─ iqsim-units ─┬─ iqsim-contracts ─┬─ iqsim-control      (adapters → handler traits)
            │               │                   ├─ iqsim-io ── iqsim-hil
            │               │                   ├─ iqsim-receiver
            │               │                   ├─ iqsim-scenario ── iqsim-behavior
            │               │                   └─ iqsim-runtime     (implements handler traits)
            │               ├─ iqsim-geo ── iqsim-antenna, iqsim-terrain
            │               └─ iqsim-waveform ── iqsim-behavior   (since prompt 12)
            └─ iqsim-worklist ── iqsim-render ── iqsim-render-cuda   (both also → iqsim-receiver: prompts 20, 21)
iqsim-cli = runtime + control + hil + scenario + contracts + io + core + geo + terrain (wiring, editor and reference consumers)
            + iqsim-render-cuda with the `cuda` feature
```

- **iqsim-core:** TruthTime, SampleIndex, SampleRate, `ClockMap` trait and ideal map, commit-boundary time types, fixed point, sin/cos, Philox, the amplitude scale and headroom proof (§2), tap responses and their identities (§5.1), `NUMERIC_CONTRACT_VERSION`. `libm` is a normal dependency since prompt 5, for the control-plane response math only.
- **iqsim-worklist:** the `#[repr(C)]` work-list and edge-table arena types (§5.2). **iqsim-waveform:** the edge-table builder (§5.3). **iqsim-render:** the `Backend` trait and the CPU kernel.
- **Continuous sources (prompt 6a):** the source trait, timelines and the stage-1 kernel in **iqsim-waveform** (`continuous`); window types in **iqsim-worklist**; the Farrow kernel in **iqsim-render**; the SigMF IQ reader in **iqsim-io** (`iq_input`); coordinates, grouping and the reader adapter in **iqsim-runtime**. No dependency edges were added: the runtime adapts the io reader to the waveform trait.
- **iqsim-geo (prompt 7):** vectors, geodetic ↔ ECEF, pseudo-inertial ECI, quaternions, NED/body/antenna frames, the PGM geoid reader, ISA, Gillham and the altitude chain (§12). It reads a geoid file but hashes nothing; the runtime hashes and registers it. No dependency edges were added (proptest is a dev-dependency).
- **Trajectories (prompt 8):** the `Trajectory` trait, maneuvers, routes, tracks (the smoothing spline), derived attitude and appends in **iqsim-geo** (`trajectory`, §13); the scenario → trajectory builder in **iqsim-runtime** (`trajectory`). No dependency edges were added.
- **Light time and fitting (prompt 9):** the light-time solver and the `Lookback` wrapper in **iqsim-geo** (`light_time`, `trajectory::Lookback`); the exact path model, the fitter, refinement and the fit log in **iqsim-runtime** (`geometry`), the work-list builder in **iqsim-runtime** (`scene`, which replaces `static_scene`); segment ranges in **iqsim-worklist**; the segment kernel in **iqsim-render**. No dependency edges were added.
- **Antennas (prompt 10):** patterns, the parametric library, grids, polarization and coupling, airframes and the per-path link gain in **iqsim-antenna** (`libm` added as a normal dependency, already a workspace dependency); phase centres in **iqsim-geo** (`trajectory::Mounted`); resolution, assets and mount plans in **iqsim-runtime** (`antenna`). No internal dependency edges were added (runtime → antenna already existed).
- **Behavior (prompt 11):** `CommitBoundary` and `StreamKind::Behavior` in **iqsim-core**; the engine, events, emissions, the `LinkQuery` trait, the truth log and the library behaviors in **iqsim-behavior** (no new dependencies: the link query is a trait, so behavior needs neither antenna nor runtime code); the `LinkModel` that answers link queries (`link`), the block `Pipeline` (`pipeline`) and scheduled emissions in the scene builder in **iqsim-runtime**. No internal dependency edges were added (runtime → behavior already existed).
- **SSR and Mode A/C (prompt 12):** the standard pulse layouts, reply code bits and decoder in **iqsim-waveform** (`mode_ac`); `Scan` on an antenna `Installation` in **iqsim-antenna** (`link`); auxiliary antennas, emission channels and the pressure-altitude link query in the **iqsim-behavior** engine, the interrogator and transponder in **iqsim-behavior** (`mode_ac`); resolution, the control-channel scene link and the altitude answer in **iqsim-runtime**. **New internal edge: iqsim-behavior → iqsim-waveform**, so the behavior that decides a reply and the renderer's pulse layout share one table of standard timings (waveform depends only on core and worklist, so no cycle can form). `libm` added to iqsim-behavior (a workspace dependency already) for the SLS margin in dB.
- **Reference scenario and exports (prompt 13):** the column-table type and the deterministic Parquet writer/reader in **iqsim-io** (`table`; new external dependencies `parquet` without default features, and `bytes`, §18.1); the truth tables and the consumer-knowledge file in **iqsim-runtime** (`exports`); `StreamKind::SurveyError` in **iqsim-core**. The independent checks live in a new workspace member **iqsim-testtools** (`tests/tools`): SigMF reader, pulse detector, Mode A/C decoder, Gillham table, geodesy, knowledge parser and the bistatic estimator, depending only on `libm` and `serde_json`. `cargo xtask deps` requires that it depends on **no** iqsim crate, normal or dev (it must not share code with what it checks); iqsim-runtime and iqsim-cli use it, and iqsim-testkit, as dev-dependencies only.
- **Receiver clocks and transports (prompt 15):** the oscillator, `OscillatorClockMap`, `SamplingClock`, `ReportedClock` and `StreamKind::ReceiverClock` in **iqsim-core** (`oscillator`); the framed-IQ protocol and the VITA-49 profile codec in **iqsim-contracts** (`iqframe`, `vita49`); the strict framed sender and consumer, the VITA-49 sender and consumer, the preview publisher and subscriber and the GNU Radio bridge in **iqsim-io** (`zmq_framed`, `vita49`, `zmq_preview`, `gr_bridge`), with the new external dependency **`zmq` 0.10** (libzmq built from vendored source by `zeromq-src`, so the C++ toolchain is the only system requirement) initially kept in iqsim-io; clock resolution and the `BlockSink` set in **iqsim-runtime** (`clocks`, `sinks`); `sim receive` and `sim bridge` in **iqsim-cli**. **New internal edges:** iqsim-cli → iqsim-io and iqsim-cli → iqsim-core (both already transitive through the runtime). The independent VITA-49 parser is in iqsim-testtools (`vita49`, no iqsim dependency).
- **CUDA backend (prompt 20, §23):** kernels, the FFI host module and backend selection in **iqsim-render-cuda**, with the new external dependency **cudarc 0.19** (optional, the `cuda` feature; only dependency `libloading`). **New internal edge: iqsim-render-cuda → iqsim-receiver**, so the device finalizer reads and commits the one `ReceiverChannelState` (receiver depends only on core, units and contracts, so no cycle can form). The runtime still does not depend on the CUDA crate: the CLI passes a `RunBackend` and registers the build identity.
- **Multi-device partitioning (prompt 21, §24):** the `RenderDevice` trait, `CpuDevice`, assignments, splitting, exact reduction, device finalization and the synthetic benchmark lists in **iqsim-render** (`device`, `synthetic`); `RenderDevice for CudaBackend`, CUDA streams and device-list selection in **iqsim-render-cuda**; the planner, memory plan, transfers, `DeviceSet` scheduling and the device benchmark in **iqsim-runtime** (`partition`, `pipeline`, `bench`); the sink benchmark in **iqsim-io** (`bench`); `[[devices]]`, `via` and device transfers in **iqsim-scenario** (`budget`). **New internal edge: iqsim-render → iqsim-receiver**, so every device finalizes through one `RenderDevice` interface with the one `ReceiverChannelState` (receiver depends only on core, units and contracts, so no cycle can form). No new external dependency.
- **Terrain (prompt 22, §25):** the DTED and GeoTIFF readers, the tile index, the cache, queries, profiles, the ground surface (`TerrainGround`) and the synthetic writers in **iqsim-terrain** (existing edges to core, units and geo; new external dependency **tiff 0.11** with only its `deflate` and `lzw` features, and the existing workspace `sha2`, `hex` and `libm`); the `Ground` trait's fallible heights and surface derivatives and the terrain-following clamp in **iqsim-geo** (`trajectory`); resolution, the `terrain_tile` assets, the smooth-Earth warning and the dry-run coverage in **iqsim-runtime** (`terrain`, `dry_run`). No internal edges were added (runtime → terrain already existed).
- **Libraries (prompt 17):** loading, expansion, the multi-file diagnostic span space (`Sources`) and scenario-template instantiation in **iqsim-scenario** (`library`, §20), which now reads library files itself (std only); hashing, the asset records, the run's bundle and bundle replay in **iqsim-runtime**; `sim new` and the template search path in **iqsim-cli**. No new dependency or edge.
- **iqsim-receiver:** the virtual-receiver chain and the antenna-port conversion (§5.4, §5.5). **iqsim-io:** SigMF and UTC labels (sha2, serde_json). **iqsim-runtime:** scenario resolution, the bounded pipeline and pacer, truth record, manifest and replay (sha2, serde, serde_json, hex, libm; a `build.rs` that only runs `rustc -vV`).
- **iqsim-contracts:** pure data and pure encode/decode, with no sockets, files or simulation logic (serde, serde_json, sha2, hex since prompt 6). It holds:
  - the control envelope, commands, acks and status
  - the handler traits (`CommandHandler`, `StatusProvider`)
  - telemetry records
  - the IQ frame header and context, and the VITA-49 profile constants
  - the run-manifest schema
- **iqsim-control (prompt 16)** uses the existing workspace `zmq` and `serde_json` for ROUTER and PUB, with `zmq` also used by the CLI integration test. **iqsim-contracts** uses the existing `schemars` dependency for the published schema. The runtime implements the transport-independent handler traits. No new internal dependency edges.
- **iqsim-io:** sinks that use contracts framing.
- **iqsim-runtime:** implements the handlers and owns the commit actor, pipeline and replay. It never depends on control or HIL.
- **iqsim-cli:** wires runtime to adapters.
- `cargo xtask deps` enforces the forbidden edges.

- **iqsim-hil** implements TX device operations and calibration. The CLI adapts the session to the runtime hardware sink trait. Pure radio data lives in contracts (§27).

## 10. Proposed tolerances and decisions phase 1 must settle

**Proposed tolerances**

| Item | Proposed | Settled by |
| --- | --- | --- |
| Carrier phase error (above null floor) | ≤ 0.01 rad (**settled**). Time representation contributes < 10⁻²⁰ rad, polynomial quantization < 6.9·10⁻¹⁹ rad (§1.3), so the full budget goes to fitting. | prompts 1–2 |
| Delay error | ≤ 0.001 samples (**settled**). Time representation contributes < 2⁻⁶⁴ ps, polynomial quantization < 4.7·10⁻¹⁰ samples (§1.3). | prompts 1–2 |
| Acquisition-instant representation error | < 2⁻⁶⁴ ps, floor (**settled**) | prompt 1 |
| Amplitude error (above null floor) | ≤ 0.01 dB (**settled**) | prompt 2 |
| Null floor | V_ref · 10⁻² (−40 dB) (**settled**; V_ref defined in §2) | prompt 2 |
| Absolute complex-gain error below floor | ≤ 10⁻⁵ · V_ref (**settled**; continuous with the relative bound at the floor) | prompt 2 |
| sincos max abs error | ≤ 3·10⁻⁷ (**settled**; measured 5.98·10⁻⁸) | prompt 2 |
| Power check | ±0.1 dB vs closed-form link budget (**tested**, prompt 6: worst 0.0004 dB over six tones and both taps) | phase 2 |
| Noise floor check | ±0.2 dB vs kTBF·NF (**tested**, prompt 6: total −0.037 dB, Welch passband −0.036 dB) | phase 2 |
| Diffraction check | ±0.1 dB vs independent P.526 (**tested**, prompt 23c, §26.2) | phase 8 |
| Out-of-band in-band level | ±0.1 dB vs selected H_rx/B_out (**tested**, prompt 6) | phase 2 |
| Doppler and phase | moving CW emitter's phase within the carrier-phase bound of the analytic solution (**tested**, prompt 9: 1.8·10⁻⁷ rad worst over six blocks through closest approach; frequency within 2.2·10⁻⁵ Hz) | phase 3 |
| Determinism | identical hashes (CPU, GPU models, split/unsplit) | always |

**Decisions phase 1 must settle** (record the outcome here, then bump to contract version 1):

1. **Settled (prompt 1).** `SampleRate` bounds: den ≤ 2³², num ≤ 2⁴⁸, rate ≤ 1 GS/s, enforced at construction after reduction. The u128 no-overflow proof is in §1.2.
2. **Settled (prompt 1).** `AcqInstant` is a fixed 2⁻⁶⁴ ps fraction (floor). `ChannelTimebase::index_to_time` also returns the exact rational remainder. The inverse map returns an index only, and the caller gets the offset by exact Q64.64 subtraction (§3.1).
3. **Settled (prompt 2).** `MAX_BLOCK_LEN = 4 801 281`. Quantization error < 2 output LSB: < 4.7·10⁻¹⁰ samples of delay and < 6.9·10⁻¹⁹ rad of phase (§1.3). The true delay keeps a 2 LSB margin from the Q32.32 range ends.
4. **Settled (prompt 2).** sin/cos uses a 1024-entry f32 table, a 24-bit remainder, sin δ to the cubic term and cos δ to the quadratic, and an integer Taylor table builder (§1.5).
5. **Settled (prompt 2).** Subnormals are preserved on both backends (CPU default, CUDA `-ftz=false`) (§1.4).
6. **Settled (prompt 2).** `OffsetFrequency` is an i64 in 2⁻³² Hz, with exact floor-mod phase from Q64.64 time (§1.6).
7. **Settled (prompt 2).** R₀ = 50 Ω RMS, S = 40, headroom limit L = 2⁶², null floor V_ref·10⁻² with V_ref defined per link and block, and below-floor absolute bound 10⁻⁵·V_ref (§2).
8. **Settled (prompt 3).** Philox4x32-10 with the SplitMix64-finalizer key mix (injective within a seed), counter (sample index, sub-index), the `StreamKind` registry, the in-house f32 `ln` and the unit-power Box-Muller noise (§1.5).
9. **Settled (prompts 11 and 16).** Round C up to the picosecond grid. Commands at equal times precede entity events in ingress order (§4).
10. **Settled (prompt 9).** Error-budget sampling and refinement: cubic interpolation on Chebyshev–Lobatto nodes, 15 check points per interval against the exact model, acceptance at a quarter of every budget, conservative halving up to `MAX_REFINE_DEPTH` = 12 with an explicit failure beyond it, and splits first at trajectory knots mapped to receive time (§14.3). Point checks are diagnostics, not a proof between points; the factor 4 is the margin for f⁽⁴⁾ varying across an interval.

Later phases pin these with the implementation: the manifest canonical encoding, the VITA-49 profile (timestamp units, MTU, context cadence) and the strict-sink window defaults.

## 11. Scenario quantities and files

Scenario files are TOML, read by `iqsim-scenario` into types from `iqsim-units`. `schema/scenario.schema.json` is generated from those types (`cargo xtask schema`), and a test fails when it is stale.

### 11.1 Quantity text

- A quantity is a string: a number, optional whitespace, then a **case-sensitive** unit (`"1090 MHz"`, `"1090MHz"`; `"1090 mhz"` is an error because `mHz` and `MHz` differ).
- The number is `[+-]digits[.digits][e[+-]digits]` with at most 38 significant digits. It is parsed as an **exact decimal**, never through an intermediate f64.
- A bare TOML number where a unit is required is rejected, and the message suggests a spelling. Latitude and longitude are the exception: a bare number is decimal degrees.

### 11.2 Representations

| Type | Units | Representation | Rule |
| --- | --- | --- | --- |
| `Frequency` | Hz, kHz, MHz, GHz | i64 µHz (±9.2 THz) | exact; finer than 1 µHz is an error |
| `SampleRate` | S/s, kS/s, MS/s, GS/s | `iqsim_core::SampleRate` | exact reduced rational; core bounds (§10 decision 1) |
| `Duration` | s, ms, us/µs, ns, ps | `TruthDuration` (i64 ps) | exact; finer than 1 ps is an error |
| `DataRate` | b/s, kb/s, Mb/s, Gb/s, B/s, kB/s, MB/s, GB/s | u64 bit/s | exact; SI prefixes (×1000); B = 8 b |
| `Power` | W, mW, dBm, dBW | f64 W, ≥ 0 | dB via `libm::exp10` |
| `Gain` | dB, dBi | f64 dB | both stored as dB |
| `Distance` | m, km, ft, nmi | f64 m | ft = 0.3048 m, nmi = 1852 m |
| `Speed` | m/s, km/h, kt, ft/min | f64 m/s | kt = 1852/3600 m/s; ft/min = 0.3048/60 m/s |
| `AngularRate` | deg/s, °/s, rad/s | f64 deg/s | |
| `Acceleration` | m/s², m/s^2, g | f64 m/s² | g = 9.806 65 m/s² |
| `Jerk` | m/s³, m/s^3 | f64 m/s³ | |
| `Angle` | deg, °, rad, DMS | f64 deg | |
| `Pressure` | Pa, hPa, mbar, inHg | f64 Pa, signed | inHg = 3386.389 Pa (conventional); mbar = hPa |
| `Altitude` | m, km, ft, nmi + reference, or `FLnnn` | f64 m + `AltitudeRef` | reference required |

- `Display` output parses back to the same value for every value parsed from text. A `SampleRate` prints as an exact decimal (`2.5 S/s`). Only a rate built in code with a non-decimal denominator prints as `num/den S/s`. A flight level prints as `FLnnn`.
- Float types apply decimal unit factors exactly (km, mW, ft, nmi) and round once to f64 with the correctly rounded std parser. km/h and kt then divide once by 3600. The f64 bits are therefore the same on every platform.
- **Altitude references:** `MSL`, `AGL`, `ellipsoid` (alias `HAE`). `FLnnn` is a pressure altitude in the ISA standard atmosphere (1013.25 hPa datum) and stores `AltitudeRef::PressureStd` with nnn × 30.48 m. It is not a geometric height. Converting it to geometry needs the ISA model and any local pressure offset (plan, "Mode C altitude"), so it accepts no other reference.
- **DMS:** `D°M'S"` (also `′ ″`, `º`) or ASCII `DdMmSs`. Minutes and seconds are below 60, only the last component may have a fraction, and only the degrees may carry a sign. Latitude and longitude also take an **upper-case** hemisphere letter as a prefix or suffix (N/S, E/W), which cannot be combined with a sign. Lower case is excluded because `s` is the seconds marker.

### 11.3 Positions and MGRS

- A position is a table `{ lat, lon, alt }` or `{ mgrs, alt }` on WGS84. Giving both forms, or only one of lat/lon, is an error.
- An MGRS reference names a grid square. **A scenario position is the square's south-west corner** (NGA convention). `Mgrs::center()` is also available, and it is GeographicLib's representative point.
- The decoder uses WGS84 "AA" lettering. Column sets follow the zone mod 3, and row letters start at F in even zones. The 2000 km northing cycle is chosen by requiring the **100 km block** (not the digit square, so validity does not depend on precision, as in GeographicLib) to meet its latitude band, with 0.01° slack. A southern-hemisphere block must lie south of the equator. Zones 32X, 34X and 36X are rejected. Whitespace is ignored and letters may be lower case.
- The UTM inverse uses Karney's (2011) Krüger series to n⁶ and Newton iteration, all through `libm`. It agrees with GeographicLib GeoConvert to 5·10⁻¹² ° and with PROJ to 5·10⁻¹³ °, which is the print precision of the reference files.
- Polar UPS references (bands A, B, Y, Z) are rejected as not supported.

### 11.4 Scenario file rules

- Every table uses `deny_unknown_fields`. The top level requires `schema_version = 1`, `metadata.name`, `epoch`, `seed` and `run_mode` (`offline` or `realtime`).
- **Epoch:** a TOML offset date-time (or the same text as a string) in UTC (`Z` or `+00:00`), with fractional seconds to 1 ns. It is stored as POSIX seconds plus nanoseconds. A leap second (`:60`) is rejected.
- **Seed:** a TOML integer from 0 to 2⁶³−1.
- **Names:** entity names (platforms, emitters, receivers, antenna ports, sinks, resources) share one namespace and match `[A-Za-z0-9][A-Za-z0-9_-]*`. Mount names are unique within their platform, and channel names within their receiver. Library references (behaviors, waveforms) may also contain `.` and `/`. They are not resolved yet. Since prompt 10 a mount's `antenna` must name a `[[antennas]]` entry or the built-in `isotropic`.
- **Lint checks:** references name an entity of the right kind, and a mount reference names a mount on the referenced platform. Emitter and centre frequencies are positive. Each channel's H_rx and each antenna port's B_out has 0 < bandwidth < stopband ≤ complex sample rate, compared exactly as µHz·den against 10⁶·num; the stopband defaults to the sample rate, so a bandwidth equal to the rate is an error (prompt 6; prompt 4 allowed it). Attenuation is 20–200 dB and group delay 0–1 ms. A `fixed_offset` clock or LO has an `offset` and an `ideal` one has none. Render duration and block are positive. A receiver has at least one channel.
- **Pacing (prompt 14).** Optional `[render]` fields `latency_budget` and `delivery_timeout` are positive durations with units (§19). `sim run` requires exactly one of `--offline` and `--realtime` (`sim lint` and `sim dry-run` take at most one, for the budget, §8). This explicit mode overrides the file's mode, so both modes can use identical scenario bytes.
- **Render and receiver fields (prompt 6).** `[render] duration, block` (default 1 ms; a whole number of samples at every rate, at most `MAX_BLOCK_LEN`). Per channel and antenna port: `response = { stopband, attenuation, group_delay }` (passband edge = bandwidth/2, stopband edge = stopband/2, floored to µHz; defaults rate, 80 dB, 0). Per channel: `front_end = { gain, noise_figure }`, `thermal_noise` (default true), `clock = { model = "fixed_offset", offset }` (an ideal map with a later epoch), `lo = { model = "fixed_offset", offset }`, `iq = { gain_imbalance, phase_skew, dc_i, dc_q }` (DC as a fraction of full scale), `decimation = { factor, bandwidth, stopband, attenuation }` (defaults 0.8 and 1.0 × output rate, 80 dB), `agc = { target, attack, step, min_gain, max_gain }` (defaults −12 dB FS, 0.01, 0.01, ±40 dB) and `adc = { full_scale, bits, enabled }` (defaults 0 dBm, 16, true). Per antenna port: `full_scale` (default 0 dBm). Per sink: `format = "ci16_le" | "cf32_le"`.
- **IQ-file emitters (prompt 6a).** `waveform = "iq_file"` with `iq_file = { path, start, end, normalization, sample_rate, response }`. `path` names the `.sigmf-meta` or `.sigmf-data` file, or their common stem, relative to the scenario file. `start` is the emission time of sample 0 (default 0, not negative). `end` is `stop` (strict: the recording must cover the run), `zero_pad` or `loop`, and it is required. `normalization` is `full_scale` (`power` is the power of a |x| = 1 sample) or `rms` (`power` is the recording's mean power), and it is also required. `sample_rate` is optional and must equal the recording's. `response = { bandwidth, stopband, attenuation }` is φ (defaults 0.8 × rate, 1 × rate, 80 dB). The emitter `frequency` is the RF frequency of the recording's 0 Hz. Lint requires an `iq_file` table exactly when `waveform = "iq_file"`, a non-empty path, a non-negative start, and a valid response (checked against `sample_rate` when given). The recording itself is checked at resolution.
- **Earth model (prompt 7).** `[world] geoid = { path }` (a GeographicLib PGM grid, relative to the scenario file) and `pressure_offset` (a `Pressure`, QNH − 1013.25 hPa, default 0). Lint requires a non-empty path and |offset| ≤ 200 hPa; the grid itself is read at resolution (§12.5, §12.6).
- **Trajectories (prompt 8).** `[platforms.trajectory] kind = "static" | "maneuvers" | "route" | "track" | "ground"` (default static; §13). Fields:
  - `start` (initial truth time, default 0 s), `heading` (initial track) and `speed`, for maneuvers, route and ground;
  - `attitude = { heading, pitch, roll }`, static only;
  - `angle_of_attack` and `wind = { speed, from }`, for the airborne kinds (maneuvers, route, track);
  - `limits = { bank, roll_rate, accel, jerk, vertical_accel, vertical_jerk, climb_rate }`, for moving kinds;
  - `[[…maneuvers]] { kind = straight | turn | climb | speed, duration, rate, bank, direction, heading, by, vertical_rate, angle, altitude, speed }`;
  - `[[…waypoints]] { lat, lon, alt, speed }`;
  - `points = [{ time, lat, lon, alt }]` and `smoothing` (τ), for tracks.

  Lint rejects:
  - a field its kind does not use;
  - a missing required field: heading and speed for maneuvers; speed for route and ground; at least one maneuver or waypoint; a ground trajectory needs exactly one of maneuvers and waypoints;
  - a `position` on a track (it starts at its first point), or a missing `position` on any other kind (`position` is optional in the schema since prompt 8);
  - a maneuver without exactly one rate (rate/bank or vertical_rate/angle) and one end (duration/heading/by or altitude/duration), or a turn by duration or angle without `direction`;
  - a non-positive limit, a bank outside (0°, 80°), or a speed below 1 m/s;
  - for ground trajectories, a non-AGL altitude or a climb;
  - fewer than two track points, or times that do not strictly increase.

  Geometric feasibility (a waypoint inside the turn circle, an unreachable altitude) is checked when the trajectory is built at resolution.
- **Antennas, mounts and airframes (prompt 10, §15).** `[[antennas]] { name, kind, … }` with kind `isotropic | short_dipole | half_wave_dipole | monopole | blade | ssr | dish | patch | array | grid` and the fields of §15.2; mounts `{ name, antenna, lever_arm = { x, y, z }, orientation = { yaw, pitch, roll } }`; `platforms.airframe` inline or `{ path }` (§15.5). Lint rejects: the name `isotropic` and duplicate antenna names; a field the kind does not use, or a missing required one (`height` for monopole, `beamwidth` for ssr, `diameter` for dish, `path` for grid, `element` and at least one of `elements` for array); an array element that is not a declared non-array antenna; sizes outside (0, 1000 m]; a beamwidth outside (0°, 90°); unless −30° ≤ cutoff < peak < 60°; a control fill outside [−60, 0] dB; efficiency outside (0, 1]; exponent outside (0, 100]; an element gain outside [−200, 60] dB; a body coordinate beyond ±1000 m; an airframe with both `path` and inline fields, or neither a fuselage nor plates; a fuselage radius outside (0, 1000 m] or with coincident ends; a plate with fewer than 3 corners; a shadow loss outside [0, 200] dB; an empty path; a mount naming an unknown antenna. Grid and airframe files are parsed and validated at resolution (non-planar or non-convex plates there).
- **Behaviors (prompt 11, §16.4).** `behavior = "always_on" | "periodic" | "responder"`. `always_on` takes `waveform = "cw" | "iq_file" | "sdr_rx" | "multitone"`; `periodic` and `responder` take `waveform = "pulse"` with `pulse = { width, rise, fall }` (rise and fall default 50 ns, each at most 1 ms). `periodic = { interval, start }` (start default 0) goes exactly with `behavior = "periodic"`, and `responder = { source, delay, sensitivity }` exactly with `behavior = "responder"`. `[truth] state_interval` sets the entity-state snapshot interval (default 100 ms). Lint rejects: an unknown built-in behavior; a waveform the behavior does not take; a `pulse`, `periodic` or `responder` table without its key, or the key without its table; width ≤ 0, rise outside [0, min(width, 1 ms)], a width under 50 ns without an explicit rise (the default rise would exceed it), fall outside [0, 1 ms]; interval ≤ 0, start < 0; a responder source that is itself, not an emitter, or not pulsed; delay < 0; state_interval ≤ 0. A behavior or waveform that is a library path (contains `/` or `.`) is not checked by lint; resolution rejects it.
- **Additional waveform choices (prompt 26, §29).** `periodic` also accepts `adsb`, `dme` and `radar`. `responder` also accepts `mode_s_reply` and `dme`. `always_on` also accepts `am`, `fm`, `psk` and `qam`.
- **SSR and Mode A/C (prompt 12, §17).** `behavior = "ssr_interrogator"` takes `waveform = "mode_ac_interrogation"` and `[emitters.ssr_interrogator] { control_antenna, control_power, scan_period, start_azimuth, prf, stagger, jitter, interlace, start, rise, fall }`; `behavior = "mode_ac_transponder"` takes `waveform = "mode_ac_reply"` and `[emitters.mode_ac_transponder] { interrogators, squawk, altitude_reporting, mtl, reply_delay, reply_jitter, carrier_spread, dead_time, suppression, ident = [{ at, duration }], rise, fall }`. Each table goes exactly with its behavior. Lint rejects: an interrogator without a mount (its sum antenna), an unknown control antenna, a frequency outside 1030 ± 0.2 MHz, scan_period ≤ 0, start < 0, jitter < 0, prf below 0.1 Hz, a stagger entry or jitter beyond ±1/prf, a shortest interval (1/prf + most negative stagger − jitter) below 23.8 µs (P1 → P3 of Mode C plus P3, plus 2 µs); a squawk that is not four octal digits; an interrogator name that is not an emitter or not an `ssr_interrogator`; reply_delay ± reply_jitter (defaults included) outside 2.5–3.5 µs, reply_jitter outside 0–50 ns, an MTL that is not a positive power, dead_time outside 0–125 µs, suppression outside 25–45 µs; frequency ± carrier_spread (default 1 MHz) outside 1090 ± 3 MHz; an ident window with a negative start, a duration outside 15–30 s or an end beyond the time range; and for both, an edge outside [0, 1 µs] or rise + fall above twice the half-amplitude pulse duration. `interrogators` omitted means every `ssr_interrogator`; an explicit empty list means none. A `responder` may now answer any pulsed behavior (on its primary channel only, §16.4).
- **Consumer knowledge (prompt 13, §18.2).** `[consumer_knowledge] { survey_error }` (optional table; unknown keys rejected). Lint rejects a survey error outside 0 m – 10 km.
- **What `sim run` supports (prompt 6, updated in prompts 7, 8, 9, 10 and 11).** Static and moving platforms of every trajectory kind (since prompt 9): every trajectory is built at resolution, extended straight and level to the run end if its plan ends earlier, and rendered through light time (§14); MSL heights add the geoid height (0 without a grid), flight levels resolve through the inverse pressure-altitude chain, and AGL heights are above the terrain surface with `[terrain]` (since prompt 22, §25.6), otherwise above the ellipsoid (the explicit smooth-Earth fallback); antennas, mounts and airframes are applied (§15, since prompt 10); emitters use `behavior = "always_on"` with the built-in `waveform = "cw"`, `"iq_file"` (prompt 6a), `"sdr_rx"` (§28) or `"multitone"` (§5.7), or `behavior = "periodic"` or `"responder"` with `waveform = "pulse"` (prompt 11), or `"ssr_interrogator"` and `"mode_ac_transponder"` with their Mode A/C waveforms (prompt 12), plus the choices in §29 and §30. SigMF, `zmq_framed`, `vita49` and `zmq_preview` sinks are written (since prompt 15; before it only SigMF), and a stream's sinks must agree on the format. Anything else is a resolution error, never a silent default.
- **Library references (prompt 17, §20).** `[library] paths` (strings, relative to the scenario file unless absolute; each must be a directory). Platforms take `template` and `emitters` (an array of emitter tables without `platform`); emitters and `[[antennas]]` entries take `preset`; receivers take `profile`; a mount, control-antenna or array-element name that is neither declared nor `isotropic`, and an emitter `waveform` that is not built in, are library names when the scenario has library paths. Every library name is a plain identifier. The checks of this section run on the expanded scenario; diagnostics name the file that supplied the offending value.
- **Diagnostics:** `file:line:col: error: message` (or `warning:`) with 1-based lines and columns counted in characters, then the source line with a caret under the span. Duplicates add a `note:` at the first definition. Since prompt 18 a diagnostic may end with `  = help: …` (continuation lines indented to the text), saying how to fix it: an unknown reference lists the declared names of its kind, and a duplicate says which names share the namespace. `sim lint [--realtime|--offline] <FILE>` also prints the advisories of §21 and the budget of §8. It prints `FILE: ok` when clean, `FILE: ok (N warnings)` with warnings only (both exit 0), and `FILE: N errors, M warnings` on errors (exit 1). An unreadable file is exit 1, and a usage error exit 2.
- **Resources (prompt 18).** `[[resources]] { name, kind = "nic" | "disk" | "usb" | "pcie", capacity, headroom }`. `capacity` is a data rate, a NIC's or PCIe link's per direction. `headroom` is a fraction from 0 to 0.9, default 0.1; lint rejects one outside that range, and NaN.
- Clock and LO models (`{ model = "ideal" }`), sinks and resources are placeholders that later prompts extend. Resource capacity is optional, and a missing capacity is reported as unverified (§8).
- **Receiver clock tables (prompt 15).** A receiver may have `clock = { offset, frequency_error_ppm, aging_ppb_per_day, random_walk_per_sqrt_s, update_interval, gpsdo = { time_constant, pps_noise } }` (offset ≥ 0; \|ppm\| < 1953; \|aging\| ≤ 10⁶ ppb/day; random walk 0 to 10⁻³ /√s; update interval 1 µs to 1 s, default 100 ms; GPSDO τ ≥ 20 update intervals, default 100 s; PPS noise ≥ 0, default 20 ns), `timestamp = { model = "ideal" | "sample_counter" | "independent", offset, frequency_error_ppm }` (its own ppm only when independent) and `lo = { coupling = "oscillator" | "independent", frequency_error_ppm }` (own ppm only when independent). These are receiver-wide, shared by every channel. They are distinct from the per-channel `clock`/`lo` `fixed_offset` models of prompt 6, which still apply on top.
- **Network sink fields (prompt 15).** `endpoint` (required for every kind but `sigmf`, where it is refused; `udp://<IPv4 address>:<port>` for `vita49` (IPv4 only since prompt 18: the sender binds IPv4), `tcp://<host>:<port>` or `ipc://<path>` for ZMQ), `zmq_framed`: `consumers` (non-empty, unique), `window_blocks` (1–4096, default 8), `window_bytes` (≥ 4096, default 64 MiB), `startup_timeout`, `operation_timeout` (> 0, default 30 s); `vita49`: `mtu` (576–9000, default 1500), `bind` (`<IPv4 address>:<port>`, default `0.0.0.0:0`), `context_interval` (> 0, default 1 s); `zmq_preview`: `queue_blocks` (1–4096, default 16), attached to at most one stream. A field for another kind is an error.

## 12. Frames, geodesy and altitude (settled, prompt 7)

All in `iqsim-geo`, f64, every transcendental through `libm`, every product and sum a separate operation in a fixed order (no FMA), so the bits are the same on every machine. These are control-plane computations; the render path still sees only fixed-point polynomials.

### 12.1 Frames and Earth rotation

- **WGS84** a = 6 378 137 m, f = 1/298.257 223 563. **ECEF** is WGS84 Earth-fixed.
- **ECI is pseudo-inertial:** it coincides with ECEF at the scenario epoch (truth time 0), and ECEF spins about the shared z axis at ω_E = 7 292 115·10⁻¹¹ rad/s (WGS84). No precession, nutation, polar motion or UT1 (plan: below this fidelity). `r_eci = R_z(θ)·r_ecef`, `v_eci = R_z(θ)·(v_ecef + ω × r_ecef)`, θ = ω_E·t.
- **θ is reduced in integers** (`earth_rotation_angle`): for `t = ps + frac·2⁻⁶⁴` ps, `S = ps·7 292 115·2⁴¹ + ⌊frac·7 292 115/2²³⌋` (i128, units 10⁻²³·2⁻⁴¹ rad, |S| < 2¹²⁷ over all i64 ps), `r = S mod round(2π·10²³·2⁴¹)`, `F = ⌊r·2⁶⁴/T⌋` by exact long division (a 64-bit fraction of a turn), then `θ = F·2⁻⁶⁴·2π` with a double-double 2π and Dekker's two-product (no FMA). θ ∈ [0, 2π] is within 0.5 ulp + 3.5·10⁻¹⁹ rad of the exact angle at any time in the truth-time range (≤ 4.5·10⁻¹⁶ rad: 1.9·10⁻⁸ m at GEO radius, 1.7·10⁻⁷ m at lunar distance); a naive f64 ω·t has a 1.1·10⁻¹³ rad ulp at 100 days. Checked within 1 ulp (or 3.5·10⁻¹⁹ rad) of mpmath at 212 instants, including both ends of the i64 range. After rounding, θ can equal 2π just before a whole turn.

### 12.2 Geodetic ↔ ECEF

- **Forward:** the closed form `N = a/√(1 − e² sin²φ)`, `((N+h) cos φ cos λ, (N+h) cos φ sin λ, (N(1−e²)+h) sin φ)`. Its bits are unchanged since prompt 5.
- **Inverse:** Bowring's iteration on the parametric latitude, `β₀ = atan2(z, (1−f)p)`, `φ = atan2(z + e′²b sin³β, p − e²a cos³β)`, `β = atan2((1−f) sin φ, cos φ)`, stopping when |Δφ| ≤ 10⁻¹⁵ rad, capped at 8 steps (not converging is an error). Then `h = p cos φ + z sin φ − a√(1 − e² sin²φ)`. Domain 1000 km ≤ |r| ≤ 10¹² m (the evolute, where latitude is not unique, is within 43 km of the centre; the upper limit keeps `hypot` and h finite). On the polar axis φ = ±90°, λ = 0, h = |z| − b. λ = atan2(y, x) in (−180°, 180°]. Measured: at most 3 steps from −11 km to 4·10⁸ m.
- **Tolerances** (separate per dimension, tested against PROJ and a 60-digit mpmath reference, and by 2048-case round trips):
  - ECEF position and height: **10⁻⁶ m**, with a scale-aware allowance max(10⁻⁶ m, 4 ulp(|r|)) that only exceeds 1 µm beyond 2³⁰ m ≈ 1.07·10⁹ m. Measured worst: forward 7.9·10⁻⁸ m, inverse 1.4·10⁻⁷ m.
  - Latitude and longitude as arc lengths, |Δφ|·(N + h) and |Δλ|·p, within the same metre bound (≈ 1.6·10⁻¹³ rad at the surface, scaling with distance). Longitude is unconstrained on the polar axis.
  - PROJ's own geocentric inverse is only accurate to ~10⁻⁵ m at the surface and degrades with height, so it is a loose cross-check (2·10⁻⁵ m below |r| = 6400 km).
- **Why 1 µm, not 1 nm.** The highest carrier in the plan is Ka band (uplinks to ~31 GHz, λ ≈ 9.7 mm). The §10 phase budget of 0.01 rad is 15 µm of path there; 1 µm costs ≤ 6.5·10⁻⁴ rad (6.5 % of the budget), and 2·10⁻⁵ rad at 1.09 GHz. The delay budget (0.001 samples, ≥ 1 ps = 0.3 mm at the 1 GS/s maximum rate) is 300× looser. Besides, a position is computed once from its definition and used consistently, so the inverse's error only enters where a round trip feeds geometry (NED-defined trajectories, prompt 8), and there it is a fixed offset, not noise. A universal 1 nm bound is finer than one f64 ulp beyond 2²³ m ≈ 8400 km.

### 12.3 NED, body and antenna frames

- **NED** at geodetic (φ, λ, h): origin at that point; axes north `(−sφcλ, −sφsλ, cφ)`, east `(−sλ, cλ, 0)`, down `(−cφcλ, −cφsλ, −sφ)` in ECEF (`C_ecef_ned` has them as columns). Down is the inward **geodetic** normal.
- **Body:** x forward, y right, z down. Attitude is `q_ned_body` relative to the NED frame at the platform's own position.
- **Antenna:** mount orientation `q_body_ant`; the lever arm is the phase-centre offset in body coordinates (`PlatformPose::antenna_position`). Since prompt 10 the light-time solver uses it through `trajectory::Mounted` (§15.4).

### 12.4 Quaternions

- **Hamilton** (ij = k), stored `(w, x, y, z)`. `q_a_b` maps frame-b coordinates to frame a by `v_a = q ⊗ v_b ⊗ q*`; this is simultaneously the active rotation that turns a's axes onto b's and the passive change of coordinates b → a. Composition `q_a_c = q_a_b ⊗ q_b_c` (the `*` operator; right factor applies first). `to_mat3` gives `C_a_b` with `v_a = C_a_b·v_b`. `normalized` picks w ≥ 0.
- **Euler:** aerospace 3-2-1, `q_ned_body = q_z(yaw) ⊗ q_y(pitch) ⊗ q_x(roll)`; positive yaw turns the nose east of north, positive pitch raises it, positive roll lowers the right wing. Pinned by tests (heading 090 → nose east; pitch +10° → nose (cos10°, 0, −sin10°); roll +30° → right wing (0, cos30°, sin30°)). `to_euler_zyx` takes pitch as atan2(−C₂₀, hypot(C₀₀, C₁₀)); when cos(pitch) < 10⁻⁸ (gimbal lock) roll is 0 and yaw = atan2(−C₀₁, C₁₁). The rebuilt rotation matches to ~2·10⁻⁸ near the lock and ~10⁻¹⁵ elsewhere.

### 12.5 Geoid

- **Format:** GeographicLib PGM (`egm96-5.pgm`, `egm2008-1.pgm`, …): `P5`, `# Offset` and `# Scale` comments (required; netpbm comment rules: `#` to the next CR or LF, anywhere in the header including directly after maxval), width × (width/2 + 1) big-endian u16 samples, maxval 65535, rows from 90° N to 90° S inclusive, columns from 0° E at 360°/width spacing. N = Offset + Scale·v. Anything else (shape, maxval, missing or extra bytes) is an error.
- **Interpolation:** bilinear, in GeographicLib's order: `a = (1−fx)v₀₀ + fx·v₀₁`, `b = (1−fx)v₁₀ + fx·v₁₁`, `c = (1−fy)a + fy·b`, longitude wrapped to [0°, 360°) with the last column joined to the first, and the south-pole row folded into the cell above it. The model error is the grid's own (EGM96 5′ bilinear: 0.14 m max).
- **Configuration:** `[world] geoid = { path }`. **Without a grid, N = 0 everywhere** (MSL = ellipsoid): the resolved scenario records `world.geoid = { model = "zero" }` explicitly, and the run manifest carries the warning `no geoid grid configured: …`; `sim run` prints it.
- **Manifest:** a grid registers asset `geoid` (kind `geoid_grid`, format `geographiclib-pgm`), with the file SHA-256 and length, and a metadata hash over width, height, Offset, Scale and interpolation. The resolved scenario also carries the file hash, so a changed grid fails replay at asset verification, before any rendering.

### 12.6 Pressure altitude and Mode C

- **ISA**, U.S. Standard Atmosphere 1976 form (the ICAO Doc 7488 layers below 51 km): g₀ = 9.806 65, R = R*/M₀ = 8314.32/28.9644 (Doc 7488 rounds R to 287.052 87, a 7·10⁻⁷ relative difference, ≈ 8 mm of pressure altitude at FL400), T₀ = 288.15 K, p₀ = 101 325 Pa; geopotential layer bases −5, 0, 11, 20, 32, 47 km (top 51 km) with lapse rates −6.5, −6.5, 0, +1, +2.8, 0 K/km. Base pressures are computed from p₀ and match the published 22 632.06, 5474.889, 868.0187, 110.9063, 66.938 87 Pa within 2·10⁻⁷ relative. Closed-form inverse per layer.
- **Geopotential:** H = r₀h/(r₀ + h), r₀ = 6 356 766 m. ISA (and pressure) altitudes are geopotential; platform heights are geometric.
- **Local pressure offset** Δp = QNH − 1013.25 hPa (`[world] pressure_offset`, |Δp| ≤ 200 hPa, default 0): the local atmosphere is the ISA temperature profile with sea-level pressure p₀ + Δp, which scales pressure at every height by (p₀ + Δp)/p₀.
- **Chain** (`AltitudeModel`): ellipsoid h → MSL (h − N) → geopotential → local pressure → ISA pressure altitude → Gillham. The inverse resolves `FLnnn` scenario positions (pressure altitude nnn × 100 ft) to ellipsoid heights.
- **Gillham:** 500 ft index n = ⌊(alt + 1200)/500⌋ as a reflected Gray code on D2 D4 A1 A2 A4 B1 B2 B4; C1 C2 C4 = 001, 011, 010, 110, 100 for the 100 ft step m = 0…4 within the band, reversed when n is odd; D1 always 0; C patterns 000, 101, 111 illegal. Range −1200 ft to 126 700 ft, the full published table (ICAO's nominal range starts at −1000 ft; the two lower codes exist and are accepted). Encoding rounds to the nearest 100 ft with transitions at ±50 ft and ties toward +∞. All 1280 rows of the AirSport Avionics published table match.

## 13. Trajectories and attitude (settled, prompt 8)

All in `iqsim-geo::trajectory`, f64 through `libm`, separate multiplies and adds in a fixed order, as in §12. A trajectory is control-plane truth: prompt 9 fits render polynomials to it.

### 13.1 Trait and state

- `Trajectory::state(t: AcqInstant) -> State` is pure and deterministic, for any instant in `span()` (fractional picoseconds allowed); outside it is `GeoError::OutsideSpan`. `knots(from, to)` lists every instant where jerk (and so angular rate) may be discontinuous; prompt 9 splits fits there.
- `State`: ECEF position (m), Earth-relative velocity and acceleration in ECEF axes (m/s, m/s²), `q_ecef_body` (§12.4 convention; `q_ned_body()` and `pose()` derive the NED form), and the angular velocity of the body **relative to ECEF**, in **body axes** (rad/s). Add Earth rotation for inertial rates.
- Inside a piece, local time is the exact Q64.64 difference `t − start`, rounded once to f64 ps and divided by 10¹², so no absolute time meets a floating-point product.

### 13.2 Representation

- Every moving trajectory (`Flight`) is a `Path` of `Piece`s with **knots at whole picoseconds**. A piece is a quintic per ECEF axis in local seconds (tracks use its cubic subset). Velocity, acceleration and jerk are its derivatives, so they are always consistent with position.
- Maneuver pieces are quintic Hermite interpolants of (p, v, a) at both ends, and consecutive pieces share their knot values, so motion is **C2** (to f64 rounding: over the 356 knots of the test flight the largest jumps are 0 m, 2·10⁻¹² m/s and 6·10⁻¹² m/s²). Jerk is discontinuous at knots.
- Nodes are placed at:
  - segment ends;
  - every channel breakpoint, rounded to the nearest ps;
  - extra nodes so spacing is at most **1 s**, and at most **0.1 rad of turn** (spacing ≤ 0.1/|ω|max, for fast turns at low speed).
- Nodes closer than **1 ms** merge, which leaves that breakpoint just inside a piece.
- **Segments** last at least 1 ms: shorter transitions are held to 1 ms, and an explicit duration under 1 ms is an error. A segment with nothing to do (a change to the current speed or heading) adds no piece.
- **Short pieces** (< 0.1 s) take their displacement from the end velocities and accelerations, `Δp = T(v₀ + v₁)/2 + T²(a₀ − a₁)/12` (exact for quartic motion), instead of `p₁ − p₀`. Otherwise the ~10⁻⁹ m rounding of Earth-sized positions would be divided by T² and T³. They end within that rounding (plus < 10⁻¹¹ m truncation) of the next knot's position, with velocity and acceleration matched exactly. Pieces of 0.1 s or more use `p₁ − p₀`, which keeps acceleration rounding noise below 6·10⁻⁶ m/s².
- Piece lengths are computed in i128, and a non-positive length is an error.
- The Hermite error against the ODE solution is O(h⁶) (≈ 2·10⁻⁹ m for a 3°/s turn at 1 s spacing). It is not a model error: the pieces *are* the truth.

### 13.3 Horizontal motion (n-vector ODE)

- State `(n, d)`:
  - `n` is the geodetic up normal; with height h, `point(n, h) = (N n_x, N n_y, N(1 − e²) n_z) + h n`.
  - `d` is the horizontal unit track direction.
- Neither has a pole singularity.
- ODE:
  - `ṅ = K(n, h)·V_h d`, with `K x = x/(N + h) + c (w·x) w`, `w = ẑ − n_z n` and `c = a e²/(W³(M + h)(N + h))`. This equals the meridian and prime-vertical rates and is smooth at the poles.
  - `ḋ = −ω (n × d) − (d·ṅ) n`.
  - ω > 0 turns right (clockwise seen from above).
  - ω = 0 is parallel transport: **"straight" means zero lateral acceleration**, a geodesic of the height surface, not a rhumb line. The right-hand lateral acceleration is exactly `V_h ω + ḣ (ṅ·right)`; the second term is ~10⁻⁹ of the first.
- Integration: classic RK4 with steps ≤ min(0.125 s, 0.02 rad/|ω|max), renormalizing n and re-orthogonalizing d after every step.
- `V_h = √(V² − ḣ²)` (V is the total speed). It must stay ≥ **1 m/s**.

### 13.4 Channels and primitives

- **Channels.** Turn rate ω is continuous and piecewise linear, ramping at `g₀·roll_rate/V` (V at the segment start). Speed V and vertical rate ḣ are S-curves: their derivative is continuous, piecewise linear, bounded by the acceleration limit, and changes at the jerk limit. h is the exact integral of ḣ (piecewise cubic).
- **S-curve** from (x₀, ẋ₀) to x₁ with ẋ = 0 at the end:
  - The direction comes from the stopping point `x₀ + ẋ₀|ẋ₀|/(2J)`.
  - The peak is `p² = J·D + b₀²/2`, clamped to A with a hold of `(D − (2A² − b₀²)/(2J))/A`.
  - An initial |ẋ₀| above A raises the limit to |ẋ₀|.
- **Move by Δ** (turn by angle, climb to altitude): rise to a peak, hold, fall to 0, with total integral Δ. Either the peak is ±peak_max with a closed-form hold, or it is a root of `integral(peak) = Δ`.
  - The integral is not monotone in the peak when the start has non-zero rate and acceleration. So the range is scanned in 64 steps from ±peak_max towards ∓peak_max, and the first sign change is refined by 200 bisection steps (the root with the largest peak towards Δ).
  - No root is an error: the start state overshoots Δ whatever the peak.
- **Primitives:**
  - `straight {duration}`
  - `turn {rate | bank; duration (total) | heading | by; direction}`
  - `climb {vertical_rate | angle; altitude | duration}`
  - `speed {speed}`

  Each primitive is one segment that commands all three channels. Channels it does not name return to rest: ω → 0, ḣ → 0, and V̇ → 0 at the speed reached. A segment lasts until its channels finish, or its duration if that is later. Turns and climbs by duration fail if the duration is shorter than their transitions.
  - A bank-specified turn uses `ω = g₀ tan φ / V` at the start speed. Banks of 80° or more are rejected.
  - A climb by angle uses `ḣ = V sin γ` at the start speed.
  - Altitude targets convert to ellipsoid heights through the `AltitudeModel` (and the `Ground` for AGL) **at the point where the climb starts**. The platform then holds constant ellipsoid height, so a flight level is not followed across geoid or pressure changes.
  - **Turn to heading** shoots on the turn angle, `Δ ← Δ + wrap(target − final track)`, to 10⁻¹² rad, because the track also drifts over the curved Earth (`χ̇ = ω + λ̇ sin φ`). The default direction is the shortest way. **Turn by** is relative to a straight path, so the final track differs from start + Δ by that drift.
- **Defaults** (`Limits`; `[platforms.trajectory.limits]`):

  | Limit | Default |
  | --- | --- |
  | route bank | 25° |
  | roll rate | 10°/s |
  | accel | 1 m/s² |
  | jerk | 0.5 m/s³ |
  | vertical accel | 0.5 m/s² |
  | vertical jerk | 0.25 m/s³ |
  | route climb rate | 1500 ft/min = 7.62 m/s |

### 13.5 Derived attitude

- One function of (p, v, a, j) for every moving source, so attitude always agrees with the kinematics:
  - n comes from the geodetic inverse, with `ḣ = v·n`, `v_h = v − ḣn`, `ṅ = K v_h`, `ḧ = a·n + v·ṅ`;
  - with a constant wind w (NED, rotated with the local frame), the air-relative horizontal velocity is `u = v_h − w`;
  - the heading frame H is x along u, y right, z down;
  - **pitch** `θ = atan2(ḣ, |u|) + α`;
  - **bank** `φ = atan2(a·y_H, g₀)` with g₀ = 9.806 65 m/s², i.e. `tan φ = V ω / g₀` in a coordinated turn;
  - `q_ecef_body = q_ecef_H ⊗ q_y(θ) ⊗ q_x(φ)`, which is heading (track plus crab), pitch, roll in the aerospace 3-2-1 sequence;
  - the angular rate is `Ω_H + θ̇ y_H + φ̇ x_body`, with `Ω_H = ½ Σ hᵢ × ḣᵢ`, all in closed form (φ̇ uses the jerk).
- Approximations:
  - α is applied as a pitch offset before bank;
  - bank uses the Earth-fixed lateral acceleration, so Coriolis (≈ 0.04 m/s² at 250 m/s) and the curvature's vertical acceleration (V²/R ≈ 0.01 m/s²) are excluded, as the design's formula says.
- Errors:
  - the heading is undefined below 0.1 m/s air-relative horizontal speed (an error at evaluation);
  - wind is rejected within 0.01° of a pole.
- Modes:
  - `Derived {angle_of_attack, wind}`: the airborne kinds.
  - `Ground`: no bank and no α; pitch follows the along-track slope.
  - `Fixed(q_ned_body)`: static platforms only.
- Measured:
  - bank within 0.01° of `atan(Vω/g₀)` at five latitudes up to 89.5° and three speeds;
  - the angular rate matches quaternion differences to 2·10⁻⁶ rad/s.

### 13.6 Routes

- Waypoints `{lat, lon, alt, speed?}` are flown over. Each leg is one segment from the previous waypoint (or the start):
  - turn by Δ at the route bank;
  - climb or descend at the route climb rate to the waypoint altitude (converted at the waypoint), starting at the leg start and level by the waypoint;
  - change to the waypoint speed (kept if not given);
  - straight for the rest.
- Shooting on (Δ, leg duration T):
  - From the end state, the along-track miss `e_a` and the cross-track miss `e_c` update `T += e_a/V_h` and `Δ += e_c/L`, with L the distance flown after the turn.
  - The misses are the chord projected on the local horizontal when the normals are within 10⁻³ rad. Beyond that they are the surface arc `angle(n, n_w)·(N + h)` along the initial direction to the waypoint, so a far waypoint is never mistaken for an arrival. An antipodal waypoint (no defined direction) is an error.
  - It stops at **10⁻⁴ m** in both, and at 10⁻³ m in 3-D distance. It fails after 40 iterations, or when the waypoint is too close for the transitions.
- The initial heading defaults to the bearing of the first waypoint.
- Tested passing within 1 cm horizontally and 1 cm vertically, with the speed reached, in three cases: a four-waypoint route in England, a dateline crossing, and a route over the North Pole.

### 13.7 Track replay

- **Reinsch** natural cubic smoothing spline per ECEF axis (relative to the first point):
  - It minimizes `Σ |y_i − f(t_i)|² + λ ∫ |f″|² dt`.
  - The solve is a banded LDLᵀ in a fixed order.
  - Knots are at the timestamps.
  - The span is [t₀, tₙ].
- **Smoothing parameter.** `smoothing = τ` (default 0 s, which interpolates exactly), with `λ = τ⁴/Δt̄`, where Δt̄ is the mean spacing. For uniform sampling the spline acts on motion at angular frequency ω as the zero-phase gain `1/(1 + (ωτ)⁴)`. Measured: 0.500 000 03 at ωτ = 1 and 0.941 176 48 at ωτ = 0.5.
- Points convert with the `AltitudeModel` at each point.
- Replay timing:
  - at τ = 0, positions at the timestamps match within 1 µm;
  - at τ = 2 s, the closest approach to each point is at its timestamp within 10 ms (mean offset < 0.2 ms), with local shifts only where the recorded motion's jerk steps.

### 13.8 Static, ground and appends

- **`Static`:** fixed position and attitude relative to NED (`{heading, pitch, roll}`, default 0), zero velocity, acceleration and rate, unbounded span.
- **Ground-clamped:** maneuvers without climbs, or routes whose heights are AGL over a `Ground` surface. Without `[terrain]` the surface is `FlatGround` at the ellipsoid, consistent with AGL positions (§11.4), and the code path is unchanged from prompt 8 (bit-identical). Over terrain (prompt 22) the platform follows the terrain surface (§25.6); the flight stays C2 by construction (quintic Hermite pieces through exact node states).
- **Append** (`Flight::append(t, primitives)`, `append_route(t, waypoints)`, used by runtime maneuvers in prompt 16):
  - It replaces everything planned after t.
  - The piece containing t keeps its coefficients and only ends at t, so **every instant before t evaluates to the same bits**.
  - The new channel and ODE state is the exact inverse of the node formulas applied to the (p, v, a) at t (`ω = (a·right − ḣ ṅ·right)/V_h`, …).
  - The first new piece starts from that exact (p, v, a), so the join is C2. The geodetic round trip (~10⁻⁷ m) is absorbed inside that first piece.
  - Appends work after track prefixes too.
  - On error the flight is unchanged.
- **`extend_to(t)`** appends straight and level until at least t.

## 14. Light time and per-block polynomial fitting (settled, prompt 9)

`iqsim_geo::light_time` (the solver), `iqsim_geo::trajectory::Lookback`, `iqsim_runtime::geometry` (exact model, fit, checks, refinement, log) and `iqsim_runtime::scene` (work lists). Control plane, f64 through `libm`, fixed operation order; the render path still sees only fixed-point polynomials.

### 14.1 Light time

- Every path solves `|r_rx(t) − r_tx(t − τ)| = c·τ` in the pseudo-inertial ECI frame (§12.1), each endpoint rotated at its own instant (`EarthOrientation::at`), velocities including ω × r. Earth rotation during the light time (the Sagnac term) is therefore included: ≈ 155 ps on a 30 km east–west link at the equator.
- `solve_receive(rx, tx, t)`: fixed-point iteration from τ₀ = |r_rx(t) − r_tx(t)|/c, `τₙ₊₁ = |r_rx(t) − r_tx(t − τₙ)|/c`, with `t − τ` formed as Q64.64 ps (`instant_offset`, τ rounded once to f64 ps then scaled exactly by 2⁶⁴; |τ| ≤ 10⁶ s), so no absolute time meets a float product. **Stopping rule:** stop when `|τₙ₊₁ − τₙ| ≤ max(10⁻¹⁶ s, 4·ulp(τₙ₊₁))`, at most 10 updates (`NoConvergence` beyond); the transmitter is then evaluated once more at `t − τₙ₊₁`, and τ is reported as that distance / c, so τ, the range and the endpoint states agree. The map contracts with factor β ≈ |v_tx|/c (3·10⁻⁵ for LEO), so the remaining error is ≈ β/(1−β) times the last step (< 10⁻²⁰ s); LEO and GEO converge in 3 updates (tests assert ≤ 5). Coincident endpoints are an error. **Steps (prompt 30):** a transmitter whose position steps at an instant (a new broadcast ephemeris, §33.2) can make the iteration alternate between the two sides. On the last update only, that 2-cycle is accepted with the state after the step instead of failing. No converging solution changes.
- `tau_rate` = dτ/dt = `û·(v_rx − v_tx)/(c − û·v_tx)` (ECI, û from transmitter to receiver). The received carrier's Doppler shift is `−f_e·τ̇`.
- `solve_emit(rx, tx, t_e)` solves `|r_rx(t_e + τ) − r_tx(t_e)| = c·τ` the same way; it maps a transmitter knot (emission time) to its receive time.
- The first guess evaluates the moving endpoint at the fixed instant **clamped into its span** (review fix: a transmitter knot before the receiver's start, or a reception after the transmitter's end, made the first guess fail although the solution was valid).
- **Phase centres:** since prompt 10, antenna phase centres (`Lookback(Mounted(platform))`, §15.4); platform origins for isotropic origin mounts.
- **Tested** (`crates/iqsim-geo/tests/light_time.rs`): two Earth-fixed equator points against an independent bisection of `cτ = 2R·sin(|Δλ − ω_E·τ|/2)`, both directions (Sagnac of opposite sign) at 30 km and 3000 km and at 100 days; uniform ECI motion (7.5 km/s) against the closed-form quadratic root and its derivative: worst 5.6·10⁻¹⁸ s (bound 10⁻¹⁵ s), τ̇ within 2.8·10⁻¹³ of a finite difference; `solve_emit` inverts `solve_receive` within 10⁻³ ps for LEO and GEO (measured 0).

### 14.2 Look-back before a trajectory start

Light time evaluates the transmitter before t = 0, which is before a `Flight`'s span start. **Decision (with the user): extrapolate.** Every transmitter trajectory is wrapped in `Lookback` (1 s, `MAX_LOOKBACK`): for t in [start − 1 s, start) the state is the second-order Taylor extrapolation of the start state, `p₀ + (v₀·dt + (a₀·(½dt))·dt)`, `v₀ + a₀·dt`, `a₀`, with attitude and angular rate held, so the join is C2; the start itself is reported as a knot (a jerk step), so no fit crosses it. A trajectory without a start (`Static`) passes through unchanged. Before start − 1 s it is `OutsideSpan`. Receivers are evaluated only at their own acquisition instants and are not wrapped.

### 14.3 Exact model, fit and refinement

For sample k of a block at acquisition instant t (`ClockMap.instant`, the Q64.64 fraction kept), with τ and τ̇ from §14.1:

| Quantity | Exact model | Representation |
| --- | --- | --- |
| delay | τ·F_s target samples | f64 |
| phase | `phase_at(f_off, t′) − carrier_phase(f_e, τ(t′))` | u64, 2⁻⁶⁴ cycle, modular |
| coordinate | `q64_interval_to_q32(t − t_ref, F) − round(F·τ·2³²)` | i128, Q32.32 in coordinate units |
| amplitude | `v_iso·g·|c|`, `v_iso = √(P·R₀)·λ/(4π·c·τ)`, c the link gain (§15.4; signed through nulls, §15.6) | f64 volts |

t′ = t, except for CW through a response with group delay, where t′ = t − τ_g (below).

With an atmosphere (§32, prompt 29) a path has two delays. The delay and coordinate rows use the envelope delay τ + T + I. The phase row and f_inst use the carrier delay τ + T − I. The amplitude keeps the geometric range. Without an atmosphere T = I = 0 and every operation gives the same bits as before.

- `carrier_phase(f_e, τ) = ⌊f_µHz·d/10¹⁸⌋ mod 2⁶⁴` with d = τ as Q64.64 ps: an exact 64 × 128-bit product in three limbs and long division by 10¹⁸, so `f_e·τ` keeps its fraction for any link (prompt 5's 2⁴⁰-cycle limit is gone; τ's own f64 precision is what remains).
- **CW fold:** `g = |H(f_inst)|` at the instantaneous offset `f_inst = f_off − f_e·τ̇`, and the response's group delay is applied **exactly**: the whole geometry (phase, τ, amplitude) is evaluated at `t − τ_g`, because a linear-phase response delays an in-band tone's trajectory by τ_g. (Review fix: the first-order fold `−f_inst·τ_g` omitted ½τ_g²·φ̈, measured 0.029 rad for a 31 GHz pass at 7.5 km/s and 550 km with τ_g = 1 ms; the exact form is within 1.0·10⁻⁶ rad there.)
- **Pulses and continuous sources are filtered at the Doppler-shifted offset** (review fix: they were filtered at the nominal offset, which for a 31 GHz emitter closing at 7.5 km/s is 775 kHz off). Each segment's edge tables or resampling kernel are built at `offset_uhz = f_off + round(D/grid)·grid`, D = the mean of f_inst over the nodes minus f_off, on a grid of half the tolerance `doppler_tolerance_hz` = min(¼·A_budget·√(2π)·σ, ¼·P_budget/(2π·τ_g)): max|H′| = 1/(√(2π)σ) bounds the magnitude change, 2π·δ·τ_g the group-delay phase. With no Doppler the key is exactly f_off. Tables and kernels are cached by key and built when a segment first needs them, before its block renders; a pulse's activity is tested on its nominal-offset tables with one sample of margin. The Doppler compression of the source's own spectrum (ν·τ̇, ≤ 25 Hz for 1 MHz at LEO speeds) is not modelled in the key. `g = 1` for them.
- The coordinate origin `t_ref` is the pulse train's emission time (F = F_s) or the continuous source's sample-0 time (F = F_n, rebased to the window per §5.6).
- **Nodes:** an interval of n samples is interpolated through the samples at `u = 0, ¼, ¾, 1` (`j = round(u·(n − 1))`, duplicates dropped, so the degree is ≤ min(3, n − 1)): the degree-3 Chebyshev–Lobatto points, which include the ends, so adjacent segments and blocks meet at exactly evaluated values. Each quantity's variation from the first node is interpolated (Newton divided differences, expanded to the power basis in j, then forward differences `D1 = a1 + a2 + a3`, `D2 = 2a2 + 6a3`, `D3 = 6a3`). Delay D0 = τ₀·F_s; phase D0 = the exact phase at j = 0 (high word); the coordinate's exact Q32.32 start is kept as an i128 beside a D0 = 0 variation polynomial and placed into D0 after rebasing (|w| < 2³⁰ samples, §5.2). Amplitude: an f32 cubic in the kernel's `x = f32(j)·f32(1/n)` through the same nodes (constant when all node values are equal).
- **Checks:** at 15 points, `u = 0, 1/16, ½ − √(5/32), 3/16, ¼, 5/16, 7/16, ½, 9/16, 11/16, ¾, 13/16, ½ + √(5/32), 15/16, 1`: the ends, the inner nodes, the three extrema of the nodal polynomial `u(u − ¼)(u − ¾)(u − 1)` (where a smooth function's interpolation error peaks; |ω| = 1/64 at ½ and 9/1024 at the outer two) and the odd sixteenths. The fixed-point polynomials are evaluated exactly as the kernel does (jump, floor extraction, f32 Horner), against the exact model:
  - delay: |Δ| in target samples;
  - phase: the wrapped difference of the two u64 phases, radians (antenna phase included; complex comparison and the null floor per §15.6);
  - coordinate: |Δ| in target samples (native units × F_s/F);
  - amplitude: |Δa|/a above the null floor; below it the complex error over 10⁻⁵·V_ref/budget, so acceptance there is the §2 absolute bound (review fix: a deep-stopband value that underflows f32 had counted as a 100 % error); V_ref is the block start's (§2);
  - angular step (prompt 10): each end's antenna-frame direction change between adjacent checks over 0.25° (§15.6);
  - response (`Residuals::response`): for pulses and continuous sources |f_inst − key|/tolerance; for CW the change of f_inst between adjacent check points over σ/8, so |H(f_inst)| is resolved by the checks (review fix: a sweep through a sharp edge could vanish between checks). Accepted at ≤ 1.
- **Acceptance:** every residual ≤ budget / `FIT_MARGIN` (4): delay 2.5·10⁻⁴ samples, phase 2.5·10⁻³ rad, coordinate 2.5·10⁻⁴ target samples, amplitude 2.88·10⁻⁴ (¼ of 0.01 dB). Since prompt 10 phase is checked only at or above the null floor, as §2 always specified; below it the complex error bounds both (§15.6).
- **Why this is conservative.** On an interval without known discontinuities the interpolation error is ≈ f⁽⁴⁾(ξ)/24·ω(u)·T⁴, and the checks include ω's extrema, so the error between checks exceeds the largest checked residual only through the variation of f⁽⁴⁾ across the interval. The factor 4 covers f⁽⁴⁾ changing by up to 4× within one interval. Point checks remain diagnostics, not a proof between points (plan, "Error budget").
- **Refinement:** an interval that misses acceptance is halved and both halves are fitted and checked again, depth first, left half first, at most `MAX_REFINE_DEPTH` = 12 halvings (4096 segments per knot-free interval); missing it there is `FitError::Budget` with the interval and residuals, and the block (and the run) fails. Halving an interval cuts the cubic interpolation error by ≈ 16.
- **Knot splits first:** before fitting, the block is split at every receiver knot (receive time) and every transmitter knot mapped to receive time by `solve_emit`, at the first sample whose instant is at or after it (`index_at_or_after`); a split at a block edge needs none. The transmitter knots searched are those between the emission instants of the block's first and last samples. Jerk is discontinuous at knots, so no fitted interval crosses one. Explicit boundaries (`PathModel.boundaries`, §15.6) enter the same list; gain-state changes (blockage, pattern regions) are found by bisection inside each fitted interval (§15.6).
- **Delay range:** the fitted delay cubic must stay inside ±(2³¹ − 1) samples over the whole interval, its interior extrema included (review fix: node checks alone missed an interior crossing that wraps in Q32.32), else `FitError::DelayRange`.
- **Coordinates far from their origin:** the interval `t − t_ref` is taken as whole ps (i128) plus the fraction (review fix: two instants ±100 days apart overflowed one Q64.64 i128).
- **Measured** (`crates/iqsim-runtime/tests/geometry.rs`, against independent light-time references that solve the closed-form ECI motion directly):
  - moving CW (uniform ECI motion at 7.5 km/s passing 50 km over the receiver, 2.2 GHz, 2 MS/s, 10 ms blocks; Doppler −12.5 to +26.4 kHz): rendered phase within **1.8·10⁻⁷ rad** of `f_off·t − f_e·τ(t)` at every sample of six blocks through closest approach; frequency over 1 ms windows within 2.2·10⁻⁵ Hz;
  - LEO pass (circular orbit at 550 km passing overhead, 10 GHz, 1 MS/s, 4 s blocks, a CW and a pulse emitter): one cubic per block misses the budget; 3090 refinement splits over three blocks, most of them on the pulse path, whose 14 kHz Doppler sweep per block must stay within the 8.7 Hz tolerance of a 400/500 kHz response; at ≥ 98 points per segment the worst errors are delay 5.2·10⁻⁹ samples, phase 3.3·10⁻⁴ rad, coordinate 1.0·10⁻⁹ samples, amplitude 7.3·10⁻⁸;
  - review regressions: a CW sweep at ≈ 1 kHz/s through a 100/200 Hz response edge refines until every sample's amplitude is within 0.23 of its budget; a pulse from a 31 GHz emitter closing at 7.5 km/s, nominally 775.5 kHz off, arrives at the channel centre at its Friis level within 2·10⁻⁷ dB; a moving receiver whose plan ends inside the final block, with a 100 µs clock offset, renders;
  - an aircraft whose turn knots fall inside blocks: each transmitter-knot split is the first sample whose emission time is at or after the knot; output is identical across 1, 3 and 8 threads and chunk lengths 777 and 1.

### 14.4 Work lists, culling, headroom and the fit log

- Each fitted interval becomes one `PathSegment` (§5.2). Culling is per segment (lossless at the default threshold, as in §2: every component of a culled segment rounds to 0). The headroom proof adds, per path, the **largest** bound over its kept segments, because segments of one path never overlap in time.
- Pulse activity uses the coordinate over the whole block (the first segment's start to the last segment's end; the coordinate is monotone). A continuous path's window covers all of its segments' coordinates, and each segment's start is rebased to the window origin.
- Pulses get one `PulseTrain` per segment, with the tables at that segment's offset, and continuous segments are grouped into windows by their segment's kernel.
- **`stop` sources:** exhaustion is checked on the **exact** retarded coordinate of the last kept sample (review fix: the fitted one can fall short by the fit residual).
- **Fit log:** `SceneBuilder::build_block_logged` returns every path's segments (with residuals) and splits (`rx_knot`, `tx_knot`, `refine` with the halved interval's residuals; since prompt 10 `blockage`, `pattern_region` and `boundary`, §15.6). The offline runner aggregates them per (stream, emitter) into the truth record's `geometry_fit`: blocks, segments, worst residuals, and every split with its block, sample and reason. The log is deterministic and covered by the truth hash.

### 14.5 Resolution

- Every platform's trajectory is built at resolution and, if its plan ends earlier, extended straight and level (`trajectory::build_until`, `Flight::extend_to`) to the last instant the run can evaluate: duration + one block (the final block is fitted whole) + the largest receiver clock offset + 1 ms (review fix: extending to the nominal duration left the final block's tail outside the span).
- The resolved scenario's `platforms` record kind, span, knot count and `trajectory_sha256` = SHA-256(`"iqsim.trajectory-fingerprint.v1\0"` ‖ per instant: ps (i64 LE) ‖ position, velocity, acceleration, q_ecef_body (w, x, y, z), angular rate as f64 bits LE) over max(span start, −1 s), every knot before that last instant, and the last instant (or the span end).

## 15. Antennas, mounts and airframe blockage (settled, prompt 10)

`iqsim-antenna` (patterns, polarization, coupling, airframes, `link`), `iqsim_geo::trajectory::Mounted` (phase centres), `iqsim_runtime::antenna` (resolution, assets, `MountPlan`) and the antenna parts of `iqsim_runtime::geometry` and `scene`. Control plane, f64, every transcendental through `libm`; the render path still sees only the fitted amplitude and phase polynomials.

### 15.1 Antenna frame and field convention

- Right-handed antenna frame; θ from +z in [0, π], φ = atan2(y, x) from +x toward +y, φ = 0 at both poles. θ̂ = (cosθ cosφ, cosθ sinφ, −sinθ), φ̂ = (−sinφ, cosφ, 0).
- Directional antennas look along +z; wire antennas (dipoles, monopoles, blades) lie along +z. An SSR's +x is "up": elevation = asin(x), azimuth = atan2(y, z).
- A pattern returns the far field `FieldGain { e_theta, e_phi }` (complex, phase referred to the antenna-frame origin) normalised so that `|e_θ|² + |e_φ|²` is the realized gain over isotropic, efficiency included; a lossless pattern integrates to 4π over the sphere.
- Time convention e^{+jωt}. IEEE RHCP toward +z is (x̂ − jŷ)/√2 = e^{−jφ}(θ̂ − jφ̂)/√2; LHCP flips both signs.
- `Pattern::region(dir)` numbers the pattern's smooth regions (a ground-plane horizon, an SSR elevation kink, an aperture's back hemisphere, a grid cell). The field may step or kink only where the region changes.
- `Pattern::polarization_agnostic()` is true only for the isotropic antenna (and arrays of isotropic elements), which adapts to its partner's polarization (§15.4).
- A linear polarization is the transverse projection of its reference. The SSR uses the unnormalised projection, so its field vanishes smoothly where the reference points along the ray (the zenith, the cone of silence). Dish and patch use the unit projection, which is undefined only at θ = 90°, where their field is zero (patch) or at a region edge (dish).

### 15.2 Parametric library

| Kind | Field | Peak gain | Notes |
| --- | --- | --- | --- |
| `isotropic` (built in) | θ̂, amplitude 1 | 1 | polarization agnostic |
| `short_dipole` | θ̂ · √1.5 · sinθ | 1.5 | |
| `half_wave_dipole` | θ̂ · cos(½π cosθ)/sinθ, normalised | 1.6409 (4/Cin 2π) | |
| `monopole { height, ground_radius? }` | image-theory wire of electrical height h = height/λ ∈ (0, ½] above the x–y plane | numerical | finite disk: declared approximation below |
| `blade { ground_radius? }` | a λ/4 monopole | 3.28 (infinite plane) | |
| `ssr { beamwidth, elevation_peak = 3°, elevation_cutoff = −5°, control_fill = −15 dB, channel = sum }` | separable az × el times the transverse projection of x̂ (vertical polarization, \|E\| ∝ cos el, zero at the zenith) | numerical | sum sinc, difference t·e^{(1−t²)/2} (signed), control notched; csc² elevation |
| `dish { diameter, efficiency = 0.6, polarization }` | Airy 2J₁(u)/u, u = πD/λ·sinθ, front hemisphere | η(πD/λ)² | `libm::j1` |
| `patch { exponent = 2, polarization }` | √(2(q+1)) cos^{q/2}θ, front hemisphere | 2(q+1) | |
| `array { element, elements = [{x, y, z, gain, phase}] }` | element × Σ wₙ e^{+j2π pₙ·d̂/λ}, normalised to the element's power | searched, or a certified upper bound | elements share the element's frame |
| `grid { path }` | `iqsim-pattern v1` file (§15.3) | the largest node gain | bilinear in re/im |

- `polarization` = `vertical` (antenna +x reference, the default), `horizontal` (+y), `rhcp`, `lhcp`; a linear field is the unit transverse projection of its reference.
- Physical sizes (height, ground radius, diameter, element positions) become wavelengths at the **emitter's carrier**; a path's two patterns are built at that frequency. A monopole outside (0, ½] λ there is a resolution error.
- Normalisations are computed once at construction by fixed-order quadratures; the crate's tests integrate every pattern with an independent rule: short and half-wave dipole, λ/4 monopole on an infinite plane (3.2818), `cos^q` patch, Airy dish (mean gain η[1 − J₁(2k)/k] exactly), 2-, 4- and 8-element λ/2 broadside arrays (peak N), SSR channels, finite-plane monopoles and grids integrate to 4π within 4.5·10⁻⁷ relative.
- **Declared approximations.** The finite ground plane is an engineering model, not a diffraction solution: with e₀ = atan(1/(2πR)) and L = sin e₀, the upper field is multiplied by 1 − (1 − L)e^{−e/e₀} and the lower hemisphere mirrors the wire field times L·e^{e/e₀}, then the whole is renormalised. The SSR model is a separable analytic beam (sinc sum, derivative-of-Gaussian difference, notched control above the sum sidelobes, −30 dB rear pedestal), not a measured LVA. An array's reference gain is an upper bound when its peak search cannot certify the peak to 10⁻⁶ (an arbitrary element), so V_ref can only be high, never low.

### 15.3 Pattern grid file (`iqsim-pattern v1`)

Text; `#` starts a comment; blank lines are ignored. Line 1 `iqsim-pattern v1`; then `theta <deg> …` (strictly increasing from 0 to 180) and `phi <deg> …` (strictly increasing within [0, 360)); then one row per node in θ-major order: `θ φ Re e_θ Im e_θ Re e_φ Im e_φ` (field normalised as in §15.1, θ̂/φ̂ of that node's direction). Rows must repeat the node's θ and φ exactly; a missing, extra or malformed row is an error naming its line. Interpolation: φ first (wrapping through 360°), then θ, linear on each real and imaginary part; the gain therefore peaks at a node. Each cell is a region. A grid registers asset `<antenna>` (kind `antenna_pattern`, format `iqsim-pattern/1`; an array's grid element registers `<antenna>.element`), keyed by file SHA-256, so a changed file fails replay at asset verification.

### 15.4 Mounts, phase centres and the link gain

- A mount is `{ name, antenna, lever_arm = { x, y, z }, orientation = { yaw, pitch, roll } }`. The lever arm is the phase centre in the platform body frame (x forward, y right, z down; §12.3). The orientation is `q_body_ant` as yaw–pitch–roll (Z–Y–X) from body to antenna axes. Examples: a horizontally looking SSR on a level ground platform has pitch 90° (antenna z → body x, antenna x → up); a belly blade has the identity (element along body +z, down); a vertical ground dipole has roll 180°.
- **Phase centres.** Each end's trajectory is wrapped as `Lookback(Mounted(platform))` when its mount is not the origin: `Mounted` adds `q·l`, `q·(ω × l)` and `q·(ω × (ω × l))` to position, velocity and acceleration (ω the body rate; the angular-acceleration term α × l is omitted, a declared approximation). Light time, Doppler, knots and fingerprints are then those of the phase centre. A 20 m lever arm toward the receiver shortens the delay by 20 m/c = 66.71 ns (tested).
- **Directions and instants.** k̂ points from the transmitter's phase centre at the emission instant to the receiver's at the receive instant, in ECI. The transmitter sees k̂ rotated ECI → ECEF (Earth angle at the emission instant) → body (`q_ecef_body*` at that instant) → antenna (`q_body_ant*`); the receiver sees −k̂ at the receive instant. A TX gain is the gain when the signal left; an RX gain when it arrived. Velocity aberration (≤ |v|/c) is not modelled.
- **Scanning installations (since prompt 12).** `Installation.scan` turns the antenna about body z with time (§17.2); `q_body_ant` above is then `q_body_ant(t)` at the same emission or receive instant. Installations without a scan are unchanged.
- **Coupling.** Both fields are rotated into ECI and coupled bilinearly, without conjugation: `c = E_tx(k̂) · E_rx(−k̂)`. Then |c|² = G_tx·G_rx·p, p the polarization efficiency (linear ↔ circular −3.0103 dB, co-polar 0 dB, crossed linear and opposite circular hands 0; tested), and arg c is the sum of both pattern phases and the polarization phase. An agnostic end keeps its own complex amplitude A (its e_θ: 1 for the isotropic antenna, the array factor for an array of isotropic elements) and adapts its polarization: with one agnostic end `c = A·√G_other` (the partner's pattern phase and sign are dropped, and a smooth zero of the partner's pattern becomes a kink |a| that the fitter refines around); with both, `c = A_tx·A_rx`.
- The path amplitude is `v_iso·|c|` and the antenna phase arg c is added to the exact carrier phase (§14.3). **Isotropic mounts at platform origins** (and any end whose pattern is agnostic with unit gain and no airframe) take the prompt 9 path unchanged: no `Mounted` wrapper, no antenna evaluation, bit-identical samples.

### 15.5 Airframe blockage

- `airframe = { fuselage = { radius, front, back }, plates = [{ corners = [...] }], shadow_loss = 20 dB }` inline, or `{ path }` naming a TOML file with the same fields (relative to the scenario; asset `<platform>.airframe`, kind `airframe`, format `iqsim-airframe-toml`). Coordinates are body-frame distances (`{ x, y, z }`, each within ±1000 m).
- Primitives: a solid cylinder with flat caps (the fuselage) and zero-thickness convex plates (wings, tail), corners ordered and coplanar within 10⁻⁹ of the plate's size.
- **Who is blocked.** Only mounted antennas. An end without a mount is an isotropic point at the platform origin, usually inside the fuselage, and its platform's airframe does not apply to it. A mount whose phase centre lies inside a cylinder (by more than ε) is a resolution error; a phase centre on the surface is allowed.
- **Test.** Each end's ray from its lever arm along its body-frame direction is tested against its own platform's airframe. A cylinder blocks when it holds more than ε = 1 µm of the ray beyond ε (tangent and outward rays are clear); a plate blocks when the ray crosses it beyond ε, edges and vertices included.
- **Loss model: a hard step.** A blocked end multiplies c by 10^(−shadow_loss/20). Nothing smooths the transition; it becomes an explicit segment boundary at the first blocked (or unblocked) sample (§15.6). Declared approximation: the step is applied at sample resolution and is not band-limited by the tap response (an edge-table treatment of gain steps is future work); diffraction around the airframe is not modelled.

### 15.6 Gain in the fitter

- **Gain state.** `GainState` = (TX region, RX region, TX blocked, RX blocked). The gain is smooth while it is constant.
- **State splits.** Every check point (§14.3) is evaluated first. If the state differs between adjacent checks, the interval is bisected to the first sample in the new state and split there (`SplitReason::Blockage` when a blocked flag changes, else `PatternRegion`); state splits do not count toward the refinement depth. A change that both starts and ends between two checks is not seen: the **angular-step residual** bounds that, requiring each end's antenna-frame direction to move at most 0.25° between adjacent checks (`Residuals::angular_step`, accepted at ≤ 1). Features narrower than 0.25° in direction can still be stepped over; that is a declared limit.
- **Signed amplitude through nulls.** At each node the antenna phase is taken on a continuous branch: ψ′ is ψ or ψ + π, whichever is within π/2 of the previous node's ψ′, and the amplitude takes the matching sign (negative with ψ + π). A node with zero gain has no phase and keeps the previous ψ′. The phase polynomial carries ψ′ and the amplitude cubic is signed, so a real pattern crossing zero (a dipole's axis, a monopulse difference null) is a smooth sign change with no π jump (tested: 4·10⁻⁸ V deep, no split, every residual ≤ 2·10⁻⁶ of its budget). The branch starts afresh in each interval, so the sign of the fitted amplitude means nothing across blocks.
- **Complex residuals.** With V_ref at the block start (§2): where the exact |a| ≥ 10⁻²·V_ref, the amplitude residual is ||a_fit| − a|/a and the phase residual is the wrapped difference, plus π when a_fit < 0. Below the floor, only the complex error `√((a_fit − a)² + 4·a_fit·a·sin²(Δφ/2))` is checked, against 10⁻⁵·V_ref (scaled into the amplitude residual so the same ¼-budget acceptance applies); phase alone is not checked there.
- **Boundaries.** `PathModel.boundaries` lists effective parameter changes as `Boundary { at, side }`: `Receive` boundaries inside the block's acquisition span cut at the first sample whose acquisition instant is at or after `at`; `Emit` boundaries cut at the first sample whose retarded emission instant (inverse light time at the receive geometry instant, including CW group delay) is at or after `at`, and only if `at` falls after the block's first emission instant and no later than its last. This is the same query that active-epoch filtering uses (§26.9), so a cut and the filter cannot disagree by a sample; until the review after 23l the cut used forward `solve_emit`, which differs by ~10⁻⁵ ps. Each is a `boundary` split. The runtime passes none yet; behaviour (prompt 11 on) will.
- **Fit log and truth.** Splits carry the new reasons (`blockage`, `pattern_region`, `boundary`); `geometry_fit` gains `v_ref_volts` = [min, max] of the per-block V_ref and `max_residuals.angular_step`. Each truth link gains `antennas` = `{ tx_mount, rx_mount, path_gain_db }`, and when antennas are evaluated `tx_gain_dbi`, `rx_gain_dbi`, `polarization_db`, `tx_blocked`, `rx_blocked` and `path_phase_rad`, at the stream's first sample (a gain of exactly 0, −∞ dB, is written as `null`); its powers include |c|².

## 16. Behavior engine, lookahead and the truth log (settled, prompt 11)

Plan: "Emitters, behaviors and waveforms" (Behavior engine), "Time, numerics and determinism" (Commit boundary), "Interfaces" (Exports). Code: `iqsim-behavior`, `iqsim_core::commit`, `iqsim_runtime::{link, pipeline}`.

### 16.1 Engine, ordering and the commit boundary

- **Entities.** A behavior entity has an id (`EntityId`, the emitter's §1.5 entity id), a name, an optional antenna, a list of entities it listens to, an optional start time and a `Behavior`. Entities and render receivers are added before the first advance.
- **Events.** `EventKey = (time, lane, id, seq)`, compared in that order. Lane 0 is commands (`id` = ingress sequence, `seq` = 0), lane 1 entity events (`id` = entity id, `seq` = the per-entity scheduling sequence; the start event is 0). Event identity (`EventId`) is (entity, seq) or the ingress sequence. Because sequences are per entity and assigned in processing order, ids depend neither on insertion order nor on when commands were admitted nor on how the engine is advanced (tested: six insertion orders, three advance step sizes and live versus logged admission give identical truth).
- **Handlers.** `Behavior::handle(&mut self, ctx, event)` sees its own state, the event and a `Ctx`: the time, its antenna, `schedule` (not before now), `emit` (at now), `link` (§16.3) and `philox(instance)` (key (seed, entity, `StreamKind::Behavior`, instance)). Nothing else: no wall clock, no globals. A handler error stops the run.
- **Advance.** `advance(boundary, render_at, until, links)` first checks `until ≤ render_at + budget` (the same total latency budget used for queue sizing in §19), then reserves `[C, until)` at the boundary, then processes every event with time < until in key order. Events a handler schedules at the current time with a smaller key are processed next. After it, every event before `until` is processed (`processed() = until`) and C ≥ until. An engine whose boundary is behind its processed horizon refuses to advance or admit (`BoundaryBehind`).
- **Receive-side dependencies (prompt 16).** A maneuver recomputes queued listener receptions and stored render windows against the prospective trajectories. Event identity is retained when reordering by revised arrival time. A failed query, a reception moved behind C or a changed committed arrival rejects the maneuver before installing any revision. Emission parameters are immutable.
- **Admission.** `admit(boundary, requested, command)` assigns the next ingress sequence, computes `t_eff = max(requested, C)`, inserts the command at `t_eff` in lane 0 and logs the admission. An unknown target is rejected, numbered and logged. Since t_eff ≥ C ≥ processed, an admitted command never changes processed state and is processed before any entity event at t_eff. `insert_logged` replays an admission with its logged t_eff and ingress sequence, never recomputed; it refuses one whose t_eff is before C, whose ingress sequence is not increasing or is the last u64, or that was accepted for an unknown entity, and a refused record changes nothing. Scheduled actions now include enable, retirement, carrier, power and squawk. The operator actor uses the same insertion path with global ingress numbers, including gaps for other kinds of commands.

### 16.2 Emissions and rendering

- **Emission.** Made by `ctx.emit` at the handler's time `t_e`: id (creation order), emitter, antenna, carrier (µHz), peak power (W), pulses relative to t_e (`start, rise, fall_start, fall, amplitude`, sorted, start ≥ 0, `start + rise ≤ fall_start`, each edge 0 to 1 ms, linear edges as in §5.3) and its cause (§16.5). Its parameters are fixed for its whole flight.
- **Deliveries.** Each listener of the emitter gets a `Reception` event at `arrival = t_e + ⌈τ⌉` (the link query at t_e, rounded up to 1 ps so it never precedes the physical arrival), carrying the emission and the link report.
- **Arrival windows.** For every render receiver r, `LinkQuery::arrival_span` gives the arrivals of the first pulse start and the last pulse end (arrival t + τ(t) increases with t, so they bound the emission). By default it is two link queries. A model with delayed paths extends the end over them (§26.8). The window is `[a_first − lead_r − margin − 1 ps, a_last + lag_r + margin]`, with margin 1 µs. `lead_r = max(0, T_h − τ_g)` and `lag_r = τ_g + T_h` of the target's response (`TapResponse::support_s`), each plus 2 target samples, rounded up to 1 ps: an output responds at most lead before an arrival and at most lag after its end (§5.1, §5.3).
- **Lookahead.** An emission at t_e arrives no earlier than t_e and its output starts at most lead before arrival, so a block whose receive interval is `[from, to)` needs behavior processed to `horizon = to + lead`. `emissions_for(r, from, to)` refuses (`NotAdvanced`) below that horizon, so a block can never be built from an incomplete emission set. It returns every stored emission whose window meets the interval, in id order. `retire(t)` forgets emissions whose every window ends before t (the truth log keeps them).
- **Pipeline (block-major).** Per block b: each stream's interval is `[first acquisition, last acquisition + 1 ps)` of the whole block from its ClockMap (also for the truncated last block); behavior advances to the largest horizon over all streams, with the earliest interval start as render progress; each rendered stream builds its work list from `emissions_for`; then emissions older than the render progress are retired. Streams without sinks take part in the horizons, so the truth does not depend on which streams render. A scenario with no stream at all still runs behavior over the render duration in blocks of `[b·block, min((b+1)·block, duration))`.
- **Scheduled links in the scene builder.** An emitter with a pulsed behavior is `StaticWaveform::Scheduled { entity }`. Per block, its emissions are merged into one pulse train. The coordinate origin depends only on the block: its first acquisition instant, floored to the grid on which truth time is a whole number of samples (period `den·10¹²/gcd(num, den·10¹²)` ps; when that period is over 2²⁰ samples, the first acquisition itself). Each pulse is shifted by its emission's offset from that origin (exact integer ps, then §5.2's floored Q32.32 conversion), so its coordinate depends neither on which other emissions the block was handed nor, on the sample grid, on the block. Pulses are sorted stably by start; amplitudes are scaled by `√(P_emission/P_emitter)` (exactly 1 when equal), and each retune creates a separate carrier interval so delayed trains on both sides can coexist in a block. A scheduled link with no emission in the block is not fitted. Everything after that (activity test, edge tables, cull, headroom) is the §5.2/§14 pulse path. Uncontrolled CW and IQ-file links keep their original sample hashes.
- **Tested.** Rendering every block with only the emissions the engine handed it equals rendering it with every emission of the run, bit for bit, on two channels, with 4.7 ms and 9.3 ms paths, a reply chain and 250 µs blocks. The work lists themselves are equal field for field, for that scenario and for a near-zero-delay one (≈ 150–600 m paths) with a clock-offset virtual-receiver channel, an antenna port, filter lead and a partial last block. Making the window ignore the emission's duration fails the render-level and engine-level tests; taking the origin from the earliest emission fails the work-list test.

### 16.3 The link query

- `LinkQuery::query(LinkRequest { tx, rx, emit_time, carrier_uhz, power_w })` → `LinkReport { emit_time, delay_s, arrival, range_m, free_space, tx_gain, rx_gain, polarization, shadow, tx_blocked, rx_blocked, obstructed, diffraction_loss_db, received_power_w }`. It is a pure function. `obstructed` and `diffraction_loss_db` (since 23i) are false and 0 without propagation; with it, the report is the direct ray's (§26.8).
- `LinkQuery::arrival_span(request, last_emit)` → `ArrivalSpan { first, first_delay_s, last }` (since 23i): the direct arrival and light time of `request.emit_time` and the latest arrival of `last_emit` over every modelled path. The engine builds windows and their maneuver revisions from it, and records `first` and `first_delay_s` as the truth arrival. The runtime answers it with light time alone, so the arrivals equal those of `query` without evaluating antennas.
- The runtime's `LinkModel` registers each pulsed emitter's antenna and each stream's antenna (platform trajectory and `MountPlan`). It solves light time forward from the emission instant (`solve_emit`) between the phase centres (transmitter in a 1 s `Lookback`), evaluates `LinkAntennas` at the solution, and reports `received_power_w = P·(λ/(4πR))²·|c|²`, the power form of the renderer's amplitude (§15.4); `shadow` is the product of the blocked ends' squared shadow factors. Two isotropic platform origins without airframes have gain exactly 1, as in the scene builder. Installations are cached per (antenna, carrier).
- **Span.** With scheduled emitters, resolution builds every trajectory to the run end plus one block, the largest clock offset, 1 ms, the longest pulse (width + fall) and 2 s (`BEHAVIOR_SPAN_MARGIN_PS`), which covers the final filter lead and the light time of the last link queries. A query beyond that is an out-of-span error, never an extrapolation.
- Tested: the receive-side solution at the reported arrival returns the emission instant within 2 ps and the same τ within 1 ps; the power equals Friis with the reported gains to 10⁻¹²; a mounted dipole's gain equals the antenna module's own evaluation.

### 16.4 Library behaviors

- **`periodic`:** emits its pulse at `start` and every `interval` after while enabled; a disabled emitter keeps its timer, so re-enabling resumes on the original grid. State: `enabled`, `emitted`, `ticks`.
- **`responder`:** listens to `source` (its primary channel only, since prompt 12: a reception is delivered at the arrival of the emission instant, and another channel's pulses, such as an SSR's P2, may start later); on each arrival with received power ≥ `sensitivity` while enabled it schedules a timer `delay` later, and emits its pulse then if still enabled (otherwise counts it as `suppressed`). State: `enabled`, `heard`, `below_sensitivity`, `replies`, `suppressed`. It receives with its own mount's antenna.
- These are generic vehicles for scheduled emissions and causal links; neither draws random numbers. The SSR interrogator and the Mode A/C transponder (prompt 12, §17) are separate behaviors built on the same engine.
- **Channels and auxiliary antennas (since prompt 12).** An entity has a primary antenna (channel 0) and optional `aux_antennas` (channels 1, 2, …; an auxiliary without a primary is an error). `ctx.emit` emits on channel 0 and `ctx.emit_on(channel, spec)` on another; `Emission.channel` records it, and arrival windows, deliveries and link queries use that channel's antenna. Listening always uses the primary antenna. The scene builder's `StaticWaveform::Scheduled { entity, channel }` takes only that channel's emissions, so each (entity, channel) is its own link with its own mount plan.
- **Pressure altitude.** `LinkQuery::pressure_altitude_ft(antenna, at)` (default: an error) reports the pressure altitude of the antenna's platform at an instant. The runtime answers from the platform trajectory through the scenario's altitude model (§12.6), at the platform origin.

### 16.5 The truth log (truth schema 5, or 6 with an atmosphere, §32.6, or 8 with a constellation, §33.8)

The truth record's `behavior` object, privileged like the rest of truth:

- `commit_boundary_ps` and `processed_ps` (final C and behavior horizon), `state_interval_ps`, `entities` (name, entity id, behavior).
- `emissions`: id, emitter, `time_ps`, carrier, power, pulses and `cause` = { `event` (entity and seq, or command ingress), `event_kind` (`start`, `timer`, `reception`, `command`), `trigger` }. The trigger is the emission that ultimately caused it: a reception's own emission, inherited by every event its handler schedules (a reply's timer carries the interrogation).
- `causal_links`: per triggered emission, `{ emission, caused_by_emission, via }`.
- `arrivals`: per emission and stream, the arrival of the first pulse start (ps), the light time and the first render sample index at or after it (`ClockMap::index_at_or_after`).
- `receptions`: per processed delivery, the listener, direct arrival, delay, range, received power, gains, `obstructed` and `diffraction_loss_db`.
- `admissions` (ingress, requested, effective, target, action, outcome) and `applied_commands` (ingress, time, target).
- `states`: at every multiple of the interval from 0 up to the final horizon, each entity's snapshot (integers and flags only); a snapshot at s reflects every event before s.

## 17. SSR interrogator and Mode A/C transponder (settled, prompt 12)

Plan: "Emitters, behaviors and waveforms" (SSR interrogator, Mode A/C transponder, Rendering paths). Code: `iqsim_waveform::mode_ac`, `iqsim_antenna::link::Scan`, `iqsim_behavior::mode_ac`, `iqsim_runtime::plan::{ResolvedInterrogator, ResolvedTransponder}`.

Timing constants cite ICAO Annex 10 Vol IV (Surveillance and Collision Avoidance Systems), §3.1.1, in `iqsim_waveform::mode_ac`. Values and paragraphs were taken from secondary sources quoting the standard (see progress.md, prompt 12). Where the sources disagree on the sub-paragraph (pulse shapes, suppression duration, dead time, MTL), the citation names the enclosing paragraph (3.1.1.4 or 3.1.1.7) and its subject. All must be checked against the edition in force (Amendment 92 applies from June 2026) before external use.

### 17.1 Pulses and layouts

- **Half-amplitude timing.** The standard times pulses at their half-amplitude points. A linear-edge pulse of nominal width w (half-amplitude leading to trailing) with rise r and fall f, whose half-amplitude leading edge is at p, starts at `p − r/2` and its fall starts `⌊(r + 2w − f)/2⌋` after that (integer ps; the trailing half point is then within ½ ps of p + w). All pulses of one train share edges, so rise-start spacing equals half-amplitude spacing.
- **Interrogation (3.1.1.4; P2 3.1.1.5).** P1 and P3 0.8 µs wide; P1 → P3 8.0 µs (Mode A) or 21.0 µs (Mode C), decoded within ±0.2 µs; P2 0.8 µs wide, 2.0 µs after P1. Default edges: rise 75 ns, fall 100 ns (within the standard's 0.05–0.1 µs rise and 0.05–0.2 µs decay). P1 and P3 are the sum emission (channel 0); P2 is the control emission (channel 1), made at the same instant with its pulse at +2 µs.
- **Reply (3.1.1.6).** 0.45 µs pulses; F1 → F2 20.3 µs; the 12 code pulses on the 1.45 µs grid in the slots C1 A1 C2 A2 C4 A4 · B1 D1 B2 D2 B4 D4 (slots 1–6 and 8–13; slot 7, the X pulse, is never transmitted); SPI 4.35 µs after F2, on Mode A replies only. Default edges: rise 75 ns, fall 100 ns. `decode_reply` recovers bits and SPI from a pulse list (within a tolerance).
- **Code bits.** Mode A: the squawk's octal digits ABCD → A4 A2 A1, B4 B2 B1, … Mode C: the Gillham bits of §12.6 for the pressure altitude, rounded to the nearest 100 ft.

### 17.2 Scan (rotating antenna)

- `Installation.scan = Some(Scan { period_ps, azimuth0_rad })` rotates the antenna about **body z** (down), so a positive angle turns clockwise seen from above; for a level ground platform the azimuth is from north when the mount points along body x at angle 0 (an SSR mount has pitch 90°). The rotation precedes the mount orientation: `q_body_ant(t) = R_z(θ(t))·q_body_ant`.
- `θ(t) = azimuth0 + 2π·((t_ps mod period) + frac/2⁶⁴)/period`, from the exact acquisition instant, so whole turns repeat to 10⁻⁹ and nothing drifts over long runs. It is evaluated at the emission instant on transmit and the receive instant on receive (§15.4), in both the link query and the renderer. The scan is smooth (the fitter's §15.6 residuals see it as any attitude change; at 75°/s the beam moves 0.075° per 1 ms block).
- `start_azimuth` (default 0°) and `scan_period` (default 4.8 s, 12.5 rpm, a typical terminal SSR) come from the interrogator table and apply to both its channels, which share the mount's phase centre and differ only in antenna.

### 17.3 Interrogator

- **Schedule.** The k-th interrogation (k from 0) is at `start + Σ_{j<k} interval_j`, `interval_j = PRI + stagger[j mod n] + jitter_j`, PRI = round(10¹²/prf) ps, jitter_j uniform in [−jitter, +jitter] ps from Philox (seed, entity, `Behavior`, instance 0) counter j. Mode = `interlace[k mod m]` (default A, C). `check` requires a carrier of 1030 ± 0.2 MHz, PRI ≤ 10 s, every stagger entry and the jitter within ±PRI (so no interval overflows), and every interval ≥ 23.8 µs (the longest interrogation plus 2 µs), so interrogations never overlap.
- **Emissions.** Sum: P1 and P3 at the emitter's power on its mount. Control: P2 at `control_power` (a gain relative to the emitter power, default 0 dB) on the control antenna; omitted when that power is 0. Both carry the emitter's carrier.
- **Rendering.** The control channel is a scene emitter of its own (mount plan: same platform, lever arm, orientation and scan; antenna = control_antenna; power = control power), named `<emitter>.control` in truth links and in `RunPlan::channel_name`. `RunPlan.channels[i] = (resolved emitter, channel)` maps scene emitters back.
- **State:** `enabled`, `ticks`, `mode_a`, `mode_c`, `last_interval_ps`. `SetEnabled(false)` skips interrogations but keeps the schedule.

### 17.4 Transponder

- **Reception is link-level, pulse by pulse.** A transponder listens to its interrogators (scenario `interrogators`: omitted = every SSR, `[]` = none) on its primary antenna. Each delivered sum emission (exactly two pulses) creates a pending interrogation. P1 and P3 each get their own link query at their own emission instant (t_e + pulse start): power `received_power_w · amplitude²` and arrival A of the rise start, so a scanning beam or moving aircraft changes P3 relative to P1. t_P1, t_P3 are the half-amplitude arrivals A + ⌊r/2⌋; the mode is decoded from the spacing (within ±0.2 µs of 8 or 21 µs, else unknown); the decision timer is at t_P3 + 1 ps. The matching control emission (same emitter, same emission time) gets P2's power and arrival the same way and a timer at t_P2.
- **SLS at t_P2 (Annex 10 Vol IV 3.1.1.7, side-lobe suppression).** If P1 ≥ MTL and P2 was received: margin = 10·log10(P1/P2). Margin ≤ 0 dB suppresses; ≥ 9 dB never does; in between, the pair is suppressed unless a Philox draw u ∈ [0, 1) (instance 1, counter = number of draws so far) is below margin/9: the reply probability rises linearly in dB. A suppression marks the pair and opens a window [t_P2, t_P2 + suppression) (default 35 µs; Annex 10 Vol IV 3.1.1.7, side-lobe suppression characteristics).
- **Decision at t_P3 + 1 ps** (so every suppression starting at or before P3 has been processed, whatever order the events were scheduled in), in order: P1 or P3 below MTL → `below_mtl`; unknown mode → `unknown_mode`; SLS-marked → `sls_suppressed`; a planned reply not yet ended (`busy_until > t_P1`) or the dead time of a radiated one (`dead_until > t_P1`) → `dead_time`; a suppression window with start ≤ t_P3 and end > t_P1 → `suppressed`; disabled → `disabled`. Boundaries are exact: a dead time or window ending at t_P1 does not block (tested to 1 ps). Otherwise reply: F1's half-amplitude point at P3's exact half-amplitude arrival + reply_delay (default 3.0 µs, 3.1.1.7.10) + jitter (uniform ±reply_jitter, default 50 ns, Philox instance 0, counter = replies decided), computed in half picoseconds and rounded down once (within ½ ps). `check` keeps delay ± jitter within 3 ± 0.5 µs and the carrier within 1090 ± 3 MHz.
- **Radiation and dead time.** At the reply time a disabled transponder cancels the reply: nothing is radiated, `busy_until` is cleared and no dead time follows. Otherwise it radiates and `dead_until` = end of the reply's last pulse + dead_time (default 100 µs; at most 125 µs, Annex 10 Vol IV 3.1.1.7, dead time). Reply and altitude counters change only when a reply is radiated.
- **MTL.** Default −74 dBm. The standard's MTL is nominally −71 dBm within −69 to −77 dBm (Annex 10 Vol IV 3.1.1.7, receiver sensitivity; FAA TSO-C74c); −74 dBm stands for typical equipment, which is more sensitive than nominal.
- **Reply content.** Mode A: the squawk, with SPI when t_reply lies in an ident window `[at, at + duration)` (default 18 s, 3.1.1.6.3). Mode C: Gillham of `pressure_altitude_ft` at the decision; without altitude reporting, or outside the Gillham range, framing pulses only (`no_altitude`).
- **Carrier.** Each unit's carrier = frequency + offset, the offset uniform in ±carrier_spread (default 1 MHz) µHz from Philox (seed, entity, `Behavior`, instance 2) counter 0, drawn at resolution and recorded in the resolved scenario; lint keeps the whole spread within 1090 ± 3 MHz (3.1.1.2).
- **State:** `enabled`, `squawk`, `heard`, `below_mtl`, `unknown_mode`, `sls_suppressed`, `suppressed`, `dead_time`, `disabled`, `replies_a`, `replies_c`, `no_altitude`, `sls_draws`, `altitude_reported`, `altitude_ft`.
- **Declared approximations.** Detection is at link level: no pulse-amplitude, pulse-width or P1–P3 amplitude-ratio tests beyond the SLS margin, no overlapping-interrogation (garble) analysis, no reception of other interrogators' P2 without their sum pair, and the control antenna must share the sum antenna's mount.

### 17.5 Tested

Engine level (`iqsim-behavior/tests/mode_ac.rs`): every pulse position and width against the standard; interlace; stagger and jitter reproducible and bounded; reply codes, Mode C altitude and SPI; the reply delay exact to ½ ps with odd rises; P2 at 0 and +3 dB suppresses, P2 9 and 20 dB down always replies; the 0–9 dB band follows its draws; another interrogator's pair inside the suppression window is blocked and one after it answered; a suppressing P2 1 ps before or exactly at P3 blocks, 1 ps after does not; dead time (80 µs later dropped, 200 µs answered, zero dead time answers both) and its exact end (P1 at the end answered, 1 ps earlier not); a cancelled reply leaves no dead time; a beam fading between P1 and P3 leaves P3 below MTL; the MTL boundary; reply jitter; a generic responder ignores the control channel. The waveform tests also place each code bit alone at an independently written position. Runtime (`iqsim-runtime/tests/mode_ac.rs`, `examples/mode_ac.toml`): goldens across thread counts and replay; with the real rotating LVA sum/control patterns every reply was made within 2° of the beam, every interrogation with margin ≥ 9 dB above MTL was answered, and sidelobe interrogations with P2 ≥ P1 were suppressed (≥ 20 per aircraft); reply codes; per-unit carrier offsets; and every pulse at ≥ 30 dB SNR in the rendered IQ has its half-amplitude leading edge within 20 ns of truth + group delay and its width within 30 ns (measured: σ ≈ 4 ns, |error| ≤ 15 ns and ≤ 20 ns).

## 18. Reference scenario, exports and the independent checks (settled, prompt 13)

`examples/reference_modeac.toml` is the reference scenario: three Mode A/C aircraft on maneuvering routes (a 90° turn, a climb, a speed change then a turn), four fixed SSRs with different scan periods (4–6 s), PRFs (250, 310, 370, 430 Hz), staggers and jitters, and one fixed receiver with two 10 MS/s channels (8 MHz bandwidth) at 1030 and 1090 MHz, for 1.2 s with thermal noise. Every aircraft is in the main beam of every SSR once (12 reply bursts of 8–20 replies).

### 18.1 Truth tables (Parquet)

Written to `run/truth/<table>.parquet` by `iqsim_runtime::exports`, from the same pipeline result as `run/truth.json`, and listed in the manifest (§6). Never consumer-visible. Deterministic bytes: one row group, `PARQUET_1_0` writer, uncompressed, PLAIN, no dictionary, no statistics, no bloom filters, `created_by` = `iqsim <version>`; columns INT64 (unsigned ones as `Integer(64, unsigned)`), DOUBLE, BOOLEAN or UTF8 byte arrays, optional where nullable. Tables:

- `platform_states`: per platform at every multiple of the truth-state interval within the run and the trajectory's span: time, ECEF position and velocity, geodetic position, and pressure altitude (ft) where defined.
- `emissions`: id, emitter, channel, time, carrier (µHz), power, pulse count, first pulse start and last pulse end, cause (event kind, entity, sequence, command), trigger emission, the phase centre at the emission time (`tx_x/y/z_m`, `tx_lat/lon_deg`, `tx_height_m`), and the emitting platform's pressure altitude (`platform_pressure_altitude_ft`: the platform origin's, which is what a transponder reports, not the phase centre's).
- `pulses`: per emission and pulse index, start, rise, fall start, fall (ps) and amplitude.
- `causal_links`: emission → the emission that caused it, via which event.
- `arrivals`: per emission and receiver stream, the first pulse's arrival (ps), delay (s), and the render and output sample indices of that arrival (output index = ⌈(render index + decimation delay)/M⌉).
- `receptions`: per emission and listening behavior, direct arrival, delay, range, power, gains, polarization, shadow, `obstructed` (BOOLEAN) and `diffraction_loss_db` (DOUBLE).
- `entity_states`: long format (time, entity, behavior, key, value kind, value as i64).
- `admissions`: committed commands (ingress, requested and effective times, target, action, outcome).
- `path_delays`, only with an atmosphere (§32.6): per stream, emitter and ray at every multiple of the truth-state interval: time, `ray` (`direct` or `reflected`), geometric delay, tropospheric delay, ionospheric group delay, slant TEC and elevation.

### 18.2 Consumer knowledge (`consumer/knowledge.json`, schema version 1)

What a geolocation consumer is told, and nothing else. Per interrogator: name, surveyed position (WGS84 geodetic of the sum antenna's phase centre, height above the ellipsoid) and `survey_sigma_m`, carrier, nominal PRF and PRI, the mode interlace, and the scan: period, a UTC reference time (truth time 0, or the site trajectory's start if later; positions are evaluated there too), the boresight azimuth from true north at that time and the direction (clockwise or counterclockwise, from a 1/64-turn step). Emission positions and the scan use the renderer's transmitter lookback, so every rendered run exports. The scenario's name is not included. Per receiver: name, site, and per channel the stream id, centre frequency, sample rate and recording paths. No stagger, jitter, transponder, aircraft or causal field. With `[consumer_knowledge] survey_error = σ`, each published interrogator position is offset by an ENU vector of three independent N(0, σ²) components from the `SurveyError` stream (key (seed, interrogator entity, `SurveyError`, 0); sample 0 gives east and north, sample 1's I gives up; each unit-power component is scaled by √2·σ). The offsets are recorded in the resolved scenario. Without the table, σ = 0 and the positions are exact.

### 18.3 Independent decoder and estimator (`iqsim-testtools`)

Shares no code with the simulator (enforced, §9). Reads only SigMF recordings and the knowledge file.

- **Pulses.** Noise σ from the median power (`σ² = median/ln 2`); threshold max(6σ, 2.5·10⁻⁴ FS); each half-amplitude crossing interpolated by the cubic through the four surrounding magnitude samples; within one threshold run, parts more than 24 dB below the run's peak are ringing and are dropped; each adjacent pair of pulses is judged on its own, and both are `overlapped` only if a crossing between them is hidden or the magnitude between them stays ≥ half the weaker one. Recordings with non-finite samples are rejected. Measured edge error over all sampling phases: ≤ 4.2 ns (10 MS/s) and ≤ 6.9 ns (8 MS/s) without noise.
- **Mode A/C.** P1/P3 pairs by spacing (8/17/21/25 µs ± 0.2 µs, widths 0.8 ± 0.25 µs, within 6 dB); replies by F1–F2 20.3 ± 0.1 µs, code slots on the 1.45 µs grid ± 0.1 µs, SPI at F2 + 4.35 µs. A frame is garbled by an extra or overlapped pulse in its window within 20 dB of its framing amplitude (weaker ones are ignored), by the X slot, or by starting inside an earlier clean frame (phantoms made from that frame's own pulses). Gillham decoding is checked against all 1280 rows of the published table.
- **Estimator (`bistatic`).** Declared assumptions (`Assumptions`): transponder delay 3.0 µs, jitter uniform within ±100 ns, inter-channel TOA bias ≤ 15 ns, excess path ≤ 200 km, stagger and jitter within ±5 % of the nominal PRI, nominal PRIs more than 10 % apart, a symmetric reply region, ISA pressure altitude with MSL on the ellipsoid, ≥ 4 replies per burst. Association: every clean reply is paired with every interrogation whose P3 precedes it by a plausible Δ; pairs with Δ within 0.25 µs and replies within 3.5 slowest PRIs are linked (single linkage); a reply goes to the largest burst claiming it, decided after all claims (a tie for the largest: ambiguous, left out); the burst's median interrogation spacing must match exactly one nominal PRI within 5 %; identity is the strict Mode A majority (else none), altitude the Mode C median. The fix lies at the beam-centre azimuth (midpoint of the first and last answered interrogations, back-dated to emission, through the scan schedule), on the range-sum ellipsoid `L = c(Δ̄ − 3 µs) + |S − R|`, at the Mode C height. That point is not always unique: at a fixed height the range sum can first fall along the beam (aircraft high and close to the SSR, towards the receiver). The solver scans ρ ∈ [0, L] in L/2000 steps for sign changes and rejects a burst with two roots (`AmbiguousGeometry`). Error budget per fix, propagated through the solver's Jacobian: σ_L = c·√(J²/(3N) + Σ(σ_P3² + σ_F1²)/N²), each edge's TOA σ being half a sample over its own channel's amplitude SNR; σ_θ = √((ω·PRI)²/24 + σ_edge²/2) with σ_edge = 0.25° (the 0–9 dB SLS band assumed ≤ 0.9° wide); σ_h = 100 ft/√12; the stated survey σ per axis; bias bound c·15 ns. Truth is read only after estimation, to score.

### 18.4 Tested (`iqsim-runtime/tests/reference.rs`, `iqsim-cli/tests/cli.rs`)

Four runs: the example; a noiseless variant (no thermal noise, no reply jitter); seed 14 with a 5 m survey error; and the held-out seed 21. Decoding is scored one to one: every truth reply is decoded clean with the right squawk, SPI (ac1 only) and Mode C altitude (truth platform pressure altitude rounded to 100 ft), no clean decoded reply is unmatched, and every matched interrogation has the right mode (≥ 95 % of replies and ≥ 90 % of interrogations decoded, four SSRs sharing the uplink; interrogation precision ≥ 95 %, ≥ 75 % without noise). Reply delay from the IQ minus the truth bistatic excess: noiseless within 10 ns of 3 µs; with 50 ns jitter, mean within 3σ/√N + 4 ns of 3 µs, σ in 25–35 ns, every value within 70 ns, both tails beyond ±40 ns. Geolocation: all 12 truth bursts of ≥ 4 replies give exactly one fix with the right interrogator, identity and Mode C level, no spurious fix, each within 4σ + bias horizontally and vertically, and the RMS normalized horizontal error in [0.1, 1.5], also on a held-out seed (21) scored only after the assumptions were frozen. An interrogator whose platform starts after the epoch exports and replays (`iqsim-runtime/tests/mode_ac.rs`). Library and CLI runs match the same goldens (`runtime/reference_*`); replay succeeds; the SigMF metadata and the knowledge file name no aircraft, transponder, squawk or causal field; an altered export record fails replay; the published survey offsets are nonzero and of the stated scale.


## 19. Bounded pipeline and pacing (prompt 14)

### 19.1 One window for all stages

`iqsim_runtime::pipeline::Scheduler` runs the same stages for recording and replay. `Pipeline::step` keeps the synchronous path for manual stepping and tests. Let B be the configured block duration in ps. Every stream has a whole number of samples per B. For the ideal and fixed-offset maps, stream i starts block b at bB + oᵢ. Define

- Lᵢ as the §16.2 filter lead, including the sample margin.
- Nᵢ as the duration of the noise filter's extra white samples (§5.4), rounded up to ps, or zero.
- H = max(0, maxᵢ(oᵢ + max(Lᵢ, Nᵢ))) − min(0, minᵢ oᵢ), with H = 0 for no streams.
- T as the total latency budget. The default is B + H + 100 ms. Reject T < B + H.
- D = min(⌊(T − H)/B⌋, 4096, number of blocks). The 4096 cap limits allocation for very short blocks.

One slot is acquired **before** reserving a block. It remains occupied across all queues, workers, reordering and pacing until required delivery completes. With b the oldest undelivered block, the last reserved block is at most b + D − 1. Its latest dependency is at most bB + DB + maxᵢ(oᵢ + Lᵢ), hence within T of the oldest acquisition. At most min(worker count, D) blocks are being built, rendered or converted at once, which limits source-window memory. The other main queues hold at most D blocks. A required write has at most one outstanding request.

### 19.2 Reservation and ownership

- The actor checks for waiting admissions before taking the next reservation. Holding its mutex, it advances behavior as in §16, reserving the union of all acquisition spans and their forward response support. This covers the entire fitted block even for a truncated last output. Geometry and work-list preparation only receive immutable plan data and snapshots of the reserved emissions. Retiring an emission preserves snapshots already handed off. Command insertion and ingress assignment hold the same mutex. No actor lock is held while waiting on a pipeline queue or sink.
- **Workers (prompt 30a).** `--threads` workers live as long as the run and do all of its block building, CPU rendering, receiver stages and ordered work (`pipeline/pool.rs`). With `--threads 1` one worker does everything in order. The behavior thread, which reserves blocks, and the delivery threads are separate and not counted. A free worker takes the ordered stage of the next block first, then a task of the oldest block in progress, then a new block.
- **Block building** has the stages of `scene/build.rs`: fit each link, plan and read the source windows, filter the windows in pieces, assemble. Links are fitted in batches worth at least 0.1 ms by their last measured cost (a link that costs that much alone is a batch alone, prompt 30b), and windows are cut into pieces of about 0.4 ms, so small blocks are built inline by one worker. Results go to the slot of their link or piece. Windows enter the arena in the order of their group key. Neither the thread count nor the completion order can change a work list.
- **Order of blocks (since prompt 30b per link).** Terrain surveys and tracks and grid-cell memos (§33.7) belong to one link and see the blocks in order: a link is fitted for a block once its fits for all earlier blocks are done, whatever block other links are at (`FitOrder`). A block therefore starts as soon as a worker is free. A failed fit counts as done, so that no later block waits for it. A link's state is used by one worker at a time. State that several links share must not depend on the order of blocks. An operator command replaces the scene, and the new scene has caches and an order of its own.
  - Sources see the blocks in order: a block reads its sources only when every stream of the block before it has read its own.
  - The slowest single link, or batch of links, is thus the most that fitting can limit a run beyond the workers together (§34).
  - Kernels and edge tables are shared pure functions of their key: two workers may build the same one, with no lock held, and either copy serves. The streams of one block may read a shared source in any order, so a read must not depend on earlier reads, and a source that has failed reports the same failure to every later reader.
- **Errors.** The run reports what a serial run would meet first: the lowest block; in it the lowest stream that failed to build (lowest link fit, then lowest link's windows, then the lowest window), and only if every stream was built, the lowest stream that failed to render.
- The sole CPU partition adds every path by checked i64 addition into the global sum. After reduction, workers truncate any discarded tail, then apply either the port converter or immutable receiver stages 0–4. A GPU that finalizes a receiver channel does the same (`RenderDevice::prepare_receiver`, §23.4): only stages 5–7 wait for the block before. Noise reads Philox counters only. Those counters consume no future truth events, so Nᵢ counts toward capacity without extending the behavior log. Decimation reads past samples only.
- The ordered stage reassembles by block number. One `ReceiverChannelState` per channel checks channel identity, block number and first sample before consuming a `ReceiverInput`. It carries decimation history, AGC and clip counts through stages 5–7. Noise correlation may process adjacent outputs together, always summing taps in increasing order within each output. Geometry summaries and sample progress advance in order.
- Block zero is reserved before preparing scheduled pulse tables at nominal and initial Doppler offsets. The initial one-sample fit is a cache hint. The actual work list still selects the fitted offset for each segment. Preparation precedes the timed interval. Before pacing starts, the workers also fit block 0 once for every link to fill the caches: resampling kernels, the first ground survey, the first grid cell (prompt 30b). Building the kernels of 13 satellites takes about 120 ms, longer than a block may wait. The block itself is built again from those caches.
- A run that has to keep up with a clock (`Pacer::paced`: real time, hardware pacing, SDR input) builds resampling kernels before its blocks need them (prompt 31, `pipeline/ahead.rs`). An aircraft turning at 60° of bank needs several new kernels a second, each tens of milliseconds of work, and such a run used to underrun. The kernels of the first 2 s are built on all workers before pacing starts. Then one thread, beside the `--threads` workers, stays up to 10 s ahead of delivery. It reads the direct path of every continuous link every 100 ms and builds the offsets in between and one grid step on either side. Kernels depend only on their key, so no sample changes. It is a forecast: a block still builds a kernel that is missing. That holds for edge tables of pulses, reflected paths, a relay's inputs and the links of an operator's later change.

### 19.3 Release and delivery

`Pacer` supplies the release authority. `Unpaced` skips deadlines. A hardware pacer can wait on device backpressure without a wall epoch. `WallClock` sets block zero to monotonic start + ⌈(T − H)/1000⌉ ns. Block b is due ⌈bB/1000⌉ ns after that epoch. Absolute offsets prevent cumulative rounding or sleep drift. Each block must be ready strictly before its release. A miss reports the first stage crossing the deadline and the total lateness at readiness (CLI exit 3). There is no drop or zero fill.

Required delivery must complete by scheduled release plus `delivery_timeout` (default 50 ms). The scheduler checks the worker's completion time and bounds the acknowledgement wait. A timeout fails the run (exit 4). SigMF delivery includes checked writes and flushing to the OS of every recording for that block. Closing all files, durable sync, length checks and metadata have a separate five-second bound after the last block. A blocking system call may complete after timeout. No successful manifest is produced on failure. Best-effort preview receives only IQ and block/stream indices via a separate bounded `try_send` after required delivery. Full and disconnected queues count as preview drops.

**Required sinks (prompt 15).** The one required-delivery worker owns every required sink (`iqsim_runtime::sinks::Sinks`: SigMF, strict framed ZMQ, VITA-49), each with its attached streams in plan order. It delivers block by block in the order sinks are first attached. A windowed sink (framed ZMQ) returns from `deliver` once the block is in every consumer's window. Its acknowledgement is held to the same block deadline and checked at the next block and at `finish`, so a successful `deliver` never proves delivery by itself. Only `finish` (END_ACK) does. The finish allowance is the largest of the sinks' (SigMF 5 s, framed `operation_timeout`, VITA 1 s); each sink still applies its own allowance within it (a framed END_ACK must arrive within its own `operation_timeout`).

`run/telemetry.json` records T, H, D, wall admission latency (`admission_ns`), operator commit lock duration per hold (`admission_lock_ns`), journal syncs for operator holds (`journal_syncs`), requested-to-effective delay, preview drops and per-block C, stage timings, the parts of block building (`geometry_stages`: path fits, stage 1, window arena, other), the time since the start at which each block was delivered (`delivered_ns`, prompt 30b: its slope is the run's speed without startup), four queue depths (blocks waiting for a worker, in progress, awaiting the ordered stage, awaiting release), readiness and required-delivery margins. `admission_ns` has one entry per operator command, including retries and protocol conflicts, in handling order. `admission_lock_ns` has one entry per lock hold that handled at least one command; a hold can cover several queued commands. The lock duration covers final validation, insertion and the hold's sync. Total latency also includes preparation, duty-cap waiting and earlier holds of the same batch. Both exclude reply delivery. Building, render and receiver times are worker time summed over the workers, so on several workers they can exceed the elapsed time. Wall margins are null offline. Status reports the next reservation and ordered sample progress separately. The §16.5 canonical record retains only deterministic horizons and admissions.

## 20. Libraries and templates (prompt 17)

Plan, "Interfaces" (Scenario files) and "World model" (Platforms and mounts). Code: `iqsim_scenario::library` (`load`, `instantiate_template`), `iqsim_runtime::offline` (assets, bundle, `replay_with`), `sim new`.

### 20.1 Items and files

A library root is a directory with one subdirectory per kind. An item is `<root>/<kind dir>/<name>.toml`, where `<name>` is a plain identifier (`[A-Za-z0-9][A-Za-z0-9_-]*`). The file holds `schema_version = 1`, an optional `description` string and exactly one table named after its kind; any other top-level key is an error, and a kind table in the wrong directory names the right one.

| Kind | Directory | Table | Referenced by | Item may not set |
| --- | --- | --- | --- | --- |
| Platform template | `platforms/` | `[platform]` | platform `template = "<name>"` | `name`, `template`, `position`, `airframe.path`, an emitter's `iq_file` |
| Antenna | `antennas/` | `[antenna]` | a mount `antenna`, `ssr_interrogator.control_antenna` or array `element` name; `[[antennas]] preset` | `name`, `preset`, `path` |
| Waveform preset | `waveforms/` | `[waveform]` (`kind`, `pulse`, `multitone`, `mode_s`, `dme`, `radar`, `analog`, `digital`) | emitter `waveform = "<name>"` | anything else; `kind = "iq_file"` |
| Receiver profile | `receivers/` | `[receiver]` | receiver `profile = "<name>"` | `name`, `platform`, `profile` |
| Emitter preset | `emitters/` | `[emitter]` | emitter `preset = "<name>"` | `name`, `platform`, `preset`, `iq_file` |

Interrogator and transponder presets are emitter presets. A template's `emitters` are partial emitters without `platform`. A waveform preset's `kind` is a built-in waveform (see §11.4 and §29). **Library items cannot reference files yet** (pattern grids, airframe files, IQ recordings): their relative paths would need a defined base and bundle layout.

### 20.2 Resolution order and conflicts

- **Search path:** only the scenario's `[library] paths`, in order, each relative to the scenario file's real directory (symlinks resolved, in `sim lint` and `sim run` alike) unless absolute, canonicalized. A path that is not a directory is an error at its string. There is no environment or command-line search path for runs: the scenario bytes (hashed in the manifest) fix it. The first root containing `<kind dir>/<name>.toml` wins. Since prompt 18, a later root that holds the same item is reported as a warning at the start of the winning file, naming every shadowed path (`Loaded::warnings`).
- **Declared names win:** an `[[antennas]]` entry, the built-in `isotropic` and the built-in waveforms are never looked up.
- **Without library paths**, a `template`, `preset` or `profile` is an error ("the scenario has no [library] paths"). Unknown antennas and waveforms keep their pre-library diagnostics. With library paths, every emitter `waveform` that is not built in is a waveform preset name and must be an identifier. With paths, an unknown name is reported at the reference with every searched root.
- **Nesting:** an item may reference items of other kinds (a template's mounts name library antennas, its emitters name presets; a preset names a library waveform and control antenna; a library array names a library element). Items of the same kind do not nest. The loader runs whole expansion passes, loading each pass's newly requested files, until a pass requests none (at most 64 passes). Only the final pass's diagnostics are reported, and only the files it used are recorded.
- **Template emitters** become top-level emitters named `<platform>_<name>` on that platform, after the scenario's own `[[emitters]]`, in platform and list order. A collision with another name is the ordinary duplicate-name error, reported at the `template` reference (or at the scenario's override entry).
- **Library antennas** are added as `[[antennas]]` entries after the scenario's own, in order of first reference: mounts (platform order, after templates), then control antennas (emitter order, after presets), then array elements.

### 20.3 Merge rule

The referencing table wins. For an emitter, from weakest to strongest: waveform preset, emitter preset, template entry, then the scenario's table (a top-level `[[emitters]]` entry, or the platform's `emitters` entry of the same name). Tables merge key by key, recursively. Two non-empty arrays whose elements are all tables with a string `name` (mounts, channels, template emitters) merge element by element by name: the library's elements in order (each merged with the scenario's element of the same name), then the scenario's new names in order. Every other value is replaced by the scenario's: scalars, arrays of scalars (`stagger`), arrays of unnamed tables (`maneuvers`, `plates`, `ident`), and an empty array, so `mounts = []` clears a template's mounts. There is no other deletion. Merging happens on the TOML tree before the strict typed parse, so every check of §11.4 applies to the expanded scenario, and each value keeps the span of the file it came from: diagnostics render as `<library file>:line:col` for library values and `<scenario>:line:col` for overrides (`Sources`: the scenario at offset 0, each library file one byte after the previous). The JSON Schema (`schema/scenario.schema.json`) describes the authored file: `Authored*` definitions with the reference keys, everything but `name` (and `platform`) optional with nested tables partial, and the full requirements applied when the reference is absent. `sim lint` is authoritative.

### 20.4 Scenario templates and `sim new`

A scenario template is a complete scenario at `<root>/scenarios/<name>.toml`, whose `[library] paths` are relative to the template itself (the starter template uses `".."`), so it lints in place. `sim new --template <name> <dir> [--library <libdir>]...` searches `--library` roots in order, then `$IQSIM_LIBRARY_PATH` (colon-separated), then `<executable>/../share/iqsim/library`, then the workspace `library/` compiled into development builds; the first root with the template wins (`sim new --list` shows the winners). It rewrites each library path to the absolute directory it names, every other relative file path (`world.geoid.path`, an antenna's `path`, an airframe `path`, an `iq_file.path`, including on a platform's emitters) to the absolute path it names, and `metadata.name` to `<dir>`'s name, by span, keeping every other byte. It lints the result through `load` and only then creates `<dir>/scenario.toml` with `create_new` (`<dir>` must be absent or empty; an unreadable `<dir>` is an error, and an existing file is never replaced).

### 20.5 Starter library (`library/`)

- Platform templates: `generic_transport` (2 m × 38 m fuselage, wings, fin), `generic_business_jet` (1.1 m × 18 m fuselage, low wings, T-tail), both with `top_blade` (roll 180°) and `bottom_blade` L-band blades just outside the skin and a default `xpdr` (preset `mode_ac_transponder`, bottom blade); `ssr_site` (mount `lva`: `lva_sum`, 12 m up, pitch 90°).
- Antennas: `l_band_blade` (blade, 1 m ground plane), `lva_sum` and `lva_control` (SSR, 2.4°, control fill −20 dB).
- Emitter presets: `ssr_terminal` (1030 MHz, 60 dBm, 4.8 s, 400 Hz, three-step stagger, ±2 µs), `ssr_enroute` (63 dBm, 10 s, 250 Hz, two-step stagger, ±3 µs), both on mount `lva` with control antenna `lva_control` and A/C interlace; `mode_ac_transponder` (1090 MHz, 54 dBm, squawk 1200).
- Receiver profiles: `dual_1030_1090` (`uplink` 1030 MHz and `downlink` 1090 MHz, 10 MS/s, 8 MHz, 20 dB gain, 5 dB NF, 16-bit ADC at −10 dBm); `wideband` (`wide` at 1060 MHz, 80 MS/s, 64 MHz, 6 dB NF).
- Waveform preset `pulse_1us` (1 µs, 50 ns edges). Scenario template `terminal_area`.

`examples/reference_modeac.toml` uses `ssr_site`, `lva_*`, `ssr_terminal`, `mode_ac_transponder` and `dual_1030_1090`, and resolves to exactly the scenario it replaced (`crates/iqsim-runtime/tests/library/reference_modeac_inline.toml`, compared by resolved scenario).

## 21. Lint advisories and the dry run (prompt 18)

Plan, "Interfaces" (`sim lint`, `sim dry-run`) and "Output/resource budget". Code: `iqsim_scenario::{advise, budget}`, `iqsim_runtime::dry_run`, `sim lint`, `sim dry-run`.

### 21.1 Rule: every message is actionable

Every lint, budget and dry-run diagnostic says what is wrong, where (`file:line:col`, with the source line and a caret), and how to fix it (a `help:` line). The dry run's JSON carries the same text and location per diagnostic. Diagnostics are sorted by position in the file.

### 21.2 Advisories (warnings on a valid scenario)

- **Unattached antenna:** an `[[antennas]]` entry that no mount, control antenna or array element names. A mount the scenario itself declares (not a template's) that nothing uses.
- **No mount:** an emitter (not an interrogator, which must have one), receiver or antenna port without `mount` radiates or receives isotropically at its platform's reference point. The help names the platform's mounts, or says how to declare an explicit isotropic mount, which renders identically (tested).
- **Overlapping channels:** two channels of one receiver whose passbands (centre ± bandwidth/2) overlap, computed exactly in doubled µHz. A note points at the other channel.
- **Library shadowing:** §20.2.
- **Plausibility:** values outside these ranges (`iqsim_scenario::PLAUSIBILITY`):

| Value | Range | Basis |
| --- | --- | --- |
| Mode A/C transponder power | 48.5 – 57 dBm | ICAO Annex 10 Vol IV: 18.5 – 27 dBW (70 – 500 W) at the antenna end |
| Mode A/C transponder MTL | −77 – −71 dBm | ICAO Annex 10 Vol IV: −74 ± 3 dBm |
| SSR interrogator power | 50 – 67 dBm | about 0.1 – 5 kW peak |
| SSR interrogator PRF | 50 – 500 Hz | typical 100 – 450 Hz |
| any emitter power | −150 – 90 dBm | above 1 MW, or far below any thermal noise |
| front-end noise figure | 0.3 – 30 dB | best LNAs to poor front ends |
| front-end gain | −30 – 100 dB | one front end |

- **Budget:** §8. A real-time overload is the only advisory that is an error.

### 21.3 `sim dry-run [--realtime|--offline] [--json] [--bin <SECONDS>] <FILE>`

The scenario is loaded, linted and resolved exactly as for `sim run`. Then behavior and geometry run over the whole duration, and work lists are built for every receiver channel and antenna port, with or without sinks. Nothing is rendered or written. A stream without sinks takes part in behavior and horizons as in a run. The report is text on stdout, or one JSON object (`"schema": "iqsim-dry-run/1"`) with `--json`; a scenario that fails to load still prints one object (`"failed": true`, `"error"`: the rendered diagnostics) with `--json`. A survey's extra receiver chains (streams without sinks) add no noise lookahead, so latency admission and horizons are those of a run. Exit 1 if any diagnostic is an error, or the scenario fails to load.

- **Bands.** Per (emitter channel, target) link: `pass` when |carrier − centre| ≤ the passband edge, `transition` below the stopband edge, `stop` beyond it.
- **Visibility.** A link is visible in a bin (default 100 ms, rounded up to whole blocks, at most the run) when the block's work list keeps one of its segments: the scene's own activity filter and lossless cull (¼ LSB, §2) decide, not the dry run. Segments map to their emitter through the scene link that built them (`PathSegment::coord_source` → `BlockLog::paths[..].link`). Fitted paths that never reach a work list (an inactive recording, a culled path) count only in the fit statistics. Intervals of adjacent visible bins are merged. Times print to the microsecond.
- **Power.** The largest |amplitude| of the link's kept segments (evaluated at nine points per segment), in volts at the target's reference plane. That includes antenna gains, blockage and, for CW, the tap response. For pulsed and sampled emissions it is multiplied by |H(carrier − centre)|, because their edge tables and kernels carry the response. A stop-band pulse is thus counted at its narrowband level, a lower bound on its edge transients. A kept link whose narrowband level is nil (far stop band) shows "edges only" (JSON `peak_power_dbm: null` with visible intervals).
- **SNR.** P / (k·T₀·F·B_n), with k = 1.380649·10⁻²³ J/K, T₀ = 290 K, F from `front_end.noise_figure` (0 dB without a front end) and B_n = ∫|H_rx(f)|² df over the complex sample rate (8192-point midpoint rule). There is none for antenna ports or with `thermal_noise = false`.
- **Full scale.** Peak power relative to a full-scale tone (V_fs²/R₀), in dBFS. Per target, the clip check takes the largest per-block sum of the always-on links' peaks (CW, sampled sources) plus the strongest pulsed link's peak. Short pulses of independent emitters rarely coincide. Above 0 dBFS it is a warning: the ADC may clip (counted), or an antenna port would fail the run (§2). For the reference scenario the check flags `rx.uplink` at +0.5 dBFS, and the rendered run counts 4 clipped ADC components there.
- **Silent links.** An in-band (pass or transition) link that is never visible is one warning per emitter channel, listing its targets. A transponder with no interrogator in the scenario gets that as its help.
- **Out of band.** An emitter whose primary carrier is in the stop band of every target is listed and warned at its `frequency`: it reaches them only at least the smallest stopband attenuation down (it may still be rendered, attenuated). The help gives the nearest target and its distance beyond the passband edge.
- **Terrain coverage** (since prompt 22, §25.8): `smooth_earth` without `[terrain]`; otherwise `loaded` with the source, formats, finest post spacing, the selected tiles and, per platform, how many of its sampled positions the tiles cover. Propagation is opt-in (§26.5).
- **Geometry fits.** Per target: the path-blocks fitted, segments, and splits by reason (`rx_knot`, `tx_knot`, `refine`, `blockage`, `pattern_region`, `boundary` and the §26.7 transitions). See §26.10 for per-ray power and timing.
- **Render cost** per second of scenario, per target: mean and largest work-list paths per block, and path-samples by emission kind. CW and sampled sources count every segment sample. Pulses count each pulse's extent (rise table start to fall table end), capped at the segment length, because the kernels skip empty chunks. `dense` counts every segment sample. Output samples are also given.
- **Budget.** The tables and diagnostics of §8.
- **Real time** (since prompt 30b). Whether a machine can keep up, from the same work lists (§34). `--profile <FILE>` gives a measured machine, `--threads` and `--backend` the workers and devices, none of which is opened. Without a profile the text says that it describes an unmeasured machine and does not depend on the machine that prints it. JSON: `estimate`, or `estimate.error` when there is none. A "no" is not an error and does not change the exit status.

Golden text for `sim lint` and `sim dry-run` (the reference scenario, `examples/minimal.toml` and the fixtures in `crates/iqsim-cli/tests/dry_run/`) lives in `tests/golden/cli/*.txt` (`iqsim_testkit::assert_golden_text`, blessed like any golden). PCIe partition cases are tested through `budget::budget_with`. Prompt 21 extends them.

## 22. Packaging and replay bundles (prompt 19)

Prompt 24 adds an optional third executable, `sim-uhd`. The sole exception to the hardware link ban below is its pinned dependency on `libuhd.so.4.6.0` (§27).

Plan, "Requirements" (Easy installation). Code: `xtask/src/package.rs` (`package`, `vendor`, `container-test`), `xtask/src/tar.rs`, `packaging/`, `iqsim_runtime::bundle`, `sim bundle`, `sim replay --bundle`. Operator guide: `docs/install.md`, `docs/quickstart.md`.

### 22.1 Install tree and artifacts

`cargo xtask package` builds `sim` with `cargo build --release --locked --offline -p iqsim-cli` and stages `<target dir>/package/iqsim-<version>-<target>/`. The tree is an install prefix: `bin/sim`, `share/iqsim/{library,examples,schema,gnuradio,quickstart}`, `share/doc/iqsim/` (README, install, quickstart, transport, contracts, `BUILD-INFO.txt`) and `share/licenses/iqsim/` (`THIRD-PARTY.md`, each linked crate's license files, libzmq's `COPYING*` and its bundled SHA-1's BSD notice; a crate with no license file of its own fails the package unless `LICENSE_FROM` names the crate whose files apply). `sim` finds templates at `<bin>/../share/iqsim/library` (§20.4), and the examples' relative `[library] paths` (`../library`) hold in the tree, so it works unpacked anywhere and under `/usr` from the RPM. Before writing archives, the staged binary must:

- print exactly `sim <version>`;
- find its templates under the staged library;
- lint every shipped example;
- link no library whose name contains `cuda`, `nvidia`, `nvrtc`, `cublas` or `uhd` (`readelf -d` on Linux, `otool -L` on macOS; a missing or failing tool fails the package). On Linux it must link only `libc`, `libm`, `libgcc_s`, `libstdc++`, `libpthread`, `libdl`, `librt`, `libutil` and the dynamic loader.

Artifacts: `iqsim-<version>-<target>.tar.gz` and, on Linux with `rpmbuild`, `iqsim-<version>-1<dist>.<arch>.rpm` built from that tarball by `packaging/rpm/iqsim.spec`, plus `SHA256SUMS`. The tarball is deterministic: ustar entries sorted by path, owned by root:root (0:0), mode 0755 for directories, `bin/*` and `*.sh` and 0644 otherwise, modification time `SOURCE_DATE_EPOCH` or the last commit's time, a PAX `path` record for paths that do not fit ustar, then `gzip -9 -n`. The RPM installs the tree unchanged: no strip, no debuginfo, no build-id links, no post-install processing. So the binary keeps the hash recorded in `BUILD-INFO.txt`, and the build identity that replay checks (§6) is the one that was tested.

### 22.2 Features and native prerequisites

The default build has no CUDA dependency. `iqsim-cli`'s `cuda` feature (off by default) pulls in `iqsim-render-cuda` with its own `cuda` feature, and `sim --version` then reads `sim <version> (features: cuda)`. `cargo xtask deps` fails if the default `iqsim-cli` tree contains `iqsim-render-cuda`, or if `--features cuda` does not. Since prompt 20, the CUDA build needs `nvcc` (CUDA 13.x) at build time only. At run time it loads the NVIDIA driver (CUDA 13.0+, R580+) when present and falls back to the CPU backend otherwise. Its manifest's `build.features` is `["cuda"]` (§23.6). Packaging of the CUDA variant is described in §23.7.

Build prerequisites: the pinned toolchain, a C and a C++ compiler and `ar` for the vendored libzmq 4.3.4 (`zeromq-src` compiles it with the `cc` crate: no cmake, autotools, pkg-config or libsodium, so no ZMQ CURVE). `rpmbuild` and `gzip` are needed for packaging. Runtime prerequisites: glibc 2.34 or later (RHEL 9), `libstdc++` and `libgcc_s`; libzmq is static.

### 22.3 Vendored and offline builds

- `cargo xtask vendor [DIR]` runs `cargo vendor --locked --versioned-dirs DIR` (default `vendor/`, ignored by git).
- `.cargo/vendored.toml` replaces crates.io with `vendor/` and sets `net.offline`.
- `.cargo/internal-registry.toml` replaces it with a sparse-index mirror instead.

Either is passed with `cargo --config <file>`, or appended to `.cargo/config.toml` so that the cargo commands `cargo xtask` spawns use it too. Relative paths resolve from the workspace root.

`packaging/verify-offline-build.sh [--isolation auto|unshare|sandbox-exec|external]` builds `sim` with:

- an empty `CARGO_HOME`, `--locked --offline` and the vendored config;
- unreachable HTTP(S) proxies;
- networking removed: `unshare -rn` on Linux, a deny-network `sandbox-exec` profile on macOS, or a caller that already removed it.

Before building, bounded TCP probes to three public addresses must fail inside the same sandbox, and a shell that cannot probe fails the script. With `--isolation external` the caller removes the network; the probes are then only a sanity check. After building, the binary must run `--version` and a lint.

`cargo xtask container-test` (podman; prints a message and exits successfully without it) runs three steps:

1. It builds a builder image from `packaging/container/Containerfile.build`, tagged with the toolchain and a hash of the base image name and Containerfile: the RHEL 9-compatible base (default UBI 9), `gcc`, `gcc-c++`, `binutils`, `rpm-build` and the pinned toolchain. This is the only networked step.
2. With `--network=none` and the source mounted read-only, it runs `verify-offline-build.sh --isolation external` and then `cargo xtask package` from `vendor/`.
3. It takes the RPM and tarball from the fresh `SHA256SUMS` (one of each, checksums verified; earlier artifacts are removed first). With `--network=none` on a fresh base container, it runs `rpm -i`, `rpm -V` and `packaging/quickstart-check.sh`, and checks that the unpacked tarball finds its own library.

`packaging/quickstart-check.sh` runs `docs/quickstart.md` step by step. The CLI test `quickstart.rs` runs it against the development binary in CI.

### 22.4 Replay bundles (`iqsim-replay-bundle/1`)

`sim bundle <MANIFEST> --out <DIR>` (`write_bundle`) writes a directory, which must not exist or be empty:

- `bundle.json`;
- `run/manifest.json` (byte copy) and, if the manifest has an event log, `run/events.jsonl` (its recorded path is relative to the output directory and must be `run/<file>`);
- `files/<rest>` for the scenario source and every non-library asset, where `<rest>` is the recorded path, lexically normalized, below the **recorded root**: the deepest directory holding all of them;
- `library/<kind dir>/<name>.toml` for every library item, taken from the run's own `run/library` copy when it matches, otherwise from the recorded path.

Every file is streamed (bounded memory) and checked against the manifest's length and SHA-256 while it is copied. A path recorded twice is copied once, but every distinct recorded path is still read and checked; two different contents at one bundle path are refused. A recorded path whose `..` climbs above the recorded root is refused, because in the bundle it would leave `files/`. The event log must be recorded as exactly `run/events.jsonl`, and a run with an event log beside a manifest that records none is refused, as replay refuses it.

The layout is a function of the manifest and the recorded root alone. The index must be exactly that layout, and the bundle directory must hold exactly the indexed files plus `bundle.json` and the (empty) directories.

`bundle.json` (`BundleIndex`, unknown fields rejected) holds:

- `format`;
- `manifest_deterministic_sha256`;
- `recorded_root` (normalized, absolute, UTF-8);
- `scenario` (bundle path);
- `files`: role (`manifest`, `event_log`, `scenario`, `asset`, `library_item`), logical name, bundle path, length and SHA-256, sorted by role then path.

`write_bundle` ends by opening the bundle as replay does (everything but rendering). It refuses a run that would not resolve inside the bundle, such as an input named by an absolute path, reached through a symbolic link, or through a directory the bundle does not hold.

`sim replay --bundle <DIR>` (`replay_bundle`) checks, in order:

1. The tree and the index. The bundle may hold only directories and regular files: no symbolic link, no special file. The index lists exactly the files present, each once, as plain relative UTF-8 paths, with the right length and hash. The format is right and the recorded root normalized. Exactly one manifest sits at `run/manifest.json`. Every other entry, the scenario entry included, is exactly the file, role and record that the manifest's layout under the recorded root determines.
2. The manifest replay as §6, with inputs mapped by text. A recorded path `<recorded root>/<rest>` is read from `<bundle>/files/<rest>`, so `.` and `..` keep their meaning, but `<rest>` may not climb above the root. Library items come only from `<bundle>/library` (`LibrarySearch::Only`). While the scenario resolves, an input guard refuses to open any file that is not one of the bundle's indexed scenario or asset files, after canonicalization. An absolute path, a `..` out of `files/` or an unindexed file therefore fails before it is opened. Since prompt 22 a directory is accepted where it canonically holds indexed files (the terrain directory, which may also be the files root itself), and the terrain keeps the guard (now thread-safe) for every tile it loads later in the run. The scenario resolved inside the bundle is compared under its recorded paths: `ResolvedScenario::map_input_paths` maps the IQ data and metadata, geoid, pattern-grid, airframe, ground-table and terrain directory and tile paths back. The resolved-scenario hash, warnings and asset list are then checked unchanged, and a bundle path (`<bundle>/files/…`) left anywhere in the mapped scenario is an error.
3. The manifest's deterministic hash equals the index's.
4. The re-render, compared output by output with truth and exports (§6). Rendering uses the bundle paths; no path enters a sample, truth or export hash.

Bundle paths are handled as UTF-8 text; a bundle directory whose path is not UTF-8 is refused. A bundle replays only on the build that made the run (§6).

## 23. CUDA backend (prompt 20)

Plan, "Compute backends and scaling", "Time, numerics and determinism", "Receiver model". Code: `crates/iqsim-render-cuda` (`build.rs`, `src/kernels/iqsim.cu`, `src/device.rs`, the FFI module, and `src/lib.rs`), the `ChainConstants`/`ChainHistory`/`commit_external` interface in **iqsim-receiver**, `RunOptions::backend` and `register_cuda_build` in **iqsim-runtime**, `--backend` and `sim backend` in **iqsim-cli**, `cargo xtask gpu-test`, `package --cuda` and `container-test --cuda`.

### 23.1 Build

- The crate's `cuda` feature (off by default; `iqsim-cli/cuda` turns it on) runs `nvcc` from `build.rs`. It looks in `$NVCC`, `$CUDA_HOME/bin`, `$CUDA_PATH/bin`, `/usr/local/cuda/bin` and then `PATH`. Without nvcc the build fails with a message that names the toolkit (CUDA 13.x, tested 13.4.92) and explains that only the build needs it. Without the feature, nvcc is never looked for and the crate only reports `NotBuilt`.
- The command is `nvcc --fatbin -O3 --fmad=false -ftz=false -prec-div=true -prec-sqrt=true -std=c++17 -Werror all-warnings`, with SASS for sm_75 and sm_86 and compute_86 PTX. There is no `--use_fast_math` and no `__f*` fast intrinsic (§1.4). The PTX holds no `fma.` instruction. The SASS has FFMA only inside the correctly rounded division and square-root sequences, which `-prec-div/-prec-sqrt` define.
- The fatbin is written to `OUT_DIR` and embedded with `include_bytes!`. Its SHA-256, the `nvcc --version` release line and the flags are compiled in as `build_info()`. The `.cu` file is under `src/`, so the source fingerprint (§6) covers it.
- **Machine code.** SASS runs on compute capability 7.5 and on 8.6 to 8.9. The compute_86 PTX is JIT-compiled by the driver on 9.0 and later. A device of 7.0, 7.2 or 8.0 has no usable image: opening it fails, and `auto` falls back to the CPU.

### 23.2 Runtime prerequisite and fallback

- The host side uses cudarc 0.19 with `dynamic-loading`. `libcuda.so` is opened at run time, and the binary links no CUDA library, so the §22.1 link check applies to `sim-cuda` unchanged. nvrtc is never loaded.
- The driver must support CUDA 13.0 or later (`MIN_DRIVER_VERSION` 13000, NVIDIA R580+). No CUDA toolkit is needed at run time.
- `select(Auto)` opens device 0 (the CLI's `auto` opens every usable GPU since prompt 21, §24.1). When any of the following holds, `auto` uses the CPU backend and records the reason (`Unavailable`), and the CLI logs it on stderr:
  - no `libcuda` (checked with `is_culib_present` before any call);
  - a missing driver symbol (caught with `catch_unwind`);
  - a driver that is too old;
  - no device (`CUDA_ERROR_NO_DEVICE` counts as zero devices, so `CUDA_VISIBLE_DEVICES=` behaves like a machine without a GPU);
  - a failure to create the context or load the module.
- `cuda` and `cuda:N` fail instead (CLI exit status 1). `cpu` never touches the driver.

### 23.3 Kernels (bit-exact ports)

Every kernel follows the iqsim-core code line by line:

- Each 128-bit polynomial cursor jumps once to its thread's chunk start (`C(k,1..3)` binomials, §1.3) and then steps with 128-bit adds.
- sincos uses the 1024-entry table in `__constant__` memory, uploaded from `iqsim_core::SIN_TABLE`, plus the 24-bit remainder correction (§1.5).
- `ln` uses the bit-pattern range reduction. Philox4x32-10, `radius_uniform` and Box-Muller follow §1.5.
- f32 → i64 conversion is `rintf`, then the range check [−2⁶³, 2⁶³), then `__float2ll_rn` (§1.4). Every accumulator add is checked.
- Pulse edges use edge-table linear interpolation from global memory. Continuous sources use the 6-tap Farrow resampler, with the `FARROW` matrix in `__constant__` memory (§5.3, §5.6).
- The amplitude polynomial is evaluated by Horner's rule in `x = f32(j)·inv_len`.
- Pulse trains are narrowed to the pulses whose extent overlaps the thread's chunk, exactly as on the CPU.

- A window of chips (§5.6) is filtered inside the render kernel: a thread computes the grid points its samples read from the chips and the kernel's tables, in f64. A separate pass that stored the points first was slower at every rate up to 20 MS/s on both cards.

Each render thread owns a contiguous chunk of output samples (`chunk_len`, by default ⌈len/16384⌉ limited to 1–32 with chip windows and 2–32 without, since prompt 30b; before it was 32. Any value ≥ 1 gives the same sums, up to `u64::MAX`, because threads past ⌈len/chunk⌉ leave before computing their start) and loops over every path. There are no atomics, and integer addition makes the order irrelevant. A thread records its first failure (`Contribution` or `Overflow` at sample k). The host reports the failure of the lowest failing chunk, as the CPU backend does, so with equal chunk lengths the error is identical. A work list is validated (`BlockWorkList::validate`) before anything is uploaded. The C structs mirror the `#[repr(C)]` work-list types, and sizes and offsets are checked on both sides (`static_assert`, and a Rust test with `offset_of!`).

### 23.4 Raw sums, finalization and the runtime

- `render_sums(work)` returns `DeviceSums`: the raw interleaved i64 I/Q accumulators of one work list, resident on the GPU. They hold no noise, gain or any other receiver effect. `download()` copies them to the host, and `upload_sums(acc)` puts a host sum (for example a global reduction of emitter partitions) on the GPU.
- **Antenna port.** `finalize_port(sums, take, format)` is §5.5 on the device: ci16 is `round_shift(acc, 25)` with the clip error at the first clipping sample, and cf32 is `f32(acc)·2⁻⁴⁰`. It uses no virtual-receiver state.
- **Virtual receiver.** `finalize_receiver(sums, take, state, block, first, clock)` runs the §5.4 chain on the device. The `ReceiverChannelState` stays the designated finalizer's single owner of the channel's history:
  - The GPU reads the state's constants and history. It gets gain, noise key and taps, IQ coefficients, decimation taps, AGC, ADC and the output format from `ChainConstants`, and the decimation FIR tail and the AGC gain and power from `ChainHistory`.
  - It writes the new history and output back through `commit_external`. That call checks block order and gap, history shape, the output's format (the configured `Samples` variant), its first index and its exact component count (2 per output sample). It changes nothing on error.
  - Since prompt 30b the call is split at the first stage with state. `prepare_receiver(sums, take, front, …)` runs stages 0–4 below and may run for several blocks at once. The ordered call then runs decimation, AGC and ADC on its result. `ReceiverFront` (`ReceiverChannelState::front`) holds the constants of those stages and no history. Passing unprepared sums to the ordered call still runs the whole chain.
  - Blocks therefore continue each other's filter, AGC and LO state: no CUDA chunk or block resets them. CPU (`process`) and GPU blocks may interleave on one state.
- **The finalization stages:**
  1. volts = f32(acc)/lsb_per_volt, then the gain.
  2. Coloured noise: the white Philox samples `n` of the channel's stream, filtered by the noise taps (sum from 0.0 in increasing tap order).
  3. The LO rotation by the exact modular phase. The host computes it per sample through the `ClockMap` (`lo_phases`) and uploads it as a u64 per sample.
  4. The IQ imbalance and DC.
  5. Decimation: the carried tail is joined to the block, and each output is the FIR sum in tap order at the absolute decimation phase.
  6. AGC: one sequential thread, with Rust `clamp` semantics.
  7. ADC (ties-even, clip count, then `code << shift` as i16; cf32 = code·2⁻¹⁵), or unquantized `x·inv_fs`.
- Non-finite values and clips report the first index, as the CPU does.
- **Order of operations across GPUs.** An emitter partition always yields raw sums (prompt 21 reduces them). The global reduction comes before exactly one finalization, which is one noise and receiver-chain pass and one output conversion. A complete channel may finalize on its owning GPU, so only ci16 or cf32 leaves it.
- **In the runtime (this prompt).**
  - `RunOptions::backend` (`RunBackend`: a shared `Backend` plus the manifest record) replaces the per-worker CPU backend.
  - `CudaBackend` implements `Backend` as the CPU backend does: the device starts from a copy of the caller's accumulator and adds path by path with checked adds. So an overflow of what the caller already holds is reported at the same path and sample, even if a later path would cancel it. On success the result is copied back; on failure the caller's accumulator is unchanged. A driver failure is `RenderError::Device { code }`.
  - The pipeline's host finalization is unchanged. Device-side finalization is exposed and tested, and prompt 21 schedules it (§24: port taps are finalized in the parallel compute stage, receiver taps in the ordered stage with the stream's `ReceiverChannelState`).
- **CLI.** `--backend auto|cpu|cuda|cuda:N` on `run`, `serve` and `replay`. The default is `auto`, which in a build without the feature is the CPU, silently. Since prompt 21, `--backend` takes a device list and `auto` opens every usable GPU (§24.1). `sim backend [--json]` lists the build, the fatbin, the devices and the default.

### 23.5 Equivalence tests (`cargo xtask gpu-test`)

The task skips with a message when nvcc is missing. Otherwise it runs, with the `cuda` feature:

- clippy and rustdoc with `-D warnings`;
- `cargo test -p iqsim-render-cuda --release` on every device present (each test skips with a message when there is none);
- the CLI tests with the feature;
- a throughput report.

The tests compare bits, never tolerances:

- **Primitives.** sincos on every table cell and 10⁶ random phases. `ln` on the 4095 smallest subnormals and on random positive floats. 750 000 Gaussian pairs at three counter origins, one of them near 2⁶⁴. 20 000 random polynomial jumps and steps, up to the end of `MAX_BLOCK_LEN`. f32 → i64 rounding at ties, at the range limits and on non-finite inputs.
- **Random work lists.** `IQSIM_GPU_CASES` lists (default 3000), with lengths from 1 to 40 000, made of:
  - CW, pulse trains with random edge tables, IQ-file windows and partial segments;
  - phase registers that wrap every sample;
  - exact rounding ties;
  - subnormal amplitudes on a 2¹²⁷ scale;
  - sums near the 2⁶² headroom;
  - both taps;
  - CPU thread and chunk counts that differ from the GPU chunk length.

  For each list the raw sums must be equal, and so must both port formats from the device finalizer, compared byte for byte. The `Backend` path must add onto a random existing sum exactly as the CPU does, or fail identically and leave that sum unchanged. A running SHA-256 over all sums must match.
- **Chunking.** GPU chunk lengths from 1 to `u64::MAX` give the same sums.
- **Windows of chips** (prompt 30b). Random windows with U from 16 to 256, every branch, runs across native-sample boundaries, all-equal and mixed chips and several chunk lengths equal the CPU's sums. Kernel tables evicted from a small cache come back with the same result. A malformed window or a missing kernel is the CPU's error.
- **Errors.** Overflow, out-of-range contributions and malformed lists give the CPU's error. An overflow of the caller's sum is reported even when a later path cancels it, as on the CPU.
- **Receiver chains.** Random chains are run over 2–5 consecutive blocks of arbitrary length, which need not be multiples of the decimation factor. The chains combine gain, noise, a free or coupled LO, IQ, decimation, AGC, ADC with ci16/cf32 and unquantized output. The clocks are ideal and a perturbed random-walk oscillator. The checks:
  - outputs (byte for byte), history (bit for bit), clip totals and errors equal the CPU's at every block;
  - a state that alternates CPU and GPU blocks matches;
  - out-of-order blocks, gaps and a bad `take` change nothing.
- **Port clip.** The first clipping sample is reported.

As a sensitivity check, rebuilding the kernels with `--fmad=true` fails six of these tests, and `-ftz=true` fails two. `compute-sanitizer --tool memcheck` reports no error on the render, chunking, receiver, port and error tests. The ADC stage forms `q·2^shift` with a multiply, because shifting a negative value left is undefined in C++17.

### 23.6 Manifest and build identity

- A binary built with the feature registers its kernels at startup (`iqsim_runtime::register_cuda_build`, since the runtime does not depend on the CUDA crate). Its `build.features` is then `["cuda"]`, and `build.cuda` is `{toolkit, fatbin_sha256, architectures}`.
- These fields belong to the build, whichever backend a run uses. A run of a CUDA binary therefore replays with that same binary on any backend, `cpu` included, and only there (§6).
- `backend` gains `device` (the GPU's description) and `fallback` (the `Unavailable` text, when `auto` fell back). Like the rest of `backend`, they are outside every deterministic hash.
- All new fields are omitted when absent, so default-build manifests serialize as before. The manifest schema stays at 3.

### 23.7 Packaging

- **One package carries both binaries** (user decision, prompt 20). `cargo xtask package --cuda` builds the default `sim`, then builds again with `--features cuda`. It stages that second binary as `bin/sim-cuda` in the same `iqsim-<version>-<target>` tree, tarball and `iqsim` RPM in `<target>/package/`. The spec takes `iqsim_cuda=1` to list `/usr/bin/sim-cuda`. Without `--cuda`, the package is the §22.1 one, unchanged.
- `sim` must still print exactly `sim <version>`. `sim-cuda` must print `sim <version> (features: cuda)` and pass the §22.1 link check, which forbids linking any CUDA library.
- `share/iqsim/cuda/iqsim.fatbin` is a copy of `sim-cuda`'s embedded fatbin, kept for audit. Its SHA-256 must equal the one `sim-cuda` reports.
- `BUILD-INFO.txt` lists the features of each binary and the SHA-256 of `sim-cuda`. It adds the toolkit (marked build-time only), the fatbin hash, the architectures, the nvcc flags and the runtime prerequisite.
- With `CUDA_VISIBLE_DEVICES=`, the staged `sim-cuda` must fall back, say so, and record the fallback and the CUDA build in its manifest.
- `sim` and `sim-cuda` are different builds under §6, because their `features` differ. Each replays only its own runs.
- `cargo xtask container-test --cuda` builds that package on the host, since nvcc is a build-time tool and is not in the builder image. It then installs the RPM on a clean UBI 9 container with no NVIDIA driver and no network, and checks the following:
  - `sim` is the default build;
  - `sim-cuda backend` reports no driver;
  - `sim-cuda run` logs the fallback and records it;
  - the run replays with `sim-cuda`, and `sim` refuses it;
  - `--backend cuda` fails;
  - the quickstart passes with `SIM=sim-cuda`.

  The binaries installed are the ones checked on the host. `rpm -V` verifies them, and `BUILD-INFO` records their hashes.

## 24. Multi-device partitioning and benchmarks (prompt 21)

Plan, "Compute backends and scaling" (multi-GPU partitioning, capacity estimate), "Output/resource budget", "Validation strategy". Code: `iqsim_render::device` (`RenderDevice`, `CpuDevice`, `Assignment`, `split_work`, `reduce_exact`, `render_assigned`, `finalize_port`, `finalize_receiver`), `iqsim_render::synthetic`, `RenderDevice for CudaBackend` with `on_stream`, `parse_devices` and `open_devices` in **iqsim-render-cuda**, `iqsim_runtime::partition` (planner, memory, transfers), `DeviceSet` and `run_with_devices` in the pipeline, `iqsim_runtime::bench`, `iqsim_io::bench`, `[[devices]]` and `[[resources]] via` in **iqsim-scenario**, `--backend <list>`, `--partition`, `--finalize` and `sim bench` in **iqsim-cli**, `docs/performance.md`.

### 24.1 Devices

- A **device** is anything that implements `RenderDevice`: the CPU backend (`CpuDevice`), one CUDA GPU (`CudaBackend`) or one CUDA stream of a GPU (`CudaBackend::on_stream(i)`, id `cuda:N/sI`, sharing the GPU's context and module). Each has a `DeviceDesc`: id, kind (`cpu`/`gpu`), physical device (memory is shared by every stream of it), name and reported memory (`cuMemGetInfo` free memory at open, else total).
- A device renders a work list into **raw sums** (`render_resident`: kept on the device; `render_raw`: returned to the host). Raw sums are the §2 i64 I/Q accumulators from zero: no noise, gain, receiver effect, clipping or conversion. `upload` places a host sum on the device; `finalize_port` and `finalize_receiver` are §5.5 and §5.4 on the device holding the sums (§23.4). Sums resident on another GPU are downloaded and uploaded first.
- **`--backend`** takes `auto` or a comma-separated list of `cpu`, `cuda` (device 0) and `cuda:N`, each at most once. `auto` opens every probed GPU whose context and module load (in ordinal order) and falls back to the CPU, with the logged and recorded reason, when none does (§23.2). A list opens exactly what it names and fails (exit 1) if one is unusable. `cpu` alone, and every option in a build without the feature, is the plain CPU backend of earlier prompts (`RunOptions::backend = None`). Probe or open failure on one ordinal leaves other usable GPUs available to `auto`. The device list never changes output (§24.6).
- Pinned backends use the selected CUDA stream for renders and uploads. Downloads and finalization of sums already on that GPU stay on the producer stream. Direct CUDA finalization rejects sums from another GPU. The trait interface migrates them through the host first.

### 24.2 The partitioner (`plan_partitions`)

Every rendered stream gets an `Assignment`: `parts` (device, weight ≥ 1) and a `finalizer` (`Host` or `Device(d)`).

- **Load.** A stream's estimated load is render rate × the expected number of emitter channels on the air (`stream_loads`), doubled when `[propagation.reflection]` is enabled (direct + reflected rays, §26.9): an always-on emitter (CW, IQ file) counts 1; a `pulse` emitter its (rise + width + fall) / interval (1 ms when it only responds); an SSR interrogator channel 30 µs per PRI (`SCHEDULED_EMISSION_PS`); a transponder 30 µs per PRI of every interrogator it answers. Each duty is capped at 1. It is an estimate for placement only. Planning rejects nonempty workloads without devices, nonpositive or nonfinite throughputs, invalid stream dimensions and negative or nonfinite loads.
- **Capacity.** A device carries 0.8 (`UTILIZATION`) of its path rate: the `[[devices]] path_rate` measured with `sim bench`, else 3·10⁷ path-samples/s per render worker for the CPU and 10⁹ for a GPU.
- **`auto` (default).**
  1. Streams in decreasing load (ties: stream order) each go **whole** to the device with the most spare capacity (ties: lower index) when it can carry them.
  2. A stream no single device can carry is **split** over the fewest devices, most spare first, whose spare capacity covers it, with weights in proportion to that spare capacity (1–1000), but only if the added transfers overload no resource that the whole-channel placement had not already overloaded. The baseline places every stream whole. Each candidate includes previously accepted splits and projects the remaining streams whole with the updated spare capacities. The candidate’s set of overloaded resource names must be a subset of the baseline set. Otherwise the stream goes whole to the device with the most spare capacity and the plan is marked overloaded (a note; real-time pacing may underrun).
- **`channels`** never splits. **`split`** splits every stream over every device, weighted by path rate (tests and benchmarks).
- **Finalizer.** `--finalize owner` (default): a whole stream on a GPU is finalized on it, so only its output (and the LO phases, §23.4) crosses PCIe; a whole stream on the CPU, on the host; a split stream on its largest GPU part (ties: lower index), or on the host when it has none. `--finalize host`: every stream on the host.
- **Splitting a work list** (`split_work`). Paths are grouped by emission (kind, index): every segment of one emission goes to one partition, together with the pulses, IQ windows and CW records it references. The original list is validated before rendering, including pathless splits. Each partition retains the original emission tables and shares both arenas with their indices unchanged. Groups are placed greedily, in first appearance order, on the partition with the smallest (assigned Σ segment length) / weight, compared by exact cross-multiplication (ties: lower index). The split is a pure function of the work list and the weights.
- **Reduction** (`reduce_exact`). The host adds the partitions' raw sums element by element with checked i64 adds (`RenderError::Overflow { k }`, never a wrap). Every block passes the §2 headroom proof before it renders, so no partial or total sum can overflow: the check is a guard. Integer addition makes the order irrelevant, so the result equals the unsplit render bit for bit.
- **One finalization.** The reduced sum is finalized once: on the host, or uploaded to the designated device. Noise, the LO, IQ imbalance, decimation, AGC, the ADC and conversion run exactly once per stream and block, with the stream's single `ReceiverChannelState` (§5.4).

### 24.3 Memory (`plan_memory`)

Per physical GPU, from its reported memory (or 4 GiB, when it reports none):

- usable = (reported − 256 MiB reserve) × (1 − 0.15 headroom);
- each worker reserves the largest per-stream allocation on that GPU. Count concurrent parts of the same stream on the same physical GPU separately. Each part reserves 64 B per block sample, 4 MiB for variable tables and segmentation, one path and emission record per emitter channel, plus one stage-1 IQ window per sampled source (all doubled when `[propagation.reflection]` is enabled, §26.9). Size each window at 32 points per native sample over the block, rounded up, plus eight points of padding, capped at `MAX_WINDOW_LEN`, with 8 B per point and one header. A port finalizer needs at most 64 B per sample.
- transient = worker reservation × workers + the largest overlapping ordered receiver finalization. Receiver scratch reserves 64 B per sample, 4096 B for small buffers and 12 B per tap for each noise or decimation filter at the receiver limit of 2,000,001 taps.
- resident = 16 B × block length summed over the streams it finalizes (sums held until the ordered stage).

Before any part uploads, the pipeline bounds its actual allocation using the full unsplit work list. Count paths, all emission and pulse records, both arenas with headers, eight-byte placeholders for empty arrays, 16 B per sample for sums and up to 8 B per sample for error flags. A block exceeding the reservation fails before upload. This check also applies during dry-run survey. Dynamic segmentation or operator changes can exceed the initial estimate. **Kernel tables of chips (prompt 30b).** A device keeps the tables of §5.6 between blocks, the least recently used leaving first above 128 MiB (`KERNEL_CACHE_BYTES`). A render call holds what it reads, so eviction never takes a table from a block in flight. All calls share them. With c workers, n chip channels on the GPU and K the bytes of one kernel per source and ray in the largest channel, the plan adds `128 MiB + K·(c + min(c, n))` to the transients, because a link moves on to its next Doppler kernel at most once per block. K takes the oversampling of the carrier's distance from the centre plus 10⁻⁴ of the carrier (30 km/s). The check before upload leaves the tables out. A live retune beyond that allowance uses the headroom.

The CUDA cache retains at most eight edge arenas of up to 8 MiB each inside the reserve. Larger arenas live only for the render call.

The run's in-flight window (§19.1) is capped at ⌊(usable − transient) / resident⌋ blocks, the smallest over the GPUs, and recorded as `backend.max_inflight_blocks`. A GPU with nothing resident does not bound the window. A GPU that cannot hold the transients and two blocks of resident sums refuses the run (`RunError::Budget`, before any output exists) and says how to fix it: a shorter `render.block`, fewer `--threads` or fewer channels on it.

### 24.4 Transfers and topology

`transfers` lists what crosses each GPU's declared PCIe links for every assignment (16 B = two i64 per complex sample):

| Kind | When | Host → device | Device → host |
| --- | --- | --- | --- |
| `output` | whole stream finalized on its GPU | LO phases, 8 B per render sample when the chain has an LO | the output (sc16: 4 B, cf32: 8 B per output sample) |
| `sums` | whole stream rendered on one device, finalized elsewhere | – | 16 B per render sample |
| `partition` | each GPU part of a split stream | – | 16 B per render sample |
| `finalize` | the GPU finalizing a reduced or foreign sum | 16 B per render sample + LO phases | the output |

At 100 MS/s a full-channel sc16 output is 400 MB/s and each i64 partition 1.6 GB/s. Work lists themselves are not in this table: paths, pulses, stage-1 points (8 B each) and chip windows (about 14 kB per 1 ms block for 13 satellites). The estimate (§34) counts them as copies.

- **`[[devices]]`** (optional): `name` (`cpu` or `cuda:N`, each once, canonical decimal ordinals without leading zeros), `resources` (the PCIe links its transfers cross: `kind = "pcie"` entries; the CPU names none) and `path_rate` (measured path-samples/s, > 0). It names no device to open: `--backend` does that, and a declaration is matched by id or physical device.
- **`[[resources]] via`** names the shared resource behind a resource: a GPU link behind its root port, a NIC behind the root it hangs from. Traffic through a resource also loads every resource on its `via` chain. Lint rejects an unknown `via` and a chain that leads back to itself.
- The budget (§8) adds the device transfers to the sinks' traffic on every resource they cross, `via` chains included: payload, framing, ACKs and fan-out copies of the strict, VITA-49 and preview sinks share roots with partitions and outputs. Each logical transfer has one list of direct resources. Charge the union of their routes once per resource, even when two links converge or a parent is also listed. Distinct transfers add independently. An empty route keeps the transfer visible as unverified. PCIe is full duplex and each direction is checked on its own.
- **Refusal.** `sim run --realtime` plans the devices it opened and refuses, before binding control or telemetry, opening a sink or creating the output directory, a scenario whose budget with those transfers has an error (`RunError::Budget`, exit 1), for example two GPUs each returning 1.6 GB/s partitions through one undersized root. Offline the overload is a warning with the slow-down. `sim lint` and `sim dry-run` plan the declared devices with `auto`, `owner` and 4 GiB assumed per GPU. Both report memory refusal as an error. Dry-run reports the plan in `devices`, a memory refusal in `devices.memory_error`, and each transfer’s direct links in `budget.transfers[].resources` (previously a single `resource`).

### 24.5 `sim bench [--out <FILE>] [--profile <FILE>] [--no-sinks] [--block <N>] [--repeats <N>] [--sink-blocks <N>]`

Wall-clock measurements: never part of a run, a manifest or a hash.

- **Devices.** The CPU (on `--threads` workers) and every GPU that `--backend` opens, one at a time. Each renders synthetic **dense** blocks (64 whole-block paths: 7 in 8 CW, 1 in 8 an IQ-file window through the Farrow kernel), **sparse** blocks (512 paths of four 4.5-sample pulses each) and **satellite** blocks (64 independent sampled paths through the six-tap Farrow kernel) of `--block` samples (default 100 000: 1 ms at 100 MS/s). The lists are deterministic (`iqsim_render::synthetic`, Philox seed 21, path index as entity, workload as behavior stream instance, draw index as counter) and valid. The CLI accepts 1000 through `MAX_BLOCK_LEN` samples. For each workload, one CPU reference is checked against both the downloaded resident render and the raw host result of each device. These checks precede timing. Each device renders `--repeats` times (default 10) into resident sums and again with the copy to the host. Path-samples are block samples × paths (a sparse figure is dense-equivalent).
- **Transfers.** For each GPU, the copy rate of one block of raw sums (16 B per sample) to and from the device. Each copy synchronizes before the timer stops. Allocation, initialization and round-trip verification are outside the timers.
- **Margins** at the reference (10 MS/s) and target (100 MS/s) rates: render margin = 1 − rate × paths / measured, with the most paths the device carries at that rate; transfer margin = 1 − 16 B × rate / measured, for a partition's D2H and a finalization's H2D, with the channel limits for each direction (`max_partition_channels` and `max_finalize_channels`).
- **Sinks** (`iqsim_io::bench`, unless `--no-sinks`): each software sink (`sigmf`, `zmq_framed`, `vita49`, `zmq_preview`) at both rates, one sc16 stream in 1 ms blocks over loopback or the temporary directory, `--sink-blocks` blocks (default 500). Reported: payload and sent bytes, ACK bytes and messages, copies, overhead fraction, per-block delivery time and margin to the block period (min/p50/p99/max), late blocks, the unpaced rate and the consumer's loss count. Paced sent bytes per second use measured elapsed time. Report sender-rejected preview payload separately and compute overhead against accepted payload (zero when none was accepted). Unpaced throughput uses accepted payload. SigMF uses exclusively created temporary children and removes only its own recordings. The method is in the module documentation.
- **Chips** (prompt 30b, GPUs only): 13 chip windows per block, filtered in the render kernel.
- **Machine profile** (`--profile <FILE>`, prompt 30b): runs small built-in scenarios through the real pipeline, fits the rate of each unit of work and writes them for the estimate (§34.3).
- The report (`--out`) is JSON: version, features, threads, configuration, devices (with per-rate margins) and sinks. A text summary goes to stdout. `docs/performance.md` says how to run it on the target host and what to record.

### 24.6 Equivalence (tested)

Output never depends on the devices, the policy, the weights or the finalizer:

- `iqsim-render/tests/device.rs`: three CPU devices with different thread counts and chunk lengths. Whole, host-finalized, split (2 and 3 parts, unequal weights), split finalized on a device, and rendered on one device but finalized on another. Checked against an unsplit CPU render and the CPU chain over 4 consecutive blocks of varying length (the last one partial) for each of 4 receiver chains (gain, noise, coupled LO, IQ imbalance, decimation by 3, with and without AGC, a 12-bit ADC that clips, ci16 and cf32) on an ideal and a perturbed clock, and antenna ports in ci16 and cf32. Raw sums, output bytes, carried history and clip totals must be equal. Also: emissions are never split, the split balances by weight, reduction overflow is an error, malformed assignments are refused, empty partitions reduce to zero.
- `iqsim-render-cuda/tests/multi.rs` (`cargo xtask gpu-test`): the same harness with two streams of GPU 0, the CPU and every other GPU, covering two streams of one GPU, GPU + CPU, a CPU sum finalized on a GPU, every device at once, and a second GPU finalizing sums from all of them.
- `iqsim-runtime/tests/devices.rs`: a scenario (five CW emitters and a pulser; a receiver channel with noise, LO offset, IQ imbalance, decimation, AGC and a clipping ADC, a plain channel and an antenna port, 12 blocks with a partial last block) split over 2 and 3 CPU devices and placed by channel gives the plain run's output hashes, truth hash and deterministic manifest hash, and replays on the plain CPU. GPU-kind test devices check the shared-root refusal, the offline warning path and the memory refusal.
- `iqsim-cli/tests/backend.rs` (with the feature): `--backend cpu,cuda:0,…` with `--partition split` (host and owner finalization) and `channels`, and `auto` over every GPU, give the CPU run's output and manifest hashes and replay on the CPU. Four scenes with satellites (a constellation; a turning aircraft across an ephemeris change; terrain with reflection; satellites with CW and an IQ file that starts inside the run) give the CPU's hashes on each GPU at 1, 2, 7 and 16 threads and split over both GPUs and over CPU and GPUs, and replay both ways (prompt 30b).

### 24.7 Manifest

`backend` gains `devices` (`{id, kind, name}` of every device used), `assignments` (`{stream, parts: [[device, weight]], finalizer}`) and `max_inflight_blocks`, each omitted when empty. Like the rest of `backend` they are outside every deterministic hash, so a run on any device set replays on any other. A plain CPU run's manifest is unchanged. The manifest schema stays at 3.

## 25. Terrain data (prompt 22)

Elevation data for AGL heights and ground platforms now, and for line of sight, diffraction and reflection from prompt 23. Everything lives in **iqsim-terrain** except resolution and manifest records (**iqsim-runtime** `terrain`) and the terrain-following clamp (**iqsim-geo**).

### 25.1 DTED (Levels 0, 1, 2)

In-house reader for MIL-PRF-89020B files (`.dt0`, `.dt1`, `.dt2`):

- **Layout.** UHL (80 bytes), DSI (648), ACC (2700), then one record per longitude line, west to east: sentinel `0xAA`, 3-byte block count, 2-byte longitude count, 2-byte latitude count (0), n_lat big-endian signed-magnitude elevations in metres from south to north (−32767 is void), and a 4-byte checksum (the unsigned sum of every preceding byte of the record). Data starts at byte 3428.
- **Spacing.** Latitude 30″/3″/1″ for Levels 0/1/2. Longitude = latitude spacing × 1 (0–50°), 2 (50–70°), 3 (70–75°), 4 (75–80°) or 6 (80–90°), by the cell edge nearer the equator. Each cell covers 1° with 1°/interval + 1 posts each way (edge posts shared).
- **Checks.** Header sentinels and lengths, the level in the DSI series designator against the file extension, whole-degree origin, spacing and counts against the level and zone, UHL/DSI agreement (origin, corners, intervals, counts), the WGS84 horizontal datum, an MSL vertical datum (`MSL` or `E96`), file length, and every record's sentinel, counts and checksum. Accuracy fields (`NA` or metres) may be space-padded on either side (the UHL field is right-justified by the specification, as the synthetic writer emits it). Any failure is an error naming the file and field.

### 25.2 GeoTIFF

The TIFF container is decoded by the `tiff` crate (strips or tiles; none, Deflate or LZW compression; one band of 8–64-bit integers or 32/64-bit floats, at most 2²⁸ posts). The GeoTIFF keys are parsed in-house (values in the double and ASCII parameter tags are range-checked, never copied):

- One `ModelTiepointTag` and a positive `ModelPixelScaleTag` (north-up); `ModelTransformationTag` is refused.
- `GTModelTypeGeoKey` = 2 (geographic); `GeographicTypeGeoKey` 4326 or 4979, or user-defined/absent with `GeogGeodeticDatumGeoKey` 6326; angular units absent or degrees (9102). `GTRasterTypeGeoKey` `PixelIsArea` (default) puts posts at pixel centres (half a pixel in from the tiepoint), `PixelIsPoint` on the tiepoint lattice itself.
- Vertical: `VerticalCSTypeGeoKey` 5773 (EGM96), 3855 (EGM2008) or 5714 means MSL; 4979 means ellipsoidal; absent defers to `[terrain] vertical_datum` (an error if that is absent too); anything else is refused. Vertical units absent or metres (9001).
- The vertical transform must be the identity (`ScaleZ` absent, 0 or 1; tie point K and Z 0); scaled or offset heights are refused.
- `GDAL_NODATA` and NaN samples are void posts. Nodata compares in the sample type: for floats the value rounded to that type (GDAL's rule, so `-9999.1` and `-3.4028235e38` match Float32 samples); for integers an exact integral match (i128). A post that is not void must be finite and within ±100 km, otherwise the file is refused.

Both readers produce one `PostGrid`: rows south to north, row-major, f32 metres, NaN void.

### 25.3 Scenario, index and selection

```toml
[terrain]
path = "terrain"                       # a directory, relative to the scenario (or library template)
bounds = { south = 38.5, north = 39.0, west = -77.5, east = -76.5 }   # optional
vertical_datum = "msl"                  # optional: "msl" | "ellipsoid", for GeoTIFFs that declare none
cache_mib = 1024                        # optional, 1 … 2^20, default 1024
```

- **Index.** The directory tree is walked in sorted order; files are recognised by extension (`.dt0/.dt1/.dt2/.tif/.tiff`, any case) and only their headers are read. A recognised file that fails to parse is an error, so a damaged tile never silently vanishes. Directory symlinks are not followed; names must be UTF-8. Every file opened passes the run's input guard (bundles, §22.4).
- **Selection.** Tiles whose post extent overlaps `bounds` with positive area, or every tile without bounds. An empty selection is an error. Each selected tile is read once: its SHA-256 and its header information are both taken from those bytes and must equal the scan's, so the recorded metadata always describes the hashed content. That digest is its identity in the resolved scenario and the manifest.
- **Priority.** A point belongs to the first selected tile, ordered by finer latitude spacing, then finer longitude spacing, then relative path, whose extent contains it (edges included, 10⁻⁹° tolerance). Lookups search every whole-degree bucket within that tolerance (a whole degree may arrive a few ulps low after a radian round trip) and, near ±180°, both longitude representations, so tiles either side of the antimeridian are neighbours (for points and surface stencils alike).
- **Records.** The resolved scenario records the directory, bounds, default vertical datum, cache limit, formats, finest resolution and every tile (§6). Replay re-scans and must select the same tiles with the same metadata ("the terrain directory now selects different tiles").

### 25.4 Tile cache

Tiles load on first use, read into owned memory (not memory-mapped: mapping needs `unsafe`, forbidden in this crate, and a mapped file could change after its hash was checked; a recorded deviation from the plan). Every load, reloads after eviction included and on any thread, first passes the run's input check (the bundle guard on bundle replay, kept by the terrain as a thread-safe `InputCheck`), then re-hashes the bytes against the selection digest, re-derives the header information from them and compares it (geometry, datums, CRS, details) and the parsed grid with the selection, so a tile changed during the run is an error, never a silent value change. Decoded grids are evicted least-recently-used once they exceed `cache_mib` (the tile just loaded always stays). Eviction affects only timing, never values.

### 25.5 Queries and profiles

- **Elevation:** bilinear interpolation of the cell's four posts in GeographicLib's order, within one tile; a void post makes the point void; outside every tile is `Outside`. Ellipsoid height = native height + the run's geoid N for MSL tiles (0 with the zero geoid).
- **Profile** between two points: the path is the slerp of the endpoints' unit normals; samples at f = k/(K−1), K = max(2, ⌈θ·R/step⌉ + 1) with R = a/√(1−e²), the polar radius of curvature, which bounds every normal-section radius (both endpoints included, every chord ≤ step; at most 2²⁴ points, else an error); the step defaults to the finest post spacing (`resolution_m`: the minimum over tiles of the latitude spacing and the longitude spacing at the tile's centre latitude). Distance accumulates surface chords. Each sample carries its bilinear elevation (or void/outside).

### 25.6 Ground surface and terrain following

- **Surface.** AGL heights and ground platforms use a bicubic Catmull-Rom surface over the 4 × 4 posts around the cell: it passes through every post, is C1, and gives first and second derivatives per metre via (M+h) and (N+h)cos φ. Stencil posts beyond a tile come from a neighbouring selected tile on the same lattice, otherwise by linear extrapolation (C0 across that edge). The geoid's slope is not differentiated. A void or uncovered point under an AGL position or a ground platform is a resolution error naming the platform.
- **Following.** The climb channel becomes the AGL offset c(t). With the surface gradient along track g, cross-track τ and curvature κ: horizontal speed V_h = (√((1+g²)V² − c²) − g c)/(1+g²), ḣ = V_h g + c, and the matching second derivatives (module docs of `iqsim_geo::trajectory::flight`). The commanded speed is the speed along the surface. A negative (1+g²)V² − c² (no horizontal speed gives the commanded speed at that AGL rate on that slope) is an error; the V̇_h denominator V_h + ḣg equals √((1+g²)V² − c²). Nodes and integration steps are at most `resolution_m / v_max` apart, and every following piece is a quintic with the actual displacement p₁ − p₀ (never the short-piece formula of §13), so positions meet at every knot over a surface whose curvature jumps. Waypoint altitudes of ground routes must be AGL; route shooting uses the physical horizontal speed, starts from the faster of the start and waypoint speeds, and shortens a trial that leaves the terrain. Appends keep every earlier instant bit-identical.
- Without terrain the code path is that of prompt 8 (`FlatGround`), bit-identical.

### 25.7 Synthetic tiles

`iqsim_terrain::synth` writes DTED (every header field at its specification offset, independent of the reader's table) and baseline little-endian GeoTIFF (strips or tiles, chosen keys) files. Every terrain test generates its tiles with it; no binary tiles are checked in.

### 25.8 Dry-run coverage

`terrain` in the report: `status` (`smooth_earth` | `loaded`), `note`, `source` (`terrain.path` as written), `formats`, `bounds`, `resolution_m`, `bytes`, `tiles` (relative path, format, spacing, vertical datum, length) and `platforms` (per platform: positions sampled at every bin start and at the run end within the trajectory's span, as integer picoseconds, and how many are over a height, a void post or outside, with the first gap). A platform not fully covered gets a warning at its name. Text output prints the same as two tables.

## 26. Propagation paths (prompt 23)

Direct-path line of sight, diffraction and ground reflection over the terrain of §25 or the smooth Earth. **iqsim-terrain** owns the terrain-only calculations. The independent ITU-R P.526-16 diffraction reference and its fixtures live in `tests/reference/` (prompt 23a; README there).

### 26.1 Line of sight (prompt 23b)

`iqsim_terrain::clearance(terrain: Option<&Terrain>, tx: Ecef, rx: Ecef, &LosParams) -> Clearance`, for two antenna phase centres. Geometry-time evaluation starts in prompt 23g. See §26.5 for settings.

- **Interpolation.** Line of sight and diffraction use the **bilinear** elevations of `Terrain::profile` (§25.5). The bicubic surface (§25.6) stays the ground of AGL heights and ground platforms only.
  - Bilinear never exceeds a cell's highest post, so it creates no false ridge obstructions.
  - The two interpolants agree at every post.
- **Datum.** Phase-centre heights (the geodetic inverse of their ECEF positions) and terrain heights (bilinear, plus the geoid N for MSL tiles) are WGS84 ellipsoid heights in metres, with no curvature correction.
- **Sampling.** The slerp path of §25.5 between the phase centres' sub-points, with samples at most `step_m` apart (default `Terrain::resolution_m`, or `SMOOTH_EARTH_STEP_M` = 100 m without terrain), both endpoints included. dᵢ is the distance along the ellipsoid from the first endpoint and D the path length. Nothing between samples is modelled, as in P.526. On the smooth Earth the sampled minimum is at most step²/(8aₑ) above the true one.
- **Curvature.** The effective-Earth convention of P.526 and of the 23a fixtures, applied once:
  - The vertical clearance at interior sample i is cᵢ = (h_tx·(D − dᵢ) + h_rx·dᵢ)/D − hᵢ − dᵢ(D − dᵢ)/(2aₑ).
  - aₑ = k·R_α, where R_α is the WGS84 normal-section radius in the path azimuth α at the midpoint of the slerp (1/R_α = cos²α/M + sin²α/N; √(MN) for zero length). This deviates from P.526's k × 6371 km: it is within 0.3 % of the true geometry at k = 1.
  - k must be finite and positive; the default `DEFAULT_K_FACTOR` is 4/3.
  - This is the small-angle model (ray angles below about 5°). For steeper rays the clearance is still vertical, and the slope ignores the h/R growth of horizontal distance with height (0.16 % at 10 km altitude).
  - At k = 1 the minimum clearance matches the lowest ellipsoid height of the straight ECEF segment (0.8 mm on a 33 km test link).
- **Endpoints near the ground.**
  - The two end samples are the terminals' own ground and never obstacles; the phase-centre heights replace them, as in P.526.
  - `tx_above_ground_m` and `rx_above_ground_m` report each phase centre's height above its end sample. These can be slightly negative for a phase centre close to the ground, because the platform stands on the bicubic surface.
  - There is no guard zone: samples next to a terminal can block.
- **Grazing.** `visible` = minimum clearance ≥ 0, so grazing is clear. This matches the 23a reference's tie rule.
- **Short links.** A path with no interior sample (coincident sub-points, one point vertically above the other, or shorter than one step) is visible, with no minimum. Sub-point normals less than 10⁻¹² rad apart always give the two-sample profile, whatever the step (review fix after 23l: a fine explicit step had produced interior samples at zero distance and a NaN clearance).
- **Gaps and the smooth-Earth fallback.**
  - With terrain configured, a sample over a void post (`GroundSource::Void`) or outside every tile (`Outside`) takes the smooth-Earth height, the ellipsoid (h = 0, as in §25's smooth Earth). `Coverage::Terrain { void, outside }` counts them.
  - Without terrain, every sample is `SmoothEarth` and the coverage is `Coverage::SmoothEarth`, so a missing configuration is distinguishable from uncovered samples.
  - Filling gaps, rather than skipping them, keeps Earth curvature blocking links that run beyond the tiles.
  - The existing smooth-Earth manifest warning (§25) is unchanged.
- **Determinism and reciprocity.**
  - The endpoints are first ordered canonically (lexicographic ECEF coordinates), so swapping them gives bit-identical visibility, clearances and minimum.
  - The returned `PathProfile` is in the caller's order (swapped distances are D − d).
  - A tie for the minimum keeps the first sample in canonical order.
- **Result.** `Clearance` holds:
  - `visible`;
  - `min_clearance_m` and `min_index`;
  - the two heights above ground;
  - `coverage`;
  - `profile`. This is a `PathProfile` in the 23a fixture convention: k, R_α, aₑ, the step, the terminal heights, and samples with distance, position, ground height, source and clearance. Diffraction (23c) consumes it.
- **Errors** (`TerrainError`):
  - `Query`: an invalid k or step, or a phase centre the geodetic inverse refuses.
  - `Index`: nearly antipodal endpoints, or more than 2²⁴ samples.
  - Any tile load or verification failure (§25.4).

### 26.2 Direct-path diffraction (prompt 23c)

`iqsim_terrain::diffraction_loss(&PathProfile, frequency_hz) -> Result<DiffractionLoss, TerrainError>` evaluates the profile from §26.1 on the control plane. The runtime will consume the result in 23g.

- **Inputs.** Use the actual along-path distances and uncorrected ellipsoid heights in metres, replacing the two end heights with the phase-centre heights. The effective radius aₑ supplies curvature once. Use λ = 299 792 458 / f with the carrier f in Hz. A reference profile may specify +∞ for aₑ to model flat Earth.
- **String.** ITU-R P.526-16 §4.4, cascaded obstacles with cylinder radius zero. From contact s choose the farthest maximizer of (hᵢ − hₛ)/dₛᵢ − dₛᵢ/(2aₑ) towards the receiver (eq. 44). An upper hull in sample order implements this in linear time. When present, the §26.1 signed clearances govern direct visibility even at the rounding limit. Samples on or below the direct ray remain eligible for sub-path loss. Only consecutive interior profile samples on the string at most 250 m apart group into a single obstruction.
- **Loss.** Use Attachment 1 eqs. 107–116 for the vertex and height of each group. For a multipoint group use 112a when θ·aₑ ≥ d_xy (θ > 0 on flat Earth), otherwise 112b. The distances in eq. 26 run between successive vertices or terminals. Apply J(ν) from eq. 31 for ν > −0.78 and zero otherwise. Add Attachment 2 sub-path losses between groups and terminals, or over the whole path when clear. In eqs. 124–129 use zero for p ≥ q and retain the first minimum from the transmitting end of each sub-path. Sum the spreading correction −20 log₁₀ C_N (eqs. 45–48) incrementally in dB to avoid overflowing products.
- **Result.** `raw_loss_db` includes all these terms. `obstructed` means the string has an interior contact. `loss_db` equals the raw loss when obstructed and zero otherwise. Multiply direct voltage by `voltage_factor` = 10^(−loss_db/20) once. The direct path remains present with its original delay and phase. Clear and grazing paths have exactly unity gain, even with a partially occupied first Fresnel zone. The resulting step at a single grazing edge is about 6.03 dB (transition handling in 23h).
- **Degeneracies.** A pair of terminals alone, including coincident sub-points, gives zero raw and applied loss. Otherwise distances must start at zero and increase strictly. Fewer than two samples, invalid distances, nonfinite heights or supplied clearances, nonpositive or NaN effective radius, invalid carrier or wavelength (both must be finite and positive), unordered vertices or nonfinite loss calculations give `TerrainError::Query`.
- **Limits.** The same uncapped method applies over terrain, gaps and smooth Earth. A long smooth obstruction can group into one edge and substantially underestimate loss far beyond the horizon compared with spherical-Earth diffraction (§3 of P.526). Close but separate edges can give high loss from the spreading correction. The [independent fixtures](../tests/reference/README.md) cover both cases.

### 26.3 Specular reflection geometry (prompt 23d)

`iqsim_terrain::specular_path(terrain: Option<&Terrain>, tx: Ecef, rx: Ecef, params: &LosParams)` selects one visible bounce. Both phase centres must be expressed in the same Earth-fixed frame as the surface. This control-plane query owns only geometry. For moving links, 23g must express the emission and reception positions in the frame at bounce time and solve the timing consistently with §14.

- **Search domain.** Canonically order endpoints as in §26.1. With terrain, sample the sub-point slerp of §25.5 at the finest terrain spacing, independent of the LOS step override. For each selected tile, floor the fractional row and column of each sample on the extended lattice, also trying longitude ±360°. Include the cell at those indices and ±4 cells in each dimension, clipped to real cells. Deduplicate by tile, row and column. More than 2²⁰ distinct cells or exceeding §25.5 limits gives `TerrainError::Index`. The corridor bounds the work on long links and allows cross-track bounces. A more distant solution can be missed.
- **Surface.** Use the verified grid. Skip a cell with any void post. Add geoid N at each MSL post and convert the four positions to ECEF. Split SW–NE, taking the outward unit cross product in vertex order SW–SE–NE or SW–NE–NW. Outward means a positive dot product with the outward ellipsoid normal direction at the first vertex, (x, y, z/(1−f)²), not with the geocentric position, which leans up to 0.19° away and wrongly rejected steep poleward cliffs (review fix after 23l). Posts within 10⁻⁹° of ±90° are placed exactly on the pole at longitude 0. A cell on a pole row keeps only its spherical-cap triangle: the half with two vertices on the pole (SW–NE–NW at +90°, SW–SE–NE at −90°) is skipped by the search, and `Surface::new` rejects it with `TerrainError::Query`. At the bounce latitude and longitude only the §25.3 priority tile can contribute. Gaps supply no reflecting surface. This planar mesh gives one constant normal per facet and permits a closed-form solve. It can differ from the bilinear LOS and bicubic AGL heights inside cells. Even a constant-height grid has creases from Earth curvature. There is no edge scattering or interpolated edge normal, so a solution can briefly disappear at a convex crease.
- **Facet solve.** For a plane through P with normal n, require signed heights h_A and h_B of the endpoints above it to exceed 10⁻⁸ m. Intersect the segment from A − 2h_A n to B with the plane at fraction h_A/(h_A + h_B). Require the hit inside the triangle, including its edges to 10⁻⁸ m perpendicular distance. No iteration or previous solution is used.
- **Smooth Earth.** With no terrain configured, use the WGS84 ellipsoid. Scale z by 1/(1−f) and reject a terminal segment passing within a + 10⁻⁸ m of the centre in those coordinates, since no strictly front-facing tangent plane separates it from Earth. Otherwise bisect t in [0,1]. Project Q = (1−t)A + tB geodetically onto the ellipsoid at P, with outward geodetic normal n. Balance (1−t)h_A − t h_B = 0 using heights above this tangent plane, increasing t for positive imbalance. Q − P is normal, so the weighted tangential components cancel. Balancing the normal components then gives the reflection law. This solution minimizes total distance over the solid convex ellipsoid. Stop on zero imbalance, bracket length along AB ≤ 10⁻⁸ m · min(1, 0.1·min(|P−A|, |P−B|)) or no representable midpoint, with a 100-step cap. The leg-scaled tolerance keeps the direction error within the acceptance bound when one terminal is millimetres above the surface; legs of 10 m or more stop exactly as before (review fix after 23l: an 80-step bisection to a fixed 10⁻⁸ m bracket failed the reflection-law check for a terminal below about 2 mm against an aircraft 55 km away).
- **Acceptance.** The incident and reflected unit directions i and r follow travel from TX to P and from P to RX. Require i·n < 0, r·n > 0 and ‖r − (i − 2(i·n)n)‖ ≤ 10⁻⁸. Both legs must pass §26.1 `clearance` with the supplied k and step. As for any terminal, P replaces its own ground sample. Curvature via k affects only visibility. The point, normals and Euclidean leg lengths use the physical WGS84 geometry.
- **Selection and identity.** Choose the least sum of leg lengths in f64. Exact ties prefer lower tile priority index, then smaller south row, smaller west column and finally SW–SE–NE. Restore caller order for legs and directions. `SpecularPath::reflector` identifies the exact facet or the unique smooth-Earth branch. For successive observations on the same terrain, `same_solution` also accepts different coplanar facets when unit normals differ by ≤ 10⁻⁹ and each point is within 1 µm of the other's plane. This avoids a split just for crossing a diagonal on a plane.
- **Outcomes.** `Ok(Some(SpecularPath))` carries ECEF point, normal, both directions, both distances in metres and identity. `Ok(None)` means no visible front-facing solution in the modelled domain. Invalid phase centres or LOS parameters give `TerrainError::Query`. Degenerate or inverted facets, internal projection failure, exhausted bisection or a failed reflection-law check give `TerrainError::Numerical`. Tile, input guard and verification failures propagate.

### 26.4 Complex reflected field (prompt 23e)

The control plane evaluates a single coherent reflection from air onto a locally planar, homogeneous, nonmagnetic half-space. The field uses exp(+jωt) as in §15.1. All electrical properties refer to the emitter carrier. The model neglects dispersion across the signal bandwidth and diffuse scattering.

#### Ground data

`iqsim_terrain::GroundPreset::at(frequency_hz)` evaluates the equations in [ITU-R P.527-6 (09/2021), Annex 1](https://www.itu.int/rec/R-REC-P.527-6-202109-I/en). The simulator limits all four presets to the inclusive range plotted in the cited examples, 100 MHz through 1 THz. Convert Hz to GHz for the recommendation's equations. Use the factors of 18 as printed in eqs. 16, 65 and 66. The low-frequency ground-wave curves in the attachment do not supply these values.

| Preset | Parameters | P.527-6 source |
| --- | --- | --- |
| `DrySiltyLoam` | 23 °C, volumetric water fraction 0.07 | [§5.2, Table 2 class 3, eqs. 58–70, Fig. 16](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.527-6-202109-I%21%21PDF-E.pdf#page=24) |
| `WetSiltyLoam` | 23 °C, volumetric water fraction 0.50 | [§5.2, Table 2 class 3, eqs. 58–70, Fig. 14](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.527-6-202109-I%21%21PDF-E.pdf#page=23) |
| `PureWater` | 20 °C, zero salinity | [§5.1.1, eqs. 5–13, Fig. 2](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.527-6-202109-I%21%21PDF-E.pdf#page=8) |
| `SeaWater` | 20 °C, salinity 35 g/kg | [§5.1.2, eqs. 14–27, Fig. 2](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.527-6-202109-I%21%21PDF-E.pdf#page=9) |

Both soils use 30.63% sand, 13.48% clay, specific gravity 2.59 and bulk density 1.5750 g/cm³. Use eqs. 8–13 for the free-water relaxation parameters. These are example conditions. Site-specific data can use an external table.

- Each `GroundConstants::new(frequency_hz, epsilon_r, sigma_s_m)` row requires finite frequency f > 0 in Hz, dimensionless ε′ ≥ 1 and total effective conductivity σ ≥ 0 in S/m. Require finite wavelength and loss. The complex relative permittivity is ε = ε′ − jε″ with ε″ = σ/(2πf ε₀) and ε₀ fixed at 8.8541878128 × 10⁻¹² F/m. Preset values of ε″ are converted to σ by the inverse relation. This includes dielectric loss once.
- `GroundTable::new` requires at least one validated row and strictly increasing frequencies in input order. `at` returns exact knots unchanged and linearly interpolates ε′ and σ separately in Hz between adjacent rows. Convert σ to ε″ at the query frequency. No extrapolation. One row covers just its carrier. Invalid inputs or uncovered frequencies give `TerrainError::Query`. See §26.5 for file decoding, settings and guarded asset registration.

#### Surface interaction

`iqsim_runtime::reflection::fresnel` takes ground constants, incidence cosine c ∈ [0,1] measured from the normal, and finite RMS surface height h ≥ 0 in metres. Invalid inputs give `TerrainError::Query`. Use the passive square root q = √(ε − 1 + c²) with nonnegative real and nonpositive imaginary part. The smooth field coefficients follow [P.527-6, eqs. 91–92](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.527-6-202109-I%21%21PDF-E.pdf#page=28).

- ΓH = (c − q)/(c + q) perpendicular to the incidence plane.
- ΓV = (εc − q)/(εc + q) in the plane. At normal incidence ΓV = −ΓH in the travel bases. At grazing both approach −1. A matched medium (ε = 1) gives zero for both at every angle.
- For Gaussian height deviations the path perturbation is twice the height times c. The mean phasor gives the real voltage multiplier R = exp[−½(4πhc/λ)²] with λ = 299792458/f metres. R = 1 at zero roughness. The returned `Fresnel` keeps R separate from the smooth coefficients.

#### Installed coupling

`iqsim_runtime::reflection::reflected_gain` takes the §26.3 solution in ECEF at the bounce, the bounce instant and two §14 endpoint states. Check the reflection law and front faces from §26.3 and unit lengths within 10⁻¹². Use c = (−i·n + r·n)/2, capped at 1 for roundoff. Rotate i, r and n into ECI at the bounce. `LinkAntennas::evaluate_reflected` evaluates TX looking along i at emission and RX looking along −r at reception, including mount, scan and airframe (§15.4–5).

- Choose s along n × (i + r). Below a cross-product norm of 10⁻¹² use θ̂ of n from §15.1. For each travel direction k = i or r use unit p = normalize(k × s) and transverse horizontal axis p × k. This handles the change of vertical basis at normal incidence and gives a result independent of the tangent choice there.
- Project each installed complex field onto its horizontal and vertical axes to get H and V. The voltage coupling before shadows is R (ΓH H_tx H_rx + ΓV V_tx V_rx), bilinear without conjugation. Both gains are already in the fields.
- With two polarization-agnostic ends choose horizontal and use R ΓH A_tx A_rx. With one, match the partner before applying the surface coefficients. Transport between the two antenna look directions preserves the horizontal axis and reverses the travel-basis vertical axis. Use R A (ΓH |H|² − ΓV |V|²)/√G, where A is the agnostic end's complex amplitude and G the partner's gain. A partner null gives zero. As in §15.4 the partner's overall pattern phase drops out.
- `LinkGain.polarization` on this ray is the squared magnitude of the above coupling divided by G_tx G_rx, or zero for zero product. It includes the coherent surface transfer. `LinkGain.gain` is the complex coupling times each blocked end's voltage factor once. The remaining range loss, delay and propagation phase belong to 23g. Never bypass the reflection for a trivial antenna pair.

### 26.5 Propagation settings and ground assets (prompt 23f)

**Activation.** Active since prompt 23j (§26.9). The following table defines the behavior.

| Scenario | Without terrain | With terrain |
| --- | --- | --- |
| Omit `[propagation]` | Existing direct free-space path | Existing direct free-space path. Terrain still supplies AGL and ground following. |
| `[propagation]` alone | Direct path with smooth-Earth clearance and diffraction | Direct path with bilinear terrain clearance and diffraction |
| Add `[propagation.reflection]` | Also seek one WGS84 ellipsoid bounce | Also seek one visible terrain-facet bounce |

The smooth-Earth warning remains in force without terrain. With terrain, gaps use ellipsoid height for clearance and supply no reflector. The direct path stays present with unity diffraction gain for clear or grazing rays and §26.2 loss for obstructed rays. Both reflection legs must be clear (§26.3). Selecting a surface material does not change the geometry.

```toml
[propagation]
k_factor = 1.3333333333333333   # optional, default 4/3

[propagation.reflection]         # omit this subtable to disable reflection
roughness = "0.01 m"            # optional RMS height, default 0 m
preset = "dry_silty_loam"       # optional, default when no table is given
# To supply measured data, remove preset and use the next line.
# table = { path = "materials/soil.json" }
```

- `k_factor` is a positive finite number. It controls clearance on the direct ray and both reflected legs. It leaves geometric path lengths unchanged. Roughness is a finite nonnegative §11 distance.
- An empty reflection table selects dry silty loam and zero roughness. The available presets are `dry_silty_loam`, `wet_silty_loam`, `pure_water` and `sea_water`. The resolved ground record stores `model = "p527-6"` and the preset name, identifying the exact §26.4 conditions. A preset requires no file.
- `table.path` must be nonblank. A relative path starts in the scenario directory. Template instantiation anchors it at the template directory like the terrain path. A scenario may select at most one of `preset` and `table`.

**External format.** An `iqsim-ground/1` file is a UTF-8 JSON object. For example, this file covers both Mode A/C bands and the transponder offsets.

```json
{
  "format": "iqsim-ground/1",
  "rows": [
    {"frequency": "1 GHz", "epsilon_r": 4.0, "sigma_s_m": 0.01},
    {"frequency": "1180 MHz", "epsilon_r": 6.0, "sigma_s_m": 0.03}
  ]
}
```

Require the named fields shown, with no duplicate or unknown fields. Each frequency is a positive §11 frequency string, exact in µHz. Each row gives dimensionless real relative permittivity and total effective conductivity in S/m. Apply §26.4 validation and interpolation. Require at least one row in strictly increasing order, still distinct when converted to f64 Hz. A single row covers one exact carrier.

**Coverage.** With reflection enabled, check every emitted carrier, including the seeded transponder offset, regardless of receiver band or current bounce visibility. Compare the exact integer µHz against the inclusive limits before querying the material in Hz. Reject uncovered carriers during lint and resolution, and reject uncovered retunes, additions and injections before command installation. Never extrapolate or drop a reflection to compensate for missing data. Without reflection there is no material coverage constraint.

**Identity and replay.** Consult the §22.4 input guard before opening the path. Hash and decode the same owned bytes. Retain the validated knots in memory for the run. The resolved `propagation` record stores `k_factor` and either a null `reflection` or its `roughness_m` and `ground`. An external ground record contains `model = "table"`, absolute path, byte length, SHA-256 and metadata. The `ground_table` asset uses logical name `propagation.reflection.table`, format `iqsim-ground/1` and the canonical metadata hash over `{format, rows, range_uhz}`, where rows is the count and the range contains the first and last frequencies. Replay verifies the bytes, resolved hash and exact asset list before rendering. A bundle carries the file in its relative layout and maps the re-resolved path back to its recorded spelling for these comparisons.

### 26.6 Geometry-time path evaluation (prompt 23g)

`iqsim_runtime::geometry::Propagation { settings, terrain }` holds the run's `ResolvedPropagation` (§26.5) and its loaded terrain (`None` is the smooth ellipsoid). `Propagation::solve(geometry, antennas, carrier_uhz, side, instant)` returns `LinkPaths { direct, reflected: Option<_> }` of `PathSolution`. `PathModel::exact_paths(&Propagation, clock, n)` evaluates both rays at channel sample `n` and returns an `ExactPath` per ray. This is control-plane work for fit nodes and checks. The kernel never queries terrain. Sampled profiles are transient, and only the solution is kept. Through 23i nothing in a public run calls it: fitting is 23h and activation is 23j.

- **Instants.** An inverse query (`BoundarySide::Receive`) fixes reception at the `ClockMap` acquisition instant, or at t − τ_g for CW as in §14. A forward query (`BoundarySide::Emit`) fixes emission. It maps emission events for §§14–16. The trajectories are the §15.4 phase centres, with the §14 transmitter look-back.
- **Direct ray.** The §14 ECI light time is unchanged (`solve_receive` or `solve_emit`), as are the installed coupling and its shadows (§15). Clearance (§26.1) uses the resolved `k_factor` and the default step. Diffraction (§26.2) is at the emitted carrier in Hz (µHz·10⁻⁶). The complex installed gain is multiplied once by `voltage_factor`. Obstruction changes neither delay, phase nor waveform coordinate, and the direct ray is always present. A clear direct ray's `ExactSample` equals `PathModel::exact` bit for bit. *Declared approximation:* the clearance profile takes TX in Earth-fixed coordinates at emission and RX at reception, so the two frames differ by Earth rotation over τ: at most ω_E·R·τ, 0.47 m on a 300 km link.
- **Reflected timing.** Fixed-point iteration from the direct solution. Each step:
  1. Hold the free leg's time from the previous iterate: the return leg v for inverse, the outgoing leg u for forward, starting at τ_direct/2. The bounce instant is t_rx − v or t_tx + u.
  2. Rotate each endpoint into the Earth-fixed frame at bounce time by the Earth rotation over its own leg. Each rotation is computed from a short positive Q64.64 interval, never as a difference of two large absolute angles.
  3. Solve the specular geometry (§26.3) in that frame. `Ok(None)` at any step means no reflection. Since 23h a full query runs the corridor search only at its first step and re-solves the selected reflector afterwards, and a held query never searches (§26.7).
  4. Set τ = (tx_leg + rx_leg)/c and move the free endpoint: TX to t_rx − τ (inverse) or RX to t_tx + τ (forward).

  Stop when both τ and the held leg change by at most max(10⁻¹⁶ s, 4 ulp(τ)), within `LIGHT_TIME_MAX_ITERATIONS` (10). Otherwise return `GeoError::NoConvergence`. The range is the specular path length.
- **Reflected delay rate.** τ̇ = dτ/dt_rx is analytic, in the bounce frame. With incident and reflected directions i and r, endpoint velocities a and b rotated Earth-relative, and W_X = ω_E ẑ × X: c·τ̇ = r·B′ − i·A′, where A′ = a − (a + W_A)·τ̇ + W_A·v̇ and B′ = b + W_B·v̇. The specular point moves tangentially, so its own terms cancel. On the ellipsoid the v̇ coefficient vanishes. On a facet, v̇ comes from differentiating v/τ = h_B/(h_A + h_B), the heights above the facet plane. Forward queries also report dτ/dt_rx. A non-positive denominator or a nonfinite result is an error.
- **Reflected gain.** §26.4 `reflected_gain` with TX evaluated at emission and RX at reception, each along its own ray. Each ray carries its own mounted lever arm and airframe shadow. The material is `ground.at(carrier_uhz)` with the resolved roughness. This query runs whenever reflection is enabled, so an uncovered carrier is an error even with no visible bounce (§26.5 coverage). The gain excludes spreading and propagation phase.
- **Shared exact model.** Each ray goes through the same evaluation as §14 with its own τ, τ̇ and range:
  - amplitude: `volts_m/range_m · |gain|`, times `|H(f_inst)|` for CW;
  - phase: φ = f_off·t − f_e·τ + arg(gain);
  - waveform coordinate: retarded by that ray's τ;
  - instantaneous offset: f_inst = f_off − f_e·τ̇.

  The reflected ray reports the direct ray's V_ref, so the reference voltage stays per link.
- **Errors.** Terrain, guard and material errors arrive as `GeoError` (a material failure as `GeoError::Terrain`). The fit wraps them as `FitError`.

### 26.7 Terrain updates, held paths and fitting (prompt 23h)

Prompt 23g evaluated the terrain at every fit evaluation, about 19 per interval. A full reflected query cost 14.6 ms on a 30 km link at 1″ spacing, which projects to about 280 ms of CPU per millisecond of signal. 23h samples terrain only on a fixed grid of update instants. Between them it holds what the queries found.

- **Full query** (`Propagation::solve`). The direct ray is as in §26.6. The reflected ray is solved in rounds, at most `FULL_QUERY_ROUNDS` = 3:
  1. Search the corridor (`specular_path`, §26.3) once, at the first light-time iterate.
  2. Converge on that reflector's `Surface` (below) in closed form.
  3. Require the converged bounce inside its facet, and both legs visible (§26.1). If so, the round's result is final.
  4. Otherwise search again from the converged geometry. After the last round, report no reflection.

  Since 23i, a final bounce longer than the direct ray by more than the §26.8 excess limit (1 ms) also counts as no reflection.

  *Declared approximation:* the reflector is chosen at the first iterate. It can differ from a search at the converged geometry only when two candidates tie to within the endpoint motion over the excess delay (sub-centimetre at aircraft speeds).
- **Surface** (`iqsim_terrain::Surface`). One reflector held fixed: the plane of a facet, built exactly as the search builds it, or the WGS84 ellipsoid. `reflect(tx, rx, bounded)` solves the mirror in the same canonical endpoint order as the search, with no visibility test. Bounded, a facet's hit must lie inside its triangle, so it equals the search's result bit for bit. Unbounded, the hit may lie anywhere on the plane. A front-facing solution is still required.
- **Corridor implementation.** Each grid row's cells are built as merged column ranges, and each post's ECEF position is converted once per search. The cell set, its (row, column) order and every value equal those of the 23d implementation (tested against a sorted-set reference, including wrap across ±180°). This made the search 2.9× faster.
- **Update grid.** `Surveys` caches full queries at T_k = k·Δ, in receive geometry time on the absolute truth timeline. Default Δ = `TERRAIN_UPDATE_PS` = 10 ms (user decision). Receivers have no look-back (§14.2), so when a receiver trajectory starts strictly inside (T_k, T_{k+1}) the survey for k is taken at that start instead of T_k, and the interval's pieces interpolate from there (review fix after 23l: a moving receiver starting at 3 ms had failed with `OutsideSpan` at T_0). The grid is independent of block length, so the topology and held values do not depend on how a run is blocked. Survey values depend only on the link. The runtime keeps a separate survey cache in each target builder (§26.9).
- **Pieces** (`Track`, one per target clock). The samples with T_k ≤ t′ < T_{k+1} form one piece when both full queries have the same *topology*. Otherwise the transition is bisected over samples with full queries, down to the first sample in the new state, and the search repeats on the rest of the interval (A → none → B gives two transitions).
  - Topology means the direct obstruction flag, plus either no reflection or a specular solution compared with `same_solution`.
  - A change after the interval's last sample starts the next interval.
  - Both caches are pure memos: every value is a function of the scenario, k and the target clock, and tests compare cached against fresh tracks.
- **Held query** (`Propagation::solve_held`, `Held`). Within a piece:
  - **Direct ray:** clear stretches keep exactly unity gain. Obstructed stretches interpolate the raw and applied diffraction loss linearly in dB over time between the piece's two end queries, and multiply the gain by 10^(−L/20).
  - **Reflected ray:** the piece's starting reflector is re-solved unbounded on its plane (or the ellipsoid) through the §26.6 light-time iteration, with no visibility test. Losing the front-facing solution inside a piece is an error.
  - **Coplanar facets:** a reflector that `same_solution` keeps across coplanar facets may change its plane at a piece boundary by at most 1 µm and 10⁻⁹ in the normal. The reflected fit takes no cut there.
  - **Delay and phase** of both rays are exact. Only the direct loss and the reflector's validity are held.
- **Fitting** (`fit_paths` → `LinkFit { direct, reflected }`). Each ray is fitted independently with §14.3 nodes, checks and refinement and §15.6 gain-state splits (per ray, with its own antenna directions; isotropic ends have none). Both use the direct V_ref at the block start (§2). Cuts are added at:
  - receiver knots, for both rays;
  - transmitter knots and emission boundaries, each mapped through that ray's own light time. A reflected stretch is searched on its retarded emission clock (§26.9).
  - `los_crossing` on the direct ray where the obstruction flag changes;
  - `terrain_update` on the direct ray at any other piece boundary where it is obstructed (the interpolation changes slope there);
  - `reflection_appears`, `reflection_disappears` and `reflection_switch` on the reflected ray.

  Each transition cut is the first sample in the new state. A transition on a block edge needs no cut. Each sample keeps one split, with the earliest reason in declaration order (knots first). The reflected `PathFit` has segments only where the reflection is present, and none for a block without it. `reflected` is `None` when reflection is disabled.
- **Detection resolution (declared).** A change that starts and ends between two update instants is not seen. A test shows a 6.6 ms reflection missed with Δ = 10 ms. Transitions that are seen are placed at the exact sample.
- **Interpolation error (declared).** In tests the held direct loss differs from per-sample full queries by at most 4.2·10⁻³ dB, with 2 m of height change per update near grazing. The error grows roughly with the square of the height change per update.
- **Cost** (release, i7-9700KF, flat 1″ strip, aircraft at 250 m/s and 5 km, 1 ms blocks, Δ = 10 ms), in ms of CPU per ms of signal:

  | Link | Free space | Direct + diffraction | + reflection |
  | --- | --- | --- | --- |
  | 3 km | 0.063 | 0.082 | 0.26 |
  | 30 km | 0.062 | 0.093 | 0.44 |
  | 300 km | 0.076 | 0.27 | 4.2 |

  - One full query costs 0.19, 1.8 and 18.5 ms at 3, 30 and 300 km (23g: 14.6 ms at 30 km).
  - At 300 km the bounce flickers at convex curvature creases (§26.3). It was present in 58 of 100 blocks, and each flicker's bisection of full queries dominates the cost.

### 26.8 Behavior links and arrival windows (prompt 23i)

The behavior engine sees one `LinkReport` per (emission, listener) and one arrival window per (emission, render receiver), whatever paths a link has. This section defines both for a multipath link. Through 23i the runtime wires it (`LinkModel::set_propagation` in `pipeline.rs` and `pipeline/changes.rs`), but the §26.5 guard still refuses `[propagation]`, so no public run reaches it until 23j.

- **Listener timing and sensitivity (user decision).** A report describes the direct ray only. `delay_s`, `arrival` and `range_m` are the §16.3 free-space values, since obstruction changes no timing (§26.6). `received_power_w` is multiplied by the direct ray's power factor `voltage_factor²`, and `obstructed` and `diffraction_loss_db` report the applied loss. A reflection never changes a listener's timing, power or decisions, so a reflection cannot make a listener hear an emission whose direct ray is below sensitivity. *Declared approximation:* multipath fading, enhancement and garbling at a listener's detector are not modelled. Listener links never run the corridor search: the link model's propagation settings drop reflection.
- **Diffraction as the renderer holds it.** The link model keeps one `Surveys` and one `Track` per (transmit antenna, receive antenna, carrier). Full direct queries run at the §26.7 update instants of receive truth time (`TERRAIN_UPDATE_PS` in runs). Transitions are bisected on an ideal 1 GS/s truth-time grid starting at the epoch. A query solves the direct light time forward from the emission instant. It then takes the piece holding the first grid sample at or after the reception, and applies `Held::diffraction_at` at the reception instant. Between transitions this is the renderer's held loss bit for bit. A transition is placed to within 1 ns, where a render target places it at its own first sample in the new state. Receptions before the epoch are an error. The caches are pure memos, pruned 256 update intervals behind the latest query. Every value depends only on the scenario and the link.
- **Excess delay limit (user decision).** A full query (§26.7) reports no reflection when its converged bounce exceeds the direct ray by more than `MAX_REFLECTED_EXCESS_PS` = 1 ms (τ_r − τ_d of the same query). The search prefers the shortest bounce, so no other candidate is shorter. A held query fails if its reflection drifts more than `HELD_EXCESS_SLACK_PS` = 10 µs beyond the limit. Over smooth ground the excess is at most 2·min(h_tx, h_rx), so only exotic geometry is affected, such as two terminals above 150 km with a ground bounce. Crossing the limit is a topology change like any other disappearance.
- **Reflected energy is never early.** Each reflected leg is a straight ECI chord (§26.6), so c·τ_r ≥ |r_rx(t) − r_tx(t − τ_r)|. Since c·τ − |r_rx(t) − r_tx(t − τ)| increases with τ for transmitter speeds below c and vanishes at τ_d, τ_r ≥ τ_d. A window's start stays the direct first-pulse arrival.
- **Window end.** With reflection enabled, `arrival_span` extends the direct arrival of the last pulse end by `REFLECTED_WINDOW_PS` = 1 ms + 20 µs. It covers the excess limit, the held drift slack, and the same slack again for the change of the direct delay over the excess delay (|τ̇|·E, below 10 µs for |τ̇| < 10⁻²). The bound holds for any reflector the renderer can hold, including one found only by a render target's bisection and one present for part of a pulse train. The engine does no terrain work for windows, and the arrivals equal those of `query`. Retirement (`retire`) uses the same windows, so an emission stays until its last possible echo has passed. Without reflection the windows are unchanged bit for bit.
- **Maneuvers.** `refresh_links` rebuilds windows through `arrival_span`, so revised windows keep the extension. Committed arrivals, the ordering by revised arrival, emission parameters (`Arc<Emission>`) and event identity are unchanged (§16.1). Echoes arriving after a maneuver's effective time follow the revised trajectory. Those before it are unchanged, because an append changes no state before its effective time.
- **Tested** (`iqsim-runtime/tests/propagation_windows.rs`). The engine runs block by block as the pipeline does. Its selection is compared with a brute-force scan of the held exact model at every render sample over every emission of the run, none retired. A sample marks an emission when a present ray's emission instant falls inside the pulse extent, and the mark reaches outputs from lead before to lag after it.
  - An echo 12.4 µs behind the direct ray lands in later blocks. Seven blocks hold only echo energy, and windows built from the direct ray alone miss exactly those.
  - A reflection appears 1.8 ms into a 4.9 ms train and lasts to its end. It is covered to the last echo, which direct-only windows miss.
  - A responder 2.2 km away behind a 300 m ridge hears 42.5 dB less and never replies, where free space replies to all five interrogations. The loss equals the held diffraction between the surrounding full queries bit for bit, and adding reflection does not change the report.
  - A receiver maneuver at C with an echo in flight changes only uncommitted arrivals and replays identically. Building revised windows from direct queries fails the test. A maneuver behind C is refused with no change.
  - Bounces 0.87 ms longer than the direct ray are kept, and 1.07 ms longer ones are absent.

### 26.9 Rendering separate paths and activation (prompt 23j)

`SceneBuilder::with_propagation` (and `with_propagation_interval` for tests) enables `fit_paths` (§26.7) in `build_block_with`, keeping per-link `Surveys` and `Track` pure memos behind `Mutex`es (the builder remains `Sync`). `Pipeline::new` and `Changes::prepare` attach the run's resolved propagation and terrain when present. When `[propagation]` is absent, `build_block_with` runs the free-space `fit_path` path unchanged.

- **Activation.** The `RunPlan::new` guard and the `VALIDATION_ONLY` lint warning of §26.5 are removed. `sim lint`, `sim dry-run`, `sim run` and `sim replay` (including relocated bundles with `ground_table` assets) exercise configured `[propagation]` end to end.
- **Survey dependencies.** Trajectories cover an additional 10 ms when propagation is enabled. Each block reserves through the far survey endpoint for its behavior horizon, including the listener’s ceiling to its 1 ns sample grid. The endpoint itself is immutable, so the exclusive commit boundary is one picosecond later. The latency budget includes up to one survey interval plus one listener sample for this dependency. Behavior still advances only to the ordinary emission horizon.
- **Deterministic order and identity.** For each link in emitter order, `build_block_with` emits all non-culled segments of the direct ray in sample order, followed by all non-culled segments of the reflected ray (when present) in sample order. Both rays carry the emitter's `coord_source`. Both rays of a CW link share one `CwEmission` / `EmissionRef`, keeping them on the same partition under `split_work` (§24.2).
- **Per-ray timing.**
  - Active-epoch filtering checks each segment's start sample through that ray's own retarded emission instant (`held_direct` or `held_reflection` at `model.receive_instant`). Both rays place cuts on the receive geometry clock, including CW group delay. On each continuous stretch of one reflector, a binary search finds the first sample at or after each transmitter knot or epoch boundary in retarded emission time. A reflector switch starts a fresh search.
  - Static and scheduled pulses test activity and build Doppler-shifted edge tables against each ray's own retarded coordinate range and `seg.offset_uhz`.
  - Continuous IQ sources key stage-1 windows by `(source, kernel, start, len, end_policy, scale, is_reflected)`. Separating direct and reflected rays avoids filtering silent gaps across large excess delays and lets each ray use its own Doppler-shifted `ResampleKernel`. `EndPolicy::Stop` checks the exact retarded coordinate at the last kept direct sample and at the end of each kept reflected segment, because a reflector switch can move the emission clock backwards.
- **Culling and headroom.** Segments are culled independently against `cull_threshold_lsb`. Each ray is bounded by the maximum over its own non-culled segments (segments of one ray never overlap), and `headroom.add` is called once per ray with at least one non-culled segment so simultaneous direct and reflected contributions sum in the §2 headroom proof.
- **Partitioning and memory.** When reflection is enabled, `stream_loads` and `upload_reservation` budget 2 simultaneous paths per emitter channel and 2× window slots for continuous sources (§24.2–§24.3).
- **Tap isolation and backends.** Both taps render from their own `SceneBuilder` with their own `TapResponseId`, `ClockMap` and `TargetScale`, driven by the same flat `BlockWorkList` format on CPU and CUDA. `PathLog` adds `reflected: Option<PathFit>` (truth exports remain unchanged until 23k).

### 26.10 Path diagnostics and truth schema 5 (prompt 23k)

**Geometry and activity.** With propagation enabled, the fitter samples each §26.7 piece overlapping a fitted block at its first sample in that block. It uses the same held surface, interpolated diffraction and receive geometry instant as the fit, including the CW group delay. Each observation gives absolute render sample indices `[first,end)`, `obstructed`, applied `diffraction_loss_db`, `direct_delay_s` and nullable `reflected_delay_s`. Obstruction and reflection presence hold over the interval. Loss and delays are values at its start. These are geometry diagnostics before segment culling, including the fitted part of the final block beyond the recording end. A scheduled source without a selected emission has no fit and no observation for that block. Under live control, each emitter epoch's observations cover only its own active span (its direct segments, extended by a reflected tail that outlasts them), and splits outside an epoch's kept segments are dropped. When several epochs of one link are active in a block, the stream owner merges them into one non-overlapping timeline in epoch order (earlier direct spans first, then any later uncovered tails), counts the block once in `blocks`, sums segments and lists each (sample, reason) split once (review fix after 23l: overlapping epochs had duplicated observations and counted the block twice). A link whose every epoch is inactive in a block records nothing there, as for an unselected scheduled source. Gaps give no evidence about visibility. A geometric reflection can be too weak to render. A diffracted ray can still make the link visible under §21.3.

**Dry run.** The additive optional `links[].propagation` object keeps `iqsim-dry-run/1`. It contains `observations`, `power_basis = "strongest_kept_ray"` and `reflected_fit` (null when reflection is disabled, zero counts when enabled but never present). Text gives delays in ns and distinguishes disabled and absent reflections. Link and target fit counts sum both rays, including each ray's own splits. A path-block counts one ray with at least one fitted segment in a block.

- Link peaks, bin powers, dBFS and SNR use the largest individual kept ray amplitude under §21.3. This avoids assuming a relative phase or pulse overlap. Coherent IQ can reinforce or cancel, so this estimate can be above or below the measured level.
- For the target clip warning, take the sum of the direct and reflected peak voltages of each link in the block before combining links as in §21.3. This allows constructive interference even if the peaks occur at different samples. This advisory leaves the §2 headroom proof unchanged.

**Privileged truth.** `run/truth.json` keeps direct fields at link level. With propagation enabled, its first-sample snapshot uses the initial scene's held model even for silent scheduled links. Direct power includes diffraction once. The `antennas` fields describe installed coupling before diffraction. The link adds `obstructed`, `diffraction_loss_db`, `reflection_enabled` and `reflected`. A present reflection reports its own emission instant, range, delay, excess delay relative to the simultaneous direct ray, Doppler and single-ray power. Otherwise `reflected` is null. Both powers include the target magnitude at the ray's received frequency, except IQ-file reference powers, which are before the target response.

- Rendered streams retain `geometry_fit` for direct fits and add `reflected_geometry_fit` when enabled, with separate residual maxima, reference ranges, segment counts and block-local split locations and reasons. `path_observations` gives the same timeline as dry run for the fitted scene. The ordered stream owner appends in block, scene-link and piece order. Split counts and timelines never depend on render completion order.
- Behavior arrivals in JSON and Parquet keep the direct first-pulse timing (§26.8). The window extension is a scheduling bound only. Receptions report the listener's direct loss and obstruction, zero and false with propagation off. Reflections never change listener power. Consumer knowledge, SigMF, framed, preview and VITA-49 formats carry no path diagnostics.

### 26.11 Deferred Longley–Rice integration (prompt 23k)

There is no ITM implementation, feature, scenario setting or active loss term. Unknown settings are rejected. The following is the proposed integration boundary for a future opt-in NTIA ITM point-to-point adapter.

- Invoke only for obstructed direct rays at full survey queries, before building the held state shared in concept by rendering and listeners. Exclude clear and grazing rays and all reflections. Require valid, covered model inputs and reject unsupported cases explicitly.
- Supply the uniformly spaced unbulged terrain profile (interval count, spacing in metres, heights in metres above a common sea-level datum), both antenna heights above local ground in metres, carrier in MHz, horizontal or vertical polarization, relative permittivity (dimensionless), conductivity in S/m, surface refractivity in N-units, climate and variability mode, with median variability percentiles (50%). Require explicit conversion from ellipsoid heights and explicit environmental inputs. Do not apply the §26.1 curvature correction to the ITM profile.
- Return finite median basic transmission loss in dB and model status. Convert to excess over the same link's free-space loss by subtraction and floor at zero. To avoid charging diffraction twice, add only `max(0, excess_db − p526_db)` to the existing direct loss. Apply the resulting total once as a voltage factor, interpolating in dB as in §26.7. Preserve separate diagnostics for both components. This changes no path count, timing, phase or topology.
- A future implementation must pin and record the model revision and inputs for replay, define warning and error handling, and validate the composition against reference cases before activation.

## 27. Open-loop SDR transmission (prompt 24)

### 27.1 Mapping and budget

Each `[[hil.tx]]` maps one existing antenna port to one unique (device, zero-based channel). A port can be mapped once. Radio names and serials are unique. Channels on a device share an exact rational sample rate. The §5.5 tap uses its own B_out, ideal timebase and full scale. All attached sinks use ci16_le. No virtual receiver setting enters the radio configuration or sample conversion.

The capability table in `iqsim_contracts::hil` cites the plan's device specifications. B205mini has one TX channel, 70 MHz–6 GHz tuning, 56 MHz bandwidth, up to 61.44 MS/s and one USB 3 link. X410 has four TX channels, 1 MHz–7.2 GHz, 400 MHz bandwidth, up to 500 MS/s and at most two QSFP28 links. A specified master clock must divide down to the requested rate by an integer. Negotiation always verifies the actual rate.

The X410 planning ceiling is two full-rate channels per 100 GbE link, derived from the plan's dual-link requirement. The B205mini ceiling is 61.44 MS/s. The §8 model adds 16 bytes per 8160 payload bytes on USB or 82 per 7968 on jumbo Ethernet, rounding up partial packets over a second per radio. Each named resource and its upstream route carries the radio total once. Use an aggregate resource for bonded links. Radio link or shared resource overload is an error even under offline lint. Missing capacity is unverified. Lint warns about multiple radios without common clock and PPS sources.

### 27.2 Levels and converters

`iqsim-tx-calibration/1` JSON identifies model and serial and a grid per channel and TX antenna. Grid rows are increasing center frequencies in Hz, columns increasing gain settings in dB. Each row gives strictly increasing dBm at digital full scale (complex CW magnitude 32768 codes). Calibration adds the tone backoff to measured connector power. Interpolate each column linearly in Hz, then solve piecewise linearly for gain. Never extrapolate. Each named path element contributes either a signed loss in dB or a linearly interpolated `iqsim-path-loss/1` table, at port RF by default or device IF. Device full scale equals port full scale plus the sum of losses. At the actual gain, subtract losses and check the DUT residual against `level_tolerance` (default 0.25 dB). These checks use table predictions. Analyzer verification is separate.

Low injection gives IF = RF − LO. High injection gives IF = LO − RF and the adapter conjugates each sc16 pair, saturating the negation of −32768 to 32767. The hash and any simultaneous recording cover the antenna-port bytes before this device-specific conversion.

### 27.3 Pacing and failure

`sim run --hil` requires mappings. Ordinary offline and wall-paced recording refuse a mapped scenario. The CLI opens the matching model and serial through iqsim-hil, checks reference lock on external clocks, rate and requested master clock within 10⁻¹² relative, center within 1 Hz, analog bandwidth covering B_out and calibrated level. All setup precedes delivery. Shared-time radios observe PPS progression and arm zero for the same next edge. On first delivery they use the latest requested start rounded up to a common whole second. Internal time uses each device's own current time plus lead (default 500 ms).

`DevicePaced` supplies no wall epoch or release deadline. The bounded §19 window advances through blocking required delivery. Each radio's first accepted packet has a UHD time spec and starts the burst. Partial sends resume at the first unsent pair. Underflow, including within a packet, aborts with exit 3. Hardware setup errors, stalls, sequence loss, late start and missing burst acknowledgement fail with exit 4. No successful run manifest is issued after failure.

### 27.4 Recording and deployment

The resolved scenario pins mappings, device arguments, timebase, rates, path elements, conversion, levels and planned gain. Calibration and loss files are `calibration_table` assets identified by path, byte count and SHA-256. Replay bundles carry the original bytes. The privileged top-level `hil` report holds the UHD version, start estimate, board and negotiated channel details. It is excluded alongside backend and wall telemetry from deterministic hashes. Output paths are `uhd:<device>/<channel>#<port>`. Replay verifies inputs and hashes digitally without opening devices.

The `uhd` feature uses uhd-sys exclusively in iqsim-hil. Packaging with `--uhd` adds `sim-uhd` to the same tarball and RPM. The default and CUDA builds retain their link checks. The additional executable requires EPEL UHD 4.6.0.0. [Installation](install.md#uhd-46-offline-kit) specifies the separate image inventory and checks. [Conducted validation](hil.md) covers timing, absolute power and reply decoding.

## 28. Timed SDR input (prompt 25)

### 28.1 Acquisition and time

Resolver 14 accepts one always-on `sdr_rx` emitter on a platform per wall-paced run, without §27 TX. The configured channel and carrier select the radio input. Model, serial, frequency, gain and native rate must agree with the opened device (within 1 Hz, 10⁻⁶ dB and 10⁻¹² relative for the last three). Dry-run surveys use a full-scale tone at the carrier and disclose this assumption. Live runs and replay never use the survey tone. Host link traffic includes §27 framing in the inbound direction. Recording uses four bytes per complex sample on the declared disk. Both follow resource routes. The budget excludes timing metadata and assumes the live reader hits the host page cache.

After table preparation, arm a finite UHD burst at a whole device second at least 250 ms ahead. Estimate the corresponding monotonic time from the midpoint of the device time query. The first actual device timestamp D may follow the command by up to the configured latency. Map D to truth zero and shift the monotonic origin by that measured offset. For sample n the device time is D + n/F and truth time is n/F. Validate each packet against its absolute sample index with integer rational arithmetic rounded to the nearest ps (1 ps tolerance). Receiver acquisition, LO and reported clocks still use §3.

Release block b at the mapped monotonic origin plus `sdr_rx.latency` plus b times the block duration. A packet must be recorded before the deadline for its first sample. Late capture, invalid timestamps, gaps, overlaps, overflow, early device stop and missed render or delivery deadlines abort without a success manifest. The §19 pipeline budget still bounds work in flight. Both latency checks include the source reconstruction half-width and eight native samples for Farrow support and index rounding in addition to target support. Reserve this extra dependency in C before releasing work.

### 28.2 Signal and recording

Acquire ceil(duration × F) sc16 pairs. The finite capture is independent of emitter gating. On an operator stop, drain all reserved output, then finish at a packet boundary. Record the accepted count and whether the source reached its planned count or stopped early. An early stop retains the planned timeline for filter coordinates. Reads into the unrecorded portion fail. Values outside the burst are zero. Code 32768 denotes the emitter's full-scale power. The §5.6 path uses the default reconstruction response, a conservative √2 peak and scale 1. Both live and replay readers feed the same retarded windows, tap response, CPU and CUDA work lists.

Manifest schema 3 gains an optional deterministic `rx` record with the accepted byte count and SHA-256 of both privileged files under `run/`. The SigMF pair is `rx.sigmf-data` (ci16_le) and `rx.sigmf-meta`. Its iqsim extension stores device and level settings, rational rate, commanded and measured origins in ps, each packet's first index, count and timestamp, gap and overflow status and the stop decision. Replay validates the full pair and reconstructs the timeline before rendering. Reads then use §5.6 page verification. Bundles carry both files. No RX identity, timestamp record or truth label enters consumer metadata.

## 29. Waveform expansion (prompt 26)

Resolver 16 records each source's generation parameters or pulse schedule. The built-in waveform name determines the required settings. New waveform presets use §20 merging. Carrier and power stay on the emitter. All pulses use §16 arrival windows, immutable in-flight parameters, per-path §5.3 filtering and the existing signed amplitude kernel. Periodic emitters keep their timer while disabled. Responders use the source's primary channel, trigger at or above sensitivity and recheck enablement at reply time. These models use link-level triggers without pulse decoding, collision suppression or dead time. The scenario specifies carrier frequencies independently of protocol timing.

### 29.1 Mode S and ADS-B

[Example](../examples/mode_s.toml). Both waveforms take `mode_s.icao`, six hexadecimal digits from 000001 to FFFFFE. Use 1090 MHz for a nominal downlink. Each frame starts with half-microsecond pulses at 0, 1, 3.5 and 4.5 µs. From 8 µs send one bit per µs, MSB first, with the first half high for one and the second half high for zero. Merge touching high slots. Unfiltered edges are steps. Append the 24-bit remainder with generator 0x1FFF409, XOR with the address for DF4 only.

- `periodic` with `adsb` emits 112-bit DF17 frames at least 120 µs apart. Cycle through even airborne position, ground velocity, odd airborne position and ground velocity by transmitted count. CA=5. At transmission the link model queries the platform origin for geodetic position, §12.6 pressure altitude and ECEF velocity projected into the local NED frame. The example accelerates the message cadence for testing.
- TC11 uses 17-bit airborne CPR. Use 60−F latitude zones and max(1, NL(latitude)−F) longitude zones for format bit F. Round the positive fractional cell coordinate times 2¹⁷ to nearest, ties up, modulo 2¹⁷. TC19 uses one knot per component (subtype 1) or four knots if a rounded component exceeds 1022 knots (subtype 2). Use upward geometric rate in 64 ft/min units. Signed magnitudes use nearest integer plus one. Unrepresentable fields report unavailable.
- `responder` with `mode_s_reply` sends a 56-bit DF4 altitude reply. Configure the uplink timing reference with `source` and the turnaround with `delay`. The example represents an addressed interrogation with a trigger pulse. The 1030 MHz data format is outside this model. Both downlinks encode pressure altitude at emission to the nearest 25 ft with Q set (DF4 also has M clear). Outside the representable rounded range −1000…50175 ft, send altitude unavailable.

Field references from Junzi Sun's *The 1090 MHz Riddle* cover [position](https://mode-s.org/1090mhz/content/ads-b/3-airborne-position.html), [velocity](https://mode-s.org/1090mhz/content/ads-b/5-airborne-velocity.html), [parity](https://mode-s.org/1090mhz/content/ads-b/8-error-control.html) and [surveillance replies](https://mode-s.org/1090mhz/content/mode-s/3-surveillance.html).

### 29.2 DME/N

[Example](../examples/dme.toml). Set `waveform = "dme"` and `dme = "X"` or `"Y"`. The interrogator uses `periodic` with room for the entire emitted pair. The transponder uses `responder` naming a periodic DME source of the same mode. The timing follows [FAA Order 6820.14](https://www.faa.gov/documentLibrary/media/Order/FAA_Order_6820.14.pdf#page=15) and [ICAO Annex 10 Vol I §3.5](https://www.bazl.admin.ch/dam/de/sd-web/8uK1mTR6IvZh/icao_annex_10_aeronauticaltelecommunicationsvolumei-radionavigat.pdf#page=84).

| Mode | Interrogation spacing | Reply spacing | Required first-to-first responder delay |
| --- | --- | --- | --- |
| X | 12 µs | 12 µs | 50 µs |
| Y | 36 µs | 30 µs | 56 µs |

The pulse approximation uses 2.5 µs linear rise and fall with a 1 µs plateau, giving 3.5 µs width at half voltage. Equal edges in both directions preserve the nominal first-to-first delay. No Gaussian pulse shaping, channel assignment, station identification or squitter fill is simulated.

### 29.3 Pulsed radar

[Example](../examples/radar.toml). `periodic` with `radar` takes a chip duration and a code of 1…1024 values ±1. The emission is one phase-coherent train of contiguous rectangular chips at those signed field amplitudes. Use [1] for an uncoded pulse. Total duration must be positive and at most 1 s. Every PRI must cover it. `radar.stagger` supplies up to 1024 cyclic signed offsets added to `periodic.interval`, starting with the interval after the first scheduled tick. Omit the offsets for fixed PRI. An optional positive `scan_period` rotates the mounted antenna per §17.2. `start_azimuth` defaults to zero and requires a scan.

### 29.4 Periodic analog and digital modulation

[Example](../examples/modulation.toml). The four `always_on` generators share §5.7 storage, timing, lookahead and §5.6 filtering. All periods are limited to 2²⁰ native samples. Optional nonnegative `start` defaults to the epoch. Power refers to the peak native sample before filtering.

- `am` and `fm` take `analog = { sample_rate, period_samples, index }`. For N ≥ 3 samples per cycle, θ = 2πn/N. AM gives (1 + m cos θ)/(1+m) with index m in [0,1]. FM gives exp(jβ sin θ), deviation β times the tone frequency. Require β ≥ 0 and 2β + 12 ≤ 0.4N as a conservative bandwidth guard. FM has infinitely many sidebands, so this is an approximation. Generation uses f64 libm on the control plane.
- `psk` and `qam` take `digital = { sample_rate, samples_per_symbol, order, symbols, rolloff }`. Symbol rate is native rate divided by 3…1024 samples per symbol. The user supplies a nonempty periodic sequence of zero-based point indices. PSK has M = 2…256 points exp(j2πk/M). For square QAM with side L = √M, I = 2(k mod L)+1−L and Q = 2⌊k/L⌋+1−L. A period consisting only of the origin is invalid.
- Circularly convolve the symbol impulses with the real root-raised-cosine pulse truncated to ±8 symbols, summing in increasing unwrapped symbol index. At normalized symbol time t and rolloff b ∈ [0,1], the pulse is [sin(πt(1−b)) + 4bt cos(πt(1+b))] / [πt(1−(4bt)²)]. Use the limiting values at zero and within 10⁻⁸ of |4bt| = 1. Divide I and Q by the period's largest magnitude. There is no carried transmit-filter state or extra group delay. The first symbol is centered at onset. Finite support leaves residual intersymbol interference.

## 30. Satellite trajectories, relays and DVB-S2 carriers (prompt 27)

Resolver 17 adds the following choices. Every input uses the scenario directory as its base. Satellite settings stay in the private resolved scenario. Consumer IQ, stream formats, work lists and the numeric contract version are unchanged.

### 30.1 Orbit

[Example](../examples/satellite.toml). Use `trajectory = { kind = "sgp4", tle = "satellite/vanguard.tle" }` or replace the file field with `omm = "satellite/vanguard.json"`. Omit position, flight settings and static attitude. A platform library item cannot supply element files. Record the exact file length, SHA-256, platform name and format (`tle` or `omm-json`) as an `orbit_elements` asset. Apply §6 replay checks and §22 bundle relocation.

- Accept a single checked TLE with an optional name or a single OMM JSON object with the fields in the [example](../examples/satellite/vanguard.json). Earth, TEME, UTC and SGP4 are implicit when those labels are absent. Reject conflicting labels. Use ephemeris type 0. UTC days are 86400 seconds. TLE fractions are multiples of 864000 ns. Subtract the element epoch from the scenario epoch in integer ns. Add the acquisition instant in ps including its fraction before converting to minutes.
- Use the WGS72 AFSPC compatibility model of [sgp4 2.4.0](https://docs.rs/sgp4/2.4.0/sgp4/struct.Constants.html), including its deep-space branch. Each evaluation starts from the same elements. Convert TEME km and km/s to metres and m/s. At truth zero rotate by negative IAU Greenwich mean sidereal angle using UTC as UT1. Treat that alignment as fixed relative to §12 ECI. Apply the ordinary integer-reduced Earth spin from there, including the velocity cross term. This omits changes in the TEME axes, polar motion and UT1 corrections. Element age and orbit prediction error remain the user's responsibility.
- Body +z points to the geocentre, +y opposes inertial angular momentum and +x completes the triad in the direction of flight. Evaluate ECEF acceleration and body angular rate by centered differencing ECEF velocity and the body axes at ±0.1 s. No attitude steering or maneuvers. The span extends through the epoch in both directions, with no flight knots. Propagation errors stop the run. Both the transmitter and receiver use the ordinary mounted phase centre and ECI light-time solve. Orbit selection alone adds no occultation or atmosphere model.

### 30.2 Bent pipe

Use `behavior = "always_on"`, `waveform = "relay"` and the [relay table](../examples/satellite.toml). The emitter frequency is the downlink centre and its power is the peak output power. The relay listens on the same platform and mount at `center_frequency`. Its nonempty `inputs` list names each incident emitter once, including every desired interferer. Other emitters remain visible on ordinary direct links to the final receiver. Inputs may be always-on CW, generated carriers, IQ files or other relays. Scheduled pulses and live SDR inputs cannot feed a relay. Resolution checks the directed graph, rejecting cycles, and binds producers before consumers. Forward references work.

Each block pulls its required native windows through that graph. Each relay owns a shared continuous source on an ideal grid from the epoch. Before sample zero the relay output is zero. A pre-existing CW can illuminate it at sample zero. Chunks have max(1, min(2048, floor(F/1000))) native samples at rate F. The last eight generated chunks can be reused. A miss after eviction recomputes the same chunk from absolute indices.

1. Build uplink work lists only for the named edges using ordinary §14 geometry, mounts and configured propagation. The CPU backend sums the filtered paths in checked i64. The §5.1 receive filter has full passband B = `bandwidth`, stopband 2B, 80 dB attenuation and zero group delay. Require F ≥ 8B to leave room for nonlinear products. Accumulator full scale is the RMS voltage V of `saturation_input`.
2. Optionally add noise at 290 K with `noise_figure` in 0…100 dB. Use the §5.4 sampled receive response and white voltage RMS √(50 k T F · 10^(NF/10)). Each output n uses §1.5 stream 6 samples n through n + L − 1 in order for L taps. Omission disables this noise.
3. For summed noisy complex voltage v, set x = v/V and u = |x|². The normalized Saleh output is 2x/(1+u) · exp(j · θu/(1+u)), with θ = `phase_shift` in radians, default zero. Its magnitude is at most one. The ideal translator preserves the complex envelope and its frequency offsets on the new carrier, with zero phase at the epoch and no inversion. Each leg contributes its own propagation phase and Doppler. The §5.6 reconstruction and target filter precede downlink sampling. This discrete amplifier approximates a continuous one. Products above the internal Nyquist frequency can fold in strong compression.
4. Reservation, trajectory coverage and latency include the longest upstream chain. Per relay add its chunk plus 12 samples, two receive-filter half widths and a reconstruction half width, rounded up to ps. The ordinary source lead also applies. Control rejects changes to incident emitters or the trajectories of their platforms and relay platforms. A final relay can be switched or retuned with the usual epoch rules. Physical onboard noise is radiated to both taps. No downstream virtual receiver state affects the relay.

### 30.3 DVB-S2 structure

[Example](../examples/dvb_s2.toml). An always-on `dvb_s2` source uses short QPSK frames per [ETSI EN 302 307-1 V1.4.1 §5.5](https://www.etsi.org/deliver/etsi_en/302300_302399/30230701/01.04.01_60/en_30230701v010401p.pdf#page=31). The 90-symbol π/2-BPSK PLHEADER signals MODCOD 4 and short-frame TYPE 10 or 11. The 26-bit SOF and 64-bit scrambled PLS code precede 90 slots of 90 payload symbols. With `pilots = true`, insert 36 pilots after each of slots 16, 32, 48, 64 and 80. Apply physical scrambling sequence zero to data and pilots, resetting after each header. Each frame has 8190 or 8370 symbols.

Stream 7 supplies two low bits of Philox word zero at counter 8100 × frame + payload index. Random QPSK replaces encoded data. There is no transport, BCH or LDPC encoder. The period of `frames` frames repeats. Use `symbol_rate` in samples/s times `samples_per_symbol` (3…1024) for the native rate. Select `rolloff` 0.20, 0.25 or 0.35. The period must fit 2²⁰ native samples. The circular RRC, peak normalization, optional start and resampling follow §29.4.

## 31. Offline editor and browser control (prompt 28)

- **Authoring.** `sim serve` binds IPv4 loopback. The [editor](quickstart.md#offline-map-editor) embeds its UI, reference TOML and scenario schema. Drafts carry the decimal seed as text. The server supplies absolute library roots, optional terrain, the navigation file of `[gnss]` (`--navigation`), schema version and the sinks: the reference SigMF sink and disk resource, the live sinks below, or both. Save, dry run and preparation all pass the same loader and advisories as `sim lint` before writing an exclusive revision. Every run keeps its own scenario for §6 replay. Drafts still cannot name paths or endpoints directly.
- **Editor settings (prompt 31b).** On a trusted host the local operator may change every `serve` option except the HTTP port through `POST /api/config`. CLI values initialize one shared configuration for this server process. Only the dedicated settings request accepts paths, device selectors and bind addresses. The server validates the replacement before switching, between runs and outside save, survey and preparation. Stale settings revisions are rejected. Previous saved files, run IDs and control state survive the switch. Only the ordinary resolved scenario fields and run options reach simulation. The editor settings revision stays outside TOML and manifests.
- **Mounts.** The editor catalog exposes template mount arms in meters, yaw–pitch–roll in degrees, fuselage and plate geometry in meters, and default equipment assignments. The draft stores ordinary §15.4 scenario fields and §20 overrides by name. Placement presets and projections are authoring aids only. The simulator uses the saved geometry and resolved patterns.
- **Map.** The CLI now uses iqsim-terrain and iqsim-geo directly. The §25 cache and bilinear queries provide heights on an equirectangular viewport with zero geoid. Hillshade uses centered differences, local WGS84 curvature radii, fourfold vertical exaggeration and northwest light at 45° elevation. Missing neighbors take the center height. Missing centers produce byte zero. Display shading, viewport and cursor state have no effect on samples.
- **Rendering.** The server opens devices at startup and on selector changes with the §24.1 selector and shares those handles across sequential runs. With `auto`, the operator can use the automatic set, an individual available GPU or the CPU. An explicit device list fixes that selection until the operator changes it in Editor settings. The same settings control worker count, partitioning and finalization. The runtime plans each run independently. Device selection stays outside the draft TOML, IQ and deterministic hashes. The operator sees the selected backend during the run and the manifest backend record on success.
- **Control.** One active run per server. The [operator endpoints](transport.md#browser-control) exchange the §7 v1 envelope over HTTP POST and WebSocket text frames. The adapter in iqsim-control passes batches of at most 16 to the existing handler, with 64 slots for requests. Admission, durability, duplicates and replay follow §§4, 6 and 7. Delivery to a waiting reply task counts as queued. A later network failure cannot undo admission. A status query can recover that session's ack, including from the retained final snapshot and durable outcomes after the actor exits. A new run gets a distinct URL and a new queue.
- **Telemetry.** Nominal 25 ms full operator snapshots share the runtime's sequence. Each subscriber sees the latest snapshot and may miss intermediate ones. A sequence gap or reconnect calls for status. A terminal scheduler snapshot can precede output finalization. The manifest path is available only after successful finalization. The HTTP server exposes no consumer files or IQ.
- **Live IQ (prompt 31a).** `--live-iq tcp://HOST:PORT` lets a revision have one `zmq_preview` sink per receiver channel (§7: best effort, raw `ci16`, 256 blocks of queue), on consecutive ports in draft order. They are ordinary sinks of the saved scenario, so the budget, tap isolation and replay rules hold. Real-time pacing is required. The draft picks `record`, `live` or `both` using the endpoint in the current settings.
- **Positions (prompt 31a).** `--positions` receives position estimates of an external program over UDP ([formats](transport.md#position-reports)) and the map draws them. This input is display only: it never enters the scenario, commands, journal, manifest, truth or any hash, and nothing in a run waits for it. The server keeps the last 50,000 fixes and clears them when a run starts or the listener is replaced or disabled. Estimates flow from the consumer to the operator only. No truth is sent back.
- **Atmosphere (prompt 31a).** With a configured navigation file, the page offers `[atmosphere]` tables that the server makes from the file's broadcast ionosphere coefficients: as broadcast, or with the amplitude α 1.5 times as large. Both use the Saastamoinen troposphere with the Niell mapping. What the satellites transmit stays as in the file (§33). The draft may hold any `[atmosphere]` table without an IONEX file, and is linted like the rest.
- **Platforms (prompt 31a).** The map shows the true position of each platform at the end of the last delivered block, from the current flight plans including accepted maneuvers. It is privileged operator data like the snapshot, but reaches only the editor, through `StatusProvider::platforms` and `GET /api/run`. The v1 snapshot and telemetry messages are unchanged.

## 32. Atmospheric delays (prompt 29)

`[atmosphere]` is optional. Omitting it renders the same bits as before prompt 29. Code: `iqsim_geo::atmosphere::{delay, troposphere, ionosphere, ionex}`, `iqsim_runtime::{atmosphere, path_delays}` and `geometry/excess.rs`.

### 32.1 Two delays and two clocks

- **Delays.** Each path adds a tropospheric delay T and an ionospheric group delay I to its light time τ. The envelope delay is E = τ + T + I and the carrier delay is P = τ + T − I (§14.3). E sets the delay polynomial, the waveform coordinate, epoch cuts, source starts and ends, listener arrivals and windows. P sets the carrier phase, Doppler and the filter's Doppler key.
- **Evaluation.** Every fit and check node evaluates T and I at its own acquisition instant, like the light time. Searches for waveform boundaries leave out the rates, which only the Doppler needs (`excess_without_rates`, same delays to the bit). Budgets, checks and refinement are unchanged. Atmosphere terms are f64 seconds in the control plane. Phase still goes through `carrier_phase`.
- **State clock.** Transmitter position, attitude, gain and trajectory knots use the geometric emission instant t − τ. The waveform's emission instant is t − E. *Declared approximation:* the transmitter state is early by T + I, which changes the range by at most v/c of the added delay: 2.6·10⁻⁵ for LEO, 2.3 mm for 88 m of horizon troposphere. T + I is evaluated on the geometric straight ray.
- **Ray frame.** Both ends are placed in one Earth-fixed frame: reception time for a direct ray, bounce time for a reflected one. A reflection sums its two legs. The bounce point's velocity is the leg-weighted mean of the ends' velocities without its normal part. It only affects rates, so only the filter's Doppler key.
- **Formula changes.** `Excess::branch` names the formula each leg used: Klobuchar's day or night and its clamps, the IONEX map interval and grid cells, the closed form, and which end is above the shell. The fit bisects a branch change to the first sample in the new branch and splits there (`atmosphere` in truth). A step up in I moves the waveform clock t − E back, so it can cross an operator epoch twice. Epoch cuts are therefore mapped separately in each stretch between branch changes, and `end = "stop"` is checked at the end of every segment.
- **In-band dispersion.** One envelope delay is used for the whole band. The neglected phase at offset Δf from the carrier is 2π·40.3·TEC·Δf²/(c·f³): 6.0·10⁻⁴ rad at L1 for ±1 MHz and 280 TECU. Lint warns when it exceeds 0.1 rad at a channel's band edge at 280 TECU. An ionosphere needs every emitted carrier, relay uplink and live retune to be at least 100 MHz.

### 32.2 Troposphere

- **Refractivity** (default). T = 10⁻⁶·∫N ds/c along the straight ray, for any pair of heights. N = 77.6·P/T − 5.6·e/T + 3.75·10⁵·e/T² (ITU-R P.453-14).
  - *Reference profile* (no surface weather): P.835-7 pressure and temperature layers to 86 km, water vapour 7.5·exp(−h/2 km) g/m³. `world.pressure_offset` scales the total pressure.
  - *Surface profile* (`surface`): a dry exponential with scale R·T₀/g_m, g_m = 9.784 m/s², and a wet exponential with 2 km, anchored at the station, to 100 km. Vapour pressure follows P.453-14 over water.
  - Heights are above mean sea level. The geoid height is interpolated linearly along the ray. Below sea level N keeps its sea-level value.
- **Quadrature.** 6-point Gauss–Legendre on panels cut at the ray's lowest point, sea level, 2.5 km, 6 km and the P.835 layer boundaries. The error is below 10 nm against an independent adaptive integral over 39 paths, horizon and Earth-grazing rays included. The rate is the analytic derivative of the same integral.
- **Saastamoinen** (`model = "saastamoinen"`). Zenith delays from surface pressure, temperature and vapour with the `niell` (default) or `cosecant` mapping. It applies when the lower end is at or below 10 km and the upper end at or above 100 km. Elevations below 2° are evaluated at 2°. Heights are above mean sea level. Every other link uses the integral, so ground links and aircraft keep a valid delay.
- **Bending is not modelled.** The straight ray misses about 10–20 cm at 5° elevation, 50–70 cm at 3° and metres near the horizon. The k-factor of §26 still decides visibility and diffraction only, so bending is never counted twice. Tropospheric loss is not modelled.

### 32.3 Ionosphere

- **Rule.** I applies only when exactly one end is above the shell. A link entirely below or above it gets exactly zero.
- **First order only.** I = 40.3·10¹⁶·TEC/(c·f²) with TEC in TECU and f the emitted carrier. Second-order terms (1–2 cm at L1, metres at VHF) and scintillation are not modelled.
- **Klobuchar.** IS-GPS-200N §20.3.3.5.2.5 as published, with the shell at 350 km above the ellipsoid. The user position is the lower end, elevation is clamped at 0, and the L1 delay scales with 1/f². GPS time of day comes from `epoch` and `gps_utc_offset`. The published formula jumps by 2.07 % of the amplitude where the cosine starts (|x| = 1.57). The renderer keeps that step and splits there (user decision). The slant TEC in truth is the TEC equivalent to the delay.
- **Broadcast.** `[atmosphere.broadcast]` holds the coefficients that emitters transmit. They never affect rendering. GNSS-SDR replaces all-zero coefficients with its own defaults, so lint warns about them.

### 32.4 IONEX

- **Format.** IONEX 1.0 or 1.1, two-dimensional maps on one shell, at least two TEC maps and full longitude coverage. RMS and height maps are skipped. Errors name the line. Limits: 10⁴ maps, 2²⁴ grid values. An `EXPONENT` holds for every following data block, across maps and skipped sections, until the next one. An epoch of 24 h 0 min 0 s is the next day's midnight. Negative TEC values are errors.
- **Interpolation.** Epochs are UT, taken as UTC. Latitude is geocentric. Values are bilinear in space and linear in time between the two nearest maps, each turned with the Sun by 360° per day (the format's method 3). Latitudes past the grid use the edge row.
- **Mapping.** TEC over the cosine of the zenith angle at the pierce point, on a sphere of the file's base radius plus the shell height. `shell_height` overrides the file's value. The cosine is never taken below 0.1, with its own branch. Rays from the ground stay above 0.3, so this only limits a platform within about 34 km below the shell, where a thin shell would give an unbounded delay.
- **Missing values** (9999) are an error when an interpolation needs one. The maps must cover the epoch to the end of the run, and every stream's acquisition instants to within 1 s when its sampling clock is offset. Inside that second the edge interval is extended.
- **Identity.** The bytes parsed are the bytes hashed. A changed file rejects replay. Bundles carry it.

### 32.5 Behavior

- Listeners and `arrivals` use the direct ray's envelope delay. `range_m` and received power stay geometric.
- **Windows.** When any path of a link can have an excess, the arrival window opens earlier and closes later by `EXCESS_SPREAD_PS` = 2 µs, plus twice the model's largest possible ionospheric delay at the carrier when an end is above the shell (one shell crossing per leg). That bound comes from the Klobuchar coefficients or the largest TEC in the maps, never from the air the direct ray crosses, so a reflection through denser air stays inside. The §26.8 reflection extension is added to it. The fit still fails if a reflection's excess differs from the direct ray's by more than the allowance. Links that the model cannot delay keep their windows bit for bit.
- Relays apply the atmosphere to each leg at that leg's carrier.

### 32.6 Truth (schema 6)

Only a run with `[atmosphere]` writes `truth_schema_version` 6 (user decision). Nothing here reaches a consumer file.

- **Links.** `delay_s` and its sample counts are the envelope delay, `doppler_hz` uses the carrier delay, and `emission_time` stays geometric. `atmosphere` lists `geometric_delay_s`, `troposphere_delay_s`, `ionosphere_group_delay_s`, `slant_tec_tecu` and `elevation_rad`. A reflection has its own.
- **`atmosphere.paths`.** The same parts for every stream, emitter and ray at each multiple of the truth-state interval inside the stream, taken as receive time. Also the Parquet table `path_delays` (§18.1). Elevation is at the direct ray's lower end, or at the bounce towards the higher end. The carrier follows accepted live retunes, by geometric emission instant. Emitters added live have no rows, as in `links`.
- `path_observations` and `emissions` keep geometric values.

### 32.7 Tested

- `iqsim-geo/tests/atmosphere.rs`: all models against the Python references in `tests/reference/atmosphere` (IS-GPS-200N, Saastamoinen and Niell, P.453-14, P.835-7 and IONEX, written independently). Klobuchar and IONEX agree within 1 mm at L1 (in fact 10⁻⁹ relative). The integral is within 0.6 % of Saastamoinen and Niell from 15° to 90°, 2.40 m at zenith and 87.8 m at the horizon. Also rates, smoothness across panels and shell isolation.
- `iqsim-runtime/tests/atmosphere.rs`: rendered carrier phase against the fitted envelope delay follows 2·I over ten minutes of a satellite pass; fit budgets at L1 and 137.5 MHz with the Klobuchar split; a link below the shell is bit-identical; thread counts and replay; truth stays private; reflected pulses inside the windows; the relay uplink's own delay.
- `iqsim-runtime/tests/behavior.rs`: listener delays and window selections with a troposphere. `atmosphere.rs`, `bundle.rs` and `pipeline/changes.rs` unit tests: coverage, carriers, advisories, changed IONEX bytes, relocation, live retunes.

## 33. GPS L1 C/A constellation (prompt 30)

`[gnss]` is optional. Omitting it renders the same bits as before prompt 30. Sections and tables below are those of **IS-GPS-200N** (1 August 2022). Code: `iqsim_geo::gnss`, `iqsim_waveform::gps_l1ca`, `iqsim_antenna::Isoflux`, `iqsim_runtime::gnss`, `geometry/visibility.rs`.

### 33.1 Section and expansion

- `navigation = { path }` (required), `satellites` (default all), `elevation_mask`, `received_power` (−158.5 dBW), `gps_utc_offset` (default 18 s, or the value in `[atmosphere]`), `random_clock_error`, `clock_errors`.
- Each satellite becomes a platform and an emitter named `gps-gNN`, with mount `l1` and antenna `gnss.isoflux`, through the ordinary link chain. Relays cannot take these emitters as inputs.
- An epoch before 1980-01-06 is an error, and one before 2017-01-01 needs an explicit offset.
- Without `satellites`, those whose data sets do not cover the run are left out with a warning. A listed one that is not covered is an error.
- **RINEX subset:** 2.10 and 2.11 GPS files, 3.02 to 3.05 GPS or mixed files (GPS LNAV records only). Values are rounded to message integers; one that does not fit its field is an error with its line.

### 33.2 Orbit

- Position, velocity and acceleration follow the user algorithm (20.3.3.4.3, Table 20-IV) on the **quantised** message values, with the ICD's π, μ and Ω̇e. Acceleration is the exact derivative of the velocity, which differs from sheet 4's gravity model by up to 1.4·10⁻⁵ m/s².
- The result is Earth-fixed at the transmit instant and enters ECI through §12.1. ω_E and Ω̇e differ in the last digits, which moves a satellite by about 3.5 µm over a light time.
- **Data set in use:** the latest whose start has passed. A set starts at the first 30 s frame boundary at or after t_oe minus half its fit interval. Each start is a trajectory knot and steps position and clock by a small amount, as the real broadcast does.
- **Attitude (declared simplification):** +z to the Earth's centre, +x in the orbit plane, on the side of the inertial velocity. No Sun-tracking yaw. No antenna phase-centre offset: the ephemeris already refers to the phase centre.

### 33.3 Clock

Satellite time = t + Δt_SV − T_GD + extra, with Δt_SV = a_f0 + a_f1Δt + a_f2Δt² + F·e·√A·sin E (20.3.3.3.3.1, 20.3.3.3.3.2). It applies to code and carrier alike. `extra` is the sum of a fixed offset and drift (`clock_errors`) and a constant drawn from `StreamKind::SatelliteClockError` (code 8, `random_clock_error`). The message never contains it.

### 33.4 Signal

- Source sample n is chip n (±1) of C/A code (3.3.2.3, Table 3-Ia) ⊕ LNAV at 1.023 Mchip/s, evaluated at the retarded satellite time. Received code phase therefore follows the path's coordinate, with no second resampler.
- **Chip kernel:** `ResampleKernel::build_chips` multiplies the integrand of §5.6 by the chip's transform sinc(ν)·e^{−jπν}. φ is the satellite band limit: flat to 10.23 MHz (3.3.1.1), 80 dB down at 15.345 MHz. U = 64 at 4 MS/s.
- Points whose taps all read ±1 are summed eight taps at a time from a table, on a worker or on the GPU that renders them (§5.6). The choice depends only on the samples a point reads.
- **Message** (Appendix II): subframes 1 to 3 from the same integers as the orbit, subframe 4 page 18 with the Klobuchar values (from `[atmosphere.broadcast]` or else the file) and the file's UTC values, page 25 health and configuration. Almanac pages carry the dummy satellite 0 (20.3.3.5.1.2). NMCT page 13 is marked unavailable. AODO is 31. TOW, WN mod 1024 and parity follow 20.3.3 and 20.3.5. WN is the week of the frame being sent, also when a set is held past a week change for want of a successor.

### 33.5 Visibility

Decided at each whole second of true receive time and held until the next. A satellite is received while the straight line misses the ellipsoid and, with a mask, while its elevation above the receiver's own horizontal plane is at least the mask (also for a receiver above the constellation). Terrain has no part in the decision, and a hidden satellite is never asked for a terrain profile. Its appearance is a hard edge (split reason `visibility`).

### 33.6 Power

The isoflux pattern (declared model, RHCP, 13 dBi peak at the angle of 5° elevation) cancels the change of range over the Earth's disc at the nominal orbit radius. Every visible satellite then arrives at about −158.5 dBW at a 0 dBic antenna (3.3.1.6). Beyond the disc the gain falls 18 dB in 9.16°, to a floor 40 dB below the peak.

### 33.7 Fits that no block length changes

Other paths are fitted block by block, so the block length is part of a run's identity. Satellite paths are fitted on cells of the **absolute sample index** (the largest power of two of samples within 8 ms, 1 ms before prompt 31a; the run's end also ends a cell) and cut to the block. The delay, phase and coordinate polynomials are cut exactly (`BlockPoly::tail`). The amplitude is constant within a cell, which is halved until the usual budget holds, up to 15 times instead of 12, so that the finest interval is that of a 1 ms cell. A recording of satellites alone is therefore bit-identical for every block length. A link remembers the last cell it fitted, because blocks usually end inside one (prompt 30a). A fit depends only on the link and the cell, so this changes no value.

### 33.8 Truth

Schema 8 (7 before prompt 31), only with `[gnss]`. A satellite link's `delay_s` is the physical delay without the clock; `doppler_hz`, direct and reflected, includes the clock's rate. A satellite hidden at the first sample has no terrain or reflection fields, and `path_delays` has no rows for the time it is hidden. `satellite` adds `visible`, `elevation_deg`, `clock_offset_s` and `clock_rate`. `gnss.streams` lists the receive-time seconds `[from, to)` in which each satellite is received.

Since prompt 31 each entry of `gnss.streams` also holds two tables, at every multiple of `[truth] state_interval` inside the stream. No sample changed.

- `receiver_track`, columns named in `gnss.receiver_track_columns`: `time_ps`, the receive antenna's phase centre and its velocity (ECEF, metres and m/s, lever arm and attitude included), and `oscillator_error_s`, the sampling clock's error since the start. The timestamp clock is not part of it.
- `satellites[].link_track`, columns named in `gnss.link_track_columns`, only while the satellite is received: `time_ps`, `received_power_dbw` (the direct link through both antennas, with blockage and without terrain diffraction), `rx_gain_dbi`, `elevation_deg` and `rx_blocked`. A level of zero power is `null`. The levels are those of the scenario as resolved: an operator's later change of a satellite's power, frequency or state during a live run is in the event log, not here.

### 33.9 Validation

- `tests/reference/gnss_reference.py`: 648 orbit and clock evaluations and 102 subframes. Largest position difference 0.13 µm; all words equal.
- `iqsim-runtime/tests/gnss.rs` with the independent receiver in `iqsim-testtools`: acquisition, message, mask, block lengths, threads, replay and bundle.
- `cargo xtask validate gnss --smoke`: GNSS-SDR in a pinned container, never part of `ci`. GNSS-SDR is GPL-3.0 and only ever runs as a separate program.
- `cargo xtask validate gnss` (prompt 31): GNSS-SDR's pseudoranges, carrier phases, Doppler, C/N0, positions and clock estimates against truth, for the atmosphere, motion, clocks, antennas, a live hour and determinism. Limits, method and results are in [validation.md](validation.md). The scorer in `iqsim-testtools` has its own orbit, clock and atmosphere formulas.

## 34. Real-time estimate and machine profile (prompt 30b)

`iqsim_runtime::estimate`. Whether a machine can render a scenario in real time: yes, marginal or no, the resource that limits it, and what would fix a no. Nothing here changes a sample, a device assignment, a manifest or a canonical log. The checks of §8 and §24.4 still refuse what they refused before. The estimate itself only warns.

### 34.1 Work

A survey counts, for every block, link and ray, units that do not depend on the machine: light-time solves, terrain posts, smooth-Earth bounce iterations, stage-1 taps and points, chip sums, path-samples of each emission kind, pulses and upload bytes. Fit counts come from counters in the geometry code, the rest from the work lists. `sim dry-run` surveys the whole run. `sim run` and the map editor survey its start for at most about a second and say so. Beyond 2¹⁷ entries, neighbouring blocks are added together.

### 34.2 Loads and answer

A load is time needed as a share of real time. Every resource has one, and the largest decides:

| Load | What |
| --- | --- |
| the N threads | all work of the pool together, in seconds per second and thread |
| the slowest link's path fits | the links' fit chains, which run in block order (§19.2), with the batching floor of 0.1 ms |
| reading sources in order | one block at a time |
| the ordered stage | receiver stages 5–7, one block at a time, all channels |
| behavior | the thread that reserves blocks |
| delivery to the sinks | the required-delivery worker |
| GPU x; copies to and from x | kernels; uploads and downloads |
| resource y | the budget's traffic over its usable capacity (§8) |

- **Busiest stretch.** The latency budget lets a block wait `(D − 1)·B` (§19.1). The load is the smallest speed at which the work never falls further behind than that: the largest `cost / (time + slack)` over every stretch of the run, and at least the mean.
- **Answer.** At most 0.75 is yes, at most 1 marginal, above no.
- **Changes.** Each candidate is applied to the counts or the machine and evaluated again, and is listed only if the answer becomes yes: fewer satellites or emitters, more threads, a faster or a second GPU, a GPU at all, a lower sample rate, fewer channels, reflection or terrain propagation off, the receiver chain on the host. If none is enough alone, pairs are tried, else the text says that none was found. Obvious changes that do not help are named. The sizes are exact for the model, not for the machine.
- GPU memory is shown and never decides: `plan_memory` (§24.3) refuses.

### 34.3 Machine profile (`iqsim-machine-profile/1`)

JSON written by `sim bench --profile` and read by `dry-run`, `run` and `serve` with `--profile`: `cores`, `threads` (those the rates were measured with), `ns` (nanoseconds per unit on the processor) and `gpus[]` (`id`, `name`, `memory_bytes`, `ns`). Unknown or missing fields, other schemas, rates outside 0 to 10⁹ ns and duplicate GPUs are errors. A profile is a file of the machine and not of the scenario, so it is in no scenario, manifest or hash.

- **Rates** come from built-in scenarios run through the real pipeline, from its own stage timings divided by the survey's counts of the same blocks.
- **Defaults** are the rates of the development machine (i7-9700KF, RTX 3060) to two digits. Without a profile the text calls itself an estimate for an unmeasured machine.
- `[[devices]] path_rate` still places streams (§24.2). The estimate does not read it.

### 34.4 Accuracy

60 cases on one machine with a measured profile (4, 8, 13 and 32 satellites, terrain, reflection, the reference scenario, an IQ file; the CPU and two GPUs; 1, 4 and 8 threads): predicted over measured time 0.80 to 1.21. No run slower than real time was called yes. The target is 25 %. Not modelled: other load on the machine, clock changes under heat, two GPUs behind one PCIe root unless the scenario declares it, and memory bandwidth shared by the workers beyond what the profile's thread count shows.
