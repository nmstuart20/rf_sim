# Progress log

Append one entry per prompt. Newest at the bottom. Each entry covers what was built, deviations from the design and why, new dependencies, and open questions.

---

## Prompt 0: Repository bootstrap (2026-11-08)

**Built**

- Cargo workspace `iqsim` (edition 2024, resolver 3). Toolchain pinned to Rust 1.99.1 in `rust-toolchain.toml`. `overflow-checks = true` in dev and release.
- 19 crates under `crates/`, each with a crate-level doc giving its responsibility and allowed dependencies. They hold no simulation logic yet. `iqsim-cli` builds the `sim` binary: `--version` and `--help` work, and every subcommand exits 2 as not yet implemented.
- Internal dependency DAG declared in the manifests now, so it is fixed from day one. See `docs/contracts.md` §9.
- `#![forbid(unsafe_code)]` in every crate except `iqsim-render-cuda` and `iqsim-hil`, which use `#![deny(unsafe_code)]` until their FFI modules exist.
- Invariants enforced by tooling:
  - `clippy.toml` denies the std f32/f64 transcendentals and `mul_add` (use libm, no FMA), and `HashMap`/`HashSet` (deterministic iteration).
  - Workspace lints warn on `missing_docs`. CI turns warnings into errors.
- xtask (std only):
  - `ci`: fmt check, clippy `-D warnings`, tests, rustdoc `-D warnings`, deps check.
  - `bless`: runs tests with `IQSIM_BLESS=1`; extra arguments go to cargo test.
  - `gpu-test`: placeholder.
  - `deps`: forbids control → runtime/hil and runtime → control/hil, and allows only cli to depend on cuda/hil.
- `iqsim-testkit::assert_golden(name, bytes)`: compares SHA-256 against `tests/golden/<name>.sha256`. Mismatch, missing and malformed files fail with a clear message and the bless hint. `IQSIM_BLESS=1` rewrites the file. Includes a self-check golden `tests/golden/testkit/self_check.sha256`.
- `AGENTS.md`: invariants, dependency policy, commands, Definition of Done. `CLAUDE.md` only imports `@AGENTS.md`, so Claude Code and other agents read the same file.
- `docs/contracts.md`, contract version 0 (proposed): numeric rules, amplitude normalization and overflow policy, ClockMap/timestamp/LO models, the commit boundary, tap responses and state ownership, run manifest, transport and delivery guarantees, resource budgeting, and the list of decisions phase 1 must settle.

**Deviations**

- `AGENTS.md` replaces `CLAUDE.md` because several agents (Claude Code, Codex) work on this repo. `agent_prompts.md` references were updated to match.
- Added the crate `iqsim-contracts`, which the original crate list does not have. It holds the versioned protocol, handler-trait, IQ-framing and manifest types, with no I/O. Control adapters and the runtime both depend on it, so no runtime ↔ control cycle can form. This satisfies the prompt's dependency-graph requirement.
- Added the crate `iqsim-testkit` to hold the golden helper, used only as a dev-dependency.
- Added `cargo xtask deps` and included it in `ci`.
- `NUMERIC_CONTRACT_VERSION` is planned for `iqsim-core` (contracts.md §9), not `iqsim-contracts`.

**Dependencies**

- `sha2` 0.10.9 and `hex` 0.4.3, MIT/Apache-2.0, used only by iqsim-testkit. They are the de-facto standard RustCrypto SHA-256 and hex encoding, with 9 small transitive packages and no build scripts that use the network. SHA-256 is also the manifest hash, so sha2 will be reused there.

**Open questions**

- `libm` is not added yet. Prompt 1 or 2 adds it when the first control-plane math lands.
- The pinned toolchain must be present in the air-gapped RHEL 9 image (rustup offline install, or a vendored toolchain tarball). This belongs in phase 6 packaging.
- Every *proposed* value in contracts.md §10 still needs settling in phase 1.

---

## Prompt 1: Time and rate types (2026-11-08)

**Built** (all in `iqsim-core`)

- `TruthTime` and `TruthDuration` (`time.rs`): i64 picoseconds with checked add, subtract, multiply and negate. Overflow returns `TimeError::TimeOverflow`.
- `SampleRate` (`rate.rs`): reduced rational `num/den` S/s. `from_hz` and `from_ratio` reject zero and anything outside the settled bounds (den ≤ 2³², num ≤ 2⁴⁸, ≤ 1 GS/s, checked after reduction).
- `SampleIndex` and `ChannelTimebase` (`timebase.rs`): exact index → time (`ExactTime { floor, rem, rem_den }`), floor time → index (`index_at_or_before`) and a ceiling companion (`index_at_or_after`). The u128 overflow argument is in the module docs and in contracts §1.2.
- `AcqInstant` (`clock.rs`): `ps + frac·2⁻⁶⁴` ps, a signed Q64.64 value, with exact `to_q64_64`/`from_q64_64`.
- `ClockMap` trait: `instant`, `index_at_or_after`, `index_at_or_before`, `id`. `IdealClockMap` floors the exact map onto the 2⁻⁶⁴ ps grid. `ClockMapId` is SHA-256 of a versioned canonical encoding.
- A separate `TimestampClock` trait with `IdealTimestampClock`. It returns `ReportedTime`, a different type from `AcqInstant`, so a reported timestamp cannot drive geometry or phase.
- `Block` (half-open `[start, end)`), `BlockSpec` (grid aligned to multiples of the block length from index 0) and the `Blocks` iterator (`tile` clips to a span, and `iter_from` runs to the end of the u64 index space). It yields `(block number, piece)`.
- `TimeError`: one error enum for the crate's time, rate, index and block failures.
- Tests: 18 unit tests and 11 integration tests in `crates/iqsim-core/tests/timebase_props.rs`.
  - Properties (2048 cases each): exact index → time reconstruction; round trips through both inverses of the timebase and the clock map; correct bracketing by the inverse for arbitrary sub-ps instants; strict monotonicity of instants and non-decreasing time → index; overflow reported exactly when the true time does not fit in i64 (arbitrary u64 index, epoch and accepted rate); block tiling with no gaps, overlaps or empty pieces.
  - Edge cases: 61.44 MS/s (16276 + 1/24 ps period, exact every 24th sample, 1 ms = 61 440 samples, 100 days, last representable sample) and 250 MS/s (exact 4000 ps steps, negative epoch, neighbour selection, 1 ms blocks). Also the corner rates of the accepted region at 100 days.

- An independent review (Codex CLI) found no correctness bugs in the conversions. It raised four minor issues, all fixed:
  - `ExactTime` fields are now private, so callers cannot build one that panics in `to_acq_instant`.
  - `SampleRate` now orders by numeric value instead of the derived field order, which put 1/2 S/s above 1 S/s.
  - Two test oracles could panic at the slowest accepted rate (1/2³² S/s), where sample 1 is already beyond the i64 time range. They now handle that, and `slowest_rate_overflow_cases` covers it.

- Proptest policy, decided with the user: seeds stay random so runs keep finding new cases, and every `proptest-regressions/` file proptest writes is committed so a failure is never lost (AGENTS.md, Commands). The case count is 2048 by default and `PROPTEST_CASES` overrides it.

**Contracts changed** (`docs/contracts.md`, still version 0 because §10 is not fully settled)

- §10 decision 1 settled: rate bounds den ≤ 2³², num ≤ 2⁴⁸, ≤ 1 GS/s. The no-overflow proof is in §1.2.
- §10 decision 2 settled: `AcqInstant` uses a fixed 2⁻⁶⁴ ps fraction (floor). `index_to_time` also returns the exact rational remainder. The inverse map returns only an index; callers get the sub-sample offset by exact Q64.64 subtraction (§3.1).
- Tolerances: carrier phase ≤ 0.01 rad and delay ≤ 0.001 samples are settled. Time representation uses < 10⁻²⁰ rad and < 2⁻⁶⁴ ps of them, so prompt 2 owns the quantization share. Added an acquisition-instant representation error row (< 2⁻⁶⁴ ps).
- §1.1 and §3.1 now describe the representations and the `IdealClockMap` identity encoding.

**Deviations**

- The prompt asks for floor time → index. `ChannelTimebase` and `ClockMap` also provide the ceiling (`index_at_or_after`), which the contracts §3.1 trait sketch already names. A time before the epoch is an error for the floor and maps to 0 for the ceiling.
- `BlockSpec::block_len()` instead of `len()`, because clippy's `len_without_is_empty` lint applies to the name `len`.
- Block length has no upper bound yet. Prompt 2 pins it with the block polynomials (C(k,3) must fit in u64).
- `IdealTimestampClock` is the identity. Offset and drift models arrive in prompt 15.

**Dependencies**

- `sha2` (already a workspace dependency, used by testkit) is now a normal dependency of `iqsim-core`, for `ClockMapId`. Contracts §3.1 asks for a content hash, and SHA-256 is the project-wide hash. It adds no new packages to the lockfile.
- `proptest` 1.12.0, MIT/Apache-2.0, dev-dependency of `iqsim-core` only, declared with `default-features = false, features = ["std"]` to drop fork and timeout support. It is the standard property-testing crate, and writing shrinking and strategies in-house is not worth it. It adds 12 packages: bitflags, chacha20, core_detect, cpufeatures 0.3, getrandom 0.4, num-traits, r-efi, rand 0.10, rand_core 0.10, rand_xorshift, regex-syntax and unarray. None download anything at build time. It is test-only and never reaches a simulator binary. Proptest's internal RNG drives test-case generation only; simulation randomness still comes only from Philox.

**Open questions**

- `SampleRate` rejects rates above 1 GS/s. A wider-band future emitter source would need the bounds and proof revisited.

---

## Prompt 2: Fixed-point delay, carrier phase, polynomials and sin/cos (2026-11-08)

**Built** (all in `iqsim-core`, written so the CUDA backend can port it line by line)

- `wide` (public module): `U128 {hi, lo}` with wrapping add, sub, neg, `× u64` and `u64 × u64 → U128`. It is built only from `mul_hi_u64` (four 32 × 32 products), wrapping 64-bit multiply, `add_with_carry` and `sub_with_borrow`. It never uses native u128 arithmetic. Native conversions exist for host construction and tests.
- `fixed`:
  - `Delay` (Q32.32 samples in i64, range-checked, no arithmetic operators) and `Phase` (u64 cycle fraction, wrapping add/sub).
  - Ties-to-even float → integer helpers: `f64_to_i64_ties_even`, `f32_to_i64_ties_even`, `require_finite_*`.
  - Exact f64 → 128-bit fixed conversions: checked for delay, mod one cycle via the exact `x − trunc(x)` for phase.
- `poly`:
  - `BlockPoly<T>` with `DelayPoly`/`PhasePoly` aliases. Newton-form D0..D3 128-bit registers (Q32.96 for delay, 0.128 cycle for phase).
  - `jump(k)`, `eval(k)`, and `cursor(k)` → `PolyCursor::step()` (three wrapping adds).
  - Exact u64 `binomials(k)`. `MAX_BLOCK_LEN = 4 801 281`.
- `trig`:
  - `sincos(Phase) -> (f32, f32)`: 10-bit table index, 24-bit remainder, cubic sin δ / quadratic cos δ correction, every f32 op explicit.
  - `SIN_TABLE` (1024 × f32) is built at compile time by an integer-only Taylor routine in Q2.62 with explicit ties-to-even f32 rounding and quarter-wave symmetry. No float library is used.
- `offset`: `OffsetFrequency` (i64, 2⁻³² Hz) and `phase_at(AcqInstant)`. It computes the exact ⌊F·T/(2⁴⁴·5¹²)⌋ mod 2⁶⁴ with a 192-bit product, a shift, and division by 5¹² over 32-bit digits, all in u64 arithmetic.
- `NumericError` (non-finite, out of range, block length, index outside block).
- Tests: 23 new unit tests, 15 in `tests/numeric_props.rs` and 4 goldens in `tests/numeric_golden.rs`.
  - Primitives and `U128` against native u128/i128 (proptest).
  - Jump against a native reference at random k, and step against jump from random k0 (arbitrary wrapping registers).
  - Every k of full blocks: 61 440 and 250 000 samples, delay and phase, plus one block of `MAX_BLOCK_LEN` samples.
  - A phase polynomial that wraps more than 20 000 times per block.
  - A negative delay rate: strictly decreasing, crossing zero.
  - Realistic delay-quantization error, measured 1.0 LSB worst case.
  - Ties-to-even and range boundaries, and non-finite rejection on every constructor.
  - Offset phase:
    - against an independent bit-serial bignum reference
    - additivity in t (|t| up to 104 days) and in Δf
    - φ(100 days + δ) = φ(δ) exactly for whole-Hz offsets
    - closed-form values, the floor of tiny negative phases, and extreme inputs
  - sincos:
    - table correctly rounded (against f64), symmetric, and no entry near a rounding tie
    - exact quadrant points
    - a 2²⁴-point sweep of the top 24 bits with random low bits. **Max abs error: sin 5.98·10⁻⁸, cos 5.97·10⁻⁸** (target 3·10⁻⁷).
  - Goldens, each 10⁶ evaluations except the table: `core/sincos_table`, `core/sincos_1e6`, `core/block_poly_1e6` (jump and step, delay and phase) and `core/offset_phase_1e6`. All four were blessed for the first time; no existing golden changed.

**Contracts changed** (`docs/contracts.md`, still version 0: §10 decisions 8–10 remain)

- §10 decisions 3–7 settled: maximum block length and quantization bound; sincos design; subnormals preserved; offset-frequency representation; normalization (R₀ = 50 Ω RMS, S = 40), headroom limit L = 2⁶² (one guard bit), null floor and V_ref definition.
- Amplitude tolerance, decided with the user. Above the −40 dB floor the bound is 0.01 dB. Below it, the absolute bound is **10⁻⁵·V_ref**, not the proposed 10⁻³·V_ref, which would have been 100× looser just below the floor than just above it. The bound is now continuous.
- §1.1 now names where intentional wrapping lives and where it is forbidden. §1.4 pins the float → integer and integer → float rules, the subnormal policy, and CPU/CUDA compiler flags (CUDA `--fmad=false -ftz=false -prec-div=true -prec-sqrt=true`, no fast intrinsics). §1.5 and §1.6 describe the implemented sincos and offset-phase algorithms.

**Deviations**

- The headroom guard is L = 2⁶² (the contract text proposed "2⁶⁰ of slack" while also saying "about 3 guard bits", which disagree). One full guard bit is simple to state and still allows 2²² full-scale paths.
- `MAX_BLOCK_LEN` is enforced by `BlockPoly`, not by `BlockSpec`. `BlockSpec` keeps tiling arbitrary lengths (prompt 1 tests use 2⁴⁰ and 2⁶²). The render configuration must check `block_len ≤ MAX_BLOCK_LEN` when it builds work lists.
- `OffsetFrequency::phase_at` returns the exact floor. Nothing in prompt 2 consumes it yet; the LO model (prompt 15) and receiver chain will.
- Fixed a prompt 1 test-infrastructure bug. proptest's default failure persistence finds no `lib.rs` beside `tests/*.rs`, so it printed "failed to find lib.rs" and saved nothing. That silently broke the AGENTS.md rule to commit regression files. Both property files now use `FileFailurePersistence::Direct("proptest-regressions/<file>.txt")`, which I verified writes the file. AGENTS.md notes this for future integration tests.

**Dependencies**

- `iqsim-testkit` is now a dev-dependency of `iqsim-core`, for the goldens. It is an internal crate with no iqsim dependencies, so no cycle forms. There are no new external crates. `libm` is still not needed: the table builder is integer-only and nothing in this prompt computes a control-plane transcendental.

**Open questions**

- The delay polynomial's range check over a block (true delay inside Q32.32) belongs to the geometry fitter (phase 3). Evaluation cannot detect wrap-around.
- The CUDA backend must embed `SIN_TABLE` bytes exactly. The `core/sincos_table` golden pins them.

**Independent review (Codex CLI)**

- The first run, at `xhigh` reasoning, stalled after about 1.5 hours with no output for 80 minutes, and I stopped it. Before stalling it had confirmed the 128-bit primitives, the Newton jump/step identity and the offset-phase division, with all 71 core tests passing. It also raised two issues, both fixed:
  - The quantization bound was stated as "within 1.5 LSB". The exact worst case at `MAX_BLOCK_LEN` is 1.5 + 2⁻²¹ LSB, so the bound now reads < 2 LSB: 4.7·10⁻¹⁰ samples of delay and 6.9·10⁻¹⁹ rad of phase. Both are still negligible against the budgets.
  - A true delay just inside −2³¹ samples could be pushed past the range edge by quantization and wrap to nearly `i64::MAX`. I added `DELAY_RANGE_MARGIN_LSB = 2`. Contracts §1.3 now requires the geometry fitter to keep the true delay that far inside the Q32.32 range.
- A second, narrower run at `high` reasoning covered `fixed.rs` and `trig.rs`. It found no implementation bugs (ties, range checks, wrapping, signed zero, table construction, CUDA/FMA portability). It found one wrong comment: a power-of-two-scaled product *can* be subnormal (2⁻¹⁰⁷⁴·2³²). The scaling is still exact, so only the wording changed.

---

## Prompt 3: Philox and Gaussian noise (2026-11-08)

**Built** (all in `iqsim-core`, written so the CUDA backend can port it line by line)

- `philox`:
  - `philox4x32_10(ctr, key)`: Philox4x32-10 exactly as in Random123 (Salmon et al., SC'11). Passes all six philox4x32 known-answer vectors (three 7-round, three 10-round) from Random123's `tests/kat_vectors`. The vectors are checked in verbatim at `crates/iqsim-core/tests/data/random123_kat_philox4x32.txt`, with the upstream commit (`9545ff6`), the SHA-256 of the full file and the BSD-3 notice. A private round-count parameter exists only so the 7-round vectors can test the round structure.
  - `stream_key(seed, entity, stream)`: `k = mix(mix(seed ⊕ KEY_DOMAIN) ⊕ (entity << 32 | stream))`, where `mix64` is the SplitMix64 finalizer. Because `mix64` is a bijection, the key is injective in (entity, stream) for a fixed seed.
  - `PhiloxStream::block(index, sub_index)`: counter `(index_lo, index_hi, sub_lo, sub_hi)`.
  - Stream-id registry: `StreamKind` (u16 codes, append-only, 0 reserved) and `StreamId = kind << 16 | instance`, which can only be built from a registered kind. The only kind so far is `ReceiverThermalNoise` (code 1, instance = channel).
- `log`: `ln(f32) -> Result<f32, NumericError>`, the fdlibm decomposition with Taylor coefficients and a 12-bit/f32 split of ln 2. It uses integer range reduction and handles subnormals. There are no std or libm calls, and every operation is explicit. **Measured error ≤ 0.86 ulp**. On the Box-Muller range [2⁻⁶⁵, 1] the absolute error is ≤ 1.932·10⁻⁶ (asserted ≤ 2·10⁻⁶).
- `noise`: `noise(seed, entity, stream, SampleIndex) -> (f32, f32)` and `NoiseStream::sample` (the key is mixed once per stream). Box-Muller over one Philox block per sample, with **unit complex power** (`E[I²] = E[Q²] = ½`, `E|z|² = 1`):
  - The radius uniform is built exactly from 64 bits (truncated to 24 significant bits, x = 0 → 2⁻⁶⁵).
  - `r = sqrt(−ln u)`, so the maximum radius is approximately 6.71 (use 6.72 for an upper bound).
  - The angle is word 2 as a u32 phase into `sincos`. Word 3 is unused.
- Tests: 11 new unit tests, 8 property tests (`tests/noise_props.rs`), 2 statistics tests (`tests/noise_stats.rs`) and 2 goldens (`tests/noise_golden.rs`).
  - Known-answer vectors; the counter layout; the key-mix definition; the published SplitMix64 first output; registry round trip.
  - ln: the split constants (e·LN2_HI exact for every exponent), the rejected inputs, every power of two, an exhaustive sweep of 13 binades plus subnormals, ≤ 1 ulp over random positive finite f32, and monotonicity (exhaustive over [0.5, 2), random elsewhere).
  - Radius uniform: equals the exact truncated value, is monotone, and stays in (0, 1). Noise is finite and within the radius bound at random inputs. The free function matches the stream form and the raw block function.
  - Key mix: an explicit inverse of `mix64` round-trips, and unmixing a key recovers (entity, stream).
  - Statistics, with thresholds fixed in advance (6 standard errors; Anderson-Darling 1 % value 3.857). Over 10⁷ samples:
    - E|z|² = 0.999931 and E[IQ] = 1.4·10⁻⁴
    - I: variance 0.499866, skewness 1.96·10⁻³, excess kurtosis −1.3·10⁻⁴
    - Q: variance 0.500064, skewness −6.8·10⁻⁴, excess kurtosis 1.05·10⁻³
    - A²: I 1.153, Q 0.282, |z|² vs Exp(1) 0.390
  - Cross-correlation over 10⁶ samples (complex, lags −2..2, plus power correlation) for adjacent channels, entities and seeds, and for the same stream at lags 1..5. The largest |ρ| was 1.7·10⁻³ against a bound of 4.2·10⁻³.
  - Goldens `core/noise_1e6` (500 000 consecutive samples across the 2³² counter-word boundary plus 500 000 random tuples) and `core/ln_1e6`. Both are blessed for the first time; no existing golden changed.

**Contracts changed** (`docs/contracts.md`, still version 0: §10 decisions 9 and 10 remain)

- §10 decision 8 settled. §1.5 now pins the ln algorithm and error, the Philox constants and known answers, the key mix, the counter layout, the stream-id registry table and the noise transform and variance. §5's noise bullet names the registry constructor.

**Deviations**

- The prompt says counter = (sample index, sub-index). The sub-index is a full u64 in counter words 2–3, so no counter word is left reserved.
- The output is unit *complex* power (each component variance ½), not unit variance per component. A noise power P then scales by √(P·R₀) directly, matching §2's RMS convention. Box-Muller therefore uses `sqrt(−ln u)` instead of `sqrt(−2 ln u)`.
- The radius uniform takes 64 bits (two words), not 32, so the tail reaches 9.5 σ per component instead of 6.7 σ. That costs one Philox block per complex sample, with one word unused. If noise generation turns out to limit CPU real-time margin (plan, phase 5), a two-samples-per-block layout is the fallback, and it would be a contract change.
- `ln` returns `Result` at the public boundary (zero, negative and non-finite inputs are errors, §1.4). Noise uses an unchecked internal form whose input is positive by construction.
- `noise_stats` takes about 23 s in the debug test profile (10⁷ samples plus three sorts and Anderson-Darling). It is not `#[ignore]`d, because the prompt makes it part of the required tests.

**Dependencies**

- `libm` 0.2.16, MIT, **dev-dependency of `iqsim-core` only**, declared in `[workspace.dependencies]`. It provides `erfc`, `expm1` and `log` in f64 for the Anderson-Darling reference CDFs. The normal tails need an accurate erfc, which std lacks, and writing one in-house for a test oracle is not worth it. It has no dependencies. Its `build.rs` only emits cfg flags and never touches the network. It is already the project's planned control-plane math crate (AGENTS.md), so later prompts can promote it to a normal dependency without new vetting. Simulation code does not use it here.

**Open questions**

- The registry has one kind. Later prompts append theirs (SSR PRF jitter in prompt 12, the clock/GPSDO and phase-noise processes in prompt 15) and document their entity and sub-index use in the §1.5 table.
- Entity ids are raw u32 for now. The scenario resolver (phase 3+) must assign them deterministically, because the key depends on them.

**Independent review (Codex CLI, `high` reasoning)**

- It confirmed that Philox matches Random123's `philox.h` (round function, word order, key bumps) and found no correctness bugs in key mixing, ln, the radius uniform, Box-Muller or CUDA portability. It raised two minor issues, both fixed:
  - The ln absolute-error figure was rounded down: the worst case is 1.9313·10⁻⁶ at `0x1FB2E007`. The docs now say ≤ 1.932·10⁻⁶ (asserted ≤ 2·10⁻⁶).
  - The lagged cross-correlation normalized by n while summing n − 2 products, which attenuated ρ slightly. It now divides by the true product count.

---

## Prompt 4: Units, scenario schema skeleton and `sim lint` (2026-11-08)

**Built**

- `iqsim-units`: quantities parsed from strings with case-sensitive units, each with `FromStr`, serde `Deserialize` and a schemars `JsonSchema` (string with pattern, description and example). The full vocabulary is in contracts §11.
  - An exact decimal parser (`decimal.rs`, u128 mantissa and base-10 exponent) feeds every type, so there is no float round trip.
  - Exact types: `Frequency` (i64 µHz), `SampleRate` (wraps the core rational: `"61.44 MS/s"` is exactly 61 440 000/1), `Duration` (wraps `TruthDuration`, i64 ps) and `DataRate` (u64 bit/s). A value finer than the resolution is an error, not a rounding.
  - Float types: `Power` (W; dBm/dBW via `libm::exp10`), `Gain`, `Distance`, `Speed` and `Angle`. Decimal unit factors are applied exactly before one correctly rounded conversion.
  - `Angle` takes deg, °, rad and DMS in both `12°34'56.7"` and `12d34m56.7s` forms. `Latitude` and `Longitude` take numbers, decimal or DMS strings, and N/S/E/W letters.
  - `Altitude` needs an explicit reference (`MSL`, `AGL`, `ellipsoid`/`HAE`), and `FLnnn` is a standard pressure altitude.
  - `Position` is `{ lat, lon, alt }` or `{ mgrs, alt }`.
  - A bare number where a unit is required gets a message such as `frequency needs a unit: got the bare number 1090; write it as a string such as "1090 MHz" (units: Hz, kHz, MHz, GHz)`.
- **MGRS and UTM, in house** (`mgrs.rs`, `utm.rs`):
  - AA lettering, band-based selection of the 2000 km northing cycle, the Svalbard non-zones and 0–5 digit precision.
  - The UTM inverse is Karney's Krüger series to n⁶ with Newton iteration, through `libm`.
  - A position is the south-west corner of the square, and `center()` is also exposed.
- **Reference tests** (`tests/data/`, regenerated by `gen_oracle.py`):
  - 60 MGRS references decoded by GeographicLib's published GeoConvert 2.5.2 service. They are hand-picked edge cases (32V, 31X–37X, bands C and X, both sides of the equator, the antimeridian, 0–5 digit precision) plus random points, and their strings were encoded by the NGA GEOTRANS-based Python `mgrs` package.
  - 400 random UTM points inverted by PROJ 9.8.1.
  - Worst differences: **5·10⁻¹² °** against GeoConvert and **5·10⁻¹³ °** against PROJ, both at the files' print precision (under 1 µm). The asserted tolerance is 10⁻¹⁰ ° (11 µm). The UTM centre of each square also matches GeoConvert's easting and northing exactly.
- `iqsim-scenario`: strict serde types for the top level of a scenario.
  - `schema_version`, `metadata`, `epoch` (UTC, POSIX seconds + ns, in-house civil-date conversion) and `seed`.
  - `run_mode`, `library.paths` and `platforms` (position, `trajectory = { kind = "static" }`, mounts).
  - `emitters` (frequency, power, behavior and waveform library references).
  - `receivers` with channels: centre frequency, sample rate, bandwidth, and separate `clock` and `lo` placeholders (`{ model = "ideal" }`).
  - `antenna_ports` (B_out bandwidth), `sinks` (kind, resources) and `resources` (NIC/disk/USB/PCIe, optional `capacity`).
  - Every table has `deny_unknown_fields`, and names carry `toml::Spanned` source spans.
- Validation (`validate.rs`):
  - one entity namespace, with mount and channel names scoped to their platform and receiver
  - typed references, including mounts on the referenced platform
  - positive frequencies, and bandwidth ≤ complex sample rate (compared exactly)
  - at least one channel per receiver
  - diagnostics in source order, with a `note:` at a duplicate's first definition
- `Diagnostic::render` prints `file:line:col: error: message`, the source line and a caret under the span. Columns count characters.
- JSON Schema: `cargo xtask schema` runs `iqsim-scenario`'s `write_schema` example into `schema/scenario.schema.json`. xtask stays std-only. A test fails while the checked-in file is stale. The null alternatives schemars emits for `Option` are stripped (TOML has no null), and `schema_version` is pinned with `const`.
- `sim lint <FILE>`: exit 0 and `FILE: ok`, exit 1 with diagnostics and an error count on stderr (or for an unreadable file), exit 2 for usage errors.
- `examples/minimal.toml`: one static CW emitter, one receiver/channel on an MGRS-placed site, a SigMF sink and a disk resource. It lints clean (CLI test and scenario test).
- Negative fixtures in `crates/iqsim-cli/tests/lint/`: 18 files, each `minimal.toml` with one mistake and an `# expect: LINE:COL: fragment` header. The line and column were computed by the generator script, independently of the Rust code.
  - The mistakes: missing unit, bare number, wrong unit kind, unit case, unknown field, bad MGRS column, polar MGRS, altitude without reference, non-UTC epoch, dangling platform, dangling sink, wrong-kind reference, missing mount, duplicate name, bandwidth > rate, bad run mode, schema version, DMS minutes ≥ 60.
  - The test checks the first diagnostic's location and text, and the caret column.
- Cross-check, not part of CI: Python `jsonschema` (Draft 2020-12) accepts the example against the checked-in schema and rejects the 8 syntactic fixtures. The other 10 are semantic errors that only `sim lint` can catch.
- Tests: 17 unit tests and 14 integration tests in units (8 properties at 2048 cases), 6 unit tests and 8 integration tests in scenario, and 6 CLI tests.

**Contracts changed**

- New §11, "Scenario quantities and files": quantity text rules, representations, altitude references, DMS, MGRS conventions and accuracy, scenario file rules, lint checks and diagnostics format. No numeric-contract values changed, and the version stays 0.

**Deviations**

- `AltitudeRef` has a fourth reference, `PressureStd`, for flight levels. The prompt lists FL as a unit beside ellipsoid/MSL/AGL references, but FL350 is a pressure altitude, not a height above any of those, so it cannot take one. The Mode C chain (plan, "Mode C altitude") will convert it.
- Added quantity types the prompt does not list: `SampleRate` (receiver channels need one) and `DataRate` (resource capacities, contracts §8).
- MGRS positions use the square's south-west corner. GeographicLib uses the centre, so the tests compare `center()` against it.
- Polar UPS references are rejected with a clear message, not implemented.
- The scenario has a required `schema_version = 1` (plan: every interface is versioned).
- Clock and LO placeholders are per channel, following the prompt's wording. A receiver whose channels share one oscillator can be modeled when the clock models arrive (prompt 15).
- toml only reports the first syntax or type error. Semantic errors are all reported.

**Dependencies** (all declared in `[workspace.dependencies]`)

- `serde` 1.0.229 (derive), MIT/Apache-2.0: the standard serialization framework, and toml and schemars require it. Used by units and scenario.
- `toml` 1.2.1, MIT/Apache-2.0, with `default-features = false, features = ["std", "serde", "parse"]`: TOML 1.1 parser with byte spans for errors and `Spanned` values, which file:line:column diagnostics need. Writing a spec-compliant TOML parser in house is not worth it. It is used only by iqsim-scenario, plus iqsim-units as a dev-dependency.
- `schemars` 1.2.3 (derive), MIT: JSON Schema from the Rust types, which the prompt requires. Used by units and scenario.
- `serde_json` 1.0.154, MIT/Apache-2.0: already a schemars dependency. Used to write the schema and in schema transforms.
- `libm` (already vetted in prompt 3) is now a **normal** dependency of iqsim-units, for dB conversion and the UTM inverse.
- New packages built: serde, serde_core, serde_derive, toml, toml_parser, toml_datetime, serde_spanned, winnow, schemars, schemars_derive, serde_derive_internals, serde_json, zmij, itoa, memchr, dyn-clone, ref-cast, ref-cast-impl, proc-macro2, quote, syn and unicode-ident. Their licenses are MIT, Apache-2.0, Unlicense and Unicode-3.0 (unicode-ident's tables).
- Build scripts (serde, serde_core, serde_json, zmij, ref-cast, proc-macro2, quote) only emit `cargo:rustc-cfg` flags. None touch the network.
- `Cargo.lock` also lists four optional toml dependencies that are never built: indexmap, hashbrown, equivalent (`preserve_order`) and toml_writer (`display`). Cargo locks optional dependencies regardless of features, so `cargo vendor` will include their sources.

**Open questions**

- §10 decision 10 (error-budget sampling and refinement) is due before phase 3, and decision 9 (event-time grid for C) before phase 4–5. Neither is in prompt 4's scope, so the numeric contract stays at version 0 at the end of phase 1.
- Library resolution: `library.paths` and the `LibraryRef` names (antennas, behaviors, waveforms) are parsed but not resolved. `sim lint`'s "references" and "unattached antennas" checks for library items wait for the library prompt.
- UPS (polar MGRS) support, if a scenario ever needs it.
- Resource headroom allowances (contracts §8) have no scenario field yet. The dry-run prompt should add one.
- Seeds are limited to 2⁶³−1 by TOML's signed integers.

**Independent review (Codex CLI, `high` reasoning, read-only)**

- It confirmed the column sets, the even-zone row offset, digit scaling, the Krüger coefficients, the Newton iteration, longitude normalization, the integer conversions and sample-rate reduction, epoch conversion, typed references, the bandwidth comparison and character columns. It found no prohibited transcendentals, HashMap/HashSet, FMA, unsafe or nondeterminism.
- **Two MGRS bugs, both fixed, with regression tests:**
  - Band validity depended on digit precision. `31NEJ0000090000` was rejected while `31NEJ` was accepted. The band test now uses the 100 km block, as GeographicLib does.
  - `31MEA0000000000` was accepted at a southern northing of 10 000 km, a block that lies north of the equator. Southern blocks must now end at or before the false northing.
- **Five minor issues, all fixed:**
  - `SampleRate` displayed `5/2 S/s`, which does not parse. It now prints exact decimals.
  - A flight level displayed as `10668 m FL`. It now prints `FLnnn`.
  - The DMS sum overflowed on `1d0m1e-100s`, and a 38-digit length in ft overflowed the exact product. Both now fall back to f64 arithmetic instead of reporting a false "too large" error.
  - The schema accepted `mgrs` together with only `lat`. Each `oneOf` branch now excludes the other form, and Python `jsonschema` confirms the rejection.
- Added a property test: every decimal-denominator rate's `Display` parses back to the same rate.

---

## Prompt 5: Work list and CPU render backend (2026-11-08)

**Built**

- `iqsim-core`:
  - `amplitude`: R₀ = 50 Ω RMS (`rms_volts`), `TargetScale` (V_fs → the f32 factor `lsb_per_volt = f32(2⁴⁰/V_fs)`, which defines the scale), `Headroom` (Σ ceil(peak LSB) ≤ 2⁶², error otherwise), `FULL_SCALE_PATHS = 2²²` and `LOSSLESS_CULL_LSB = ¼`.
  - `response`: `TapKind`, `ResponseSpec` (integer f_p, f_s, A, τ_g), `TapResponse` (Gaussian-transition linear-phase lowpass: |H|, phase, H(f), truncated closed-form h(t), support) and `TapResponseId` (SHA-256 of kind, definition, rate and centre).
- `iqsim-worklist`: `#[repr(C)]`, padding-free types with sizes pinned by a test.
  - `PolyRegisters`, `AmplitudePoly`, `PathSegment`, `EmissionRef`, `CwEmission`, `PulseTrain`, `Pulse`, `EdgeTableHeader` and `TargetDesc`.
  - `EdgeTableArena` and `BlockWorkList`, with `validate()` (every index, code, length, coordinate bound, pulse order, and the plateau shared by a pulse's two tables) and `content_hash()`.
- `iqsim-waveform::edge`: deterministic band-limited edge tables for linear ramps or steps through any tap response at any offset, with adaptive resolution and a measured interpolation-error bound. Keyed by `EdgeTableKey`.
- `iqsim-render`: the `Backend` trait and `CpuBackend` (`std::thread::scope`, contiguous chunks or a fixed chunk length dealt round-robin). The jump-then-step kernel uses a fixed f32 operation order, ties-even conversion and checked i64 adds. `edge_value` is the table lookup.
- `iqsim-geo`: `Ecef` and `SPEED_OF_LIGHT_M_S` (minimal).
- `iqsim-runtime::static_scene`: the temporary static-geometry builder. Friis with isotropic antennas, τ = R/c, the exact `phase_at` block-start phase plus −f_c·τ, the waveform coordinate from `ClockMap` instants, the CW response fold, culling, the peak-overlap sweep for pulse trains and the headroom proof. It builds one work list per target, so antenna-port and virtual-receiver lists are always separate.
- Tests (including review regressions): 22 new unit tests (core 9, worklist 5, waveform 5, render 1, geo 1, runtime 1) and 11 integration tests in `crates/iqsim-runtime/tests/static_render.rs` (16 MS/s channel at 1090 MHz, H_rx 6/7.5 MHz 80 dB τ_g = 1 µs, B_out 7/8 MHz 60 dB τ_g = 0, 30 km link). Measured:
  - **Pulse TOA** (energy centroid, group delay removed, six fractional offsets, both taps): worst 2.5·10⁻⁶ samples (bound 10⁻³).
  - **Pulse shape against an independent Simpson quadrature** (no tables, no truncation): 3.4·10⁻⁶·V at +3 MHz and 4.3·10⁻⁶·V for a 1030 MHz pulse 60 MHz out of band (bound 10⁻⁵·V). The 1030 MHz residue at −59 dB is the pulse's real spectral splatter inside H_rx, not an alias.
  - **CW level** within 1.1·10⁻⁷ relative of independent Friis·|H(f)| at five offsets (passband and transition) on both taps. Frequency is within 1 Hz, and phase (−f_c·τ − f·τ_g) within 10⁻⁴ rad.
  - **Out of band:** 1030 MHz and 1099 MHz CW are culled. With culling off, the would-be images at −4 and −7 MHz are ≤ 10⁻⁴ of the unfiltered level.
  - **Lossless culling:** identical output with and without culling a 0.03 LSB path.
  - **Determinism:** identical across 1, 2 and 8 threads and chunk lengths 777 and 1, for two blocks and both taps, with a pulse train straddling the block boundary. New golden `render/static_scene`, blessed for the first time. No existing golden changed.
  - **Headroom:** a 10⁻²⁰ V full scale is rejected. A hand-made list that bypasses the proof fails with `Overflow` (checked add) or `Contribution` (above i64), and never wraps.
  - **Tap isolation (basic):** the antenna-port work-list hash and output are unchanged across two different virtual-receiver responses and full scales. The virtual output does change.
- Docs: contracts §2 (scale factor, peak overlap, culling), new §5.1 (response family), §5.2 (work-list layout and kernel) and §5.3 (edge tables, keys, cache preparation), and §9. AGENTS.md has invariants for normalization/headroom and band-limiting before sampling.

**Deviations**

- **Response family.** A Gaussian-transition lowpass (sinc × Gaussian impulse response) instead of an unspecified filter. "Stopband attenuation A" means ≥ A dB at and beyond f_s, decreasing monotonically, not a flat floor. A raised cosine was rejected because its 1/t³ tails need ~25× longer edge tables for the same accuracy. A measured or arbitrary H (FIR taps, a receiver profile's own curve) would be a new response kind with its own identity tag.
- `fs ≤ F_s/2` is required, so the anti-alias condition holds before folding. The scenario's single `bandwidth` field is not mapped to (f_p, f_s, A, τ_g) yet. That happens when the scenario is wired to the renderer (prompt 6).
- **Edge shapes:** linear ramp (and step) only. Other shapes become new `EdgeShape` variants and keys.
- **Interpolation error** is measured at every cell midpoint against a 2× table, not proven between points (stated in contracts §5.3).
- **The delay polynomial** is in the work list for truth and diagnostics. The kernel reads time only from the waveform coordinate, and phase from the phase polynomial.
- **Placement:** the response and amplitude code went into `iqsim-core` (waveform, receiver and the builder all need it, and core is their only common dependency), and `libm` became a normal dependency of core for that control-plane math. The edge-table arena lives in `iqsim-worklist` and the builder in `iqsim-waveform`; the runtime copies tables into the arena. The static builder lives in `iqsim-runtime`. No dependency edges were added.
- **The static builder** ignores Earth rotation (no Sagnac) and light-time iteration, and accepts only clock maps that are linear over a block (midpoint residual ≤ 10⁻⁶ sample). Phase 3 replaces it.
- **Pulse offsets** convert from ps to Q32.32 target samples by floor, with the whole-sample quotient split from the remainder so no intermediate overflows. The result is within 2⁻³² samples.
- **Work-list validation** accepts only linear, non-decreasing waveform coordinates for now (contracts §5.2). Phase 3 must add an extremum check for cubic coordinates.
- The static builder rejects links with |f_c·τ| > 2⁴⁰ cycles, where f64 can no longer resolve the propagation phase to 7.7·10⁻⁴ rad. The phase 3 fitter needs a modular propagation phase for longer links.
- A CW emission is always on. Keyed CW must be rendered as pulse edges so that it stays band-limited.

**Dependencies**

- No new external crates. `libm` (vetted in prompt 3) is now a normal dependency of `iqsim-core` and `iqsim-waveform`. `sha2` (already used by core) is a normal dependency of `iqsim-worklist` for `content_hash`. `iqsim-testkit` and `libm` are dev-dependencies of `iqsim-runtime`.

**Open questions**

- With the exact `OffsetFrequency::from_uhz`, the residual frequency rounding (≤ ½ · 2⁻³² Hz) still gives up to ~6 mrad of phase over 100 days for offsets not representable exactly. It is within the 0.01 rad budget, but the phase 3 fitter should count it.
- The edge-table cache has no eviction yet. The runtime (phase 5) should drop tables whose keys no block after C references.
- The CPU kernel filters active pulses per chunk with a linear scan. That is fine for Mode A/C. Dense pulse trains may want a binary search (phase 7 performance work).
- Noise shaping by a "digital equivalent of H_rx" (prompt 6) can sample `TapResponse::response` directly.

**Independent review (Codex CLI, `high` reasoning, read-only, about 25 minutes)**

- It confirmed no padding, prohibited-transcendental, HashMap or FMA issues, and the 8 integration tests passed. It found eight issues, all fixed, each with a regression test:
  - **P1, edge-table plateau.** At 1 MS/s with a 512 MHz offset, one Gauss–Legendre rule per 15.6 ns cell undersampled the carrier, and the base-grid plateau came out 0.355 instead of ≈ 0. Refinement then copied that value into every table. Fixed with panels of at most half a cycle of |f_off| + 2f_c, the analytic H(f_off) as the shared plateau, and a quadrature convergence check against it (`EdgeError::Quadrature`).
  - **P1, pulse extent.** A rise that outlasts the fall table (rise 10 µs, fall start 1 µs, fall 0) left a non-zero tail after the extent the kernel and builder assumed, so small chunks dropped it. The extent is now the later of both table ends (`pulse_extent`), and a test renders the pulse with chunk lengths 1, 7, 64, 777 and the whole block.
  - **µHz → f64 → `OffsetFrequency`** drifted 0.0375 rad over 100 days at 7 MHz + 1 µHz. Added the exact integer `OffsetFrequency::from_uhz`.
  - **σ solve** ignored the far Gaussian tail: f_p = 1 Hz, f_s = 1 kHz, A = 20 dB gave |H(f_p)| = 0.80 instead of ≥ 0.9. It now solves against the full droop expression.
  - **`ps_to_coord`** needed 134-bit intermediates for in-range values and could panic on `abs(i64::MIN)`. The quotient and remainder are now split before the shift.
  - **Headroom** allowed `a·lsb_per_volt` to overflow f32 when a tiny pulse amplitude hid a strong path. The envelope bound is now taken as at least 1, and |pulse amplitude| is capped at 10⁶.
  - **Validation** checked only endpoints, so a curved coordinate could wrap in the middle. Coordinates must now be linear and non-decreasing until phase 3.
  - **Propagation phase** −f_c·τ in f64 loses the fractional cycle at absurd ranges (2.1 rad at 10¹⁵ m). Such links are now rejected (|f_c·τ| ≤ 2⁴⁰ cycles).
- It also noted that the determinism test's non-zero check could be met by the CW paths alone, and that both out-of-band CW tones quantized to zero even with culling off. The test now asserts that pulse trains are present in both blocks. A new case renders an 8.3 MHz tone through B_out whose −7.7 MHz image is non-zero: measured 3.8·10⁻⁷ of the unfiltered level, against a 60 dB (10⁻³) stopband.
- No golden hash changed.

---

## Prompt 6: Receiver chain, SigMF output and first validation checks (2026-11-08)

**Built**

- `iqsim-receiver` (contracts §5.4, §5.5):
  - `chain`: `ChainConfig` with one `Option` per stage, and `ReceiverChannelState`, the single owner of a channel's state. Stages in order: accumulator → volts; front-end gain (its noise figure sets the noise level); kTBF noise, a correlation of counter-indexed Philox noise with the sampled H_rx scaled to N₀ = k·T₀·F·g²; LO offset at each sample's acquisition instant with the exact modular phase (phase noise is a stub); IQ imbalance and DC; decimation (sampled §5.1 lowpass, carried history); AGC (off by default); ADC quantization and clipping, left-justified in sc16. All f32, every operation separate.
  - Blocks must arrive in order with contiguous indices; anything else is an error that leaves the state unchanged. Output is identical for any block split, down to 1-sample blocks with every stage on.
  - `port`: `PortConverter`, integer-only antenna-port conversion (sc16 `round_ties_even(acc/2²⁵)`, clipping is an error; cf32 `f32(acc)·2⁻⁴⁰`).
- `iqsim-io` (written by Codex CLI to my spec, then reviewed): `sigmf::SigmfWriter` (ci16_le and cf32_le) over a generic `CheckedSampleSink<W: Write>` that checks every write, counts samples and hashes the exact bytes. It never overwrites, and it writes `.sigmf-meta` only on a successful `finish` (flush, `sync_all`, length check). The meta holds only SigMF core fields. Also `read_recording`, `decode_ci16`/`decode_cf32`, and `utc::format_datetime` (integer, picosecond, proleptic Gregorian).
- `iqsim-contracts::manifest`: `RunManifest` (schema version 1), `BuildIdentity`, `ScenarioRecord`, `AssetKind`/`AssetRecord`/`AssetRegistry` (register with conflict detection, verify through a caller-supplied reader, no I/O), `OutputRecord`, `TruthRecord`, `EventLogRecord` (unused until prompt 16), and canonical JSON. `deterministic_sha256` excludes `backend` and `nondeterministic`.
- `iqsim-core::NUMERIC_CONTRACT_VERSION = 0`. `iqsim-geo`: `Ecef::from_geodetic` (WGS84, libm).
- `iqsim-scenario`: `[render]` (duration, block), `response` details for H_rx/B_out, the receiver-chain stages, `fixed_offset` clock and LO models, ADC and antenna-port full scales, and sink `format`. New lint checks for these. Schema regenerated.
- `iqsim-runtime`:
  - `plan`: `resolve` → `ResolvedScenario` (every default filled in, serializable, hashed into the manifest) → `RunPlan`. Receiver entity ids come from a hash of the name.
  - `offline`: `run_offline` (static work list → CPU render → chain or port → SigMF; truth record; manifest) and `replay`. `build.rs` records the rustc release, target, profile and a fingerprint of the workspace sources.
- `sim run --offline <FILE> --out <DIR> [--threads N]` and `sim replay <MANIFEST> [--threads N]`. Run directory: `consumer/<sink>/<stream>.sigmf-*`, `run/manifest.json`, `run/truth.json`.
- `examples/minimal.toml` now renders 10 ms: the CW beacon, a channel with a 30 dB / 5 dB NF front end and a −30 dBm ADC, and a new antenna port. `sim run` then `sim replay` succeeds.
- Tests: 8 chain tests and 2 port unit tests, 2 manifest unit tests, 1 geo test, 11 + 8 io tests (Codex), 9 validation tests in `crates/iqsim-runtime/tests/validation.rs`, and updated CLI and lint tests. Measured:
  - **Delay:** pulse TOA through gain and the 16-bit ADC, worst 7.6·10⁻⁵ samples (bound 10⁻³).
  - **Power and in-band level:** six CW tones from DC to the transition band on both taps against Friis·|H(f)|²: worst 0.0004 dB (bound 0.1 dB).
  - **Noise floor:** total power −0.037 dB against k·T₀·F·G·∫|H_rx|²df (B_n = 13.70 MHz), Welch passband PSD −0.036 dB (bound 0.2 dB).
  - **Out of band:** a 1030 MHz, 60 dBm emitter into the 1090 MHz, 16 MS/s channel leaves nothing at the +4 MHz fold on either tap (the path is culled), and a 1091 MHz reference keeps its level within 0.1 dB.
  - **Tap isolation:** H_rx stopband, gain, NF, noise off, seed, clock offset, LO offset, ADC bits, IQ, decimation and AGC each change the virtual-receiver hash and never the antenna-port hash. The port's own full scale and group delay do change it.
  - **Golden:** `runtime/minimal_rx_ch0`, `runtime/minimal_port` and `runtime/minimal_truth`, plus `io/sigmf_data` and `io/sigmf_meta` (Codex). All are new; no existing golden changed. The test also checks that the manifest hashes match the files and that consumer metadata mentions no truth.
  - **Truth mapping:** with decimation by 2 and a 13 ns clock offset, truth gives 8 000 output samples at 8 MS/s, the decimation delay, and the shifted acquisition instant and reported label. The antenna port keeps its own mapping.
  - **Replay:** identical across 4 and 1 threads. Rejected: an edited or removed scenario, a different numeric contract version, lockfile or source fingerprint, a tampered resolved scenario (with and without a matching rehash), a changed or missing asset, an event log, unknown manifest fields, and different output or truth hashes.

**Contracts changed** (`docs/contracts.md`, still version 0)

- New §5.4 (receiver chain, state ownership, handoff) and §5.5 (antenna-port output). §2 output conversion settled. §1.5 entity ids. §6 implemented fields, replay order, run directory, and the canonical JSON decision ("iqsim canonical JSON v1", RFC 8785 except float formatting; prompt 9/10 had been the proposed decision point). §7 SigMF fields. §9 placements. §10 power, noise and out-of-band checks marked tested. §11 new scenario fields and what `sim run` supports.

**Deviations**

- **Bandwidth rule.** Prompt 4 allowed bandwidth = sample rate. A response needs a transition band, so lint now requires bandwidth < stopband ≤ rate (stopband defaults to the rate). Two prompt 4 tests were updated to the new rule; the negative fixtures still pass unchanged.
- **Scope of `sim run`.** Library items are not resolved yet, so emitters must use the built-in `cw` / `always_on`. MSL and AGL heights are treated as ellipsoidal (no geoid or terrain), flight levels are rejected, mounts are ignored (isotropic antennas at the platform origin), and only SigMF sinks are written. Each is a resolution error, not a silent default.
- **Clock and LO configuration.** The prompt asks to vary the clock configuration in the tap-isolation test, but perturbed clock maps belong to prompt 15. I added the smallest real models: `fixed_offset` clock (an ideal map with a later epoch) and `fixed_offset` LO (constant frequency error).
- **Noise needs no carried state.** The design lists filter history among the stateful processes. Noise shaping is instead a correlation over counter-indexed white noise, so each block recomputes its L − 1 sample lookahead. That is deterministic and split-invariant without state. Decimation and AGC do carry state.
- **Decimation** starts from zero history, so its first (L − 1)/2 outputs are a start-up transient, and it adds (L − 1)/2 input samples of delay. Truth reports that delay; consumer metadata does not.
- **The manifest records no git commit.** Instead, a source fingerprint over every crate's `Cargo.toml`, `build.rs` and `src/` (plus the root manifest and toolchain file) covers uncommitted edits too, without git at build time.
- **Effective full scale.** The antenna port's sc16 code 32768 is 2⁴⁰ accumulator LSB, which is `2⁴⁰/lsb_per_volt`, within 2⁻²⁴ relative of the declared V_fs, because the f32 factor defines the scale (§2). The truth record reports it.
- **`sim replay` checks only.** It re-renders into hashing sinks and writes nothing.
- **Out of band.** In this pipeline the 1030 MHz CW is culled (|H| ≈ 0), so the alias check is trivially met. The non-culled image level was measured in prompt 5 (render level).
- `serde_json` now has `float_roundtrip` enabled workspace-wide. Without it a manifest's resolved scenario re-hashed differently after a write/read round trip; replay caught this on the first run.
- `examples/minimal.toml`: the beacon moved from 15 m to 3 km from the site, so the example is a realistic link that stays inside the antenna port's full scale.

**Independent review (Codex CLI, `high` reasoning, read-only)**

- Codex also wrote `iqsim-io` to a spec I gave it (workspace-write, limited to that crate). I reviewed it before wiring it in and changed nothing.
- The review found four issues. All are fixed, each with a test:
  - **P1, build identity.** A code change with the same version and lockfile kept the same identity, so replay would render with different code. Added `source_sha256` (above), and a replay test for it.
  - **P1, truth time mapping.** Truth reported render-rate counts and delays without saying which index space they were in, ignored decimation, and did not change with a clock offset. Truth now has a per-stream mapping (rates, counts, index factor, decimation delay, first-sample acquisition instant and reported label, effective full scale). `delay_samples` was renamed to `delay_render_samples`. The `runtime/minimal_truth` golden was re-blessed for this; it is new in this prompt, and both sample goldens are unchanged.
  - **P2, port scale.** Conversion assumed the declared V_fs/2⁴⁰ while the f32 factor defines the scale, so a value just below full scale could report a false clip. Defined and documented the effective full scale (`TargetScale::full_scale_effective_volts`).
  - **P2, ADC overdrive.** A finite but huge value (`dc_i = 1e35`) overflowed the f32 ADC multiply and failed the run instead of clipping. The input is now checked for finiteness first, and ±∞ after scaling clamps to a clip. My own pass had already fixed the related i64-range case (`i64::MAX` input).

**Dependencies**

- No new external crates. `sha2` is also a build-dependency of `iqsim-runtime`, for the source fingerprint. `serde_json` gains the `float_roundtrip` feature, which adds no packages. Workspace dependencies added to more crates: contracts (serde, serde_json, sha2, hex), io (sha2, hex, serde_json), receiver (libm; dev libm), geo (libm), and runtime (libm, serde, serde_json, sha2, hex). No internal dependency edges were added; `cargo xtask deps` passes.
- `iqsim-runtime/build.rs` only runs the configured `rustc -vV` and reads `TARGET`/`PROFILE`. It never touches the network.

**Open questions**

- The truth record is per link (geometry and level), not per emission. Parquet truth and consumer-knowledge exports arrive with the exports prompt.
- Consumer metadata should label the decimation group delay and start-up transient once the receiver-profile prompt pins how a consumer learns about them. Truth already records the delay.
- AGC is a simple multiplicative loop. A receiver-profile AGC (attack/decay in time constants, dB-domain) may replace it.
- `ResolvedScenario` is the first canonical "resolved scenario". Library and IQ-file prompts must add their items to it and register assets so replay covers them.

---

## Prompt 6a: IQ-file emitters and CPU resampling (2026-11-09)

**Built**

- **Signal model and resampler (contracts §5.6).** A sampled source is reconstructed by φ, a zero-phase member of the §5.1 family (new tap kind `SourceReconstruction`, code 3). Each target sees `z = x ∗ K`, where `K = φ ∗ h` shifted to the carrier offset (spectrum Φ(f)·H(f + Δf), including H's group delay). The carrier phase polynomial does the frequency translation at the target rate, so a low native rate never translates its own samples.
  - **Stage 1** (`iqsim-waveform::continuous`, control plane, f64, fixed order): K comes from its frequency integral (Gauss–Legendre, convergence by doubling), is truncated to supp φ + supp h, and is evaluated on U = 2^j points per native sample. U is the smallest that keeps a 6-tap Lagrange interpolator within 2·10⁻⁶ at the highest frequency z can contain. Windows are pure functions of the grid index, so block splits agree bit for bit.
  - **Stage 2** (`iqsim-render::farrow_value`, f32): 6-tap quintic Lagrange Farrow with a fixed coefficient table and operation order, recorded for the CUDA port.
- `iqsim-worklist`: `EMISSION_CONTINUOUS`, `ContinuousEmission`, `SourceWindowHeader` and `SourceWindowArena` (a new `BlockWorkList::continuous` and `windows`). `validate()` checks native units and that every Farrow tap lies inside the window. `content_hash` covers the windows.
- `iqsim-runtime::static_scene`: `StaticWaveform::Continuous` (`ContinuousSpec`, `SharedSource`). Kernels are cached by `ResampleKey`. Per block:
  - the native coordinate is exact at k = 0 (Q64.64 instant × rational rate in i128, τ rounded once);
  - links that share a source, kernel and start share one window;
  - coordinates are rebased to the window origin;
  - the level factor applied in stage 1 (f64), the `stop` exhaustion check over the samples the run keeps, the window-size limit, lossless pre-filter culling, and the headroom bound from the window peak times the Farrow Lebesgue constant.
- `iqsim-io::iq_input` (written by Codex CLI to my spec, reviewed, unchanged): SigMF metadata validation, one streaming pass (SHA-256, per-page hashes, peak, Σ|x|², optional `core:sha512`), and an LRU page-cache reader that re-verifies each page on load.
- `iqsim-contracts`: `AssetRegistry::register_digest` / `verify_digests`, so large files are hashed and verified without loading them.
- `iqsim-scenario`: `Emitter.iq_file` (`IqFileSpec`, `EndPolicySpec`, `NormalizationSpec`, `SourceResponseSpec`) and lint rules. Schema regenerated.
- `iqsim-runtime::plan` / `offline`:
  - `resolve(scenario, base_dir)` opens the recording and records exact rate, N, start, policy, normalization factor, φ and both file hashes in the resolved scenario. CW emitters serialize as before.
  - `RunPlan::new` reopens the recording and requires the same hashes.
  - The manifest registers `<emitter>.data` and `<emitter>.meta` as `iq_input` assets. Replay verifies them by streamed digest before anything else.
  - Truth gains an `iq_file` entry per IQ-file link (CW link records are unchanged).
- `examples/iq_file.toml` with `examples/iq/chirp_2msps.sigmf-{meta,data}` (10 ms ci16 chirp + tone, regenerated and compared by a test). `sim lint`, `sim run --offline` and `sim replay` work on it, and a flipped data byte makes replay fail.
- Tests: waveform 5, render 1, worklist 1, scenario 2, Codex's io 17, and 16 in `crates/iqsim-runtime/tests/iq_file.rs` (4 of them review regressions). Measured on both taps (16 MS/s channel at 1090 MHz, 2 MS/s source at +5 MHz):
  - **Frequency and level:** four tones from −0.65 to +0.7 MHz: level within 3.5·10⁻⁷ dB of Friis·|Φ|·|H| (bound 0.1 dB), frequency within 3·10⁻¹⁰ Hz (bound 1 Hz).
  - **No native-rate images:** every 2 MHz image inside the band ≤ 1.6·10⁻⁸ of the tone (bound 10⁻⁴).
  - **Fractional delay:** a chirp at two start offsets against an independent direct sum whose kernel is a time-domain Simpson convolution of the test's own sinc·Gaussian responses: ≤ 2.2·10⁻⁷ of peak (bound 2·10⁻⁵), envelope delay ≤ 7.8·10⁻⁷ samples (bound 10⁻³).
  - **Out of band:** a 1030 MHz IQ emitter is culled, and is exactly zero with culling off. A straddling source at +8 MHz: the 7.3 MHz component matches |H| within 5·10⁻⁷ dB, and the would-be −7.3 MHz alias is ≤ 2·10⁻¹⁷ (rx) and 5·10⁻¹⁵ (port) of the unfiltered level.
  - **Port power through SigMF**, ci16 and cf32, `full_scale` and `rms`: within 10⁻⁴ dB of the link budget.
  - **Determinism:** identical across 1/2/8 threads and chunk lengths 1 and 777; blocks of 16 000, 4000 and 1777 samples are bit-identical sample for sample (the test allows 10⁻⁶); `loop` repeats bit for bit every period; `zero_pad` is exactly empty after the tail; `stop` fails the block (and the run) that outlasts the file.
  - **Replay and inputs:** a changed IQ byte, a changed meta file and a missing data file are rejected before rendering. Truncated, `ci16_be`, NaN, mismatched-rate and missing recordings are rejected at resolution.
  - **Golden:** new `runtime/iq_file_rx_ch0`, `runtime/iq_file_port`, `runtime/iq_file_truth`, blessed for the first time. No existing golden changed.

**Decisions and deviations**

- **End policy `stop`** is strict, decided with the user: the recording must cover the run, and a block whose retarded coordinate passes the last sample fails. `zero_pad` is silence afterwards, and `loop` repeats with the last sample followed directly by the first. Before `start`, every policy is silent. Offline runs render the last block whole, but the check covers only the samples the run keeps.
- **Stage 1 runs on the control plane in f64**, not f32 on the render path. Only the Farrow interpolation is a render kernel. Stage 1 computes at U·F_n, which is wasteful when the native rate far exceeds the target band; a decimating stage 1 is phase 7 performance work.
- **"Filter history"** is recomputed: every window reads its own halo from the immutable source, instead of a carried state handed off between blocks. This is deterministic and split-invariant by construction, like the receiver noise in prompt 6.
- **Level normalization** is explicit and required: `full_scale` or `rms` (Σ|x|²/N over the whole file in f64, file order). The factor is applied in stage 1 in f64, not in the f32 amplitude. The headroom bound uses the actual window peak, not a declared crest factor.
- **Native rate** comes from `core:sample_rate` via its shortest round-trip decimal, parsed exactly. A scenario `sample_rate` is an assertion, not an override.
- **φ's tap kind:** φ is not a tap, but `TapKind` gained a third code so the response machinery and identity hashing could be reused unchanged.
- **Recordings are read three times** at run start (resolution, plan and, on replay, verification). This is simple and correct. Passing the opened input through is a later optimization.

**Independent review (Codex CLI, `high` reasoning, read-only, about 20 minutes)**

- Codex also wrote `iqsim-io::iq_input` to my spec (workspace-write, limited to that crate). I reviewed it before wiring it in and changed nothing.
- The review reproduced five issues with scratch programs. All are fixed, each with a regression test. No golden changed.
  - **P1, RMS silence.** A 10⁻³⁰ recording with an RMS factor of 10³⁰ was culled: the window peak was computed from f32 squares, which underflowed, and the factor sat in the f32 amplitude. The factor is now applied in stage 1 (f64), and the window peak is computed in f64 and rounded up to an f32 bound.
  - **P1, wrapping coordinate.** `validate()` checked wrapped endpoints only, so a huge linear slope could wrap mod 2¹²⁸ back into the window and then index outside it in the Farrow kernel (a panic). It now requires `D0 + (len − 1)·D1` to fit in i128. This also closes the same gap for pulse coordinates.
  - **P2, end policy missing from window grouping.** Two links on one source with `zero_pad` and `loop` shared the first link's policy. The grouping key now includes the timeline (length, policy) and the level factor.
  - **P2, window size checked too late.** An oversized window (e.g. a 16 MS/s source in 4.8 M-sample blocks, 77 M points) was allocated and filtered before the 2²⁶ limit rejected it. It is now `WindowTooLong` before any allocation.
  - **P2, `stop` and a final partial block.** The check covered the discarded tail of the last block, so a 1 ms run in 20 ms blocks rejected a 10 ms recording. `StaticSceneBuilder::with_sample_limit`, set by the offline runner, limits the check to the kept samples.

**Dependencies**

- No new external crates. `sha2::Sha512` (already vendored) is used by `iqsim-io` for `core:sha512`. No internal dependency edges were added: the runtime adapts the io reader to the waveform trait. `cargo xtask deps` passes.

**Open questions**

- Multipath (phase 8) will put several paths on one window. Grouping by (source, kernel, start) already supports it, but the window then covers the union of their delays.
- Moving geometry (phase 3) makes the coordinate cubic. `validate()` must then bound the coordinate's interior (as for pulses), and the window must cover the extremum.
- For live or generated continuous sources, stage-1 lookahead (supp K + 3 cells) must enter the commit boundary's filter lookahead (§4).
- A recording whose content reaches native Nyquist is attenuated by φ's transition (0.8–1.0 × rate by default). That is the model, not an error, but users replaying full-band captures may want a wider φ.

---

## Prompt 7: Frames, geodesy and altitude (2026-11-09)

**Built** (`iqsim-geo`, all f64 through `libm`, fixed operation order; contracts §12)

- `vec`: `Vec3` and `Mat3`. `geodetic`: `Ecef` (moved here, forward bits unchanged), `Geodetic`, and the inverse by Bowring's iteration (stop at |Δφ| ≤ 10⁻¹⁵ rad, cap 8, domain |r| ≥ 1000 km, explicit polar axis, λ in (−180°, 180°], |r| ≤ 10¹² m).
- `eci`: the pseudo-inertial ECI frame (= ECEF at the epoch, WGS84 ω_E) and `earth_rotation_angle`, reduced mod 2π in i128 from the `AcqInstant`, then an exact 64-bit turn fraction times a double-double 2π (≤ 0.5 ulp + 3.5·10⁻¹⁹ rad at any time in the truth-time range); position, free-vector and velocity transforms.
- `quat`: Hamilton `Quat`, `q_a_b` naming (frame b → frame a, `v_a = q ⊗ v_b ⊗ q*`, both readings documented), `*` composition, axis-angle, aerospace 3-2-1 Euler both ways, matrix both ways (Shepperd). `ned`: `LocalNed` (geodetic down). `frames`: `PlatformPose` (body from `q_ned_body`) and `Mount` (antenna frame and lever arm).
- `geoid`: GeographicLib PGM grids (strict header and size checks), bilinear interpolation in GeographicLib's order with longitude wrap and pole rows; `Geoid::{Zero, Grid}`.
- `atmosphere`: ISA layers −5…51 km geopotential, both directions in closed form, geometric ↔ geopotential, and the local pressure offset as a pressure scale factor. `altitude`: `AltitudeModel`, ellipsoid → MSL → pressure altitude → Gillham, and the inverse for flight levels.
- `gillham` (written by Codex CLI to my spec, in a separate git worktree, then reviewed; unchanged): Gray-coded 500 ft bands plus the 5-state C code, encode/decode, named bits, wire order, squawk octal, rounding to the nearest 100 ft with ties up.
- `iqsim-units`: `Pressure` (Pa, hPa, mbar, inHg). `iqsim-scenario`: `[world] geoid = { path }` and `pressure_offset`, with lint rules; schema regenerated.
- `iqsim-runtime`: resolution reads the grid once and records `world` (geoid model, file SHA-256, length, header values; pressure offset) in the resolved scenario (`RESOLVER_VERSION` 2). MSL heights add N; `FLnnn` positions resolve through the inverse chain; AGL is unchanged. The manifest (schema 2) gains `warnings`, with the explicit zero-geoid warning, and registers a configured grid as asset `geoid` (`geoid_grid`, `geographiclib-pgm`, header metadata hash). Replay checks the warnings, and that the asset list is exactly what the re-resolved scenario registers. `sim run` prints warnings to stderr.
- Tests: geo 24 unit + 19 integration (geodesy 7, geoid 4, Gillham 8), units 1, scenario 1, runtime 3 (`tests/world.rs`), and one updated validation case. Measured:
  - **Forward** geodetic → ECEF against PROJ 9.8.1 and a 60-digit mpmath reference at 544 points (poles, ±180°, equator, −11 km to 3.844·10⁸ m, random): worst **7.9·10⁻⁸ m**.
  - **Inverse** against mpmath at 764 points (including random directions from 6340 km to 43 000 km and points within 1 mm of the polar axis): lat 7.2·10⁻⁸ m, lon 1.4·10⁻⁷ m, h 6.0·10⁻⁸ m as arc lengths, **at most 3 Bowring steps**. Bound 10⁻⁶ m per dimension (contracts §12.2).
  - Round-trip properties (2048 cases each) both ways, from r = 1000 km to 4·10⁸ m.
  - **Earth rotation angle** at 212 instants (both ends of the i64 ps range, random u64 fractions) within 1 ulp of mpmath.
  - NED, body and antenna axes against hand-computed cases; quaternion identities (ij = k, composition order, matrix and Euler round trips).
  - Geoid: synthetic grids, exact at nodes, the bilinear weights written independently inside cells and across the 0°/360° seam, wrap of −10° and 750°, the south-pole row, and 11 malformed files.
  - ISA: published US 1976 base pressures within 2·10⁻⁷ relative, round trips over −5…51 km within 10⁻⁷ m, continuity at layer bases, an independent troposphere closed form for the pressure offset (QNH 1023.25 hPa: −273 ft at sea level).
  - **Gillham: all 1280 rows** of the AirSport Avionics published table (bits and squawk), all 4096 wire values (exactly 1280 valid, each round-trips), the one-bit-change Gray property, rounding at ±50 ft and the range ends.
  - Runtime: the zero-geoid warning and explicit `model = "zero"`; a grid moves an MSL site by exactly N along the normal while an AGL beacon stays; one changed grid byte or a missing grid fails replay before rendering; a truncated grid fails resolution; FL350 with −20 hPa resolves to a position whose forward chain reports 35 000 ft (±10⁻⁶ ft).
  - **No golden hash changed** (MSL + zero geoid = the old ellipsoidal heights, bit for bit).

**Contracts changed** (numeric contract still version 0; §10 decision 10 is prompt 9's)

- New §12 (frames, ECI and the integer angle reduction, geodetic method, tolerances with the Ka-band justification, NED/body/antenna, quaternion convention, geoid format and fallback, ISA, pressure offset, Gillham). §6: manifest schema 2 (`warnings`, `world`, geoid asset), resolver version 2. §9: iqsim-geo placement. §11.2: `Pressure`. §11.4: `[world]`, and what `sim run` supports now.

**Decisions and deviations**

- **Tolerances.** 10⁻⁶ m for positions and heights (scale-aware beyond 2³⁰ m), angles as arc lengths in the same bound, against the Ka-band phase budget (15 µm of path for 0.01 rad at 31 GHz; 1 µm costs 6.5 %). The prompt's 10⁻⁶ m initial value is kept.
- **Second oracle.** The Python GeographicLib port has no `Geocentric` class, pymap3d's non-iterative method is not µm-accurate, and PROJ's own inverse is only ~10⁻⁵ m at the surface (centimetres at 2000 km). So the inverse is held to a 60-digit mpmath fixed-point reference, and PROJ is a loose cross-check near the surface. PROJ and mpmath agree on the forward map to 8·10⁻⁸ m.
- **ISA gas constant.** R = R*/M₀ = 287.053 07 (US 1976), whose computed base pressures reproduce the published table; ICAO Doc 7488's rounded 287.052 87 does not (2·10⁻⁶ off at 20 km). The difference is about 8 mm of pressure altitude at FL400.
- **Gillham range** is −1200 ft to 126 700 ft, the full published table, rather than ICAO's nominal −1000 ft lower bound; the two extra codes exist in every table.
- **Geoid format**: GeographicLib PGM only (the format of the freely distributed EGM96/EGM2008 grids). The optional check against a real `egm96-5.pgm` in the plan was dropped: without GeographicLib's C++ `GeoidEval` there was no independent evaluator to take reference values from, and the interpolation is tested exactly on synthetic grids.
- **Flight levels now resolve** (prompt 6 rejected them) through the inverse chain, because this prompt builds it. **AGL is unchanged** (taken as ellipsoidal) until terrain in phase 8; with a geoid grid that is inconsistent with MSL, and the resolver docs say so.
- **The zero-geoid fallback** is recorded twice: explicitly in the resolved scenario (`model = "zero"`, so it is part of the resolved hash) and as a manifest warning, which replay re-derives and compares.
- **The Hamilton product is `Quat * Quat`** (clippy rejects a `mul` method), so composition reads `q_a_c = q_a_b * q_b_c`.
- `Ecef` moved from `lib.rs` to `geodetic` (re-exported; same API). `Ecef::to_geodetic_with_steps` exposes the step count for tests.
- The runtime reads the geoid file twice per run start (resolution, then the asset digest), like IQ files.

**Independent review (Codex CLI, `high` reasoning, read-only)**

- Codex also wrote `gillham.rs` to my spec in a separate git worktree (so my in-progress edits could not break its builds). It matched all 1280 table rows on the first pass; I reviewed it and changed nothing.
- The review found no P1 issues. It found five P2 issues and one P3 issue, all fixed, each with a regression test. No golden changed.
  - **P2, gimbal lock.** `to_euler_zyx` returned (0, π/2, 0) for `(0.5, 0.5, 0.5, −0.5)`, a different rotation. At cos(pitch) < 10⁻⁸ roll is now 0 and yaw takes atan2(−C₀₁, C₁₁). Pitch now uses atan2 instead of asin, which was 1.5·10⁻⁸ rad off near ±90°. A test rebuilds the rotation at and near both locks.
  - **P2, replay asset list.** Removing the geoid asset or editing its metadata hash still replayed, because only the listed files were verified. Replay now requires the list to equal the re-resolved scenario's. This tightened a prompt 6 test that injected an unused extra asset: it is now rejected (`asset list differs`).
  - **P2, Earth-angle bound.** The old `f64(r)·unit` conversion reached 1.524 ulp at ps = 5 858 921 581 365 495 166, above the documented 1.5, and the test's 2-ulp tolerance hid it. It now uses the exact turn fraction and the double-double product, and the test holds 1 ulp at 212 instants, including that one.
  - **P2, PGM comments.** A comment directly after maxval, and comments ending in CR alone, were rejected or mis-parsed. Both follow the netpbm rules now.
  - **P2, huge inputs.** `Ecef::new(1.7e308, 1.7e308, 0).to_geodetic()` returned `Ok` with an infinite height. The domain is now capped at 10¹² m (`GeoError::OutsideDomain`).
  - **P3, case count.** The geodesy properties ran proptest's default 256 cases. They now default to 2048 like the other crates, and `PROPTEST_CASES` still overrides it.

**Dependencies**

- No new external crates. `proptest` (already vetted) is a dev-dependency of `iqsim-geo`. Reference data was generated outside CI in a scratch venv with pyproj 3.8.0 / PROJ 9.8.1 and mpmath 1.4.1; the generator is checked in (`crates/iqsim-geo/tests/data/gen_oracle.py`, provenance in `README.md` there). The Gillham table is checked in unmodified with its archive URL and SHA-256.

**Open questions**

- AGL with a geoid grid but no terrain: should AGL mean "above MSL" (ground at the geoid) until phase 8? Kept as ellipsoidal to avoid reaching ahead.
- Light time (prompt 9) will call `EarthOrientation::at` at retarded instants; `AcqInstant` arithmetic for `t − τ` with sub-ps τ needs a helper there.
- Geoid grids are held in memory as u16 (EGM2008 1′ is 466 MB). A memory-mapped or tiled reader could come with terrain (phase 8).

---

## Prompt 8: Trajectories and attitude (2026-11-09)

**Built** (`iqsim-geo::trajectory`, f64 through `libm`, fixed operation order; contracts §13)

- `Trajectory` trait: `state(AcqInstant)` (pure, any instant in `span()`, fractional ps allowed), `state_at(TruthTime)`, `span()` and `knots(from, to)` (jerk discontinuities, for prompt 9's split points). `State` carries:
  - ECEF position, velocity and acceleration;
  - `q_ecef_body`, with `q_ned_body()` and `pose()` for the NED form;
  - body-axis angular rate relative to ECEF.
- `piece`: `Path` of quintic `Piece`s with integer-ps knots. Quintic Hermite construction, Horner evaluation of p, v, a, j, and `truncate_at` that keeps the past bit-identical.
- `profile`: `Channel` (phases of constant second derivative with an exact integral), plus three planners:
  - `scurve`, closed form from any (x₀, ẋ₀);
  - `ramp`;
  - `move_by`, rise-hold-fall with a prescribed integral (bisection on the peak).
- `earth` (crate-private): n-vector point, radii, the pole-smooth curvature map K, and track angles.
- `flight`: `Flight` with five entry points:
  - `maneuvers`: straight, turn by rate/bank to duration/heading/angle, climb by rate/angle to altitude/duration, and speed;
  - `route`: fly-over waypoints;
  - `track`;
  - `append` and `append_route`: runtime maneuvers from the state at t;
  - `extend_to`.

  Horizontal motion is an n-vector ODE (parallel transport plus turn rate) under RK4, sampled into Hermite nodes at ≤ 1 s and at every channel breakpoint.
- `attitude`: derived attitude from (p, v, a, j), in three modes:
  - `Derived`: heading from the air-relative track with a constant wind (crab), pitch = flight-path angle + α, bank `atan2(a·y_H, g₀)`, and the angular rate in closed form;
  - `Ground`: no bank, pitch along the slope;
  - `Fixed`.
- `route`: two-variable shooting per leg on turn angle and duration, to 10⁻⁴ m.
- `spline` (written by Codex CLI to my spec in a separate git worktree, reviewed, unchanged): Reinsch natural smoothing spline, banded LDLᵀ, `λ = τ⁴/Δt̄`.
- `Static`; `Ground` trait with the `FlatGround` placeholder; `Heights` (geoid and atmosphere, plus ground for AGL); `AltitudeModel::ellipsoid_height_m` for every altitude reference (the runtime's old private conversion moved here, same bits).
- `iqsim-units`: `Speed` gains `ft/min`; new `AngularRate`, `Acceleration` (incl. `g`) and `Jerk`.
- `iqsim-scenario`:
  - `[platforms.trajectory]` with kinds static, maneuvers, route, track and ground, plus maneuvers, waypoints, track points, limits, wind, AoA and a static attitude;
  - lint rules for every kind/field combination (§11.4);
  - `Platform.position` is now optional (a track starts at its first point);
  - schema regenerated.
- `iqsim-runtime`: `trajectory::build` (scenario → `Box<dyn Trajectory>`). Resolution builds every platform's trajectory, then rejects moving ones explicitly (`sim run` stays static until prompt 9).
- `examples/trajectories.toml`: one platform of each kind; it lints clean.
- Tests: geo 17 trajectory integration tests (5 of them review regressions) plus unit tests in every new module (S-curve and move_by proptests at 2048 cases, Hermite, truncation, curvature against finite differences, spline 9), units 1, scenario 2, runtime 2. Measured:
  - **C2 at every joint** of a flight using every primitive kind, of the routes, of an interpolated track, and after appends (including mid-transition and after a track). The checks are one-sided second-order finite differences of position on each side (v within 2·10⁻⁵ m/s, a within 2·10⁻³ m/s²) and state at t − 1 ps against t. Knot values match to rounding (largest jumps 0 m, 2·10⁻¹² m/s, 6·10⁻¹² m/s²).
  - **Coordinated-turn bank within 0.01°** of atan(Vω/g₀) at five latitudes (0° to 89.5°) and three speeds, by rate and by bank.
  - **Routes pass through waypoints** within 1 cm horizontally and vertically, with the speed reached: England (4 waypoints, climbs, descents, speed changes), across the dateline, and over the North Pole.
  - **Replay preserves timing**: interpolated track positions at the timestamps within 1 µm, span = [t₀, tₙ]; smoothed (τ = 2 s) closest approach at each timestamp within 10 ms, mean offset < 0.2 ms.
  - Angular rate against quaternion differences within 2·10⁻⁶ rad/s, in all three modes (with wind and AoA too).
  - Turn-to-heading final track within 10⁻⁹ rad; climb to altitude levels within 10⁻⁵ m.
  - Wind crab exactly −atan(20/100); AoA pitch offset.
  - Append leaves 2000 earlier states bit-identical, and a failed append leaves the flight unchanged.
  - Ground platforms never bank or leave their AGL height.
  - Out-of-span errors; rebuilding gives identical pieces.
  - Spline gains 0.500 000 03 (ωτ = 1) and 0.941 176 48 (ωτ = 0.5) against 1/(1+(ωτ)⁴).
  - **No golden hash changed.**

**Contracts changed** (numeric contract still version 0)

- New §13 (trait and state conventions, piece representation, n-vector ODE, channels and defaults, derived attitude, routes, track smoothing parameter, static/ground/append semantics).
- §11.2: new units. §11.4: trajectory fields and lint rules, optional `position`, what `sim run` supports. §9: placement.

**Decisions and deviations**

- **"Straight" is a geodesic with zero lateral acceleration (parallel transport), not a rhumb line.** That is what a wings-level aircraft flies, and it makes the bank formula exact. Consequently "turn by Δ" is relative to straight flight, while "turn to heading" shoots on the final track.
- **Bank uses g₀ and the Earth-fixed lateral acceleration**, exactly the design's `tan φ = Vω/g`. The specific force's curvature term (V²/R ≈ 0.01 m/s²) would shift a 30° bank by 0.025°, more than the 0.01° check allows, so it is deliberately excluded and documented.
- **One attitude function for every source** (maneuvers, routes, tracks, appends), driven by p, v, a, j rather than by the commanded channels, so attitude can never disagree with the motion.
- **Appends restart from (p, v, a)**, not from stored channel state, so they work from any source (a track, a route, mid-transition). The ~10⁻⁷ m geodetic round trip is absorbed in the first new piece; the join stays C2.
- **Each primitive commands all three channels** and settles the unnamed ones (level, wings level, constant speed). Simultaneous channels (turn + climb + speed) are used inside route legs but are not a scenario primitive.
- **Durations:** a primitive lasts until its transitions finish or its duration, whichever is later; turns and climbs by duration fail if too short.
- **Altitude targets of climbs** convert at the climb's start point, then hold constant ellipsoid height. Waypoint altitudes convert at the waypoint.
- **Routes are fly-over** with turns starting at the waypoint; fly-by anticipation was not needed for "passes through waypoints".
- **Tracks are inline** (`points = [...]`); no track file, so nothing new to hash in the manifest yet.
- **Ground-clamped** = maneuvers without climbs or AGL waypoints over `FlatGround` (the ellipsoid, as AGL resolves today).
- **Units:** vertical rates and accelerations needed `ft/min`, `AngularRate`, `Acceleration` and `Jerk`.
- **`position` became optional** in the schema, enforced by lint, because a track's start is its first point; requiring a position there would have meant a second, conflicting start.

**Independent review (Codex CLI, `high` reasoning, read-only)**

- Codex also wrote `spline.rs` to my spec in a separate git worktree. I reviewed the Reinsch formulation, the λ > 1 rescaling, the trend removal and the banded LDLᵀ, and changed nothing.
- My own testing caught a sign error in the Hermite `c5` term (`+(a₁ − a₀)T²`) before the review.
- The review found three P1 and three P2 issues. All are fixed, each with a regression test. No golden changed.
  - **P1, no-op primitives.** A speed change to the current speed (or a turn to the current heading) made a zero-length piece, which divided by zero (NaN in release, a debug-assert panic otherwise). Zero-length segments now add no piece, and `Piece::hermite` returns an error for a non-positive length.
  - **P1, antipodal "arrival".** The route's tangent-plane miss of an antipodal waypoint is ~0, so the leg was accepted 12 756 km short. Misses beyond 10⁻³ rad are now surface arcs, arrival also needs the 3-D distance, and an antipodal waypoint is an error. A 2000 km leg behind the start now converges.
  - **P1, short segments.** Rounding of Earth-sized positions divided by T² and T³ gave ~6·10³ m/s² in a 1 µs segment. Pieces under 0.1 s now take their displacement from the end velocities and accelerations. Segments are at least 1 ms (an explicit shorter duration is an error), and appends 0.3 ms after a knot stay smooth.
  - **P2, fast turns.** At 1 m/s an accepted 79° bank is ~50 rad/s, so a 0.125 s RK4 step turned the wrong way and 1 s nodes could not follow the motion. RK steps are now ≤ 0.02 rad of turn and nodes ≤ 0.1 rad. A 60° bank at 2 m/s (8.5 rad/s) holds speed within 10⁻⁶ m/s and bank within 0.01°.
  - **P2, `move_by` monotonicity.** With a non-zero start rate and acceleration the integral has interior extrema, so a reachable climb (+0.05 m from 0.4 m/s, −0.5 m/s²) was rejected. The peak range is now scanned for a sign change before bisection.
  - **P2, time overflow.** `extend_to(TruthTime::MAX)` from `TruthTime::MIN` overflowed i64. It now uses a checked subtraction, piece lengths are computed in i128, and the end of a maneuver is checked.

**Dependencies**

- No new external crates.

**Open questions**

- **Light-time lookback (prompt 9):** emission times before a trajectory's `start` are outside its span. Prompt 9 must choose between starting maneuvers earlier (`start` negative), extrapolating straight and level backwards, or resolving with a margin.
- **Track files:** large recorded tracks want a file format (CSV or similar) registered as a manifest asset; inline points only for now.
- **Stops:** derived attitude needs ≥ 0.1 m/s and maneuvers ≥ 1 m/s, so ground vehicles cannot stop yet; a held-heading mode at rest would be needed.
- **Terrain clamp (prompt 22):** the clamped height must be C2 along the path; bilinear DTED is only C0, so it will need smoothing or a C2 interpolant.
- **Wind** is constant and horizontal; gusts and wind fields are out of scope.

---

## Prompt 9: Light time and per-block polynomial fitting (2026-11-09)

**Built** (contracts §14)

- `iqsim-geo::light_time` (written by Codex CLI to my spec in a separate git worktree, reviewed, unchanged):
  - `solve_receive`: |r_rx(t) − r_tx(t − τ)| = cτ in ECI by fixed-point iteration, each endpoint rotated at its own instant. It stops at |Δτ| ≤ max(10⁻¹⁶ s, 4 ulp), at most 10 updates, then re-evaluates the transmitter so τ, range and states agree.
  - `tau_rate` = dτ/dt in closed form.
  - `solve_emit`: the forward solve, which maps transmitter knots to receive time.
  - `instant_offset` / `seconds_to_q64_ps`: t − τ in Q64.64 ps, so no absolute time meets a float product.
- `iqsim-geo::trajectory::Lookback` (Codex, same worktree): 1 s second-order extrapolation before a span start, C2, with the start reported as a knot. Also `Static::from_ecef`.
- `iqsim-runtime::geometry`, the fitter:
  - The exact model per sample at ClockMap instants: delay τ·F_s; phase `phase_at(f_off, t) − carrier_phase(f_e, τ)`, both exact modular integers; the exact Q32.32 waveform coordinate; Friis amplitude at c·τ; for CW, |H(f_inst)| at the Doppler-shifted offset and the group delay applied exactly (the geometry at t − τ_g).
  - Pulses and continuous sources are filtered at each segment's Doppler-shifted offset, on a tolerance grid; tables and kernels are cached by key.
  - Cubic interpolation on the Chebyshev–Lobatto nodes u = 0, ¼, ¾, 1, then fixed-point conversion. D0 is exact for phase and coordinate.
  - Checks at 15 points: the ends, the nodes, the nodal polynomial's three extrema and the odd sixteenths. Acceptance is at ¼ of each budget.
  - On a miss the interval is halved, up to 12 times; then `FitError::Budget`.
  - Splits at receiver knots and at transmitter knots mapped to receive time.
  - `PathFit` carries the segments with residuals and the splits.
- `iqsim-runtime::scene` replaces `static_scene`:
  - `Scene` / `SceneEmitter` on `Arc<dyn Trajectory>`; `StaticScene` converts to it.
  - `SceneBuilder` (alias `StaticSceneBuilder`) fits every path per block, culls per segment, and proves headroom with the largest segment bound per path.
  - Continuous windows cover all segments, and each segment is rebased to the window origin.
  - `build_block_logged` returns the fit log.
- `iqsim-worklist`: `PathSegment.first/len`, a segment range within the block with segment-local polynomials (240 → 248 bytes). `coordinate_is_monotone` (exact checked i128 ends, and the step quadratic's minimum at the ends and the vertex) replaces the linear-only coordinate rule. The work-list hash is v2.
- `iqsim-render`: the kernel renders each segment's part of a chunk.
- `iqsim-runtime` resolution and run:
  - Every trajectory is built until the run end (`trajectory::build_until` extends a plan that ends early, straight and level).
  - `ResolvedScenario.platforms` holds kind, span, knot count and a state fingerprint (`RESOLVER_VERSION` 3).
  - Emitters and streams name their `platform`. The built trajectories travel in a `#[serde(skip)]` field.
  - `sim run` renders moving platforms.
  - Truth schema 2: light-time range, range rate, Doppler, emission instant, the response gain at the Doppler-shifted offset, and `geometry_fit` (blocks, segments, worst residuals, every split).
- `examples/moving.toml`: an aircraft CW emitter at FL100 turning near a ground site. `sim lint`, `sim run` and `sim replay` work on it.
- Tests: geo 7 (Codex, `tests/light_time.rs`); worklist 1 new and 1 extended; render 1; runtime 2 unit, 3 in `tests/geometry.rs`, 1 in `tests/moving.rs`, and updated static, IQ-file, validation and trajectory tests. Measured:
  - **Moving CW against the analytic solution:** uniform ECI motion at 7.5 km/s passing 50 km overhead, 2.2 GHz, Doppler −12.5 to +26.4 kHz, closed-form light time in the test. Rendered phase within **1.8·10⁻⁷ rad** at every sample of six blocks through closest approach (bound 0.01 rad). Frequency over 1 ms windows within 2.2·10⁻⁵ Hz.
  - **LEO pass:** a circular 550 km orbit passing overhead, 10 GHz, 4 s blocks at 1 MS/s, a CW and a pulse emitter. Every block refines: 3090 refinement splits, most on the pulse path, whose 14 kHz Doppler sweep per block must stay within the 8.7 Hz table tolerance. At ≥ 98 points per segment, against an independent light-time reference, the worst errors are delay 5.2·10⁻⁹ samples, phase 3.3·10⁻⁴ rad, coordinate 1.0·10⁻⁹ samples and amplitude 7.3·10⁻⁸.
  - **Review regressions:** a CW sweep through a 100/200 Hz edge stays within 0.23 of the amplitude budget at every sample; τ_g = 1 ms CW phase at 31 GHz LEO within 1.0·10⁻⁶ rad of the delayed trajectory, where the first-order fold misses 0.029 rad; a Doppler-shifted (775.5 kHz) pulse at its Friis level within 2·10⁻⁷ dB; a moving receiver whose plan ends in the final block, with a clock offset, renders; ±100-day coordinate intervals; interior delay extrema; light-time first guesses inside the span.
  - **Knot splits:** for an aircraft whose turn knots fall inside 2 ms blocks, each transmitter-knot split is the first sample whose emission time is at or after the knot. Block 0 hears emissions from before the flight starts (look-back).
  - **Thread independence:** output is identical across 1, 3 and 8 threads and chunk lengths 777 and 1. Rebuilding gives identical work-list hashes. A path split into shifted-register segments renders bit-identically to the whole.
  - **Light time** (Codex): equatorial Earth-fixed pairs against an independent bisection, including the Sagnac sign in both directions and at 100 days. Uniform ECI motion against the closed-form root: worst **5.6·10⁻¹⁸ s**, τ̇ within 2.8·10⁻¹³, 3 updates for LEO and GEO.
  - **Moving example end to end:** the antenna-port tone sits at 200 455.598 Hz against a truth Doppler of +455.584 Hz (0.014 Hz apart). The block-5 transmitter-knot split is in truth, and replay matches.
  - **Static checks with the ECI reference (Sagnac included):** pulse TOA worst 2.7·10⁻⁶ samples (receiver chain 3.7·10⁻⁵); CW level 4·10⁻⁸ relative; band-limited pulse against Simpson 3.7·10⁻⁶·V in band and 4.5·10⁻⁶·V at −60 MHz; chirp direct sum 1.7·10⁻⁷ of peak.

**Golden hashes (re-blessed with `cargo xtask bless`, each explained)**

- `render/static_scene`, `runtime/iq_file_rx_ch0`, `runtime/iq_file_port`, `runtime/minimal_rx_ch0`: these are sample changes. `render/static_scene` changed a second time after the review: its H_rx has τ_g = 1 µs, and the CW group delay is now applied by evaluating the geometry at t − τ_g instead of adding −f·τ_g in f64. Light time is now solved in ECI, so a static east–west link gains the Sagnac term: +155 ps, ≈ 1.06 rad at 1090 MHz, on the 30 km test link. Phase D0 now comes from the exact integer `carrier_phase` instead of an f64 product, and amplitudes are fitted from c·τ. Every physics check above still passes, against the independent ECI reference.
- `runtime/minimal_port` is unchanged: the minimal example's link runs north–south on one meridian (−77.0365°), its Sagnac term is −0.005 ps (3.6·10⁻⁵ rad), and the remaining differences stay below one sc16 code.
- `runtime/minimal_truth`, `runtime/iq_file_truth`: truth schema 2 (light-time range, Doppler, emission instant, `geometry_fit`).
- New: `runtime/moving_rx_ch0`, `runtime/moving_port`, `runtime/moving_truth`.

**Contracts changed** (numeric contract still version 0: §10 decision 9 is open)

- New §14 (light time, look-back, exact model, nodes, checks, acceptance, refinement, knot splits, culling and headroom per segment, fit log, trajectory fingerprints).
- §5.2: segment fields and kernel, and the monotone cubic coordinate rule.
- §6: resolver 3 and truth schema 2.
- §9: placements.
- §10: decision 10 settled, and the Doppler and phase check marked tested.
- §11.4: `sim run` renders moving platforms.

**Decisions and deviations**

- **Look-back (decided with the user): extrapolate.** The alternatives were a required earlier start, or silence before the start. Transmitters get a 1 s C2 Taylor extrapolation before their span start; receivers are not wrapped.
- **Refinement policy:** conservative adaptive refinement (dense checks including the nodal polynomial's extrema, a 4× margin, halving), not derivative bounds. A rigorous bound would need f⁽⁴⁾ of the light-time function through Earth rotation and, from prompt 10, attitude-dependent phase centres. The margin and its assumption (f⁽⁴⁾ varying by less than 4× per interval) are stated in §14.3.
- **Splitting is per block.** A path in a long block becomes several work-list segments. That needed a segment range in `PathSegment`, a layout change the CUDA port (prompt 20) inherits.
- **Amplitude is fitted and checked already** (Friis at c·τ and the CW fold), not left for prompt 10. Phase is checked at every point until prompt 10 brings null floors.
- **The CW response fold uses the Doppler-shifted offset, and the group delay exactly.** With τ_g = 1 µs, the LEO Doppler term alone would be 0.16 rad, above budget; with τ_g = 1 ms the first-order fold itself misses 0.03 rad (review).
- **Pulse and continuous responses at the Doppler-shifted offset (review).** Tables and kernels are keyed per segment, on a grid of half the tolerance, and built lazily. The tolerance is conservative (global max|H′|), so a fast mover in long blocks refines a lot: 3090 splits in the 4 s LEO test. 1 ms blocks need none.
- **Prompt 5's 2⁴⁰-cycle propagation-phase limit is gone** (`carrier_phase` is exact). A 10¹⁵ m link now fails at the light-time range (|τ| ≤ 10⁶ s) when its block is built; the test was updated.
- **Trajectories are not serialized** into the resolved scenario. They are rebuilt from the verified scenario file, and their fingerprints are compared. The trajectory map's `PartialEq` compares names only, because the fingerprints in `platforms` carry the content.
- **Flights that end before the run continue straight and level.** Before this, rendering past a plan's end would have been an `OutsideSpan` error.
- `NonLinearClock` is gone: the fitter checks any clock map against its own instants.
- **Transmitter carrier offsets:** there is no emitter oscillator model yet; the transmitter carrier is f_e evaluated at emission time. Receiver LO offsets stay in the chain (stage 3) at acquisition instants.

**Dependencies**

- No new external crates and no new internal edges (`cargo xtask deps` passes). `iqsim-testkit` is still a dev-dependency only.

**Open questions**

- **V_ref logging.** §2 asks for a per-block V_ref logged with the residuals; it arrives with antenna gains (prompt 10), where the null floor first matters.
- **Truth size.** A long LEO run at long blocks logs a split list every block. A summary-only mode may be wanted for multi-hour runs.
- **Fit cost.** Every interval costs 19 light-time solves (4 nodes, 15 checks), and every halving adds more. That is fine offline; the real-time budget (phase 5) may want fewer checks on intervals with a proven derivative bound.
- **Continuous sources with refined segments** share one window per (block, kernel key); a very fast mover in a long block widens it. `WindowTooLong` still guards the size.
- **Doppler table tolerance.** It uses the global max|H′|; a bound over the band where the emission actually has energy would refine far less for in-band signals.

**Independent review (Codex CLI, `high` reasoning, read-only)**

- Codex also wrote `light_time.rs`, `lookback.rs` and their tests to my spec in a separate git worktree. I reviewed them and brought them in unchanged. One review finding (below) then changed the solver's first guess.
- The review found five P1 and three P2 issues. All are fixed, each with a regression test:
  - **P1, checks missed a response sweep.** A CW Doppler sweep through a sharp response edge could be zero at every check point and in band between them. f_inst may now move at most σ/8 between adjacent checks.
  - **P1, interior delay wrap.** Only nodes were range-checked; the fitted cubic's extrema are now checked too.
  - **P1, CW group delay to first order.** −f_inst·τ_g missed ½τ_g²φ̈ (0.03 rad at 31 GHz LEO with τ_g = 1 ms). CW geometry is now evaluated at t − τ_g.
  - **P1, Doppler ignored by pulse and continuous filtering.** Tables and kernels were at the nominal offset; they are now at each segment's Doppler-shifted offset, within a tolerance that drives refinement.
  - **P1, coordinate interval overflow.** Instants ±100 days apart overflowed one Q64.64 subtraction; the interval is now split into whole ps and the fraction.
  - **P2, `stop` checked on the fitted coordinate.** It is now checked on the exact one.
  - **P2, trajectories not covering the last block.** They are now extended past the final rendered block and clock offsets.
  - **P2, light-time first guess outside the span.** It is now clamped into the moving endpoint's span.
- I also found and fixed a cost problem while fixing the above: activity tests built tables at every segment offset, and the LEO test took 9 minutes. They now use the nominal tables with a one-sample margin.
- It found no issues in the work-list monotonicity check, the kernel's segment handling, per-segment culling and headroom, the trajectory fingerprints or the truth record.

## Prompt 10: Antennas, mounts and airframe blockage (2026-12-12)

**Built** (contracts §15)

- `iqsim-antenna` (pattern library written by Codex CLI to my spec in a separate git worktree, reviewed, two call-site adaptations only):
  - `C64`, `CVec3`, `FieldGain` (θ̂/φ̂ field, |E|² = realized gain), `spherical`, and `coupling` (bilinear, no conjugate, reciprocity).
  - The `Pattern` trait (`field`, `peak_gain`, `polarization_agnostic`, `region`) and `PatternGrid` with the `iqsim-pattern v1` text format.
  - The parametric library: isotropic, short and half-wave dipoles, monopole and blade over an infinite or finite ground plane, SSR sum/difference/control, Airy dish, `cos^q` patch (linear or circular), and weighted arrays of any element. Normalisations are computed once by fixed-order quadratures.
  - `Airframe` (solid cylinders and convex plates, ray tests in body coordinates, a constant shadow loss).
  - `link` (mine): `Installation`, `LinkAntennas::evaluate(&LightTime)`. Directions go ECI → ECEF → body → antenna, TX at the emission instant and RX at the receive instant; both fields are coupled in ECI; blockage applies per end; `GainState` holds the regions and blocked flags.
- `iqsim-geo::trajectory::Mounted`: a phase centre at a body-frame lever arm (p + q·l, v + q·(ω × l), a + q·(ω × (ω × l))).
- `iqsim-runtime`:
  - `antenna`: resolves `[[antennas]]`, mounts and airframes into the resolved scenario. Pattern grids are keyed by file SHA-256, and airframe files are read and validated once. `MountPlan` turns a resolved mount into an `Installation` at a carrier.
  - `scene`: a non-origin end is wrapped as `Lookback(Mounted(platform))`, and its `LinkAntennas` are kept unless both ends are trivial.
  - `geometry`:
    - the exact model multiplies the amplitude by |c| and adds arg c to the phase;
    - gain-state changes between checks are bisected to a split (`blockage`, `pattern_region`);
    - the antenna phase is taken on a continuous branch with a signed amplitude, so nulls are smooth sign changes;
    - residuals are complex, with the null floor at 10⁻² of the block-start V_ref and phase unchecked below it;
    - a new angular-step residual (≤ 0.25° per check step);
    - a general `Boundary { at, side: Emit | Receive }` list (`boundary` splits).
    - `PathModel::exact` and `gain_residuals` expose the exact model for dense validation.
  - `offline`: truth schema 3 (per-link `antennas` and `geometry_fit.v_ref_volts`); pattern and airframe files registered as assets. `RESOLVER_VERSION` 4. `iqsim-contracts`: `AssetKind::Airframe`.
- `iqsim-scenario`:
  - `[[antennas]]`, mount `lever_arm` and `orientation`, and `platforms.airframe` (inline or a file);
  - `parse_airframe` and `validate_airframe_file`;
  - lint for every field (contracts §11.4). A mount's antenna must now resolve (`isotropic` is built in).
  - The schema is regenerated.
- `examples/antennas.toml` (+ `examples/airframes/narrowbody.toml`): a belly blade on an airframe, an SSR sum pattern on a 12 m mast, and a vertical half-wave dipole. `sim lint`, `sim run` and `sim replay` pass. Truth shows co-polarized links (0 dB mismatch), 25.3 dBi SSR gain at 8.5° elevation, and a π coupling phase on the dipole link.
- Tests:
  - antenna 18 (Codex: directivity, polarization, grid, airframe) and 3 link unit tests;
  - geo 3 (`Mounted` against finite differences in a turn);
  - scenario 2 new, 1 updated;
  - runtime 6 in `tests/antennas.rs`, 1 in `tests/antenna_assets.rs`, and updated geometry and moving tests.

  Measured:
  - **Directivity** (Codex, independent quadratures): every pattern within 4.4·10⁻⁷ relative of its closed form or of 4π. Short and half-wave dipoles, the λ/4 monopole (3.2818), the patch 2(q+1) and the dish mean gain are exact forms; 2-, 4- and 8-element broadside array peaks equal N within 9·10⁻¹³.
  - **Polarization:** linear → circular −3.0103 dB at any roll, co-polar 0 dB, crossed linear and opposite hands below 10⁻²⁹. Through the full link chain: two vertical dipoles 10 km apart give |c| = 1.5; a horizontal receive dipole is cross-polarized (p < 10⁻¹²).
  - **Lever arm:** a 20 m arm toward the receiver shortens the fitted delay by 20 m/c (66.71 ns) within 10⁻⁴ samples; a sideways arm changes it by < 10⁻³ samples.
  - **Banked turn:** in a 30° left bank, the fuselage hides a site 20 km abeam (8.5° below the horizon) on the inside of the turn from a belly blade. A top blade loses a site on the outside. The belly blade keeps the outside site. The blocked link's amplitude falls by more than 20 dB, and so does the rendered power.
  - **Blockage boundary:** the block where the site disappears splits at a pattern region (the ray crosses the blade's ground plane, sample 264) and then at `blockage` (sample 267). Sample 267 is the first blocked sample. Every sample of the block meets every budget, and output is identical across 1, 3 and 8 threads.
  - **Monopulse null:** an aircraft crossing an SSR difference beam at 20 km. The exact gain dips to 4·10⁻⁸ V. The fitted signed amplitude changes sign inside one 1 ms block with no split, and every sample is within 2·10⁻⁶ of its budgets.
  - **Zenith null:** a vertical ground dipole and a belly blade, with the aircraft directly overhead. Both patterns are zero there. The 20 blocks around it meet the complex below-floor bound at every sample with a margin over 10⁶.
  - **Boundaries:** an emission-time boundary cuts at the first sample whose emission instant is at or after it; a receive-time one cuts at its own sample.
  - **Assets:** a grid and an airframe file register as `antenna_pattern` and `airframe`. Replay rejects one changed pattern value, a changed airframe and a missing airframe before rendering. A malformed grid fails resolution.

**Golden hashes (re-blessed with `cargo xtask bless`, each explained)**

- `runtime/minimal_truth`, `runtime/moving_truth`, `runtime/iq_file_truth`: truth schema 3. Each link gains `antennas` (`path_gain_db` 0, null mounts), `geometry_fit.max_residuals.angular_step` (0) and `geometry_fit.v_ref_volts`. I diffed the old and new `iq_file` truth field by field: nothing else changed.
- **No sample hash changed.** Isotropic origin mounts take the prompt 9 path unchanged (no `Mounted` wrapper, no antenna evaluation), and the old and new example sample files are byte-identical. The new null-floor rule (phase unchecked below 10⁻²·V_ref) changed no refinement in the existing examples.

**Contracts changed** (numeric contract still version 0)

- New §15: antenna frame and field convention, the parametric library and its approximations, the grid format, mounts and phase centres, coupling, airframe blockage, and the gain in the fitter.
- §2: the V_ref formula with peak gains, logged per path.
- §6: resolver 4, truth schema 3, and the new asset kinds.
- §9: placements.
- §11.4: the antenna, mount and airframe fields and their lint; `sim run` applies antennas.
- §12.3: lever arms are used.
- §14.1, §14.3, §14.4: phase centres, the amplitude model, complex residuals, the angular step, boundaries and the new split reasons.

**Decisions and deviations**

- **The prompt's banked-turn wording versus the physics.** The prompt says a belly antenna "loses sight of a ground site on the outside of a banked turn". A bank toward the inside of the turn points the belly toward the *outside*, so a belly blade loses a site on the *inside* (the low-wing side) once the bank exceeds the depression angle; a top antenna loses the outside one. The test checks all three cases, and I confirmed them by diagnosis before writing the assertions. Tell me if the prompt meant something else.
- **Phase centres via a trajectory wrapper** (`Lookback(Mounted(platform))`), so light time, knots and fingerprints stay untouched. α × l is omitted from the acceleration (declared).
- **Signed amplitude through nulls** instead of a π phase jump, with the branch restarted in each interval.
- **Blockage is a hard step** (default 20 dB), not band-limited, and placed at the first sample of the new state. Diffraction around the airframe is not modelled.
- **Discontinuities are found by bisection between checks**, with a 0.25° angular-step residual so that narrow features cannot hide between checks; anything narrower is a declared limit. Patterns declare smooth regions (`Pattern::region`); there are no explicit boundary surfaces.
- **Isotropic is polarization-agnostic**, so isotropic mounts change nothing. An agnostic end keeps its own complex amplitude (an array factor for an array of isotropic elements). With one agnostic end the partner's pattern phase and sign are dropped, so its zeros become kinks the fitter refines around (declared).
- **V_ref is the block start's** in the fitter (§2). Truth logs its [min, max] per path, not per block, to keep the record small.
- **Patterns are built at the emitter's carrier**, and both ends of a path use it. A wideband emitter's pattern does not vary across its band.
- **Velocity aberration** (≤ |v|/c) is not modelled.
- The runtime passes no `Boundary` list yet; behaviour (prompt 11 on) will. The API and its emission/receive mapping are tested.
- Unknown mount antennas are now lint errors. One existing lint test used undeclared antennas ("iso", "dipole") and now uses `isotropic`.

**Dependencies**

- No new external crates. `iqsim-antenna` gains `libm` (already a workspace dependency, MIT). No new internal edges: runtime → antenna already existed (`cargo xtask deps` passes).

**Open questions**

- **Gain steps in the band-limited model.** A blockage step is applied at sample resolution. A truly band-limited step would need an edge-table treatment of amplitude steps, as for pulse edges. Is that wanted, or is the declared approximation enough until terrain diffraction (prompt 22)?
- **SSR model fidelity.** The analytic SSR beam is a stand-in. Prompt 12 (scan, monopulse) may want measured LVA grids, which `grid` already supports.
- **Per-link pattern frequency.** Should a receiver's pattern use the channel centre, not the emitter carrier? They differ only for out-of-band emitters.

**Independent review**

- Codex wrote the `iqsim-antenna` pattern library (complex, jones, pattern, parametric, airframe, and their 18 tests) to my spec in a separate git worktree. I reviewed it and brought it in unchanged. The two call sites I adapted were in the runtime (its dipole constructors return `Result`).
- The Codex read-only review stopped at its usage limit before reporting anything. At the user's request I did the review myself, against the same brief: the fitter, the link chain, `Mounted`, resolution and assets, lint, the patterns, and whether the tests fail when the feature is broken. Findings, each fixed with a regression test unless noted:
  - **P1, unmounted ends blocked by their own airframe.** An emitter or stream without a mount on a platform with an airframe was an isotropic point at the platform origin, inside the fuselage cylinder, so every ray lost the shadow loss (−20 dB on every link). Origin ends now ignore the airframe, and a mount whose phase centre is inside a cylinder is a resolution error (on the surface is fine). The test fails on the old code (it showed `tx_blocked` and −20 dB).
  - **P1, SSR polarization flip at the zenith.** The SSR used the *unit* transverse projection of x̂, which flips sign through the zenith while |E| is near −26 dB of the peak voltage. That is a gain step: 1 ms blocks refine to sample resolution, but with long blocks the 12-halving limit cannot reach a sample, so an overflight would fail with `FitError::Budget`. The field is now the unnormalised projection (|E| ∝ cos el, zero overhead), renormalised. The independent 4π integral still holds, and a new test checks that the field is continuous through the zenith.
  - **P2, an agnostic array lost its phase.** An array of isotropic elements is agnostic, and c was √(G_tx·G_rx), which dropped its array factor's phase and sign. Agnostic ends now keep their own complex amplitude; the isotropic antenna is unchanged (A = 1, bit-identical).
  - **P3, a zero-gain node reset the phase branch** to ψ = 0, which can flip the sign of later nodes (for ψ beyond ±π/2). The checks would catch it and refine, so it cost segments rather than accuracy. A zero node now keeps the branch (unit test with ψ = 1.7).
  - **Defensive, no bug.** Receive-side boundaries outside the block are now skipped before any clock lookup, as Emit-side ones were. With the ideal clock the old lookup was harmless: instants before its epoch map to sample 0, which is filtered.
  - Also fixed earlier in my pass: the fitter's null floor now uses the block-start V_ref (§2); two identical match arms in `link.rs` were merged; the example's description had claimed a blockage its geometry does not produce.
- **No issues found** in:
  - `Mounted` kinematics (ω relative to ECEF in body axes, checked against finite differences);
  - the ECI → ECEF → body → antenna chain and its instants (checked end to end by the co- and cross-polarized dipole tests and by the wall blockage test);
  - state-split termination (a split is strictly inside its interval);
  - consistency of the signed amplitude with the phase D0 and the residuals;
  - grid keying and replay verification of asset files;
  - the lint coverage against §11.4;
  - region numbering against field discontinuities (monopole horizon, dish and patch back hemisphere, SSR elevation kinks and rear zones, grid cells).
- The runtime tests would fail with the feature broken (by inspection of their assertions; the two regressions above were also run against the old code where noted): with gains ignored, the null and blockage tests fail their depth and amplitude assertions; with lever arms ignored, the delay test fails.

## Prompt 11: Behavior engine and truth log (2026-12-15)

**Built** (contracts §4, §16)

- `iqsim-core::commit`: `CommitBoundary` (C, `reserve`, `reserve_ceil` onto the 1 ps grid, `effective = max(requested, C)`) and `StreamKind::Behavior` (code 2) in the Philox registry.
- `iqsim-behavior` (from an empty crate):
  - `Engine`: a discrete-event engine. Events are ordered by `(time, lane, id, seq)`: at equal times commands come first, ordered by ingress sequence, then entity events, ordered by entity id and per-entity scheduling sequence. Handlers (`Behavior::handle`) see only their state, the event and a `Ctx` (time, timers, `emit`, link queries, Philox streams).
  - Lookahead: `advance` checks the latency budget, reserves `[C, until)` at the shared boundary and only then processes events before `until`. `emissions_for(rx, from, to)` hands a block every emission whose arrival window meets it. The window comes from two link queries (first pulse start, last pulse end), the target's filter lead and lag, and a 1 µs margin. It refuses below the horizon `to + lead`, so a block can never be built from an incomplete set. `retire` drops emissions that can no longer reach any receiver.
  - Admission: `admit` (atomic; t_eff = max(requested, C); next ingress sequence; unknown targets rejected but numbered and logged) and `insert_logged` (replay with logged t_eff and ingress, never recomputed). Command: `SetEnabled`.
  - `LinkQuery` / `LinkRequest` / `LinkReport` (arrival, delay, range, free-space factor, TX/RX gain, polarization, shadow, blocked flags, received power), a trait implemented by the runtime.
  - `TruthLog`: emissions with causes and triggers, arrivals, receptions, admissions, applied commands and entity states at a configurable interval.
  - Library: `Periodic` and `Responder` (generic vehicles; see Decisions).
- `iqsim-runtime`:
  - `link::LinkModel`: the link query over the renderer's own geometry. It solves light time forward from the emission (`solve_emit`) between phase centres, evaluates `LinkAntennas` and gives P·(λ/4πR)²·|c|².
  - `pipeline::Pipeline`: the v1 commit actor, block-major. Per block it takes every stream's acquisition interval, advances behavior to the largest horizon, builds each rendered stream's work list with its emissions, renders, runs the chain or port, and retires. `status()` reports C, the behavior horizon and per-stream render progress separately. `admit` and `insert_logged` pass through.
  - `scene`: `StaticWaveform::Scheduled { entity }` and `build_block_with(b, emissions)`. Per block, the entity's emissions become one pulse train whose coordinate origin is the block's first acquisition floored to the sample grid (after review; see below), and an empty block is not fitted. `block_span`.
  - `plan`: behaviors, pulses, schedules, responders, emitter entity ids (collisions rejected) and `truth_state_interval_ps`; `RESOLVER_VERSION` 5; `RunPlan.emitters`.
  - `offline`: `render_all` now drives the `Pipeline`; truth schema 4 adds the `behavior` section (`behavior_record`); `RunError::Behavior`.
- `iqsim-scenario`: emitter `pulse`, `periodic` and `responder` tables, top-level `[truth] state_interval`, and lint for all of them (§11.4). The schema is regenerated.
- `examples/behavior.toml`: a ground radar (1 µs pulse at 1030 MHz every 2.5 ms) and an aircraft responder (450 ns at 1090 MHz, 3 µs after each arrival above −74 dBm), heard by a two-channel receiver. `sim lint`, `sim run` (0.48 s for 20 ms of two 8 MS/s channels, release) and `sim replay` pass.
- Tests:
  - behavior: 8 (`tests/engine.rs`) and 1 unit test (emission extents);
  - core: 2 (commit) and the registry;
  - scenario: 1 new (behaviors and tables, 19 messages), the examples list;
  - runtime: 8 in `tests/behavior.rs` (4 of them added after the review), and 1 rejection case added to `validation.rs`.

  Measured:
  - **Tie ordering:** six insertion orders of three entities, with same-instant timers, give identical truth and the order (time, entity, scheduling). Commands at equal times precede entity events and follow ingress order.
  - **Lookahead, engine level (adversarial):** 5 ms and ≈10 ms paths, a three-stage reply chain (replies made milliseconds after their cause), 250 µs blocks and leads and lags on two receivers. Every emission whose exact footprint meets a block is in that block's set (> 200 block/emission pairs checked), and a request 1 ps short of the horizon fails.
  - **Lookahead, through the renderer:** 30 ms with 4.7 ms and 9.3 ms paths, a 0.7 ms interval, 20–30 µs pulses and 250 µs blocks. Every block rendered from the engine's set is bit-identical, on both channels, to the same block rendered with every emission of the run. A mutation (windows ignoring emission duration) fails both lookahead tests.
  - **Commit boundary:** a command requested for 2 ms after behavior reached 10 ms takes effect at C = 10 ms and runs before the entity's own 10 ms event. Committed emissions are untouched. A stale boundary, an over-budget advance and a logged admission behind C are refused.
  - **Command causality (validation table):** in the pipeline, a disable requested for 2 ms is admitted after block 32 (C ≈ 8 ms, render progress 32 000 samples on both streams). Emissions before C are identical to the baseline. Every sample stays identical until the first suppressed interrogation would arrive, so the interrogations in flight at C are still rendered. The logged admission, inserted before the run, replays to identical samples and truth. At engine level, live admission and replay with 250 µs, 3 ms and 20 ms advance steps give identical truth.
  - **Determinism:** `examples/behavior.toml` gives identical sample, truth and deterministic-manifest hashes with 1 and 5 threads, and replays.
  - **Truth against IQ:** 8 interrogations at 0.2 + 2.5k ms, each answered exactly 3 µs after its reception. Every pulse sits at the truth arrival sample, > 30 dB above the noise, with nothing in the 26 samples before it. Received power at the aircraft is −66 dBm.
  - **Link model:** the receive-side solution at the reported arrival returns the emission instant within 2 ps; power equals Friis with the reported gains to 10⁻¹²; a mounted dipole's gain equals the antenna module's own evaluation.

**Golden hashes (re-blessed with `cargo xtask bless`, each explained)**

- `runtime/minimal_truth`, `runtime/moving_truth`, `runtime/iq_file_truth`: truth schema 4, which adds the `behavior` section (empty for always-on emitters). I checked each new truth file: deleting the section and setting the schema back to 3 reproduces the old digest byte for byte.
- **No sample hash changed.** Always-on links take the old path, and the pipeline renders them identically.
- New: `runtime/behavior_truth`, `runtime/behavior_rx_uplink`, `runtime/behavior_rx_downlink`.

**Contracts changed** (numeric contract still version 0)

- §4: ordering settled (commands first at equal times, by ingress sequence; then entity id, then per-entity sequence); latency defaults; the implementation note.
- New §16: engine, ordering and boundary; emissions, windows, lookahead and the pipeline; the link query; library behaviors; truth schema 4.
- §1.5: `StreamKind::Behavior`, emitter entity ids.
- §6: resolver 5, truth schema 4.
- §9: placement.
- §11.4: behavior fields and lint; what `sim run` supports.

**Decisions and deviations**

- **Generic `periodic` and `responder` behaviors.** The prompt asks for causal links and emissions wired into rendering but defines no behavior before prompt 12. I added the two smallest generic behaviors that exercise scheduling, link-budget reception and causal links end to end. They draw no random numbers and are not SSR or Mode A/C models. Tell me if you would rather keep them test-only.
- **The link query is a trait in `iqsim-behavior`, implemented by the runtime.** `iqsim-behavior` does not depend on `iqsim-antenna` (the fixed graph), so this avoids a new edge and keeps behavior and rendering on one geometry.
- **Emissions happen at the handler's time.** A delayed reply is a timer, then an emission. So every emission at t_e < H exists once events before H are processed, and a command at C can still suppress a reply that is scheduled but not yet emitted.
- **Arrival windows use the exact link-query light time**, not a static maximum-delay bound. That is tighter and cannot be wrong for any geometry; the renderer's precise activity test still runs inside.
- **Event ids are per entity**, so truth does not depend on insertion order, admission timing or advance chunking. The first version used a global scheduling counter, and the replay test caught it.
- **Block-major offline pipeline.** All streams advance block by block through one commit actor. Before this, each stream ran to the end in turn, which cannot share behavior or a boundary.
- **Latency budget** = one block + the largest stream filter lead + 100 ms depth, measured from the start of the block being rendered. A fixed 100 ms would have rejected blocks longer than 100 ms. Without the lead, a narrow filter would have been rejected too (review finding 5).
- **Emission parameters.** Each emission keeps its own carrier and power. The scene scales amplitude by √(P_e/P_emitter) but rejects a carrier that differs from the emitter's. Per-emission carriers come with runtime frequency changes (prompt 16).
- **Truth covers behavior up to the final horizon** (last block end plus the largest lead), recorded as `processed_ps`. Streams without sinks still take part in the horizons, so truth does not depend on which streams render.
- **Lint skips library-path behaviors and waveforms** (containing `/` or `.`), as before; resolution rejects them.
- **No durable event log yet**: admission returns the record, and logging, fsync and acks arrive with prompt 16. Continuous (`always_on`) emitters are not engine entities, so commands to them are rejected rather than ignored.

**Dependencies**

- No new crates and no new internal edges (`cargo xtask deps` passes). `iqsim-behavior` still depends only on core, units, contracts, scenario and geo.

**Independent review (Codex CLI, read-only) and fixes**

Codex reviewed the whole change and reported 9 findings. Each fix has a regression test, and each test was checked to fail without its fix.

1. **P1, trajectory span.** Link queries can look past the render end: the last emissions, plus their pulse length, plus the light time. A moving responder 4.7 ms away from an interrogation made at 9.9 ms failed the run with an out-of-span error. Fix: with scheduled emitters, trajectories now extend by the longest pulse plus 2 s (`BEHAVIOR_SPAN_MARGIN_PS`, §16.3). Test: `link_queries_past_the_render_end_stay_inside_the_trajectories` (it failed before the fix with exactly that error).
2. **P1, overlapping edges.** `EmissionSpec::extent` accepted a rise lasting past the fall start, and the renderer would then draw past the end the windows were computed from. Fix: it now requires `start + rise ≤ fall_start` and edges of 0 to 1 ms (`MAX_EDGE_PS`). Resolution checks the same. Test: the unit test in `emission.rs`.
3. **P2, receive-side dependencies past C.** A link report computed at emission time describes the receiver at arrival, which can be after C. No change in v1: trajectories, mounts and antennas are fixed, and `SetEnabled` is read when the reception is handled. The rule for prompt 16 commands that change geometry or gains is now written in §16.1, and listed in the open questions below.
4. **P2, scene origin.** The coordinate origin of a scheduled link was the earliest emission handed to the block, so a pulse's floored Q32.32 coordinate could depend on which other emissions were in the set. Fix: the origin is now the block's first acquisition, floored to the sample grid, so it is independent of the set and consistent across blocks (§16.2). Test: `windowed_work_lists_equal_exhaustive_ones` compares work lists field for field. It fails at block 21 with the old origin, while the sample-level test did not catch it.
5. **P2, budget for CW-only scenarios.** A 1 kS/s antenna port at 900 Hz (≈ 120 ms response) exceeded the 100 ms depth with no behavior at all. Fix: the budget includes the largest filter lead. Test: `a_long_filter_lead_does_not_exceed_the_latency_budget` (it fails with `LatencyBudget` if the lead is removed).
6. **P2, no streams.** A lint-clean scenario with emitters but no receiver channel or antenna port ran zero blocks and produced an empty truth log. Fix: behavior now runs over the render duration in nominal blocks. Test: `behavior_runs_without_any_stream`.
7. **P3, replay state.** `insert_logged` consumed an ingress number before rejecting an invalid record, and `u64::MAX` overflowed. Fix: every check now runs before any state changes, with checked increments (also in `admit`). Test: added to the replay engine test.
8. **P3, lint versus resolution.** Lint accepted a 20 ns width with the default 50 ns rise, and edges over the renderer's 1 ms limit. Fix: lint checks the effective defaults and the 1 ms limit (§11.4). The schema was regenerated (doc text only). Test: 3 new messages in `behaviors_and_their_tables`.
9. **P3, test bug.** The command-causality test compared complex sample counts against interleaved `f32` vectors, so it checked only half the span. Fixed. The full span is unchanged.

Codex also suggested a near-zero-delay lookahead case with filter lead, a clock offset and a partial last block. `windowed_work_lists_equal_exhaustive_ones` now covers it (all 16 stream-blocks busy). The behavior goldens did not change through any of these fixes.

**Open questions**

- Commands that change geometry, antennas or gains (prompt 16) must respect the §16.1 receive-side rule: either re-query receptions at their arrival, or hold the change until every in-flight arrival it affects. Which one?
- Should `always_on` emitters become engine entities, so enable/disable and parameter commands produce `Boundary` splits in the continuous paths (the prompt 10 API)? I left that for prompt 16.
- Antenna selection per pulse: SSR P2 radiates on the control pattern (prompt 12). An emission currently has one antenna. Prompt 12 can either add a per-pulse antenna or model the control channel as a second entity.
- The truth log is JSON for now; Parquet comes with prompt 13.

## Prompt 12: SSR interrogator and Mode A/C transponder (2026-12-16)

**Built** (contracts §17; §6, §9, §11.4, §15.4, §16.4 updated)

- `iqsim-waveform::mode_ac`: the standard Mode A/C timings as integer-ps constants, each citing ICAO Annex 10 Vol IV §3.1.1 in a comment. Also linear-edge pulses placed by their half-amplitude points (`LinearPulse`), parameterized edges (`Edges`, checked: each edge 0–1 µs, rise + fall ≤ 2 × duration), the interrogation sum (P1, P3) and control (P2) layouts for Modes A and C, `ReplyBits` (squawk ↔ the 12 code bits, slot positions), the reply layout (F1, code pulses, F2, SPI), and `decode_reply`.
- `iqsim-antenna::link::Scan`: an installation can rotate about body z with a period and a start azimuth. The angle comes from the exact instant (integer ps mod period plus the fraction), so whole turns repeat exactly. `Installation::view` evaluates it at the emission instant (TX) or receive instant (RX), so the link query and the renderer see the same rotating beam.
- `iqsim-behavior`:
  - Engine: `EntitySpec.aux_antennas` (channels 1, 2, …), `Ctx::emit_on(channel, …)`, `Ctx::antenna_on`, `Emission.channel`; `LinkQuery::pressure_altitude_ft` (default: an error) and `Ctx::pressure_altitude_ft`.
  - `mode_ac::SsrInterrogator`: PRI from the PRF, a stagger pattern, Philox jitter, the Mode A/C interlace, P1/P3 on the sum channel and P2 on the control channel; `SetEnabled`.
  - `mode_ac::ModeAcTransponder`: P1/P3 vs MTL, SLS at P2 (suppress at P2 ≥ P1, always reply at P1 − P2 ≥ 9 dB, a linear-in-dB reply probability in between, drawn from Philox), a 35 µs suppression window, dead time after each reply, a reply at P3 + 3 µs + Philox jitter, Mode A squawk with SPI inside ident windows, Mode C from Gillham of the platform's pressure altitude (framing pulses only without altitude), and per-reason counters in its state.
- `iqsim-scenario`: `[emitters.ssr_interrogator]` and `[emitters.mode_ac_transponder]` tables with defaults matching typical equipment, plus lint (§11.4). The schema is regenerated.
- `iqsim-runtime`:
  - `plan`: `ResolvedInterrogator` and `ResolvedTransponder` (defaults, a check through the behavior configs, and a per-unit carrier offset drawn at resolution); `RESOLVER_VERSION` 6.
  - The interrogator becomes two scene emitters: the sum on its mount with the scan, and `<name>.control`, which uses the same mount and scan with the control antenna and power. `RunPlan.channels` and `channel_name` map them back.
  - `StaticWaveform::Scheduled { entity, channel }`; `LinkModel` answers pressure altitude through the run's `AltitudeModel`; the pipeline builds the new entities with their auxiliary antennas.
  - Truth: emissions carry `channel` when it is not 0.
- `examples/mode_ac.toml`: an LVA-type SSR (2.4° sum and control patterns, 4.8 s scan starting at 27°, 400 Hz with a three-step stagger and ±5 µs jitter, A/C interlace), two aircraft at FL100 and FL180 (squawks 4321 with ident, and 7000), and a receiver with 1030 and 1090 MHz channels. `sim lint`, `sim run` (0.9 s for 120 ms of two 10 MS/s channels, release) and `sim replay` pass.
- Tests:
  - waveform: 4 unit tests (layouts, one-hot code positions, code round trip, decoder);
  - antenna: 1 (scan pointing);
  - behavior: 16 in `tests/mode_ac.rs` (6 of them added after the review);
  - scenario: 1 new (`mode_ac_tables`, 19 + 10 messages) and the examples list;
  - runtime: 5 in `tests/mode_ac.rs` (1 added after the review).

  Measured:
  - **Standard timing (engine):** every P1/P2/P3 and reply pulse has its half-amplitude leading edge and duration exactly as specified (0.8 µs; 2, 8 and 21 µs; 0.45 µs on the 1.45 µs grid; 20.3 µs; SPI at +4.35 µs). The reply's F1 sits 3 µs ± jitter after P3, and the jitter stays within its bound and matches the Philox draws.
  - **Sidelobes (engine):** P2 at 0 dB or +3 dB relative to P1 gives 0 replies out of 8. P2 9 or 20 dB below gives 8 out of 8. Between those, every decision matches its draw, `u < margin/9`.
  - **Suppression and dead time (engine):** a second interrogator 20 µs after a suppressing pair is blocked, and one 60 µs after is answered. Interrogations 80 µs apart lose the second to the 100 µs dead time; 200 µs apart, both are answered; with zero dead time, both are answered.
  - **MTL boundary:** −74.0 dBm replies; −74.1 dBm does not.
  - **Through the runtime, with the real rotating patterns:** in 120 ms the beam sweeps both aircraft. Out of 48 interrogations, ac1 made 15 replies and ac2 made 15. Every reply was made with the beam within 2° of the aircraft. Every interrogation that arrived above MTL with a margin of at least 9 dB was answered. More than 20 sidelobe interrogations per aircraft arrived above MTL with P2 ≥ P1 and were suppressed. Codes decode to the squawks, SPI is present only for ac1, and Mode C replies carry the Gillham code of FL100 and FL180.
  - **IQ against truth:** every interrogation and reply pulse at ≥ 30 dB SNR was timed in the rendered receiver output (138 uplink and 201 downlink pulses; garbled reply pairs skipped). Each half-amplitude leading edge is within 15 ns of truth arrival + group delay (σ ≈ 4 ns), and each width is within 20 ns of the nominal width; the test tolerances are 20 ns and 30 ns. Pulses too weak to time are the sum pattern's back-lobe P1/P3.
  - **Determinism:** identical sample, truth and deterministic-manifest hashes with 1 and 6 threads, and replay passes. Carrier offsets are reproducible per seed, differ between units and between seeds, and stay within the spread.

**Golden hashes**

- New: `runtime/mode_ac_truth`, `runtime/mode_ac_rx_uplink`, `runtime/mode_ac_rx_downlink`. I blessed them on the new test, then re-blessed them with `cargo xtask bless` after the review fixes. Per-pulse link queries moved replies by 1–5 ps: the aircraft closes at ≈ 64 m/s, so P3's light time is 2 ps (Mode A) or 5 ps (Mode C) shorter than P1's. Rounding the reply time once removed ½ ps more. In the IQ, the downlink changed, and one uplink sample changed by 1 LSB, one sample before an ac2 reply: the reply's leakage into the 1030 MHz channel. Interrogation emissions and all counters are unchanged.
- **No existing golden changed.** The new resolved-scenario keys are omitted when absent, `channel` appears in truth only when it is not 0, and the earlier links render unchanged.

**Contracts changed** (numeric contract still version 0)

- New §17: pulses and layouts, scan, interrogator, transponder, tests.
- §6: resolver 6 (truth and manifest schemas unchanged).
- §9: placement, the new internal edge, and `libm` in iqsim-behavior.
- §11.4: lint for the new tables; what `sim run` supports.
- §15.4: scanning installations.
- §16.4: channels and auxiliary antennas; the pressure-altitude query.

**New dependencies**

- **Internal edge iqsim-behavior → iqsim-waveform (design change).** The transponder needs the same pulse layouts and code tables that rendering uses. Duplicating them in behavior would let the decision logic and the radiated waveform drift apart. iqsim-waveform depends only on core and worklist, so no cycle is possible; `cargo xtask deps` passes.
- `libm` in iqsim-behavior: already a workspace dependency (MIT/Apache-2.0, no transitive dependencies). It is used for log10 of the SLS margin, so behavior stays off std transcendentals.

**Decisions and deviations**

- **P2 is a separate emission on a second channel**, made at the same instant as P1/P3. A single emission carries one antenna and one link, but P2 radiates on the control pattern. The scene renders each (entity, channel) as its own link, and the truth names it `<emitter>.control`.
- **The scan is configured on the interrogator table but applied to the mount plan of both channels.** Rotation is a property of the installation, and the control antenna shares the sum antenna's phase centre and turret. A control antenna on a separate mount is not supported (lint requires the interrogator's mount; the control channel copies it).
- **SLS in the 0–9 dB band.** The standard fixes the endpoints only: suppress at P2 ≥ P1, reply at P1 − P2 ≥ 9 dB. In between, a reply probability that rises linearly in dB (one Philox draw per decision) is my choice. Tell me if you would rather use a hard threshold.
- **Decisions at the half-amplitude arrivals:** SLS at P2, then the reply decision at P3. Suppression and dead time block a pair when they extend past its P1. This is a link-level model: no pulse-shape or garble decoding (§17.4).
- **Defaults:** scan 4.8 s, start azimuth 0, interlace A/C, control power = emitter power, MTL −74 dBm, reply delay 3 µs, reply jitter ±50 ns, dead time 100 µs, suppression 35 µs, carrier spread ±1 MHz, ident 18 s, interrogation and reply edges 75/100 ns.
- **Carrier offset at resolution.** The offset is drawn once per unit from Philox (instance 2) and recorded in the resolved scenario. The emitter's carrier is therefore fixed for the run and the scene builder needs no per-emission carrier.
- **Mode C without altitude** (altitude reporting off, or outside the Gillham range) sends framing pulses only and is counted. It is not suppressed.
- **`interrogators` omitted = every SSR, `[]` = none.** The field is `Option<Vec<…>>`, so the two cases are distinct.
- **Citations.** I confirmed these values from secondary sources: the reply delay (3.1.1.7.10, 3 ± 0.5 µs with 0.1 µs jitter), the suppression window (35 ± 10 µs) and the MTL (nominally −71 dBm, limits −69 to −77 dBm). The sources are a reproduction of Annex 10 Vol IV §3.1.1, an ICAO APAC SURICG-9 information paper, FAA TSO-C74c, 14 CFR 43 App. F, MIT LL ATC-9 and DTIC ADA010473. The Codex review gave different sub-paragraphs for pulse shapes, suppression and dead time than mine, and neither set could be checked against a primary text (the copy it cited refused automated fetches). So those constants now cite the enclosing paragraph (3.1.1.4 or 3.1.1.7) and its subject. Annex 10 Vol IV Amendment 92 applies from June 2026. Every paragraph number must be checked against the edition in force.
- **Default MTL −74 dBm.** This is more sensitive than the standard's nominal −71 dBm but inside its limits, for typical equipment. The constant's comment used to call −74 dBm nominal; the review corrected that.

**Open questions**

- A runtime squawk, ident and altitude-reporting command belongs to prompt 16 (`SetEnabled` already works for both behaviors).
- Should the transponder model pulse-level decoding of overlapping interrogations, and garbling between replies at the receiver? That is beyond link level; today replies simply sum in the IQ.
- Is a control antenna on a separate mount (a different phase centre) needed?

**Codex review** (read-only, after the first CI pass; every finding fixed, each with a regression test)

- **P1, per-pulse link budgets.** P1, P2 and P3 used the link at the interrogation's emission instant, so a beam or geometry change between P1 and P3 was invisible. Fix: each pulse gets its own link query at its own emission instant (`ModeAcTransponder::pulse_at`). Test: a beam that fades between P1 and P3 leaves P3 below MTL and gets no reply; before the fix it was answered.
- **P1, reply delay ± jitter.** Lint accepted `reply_delay = "2.5 us"` with the default ±50 ns jitter, which allows 2.45 µs. Fix: lint and `TransponderConfig::check` require delay ± jitter (defaults included) within 3 ± 0.5 µs.
- **P1, PRI overflow.** Only the shortest interval was checked, so a huge stagger overflowed the interval sum. Fix: PRF ≥ 0.1 Hz, and every stagger entry and the jitter within ±1/prf, in lint and in `InterrogatorConfig::check` (PRI ≤ 10 s). Every interval then stays within 30 s.
- **P1, lint panic.** `rise = "9223372036854775807 ps"` overflowed `r + f` inside lint. Fix: the sum is computed in i128. Lint tests cover these three values.
- **P2, equal-time suppression.** A suppressing P2 at exactly another pair's P3 lost to the reply if the reply's decision had been scheduled first. Fix: the decision runs at t_P3 + 1 ps, and suppression is a list of windows [start, end). A window counts when start ≤ t_P3 and end > t_P1. Test: P2 1 ps before or exactly at P3 suppresses, 1 ps after does not. Deciding at t_P3 instead fails the test (mutation-checked).
- **P2, phantom dead time.** A reply cancelled by a disable still set dead time. Fix: a planned reply only holds `busy_until`, which is cleared on cancel; dead time starts when a reply is radiated, and so do the reply and altitude counters. Test: disable between P3 and F1, re-enable 20 µs later, and the next interrogation is answered.
- **P2, `interrogators = []`** meant every SSR. Fix: `Option`; omitted = all, `[]` = none. A runtime test resolves both.
- **P2, interrogator carrier unchecked.** A 915 MHz SSR could trigger a transponder, because reception has no frequency selectivity. Fix: 1030 ± 0.2 MHz in lint and config check (and 1090 ± 3 MHz in the transponder check).
- **P2, generic responder and P2.** With an SSR as its source, a zero-delay `responder` could answer the control emission before P2 arrived. Fix: the responder answers only its source's primary channel (§16.4). Test: one reply per interrogation, each caused by the sum emission.
- **P3:** the reply time was rounded twice, 1 ps early with odd rises; it is now rounded once, and the test is now exact (≤ ½ ps). Lint now also checks a positive MTL and ident-window end overflow. Citations and the MTL wording are fixed (see Citations above). A one-hot test now pins all 12 code positions to independently written values, since the round trip could not catch a permutation shared by encoder and decoder. Boundary tests were added: the exact end of the dead time (P1 at the end answered, 1 ps earlier not) and the coincident P2/P3 above.
- Codex found no issue in: the layouts, slot order, X slot, SPI and Gillham mapping, half-amplitude conversion, sum/control association, scan direction and instants, multi-channel windows, lookahead, retirement, scene channel filtering, Philox keying, determinism, carrier offsets, or replay.


## Prompt 13: Reference scenario end to end, offline (2026-12-16)

**Built** (contracts new §18; §1.5, §6, §9, §11.4 updated)

- `examples/reference_modeac.toml`: three Mode A/C aircraft on maneuvering routes (ac1 4521 at FL120 turning left 90° at 3°/s with ident; ac2 1200 at FL080 climbing to FL120; ac3 6543 at FL200 slowing to 250 kt, then turning right), four fixed SSRs around a fixed receiver (scan periods 5, 4.6, 4 and 6 s; PRFs 250, 310, 370, 430 Hz; different staggers, jitters, powers and start azimuths; LVA sum/control patterns; A/C interlace), and one receiver with 1030 and 1090 MHz channels. Every aircraft passes through every SSR's main beam once, which gives 12 reply bursts of 8–20 replies.
- **Exports** (`iqsim-runtime::exports`, run after the truth record and listed in the manifest):
  - Eight truth tables as Parquet under `run/truth/`: platform states, emissions (with the phase centre and pressure altitude at emission), pulses, causal links, arrivals (render and output sample index per receiver stream), receptions, entity states and admissions.
  - `consumer/knowledge.json`: interrogator positions (with an optional seeded survey error), nominal PRF/PRI, interlace, scan schedule (period, UTC reference, azimuth at reference, direction), and the receiver site with its channels and recordings.

  Truth never reaches SigMF metadata or the knowledge file (tested).
- `iqsim-io::table`: a small column table (`Table`, `ColumnData`) plus a deterministic Parquet writer and reader (§18.1).
- `iqsim-contracts`: manifest schema 3 adds `exports` (`ExportRecord`). Replay regenerates every export and compares the records.
- `iqsim-scenario`: `[consumer_knowledge] survey_error` (lint: 0 m – 10 km). The schema is regenerated.
- `iqsim-core`: `StreamKind::SurveyError = 3`.
- `iqsim-runtime::plan`: `ResolvedScenario.consumer_knowledge` (σ and the drawn ENU offsets), `survey_offset`, `RESOLVER_VERSION` 7.
- **`iqsim-testtools`** (new workspace member at `tests/tools`, depending only on `libm` and `serde_json`; `cargo xtask deps` forbids any iqsim dependency, dev ones included):
  - `sigmf`: reader and UTC parsing;
  - `pulses`: noise estimate and half-amplitude pulse detection;
  - `modeac`: interrogation pairing and reply framing, codes and garble rules;
  - `gillham`: checked against all 1280 published rows;
  - `geodesy`: WGS84, ENU and ISA pressure altitude;
  - `knowledge`: the knowledge-file parser;
  - `bistatic`: the estimator (§18.3).
  - Two diagnostic examples: `geolocate <run dir>` and `pulses <data> <from> <to>`.

  Codex wrote `sigmf`, `pulses`, `modeac` and `gillham` to my spec in a separate worktree. I reviewed and changed them (see Decisions), and wrote the rest.
- Tests:
  - testtools: 15 unit tests (2 synthetic estimator scenes: one fix per SSR within σ, and an ambiguous-PRI rejection; the solver and its ambiguous geometry; knowledge parsing; geodesy; Gillham; SigMF), 8 detection tests and 10 protocol tests.
  - runtime: 7 in `tests/reference.rs`, 2 in `tests/mode_ac.rs` (an altered export record fails replay; a late-starting interrogator exports), 1 unit test (survey offsets).
  - scenario: 1 (survey-error lint) and the examples list.
  - cli: 1 (`sim run --offline` then `sim replay` on the reference scenario, with the same goldens as the library run).
  - xtask: 1 (the independence rule).

**Reference run** (release build, Apple M2, 8 cores)

| Item | Value |
| --- | --- |
| Simulated duration | 1.2 s (block 1 ms, truth-state interval 100 ms) |
| Channels | 2 × 10 MS/s, 8 MHz bandwidth, NF 5 dB, ci16 (12 000 000 samples each, 93 MB) |
| Render time | 4.55 s with 1 thread, 4.07 s with 8: about 3.4–3.8× slower than real time |
| Test build | debug with the opt-level overrides below: 11.5 s per run (57 s without them) |
| Truth tables | 2.1 MB Parquet (largest: receptions 0.8 MB, emissions 0.5 MB) |
| Estimator | 0.49 s release (decode both channels and locate) |

**Measured** (four runs: the example; noiseless = no thermal noise and no reply jitter; seeded = seed 14 with σ = 5 m survey error; held-out = seed 21, scored only after the review froze the assumptions). Numbers are after the review fixes.

- **Decoding** (one-to-one matching): every truth reply was decoded clean (153, 153 and 157 in the example, noiseless and seeded runs), with 0 wrong squawk/SPI/altitude and 0 clean decoded replies matching no truth reply. Interrogations recalled: 94.4 %, 98.3 % and 94.9 %, with 0 wrong modes. The losses are interrogations overlapped at the receiver by another SSR's pulses. Interrogation precision: 97.0 %, 82.0 % (351 phantoms) and 97.1 %. Without noise the detector sees weak back-lobe pulses, and pairs of those from different SSRs pass for interrogations; no phantom reaches a fix. Measured edge offsets: 40 ns (replies) and 37 ns (interrogations), which is group delay plus half the rise.
- **Reply delay** (IQ P3 → F1 minus the truth bistatic excess τ_SA + τ_AR − τ_SR):
  - noiseless: 152 replies, mean 3 µs + 2.95 ns, σ 3.5 ns, worst 9.6 ns;
  - example (±50 ns uniform jitter, model σ 28.9 ns): 144 replies, mean 3 µs + 4.1 ns, σ 30.3 ns, worst 62.6 ns.
- **Geolocation**: 12 truth bursts per run. Every run produced 12 fixes with the right identity and Mode C level, 0 missed, 0 spurious and 0 rejected; 0–2 ambiguous replies and 0–2 fragments.

  | Run | Horizontal error median / RMS / max | Normalized RMS | Worst error/σ | Vertical |
  | --- | --- | --- | --- | --- |
  | noiseless | 49 / 109 / 269 m | 0.68 | 1.56 | 0.0 m |
  | example | 48 / 108 / 269 m | 0.67 | 1.56 | 0.0 m |
  | seeded | 78 / 104 / 236 m | 0.78 | 1.47 | 0.0 m |
  | held-out | 53 / 74 / 137 m | 0.54 | 1.15 | 0.0 m |

  Declared per-fix σ_h: 58–172 m (azimuth dominates); σ_v = 8.8 m; bias bound 2–8 m. The error is almost entirely along the scan direction. Through truth, the reply region extends 1.0–1.8° each side of the aircraft's bearing (the SLS band), and a lost edge interrogation shifts the midpoint by half a PRI step. Range-sum error is a few metres. Vertical error is 0 because the estimator's altitude model (ISA, MSL on the ellipsoid) is the simulator's when no geoid grid is set, and no aircraft left its 100 ft band in 1.2 s.
- **Acceptance thresholds** (in the tests):
  - decode: 0 wrong codes and 0 unmatched clean replies; ≥ 95 % of replies and ≥ 90 % of interrogations recalled; interrogation precision ≥ 95 % (≥ 75 % noiseless).
  - reply delay: noiseless ≤ 10 ns; with jitter, mean within 3σ/√N + 4 ns, σ 25–35 ns, all within 70 ns, both tails beyond ±40 ns.
  - geolocation: every truth burst of ≥ 4 replies fixed exactly once, with its Mode C level; no spurious fix; each fix within 4σ + bias horizontally and vertically; normalized horizontal RMS in [0.1, 1.5], held-out seed included.
- **Determinism:** the library run (4 threads) and the CLI run (3 threads) match the same goldens, and replay passes.

**Golden hashes**

- New: `runtime/reference_truth`, `runtime/reference_rx_uplink`, `runtime/reference_rx_downlink`, blessed by the new test and checked by both the runtime and CLI tests.
- **No existing golden changed.** `truth.json` is unchanged; the resolved scenario omits `consumer_knowledge` without the table.

**Contracts changed** (numeric contract still version 0)

- New §18: the reference scenario, truth tables, consumer knowledge, the independent decoder and estimator, and their tests.
- §1.5: stream kind 3, `SurveyError`.
- §6: manifest schema 3 (`exports`), resolver 7, run-directory layout.
- §9: placement, the new crate and its independence rule.
- §11.4: the `[consumer_knowledge]` lint.

**New dependencies**

- **`parquet` 60.2.0, `default-features = false`** (Apache-2.0; Apache Arrow project), in iqsim-io only. It writes and reads the truth tables. Writing Parquet in-house means Thrift compact encoding of the footer, page headers and repetition/definition levels. That is a lot of format code to get byte-exact and keep correct, for a file whose value is that other tools read it. With default features off there is no Arrow, no compression codecs and no async.
  - Built transitively: `ahash`, `bytes`, `chrono` (+ `iana-time-zone`, `core-foundation-sys` on macOS), `half`, `hashbrown`, `num-bigint`, `num-integer`, `num-traits`, `once_cell`, `seq-macro`, `twox-hash`, `zerocopy` (+ derive), a second `syn` (proc macros).
  - `Cargo.lock` grew from 72 to 116 packages. The rest are target-specific (Windows, wasm, Android) or optional and are locked but not built on Linux. `cargo vendor` will still vendor them.
  - Its `HashMap` use is internal. The writer emits a fixed schema, one row group, no statistics and a fixed `created_by`, so the bytes are deterministic (tested: the same table twice gives identical bytes).
- **`bytes` 1.12.2** (MIT): already a parquet dependency. Named directly because the reader takes `Bytes`.
- **iqsim-testtools** is an internal crate, used only as a dev-dependency by iqsim-runtime and iqsim-cli. It adds no internal normal edge.
- **Dev-profile opt-level 2** for iqsim-core, -geo, -antenna, -waveform, -worklist, -render, -receiver, -io, -runtime and -testtools (root `Cargo.toml`). This makes the reference tests take seconds rather than minutes. Results cannot change: there is no fast-math, no FMA contraction and no target-cpu, and overflow checks stay on. The debug run's hashes equal the release run's.

**Decisions and deviations**

- **What "baseline bistatic ellipse" means here.** One receiver hears each SSR's beam pass an aircraft once per scan, and different SSRs see an aircraft at different times. So a fix is per burst: the range-sum ellipsoid (foci SSR and receiver), cut by the scan-azimuth ray from the SSR and by the Mode C height. That point is unique. Intersecting several SSRs' ellipses would need tracking across scans, which is beyond a baseline.
- **σ_edge = 0.25° was set after a first scoring run.** I first declared 0.15° per reply-region edge. Scored against truth, that gave a normalized RMS of 1.35–1.43, so the budget was optimistic. I re-derived the term from the SLS rule (each edge lies anywhere in the 0–9 dB band, assumed ≤ 0.9° wide for a 2–3° LVA, so σ ≤ 0.26°) and set 0.25°. The derivation uses no truth, but the trigger for revisiting it was the truth score. The per-fix 4σ gate would have passed with 0.15° too (worst 2.7σ). After the review the assumptions were frozen and a held-out seed (21) was scored with the same gates: normalized RMS 0.54, worst 1.15σ.
- **The duration is 1.2 s** to keep the tests and CLI test in seconds. In that time the maneuvers have only begun (a turn of ≈ 3.6°, a climb of under 100 ft), so the burst geometry varies through aircraft placement rather than maneuvers. Longer runs only need a different `duration`.
- **Decoder changes after merging Codex's code:**
  - **Cubic crossing interpolation.** Codex kept linear interpolation and relaxed its own targets. Cubic halves the noiseless edge error: 8.3 → 4.2 ns at 10 MS/s, and 6.9 ns at 8 MS/s.
  - **Overlap rule.** A pulse is overlapped only if a crossing is hidden, or the magnitude between it and its neighbour never falls to half. Before, every pulse in a threshold run was flagged.
  - **Dynamic-range rule.** Ringing more than 24 dB down is dropped.
  - **Weak pulses.** Pulses more than 20 dB below a reply no longer garble it.
  - **Phantoms.** A frame starting inside an earlier clean frame is marked garbled; Codex's regression test had documented the phantom as a limitation.

  Without these changes the noiseless run produced no fixes. With no noise, the threshold drops to the 2.5·10⁻⁴ FS floor and band-limit ringing joins neighbouring pulses.
- **The survey error is drawn at resolution** from a new Philox stream and recorded in the resolved scenario, so replay checks it. Knowledge positions are the sum antennas' phase centres at truth 0 (the sites are fixed).
- **The truth tables and knowledge file are a separate export step** after the truth record, so `truth.json` and all earlier goldens are unchanged.
- **The truth reply-delay check uses truth link delays** (receptions and arrivals). Only the Δ comes from the IQ, so it tests the rendered timing, not the geometry code.

**Open questions**

- No burst in the reference crosses a 100 ft Mode C boundary (the climb has barely started in 1.2 s), so the median-altitude rule is not exercised across a boundary. Prompt 33's long scenario covers it.

**Decisions after review (human, 2026-12-16)**

- **SigMF `core:description` is now only the stream id** (it was `<scenario name>: <stream>` since prompt 6). The scenario name is author text and could carry truth into consumer files. Sample bytes and truth are unchanged, so no golden moved. The reference test asserts the description and that the name appears in no consumer file. Contracts §7 (SigMF) updated.
- **Slower than real time is acceptable for now.** The development machine is a MacBook Air with no GPU; real-time capacity is measured on the target host (prompt 21).
- **The larger lockfile is acceptable** for the air-gapped vendor build.
- **A tracker across scans and SSRs is planned:** prompt 33 in `agent_prompts.md` (phase 14). It is an IMM/EKF-or-UKF tracker on bistatic measurements in iqsim-testtools, scored by OSPA/GOSPA, RMSE, NEES and track continuity against the per-burst baseline.

**Codex review** (read-only, after the first CI pass; every finding fixed except where noted)

- **P1, reply ownership.** A tie between two small groups made a reply permanently unowned, so a larger burst could not claim it later (3 replies in the noiseless run). Fix: ownership is decided after all claims; the largest group wins, and only a tie for the largest is ambiguous. The noiseless and example bursts are now complete (e.g. 12/12 instead of 11/12), and normalized RMS fell from 0.84–0.91 to 0.67–0.78.
- **P1, uniqueness.** "A ray from a focus meets its ellipsoid once" does not apply: the height constraint makes the locus a curve, not a ray. Codex's counter-example: an equatorial 40 km baseline, FL100, two points 10 km and 30 km along it, same azimuth, height and range sum. Fix: `solve` scans for roots and rejects two as `AmbiguousGeometry`. Test: that exact case, plus a unique one across the baseline. No reference burst is ambiguous.
- **P1, exports and lookback.** Exports evaluated raw trajectories, so an interrogator on a platform starting after the epoch rendered (through the 1 s transmitter lookback) but failed to export. The knowledge file also probed the scan direction a quarter period ahead. Fix: emission phase centres and platform states use the renderer's `Lookback`. Knowledge positions and the scan reference are taken at the site's first defined instant ≥ 0, and the direction comes from a 1/64-turn step within the run. Test: `exports_follow_the_transmitter_lookback_of_a_late_trajectory`. While building that test I found that a receiving platform starting after the epoch fails the behavior link query (no RX lookback), and that a maneuvers trajectory whose only maneuver is a zero-length speed change fails to extend. Both predate this prompt and are left as they are.
- **P2, overlap spreading.** The pairwise overlap loop read flags it had just set, so A–B overlap marked an unrelated C. Fix: hidden crossings are kept per side and each pair is judged on its own. Regression test added.
- **P2, interrogation false positives** were not scored, and duplicate matches overwrote each other. Fix: one-to-one matching, precision reported and gated, the seeded run scored too, and every clean decoded reply must match a truth reply.
- **P2, altitude gate.** A one-level (100 ft ≈ 30 m) error fit inside the vertical 4σ gate. Fix: every fix's Mode C level must equal its burst's truth level.
- **P2, uplink TOA.** Both TOA terms used the downlink SNR and rate. Fix: P3 uses the uplink's (noise estimated per channel), F1 the downlink's, summed per pair.
- **P2, budget validation.** I froze the assumptions and added the held-out seed (above).
- **P2, squawk ties** picked the lexically first value. Fix: identity requires a strict majority, otherwise none.
- **P2, scenario name in consumer files.** Removed from the knowledge file. The SigMF description is unchanged (open question).
- **P2, pressure-altitude column.** It is the platform's, not the phase centre's. It is renamed `platform_pressure_altitude_ft` and documented.
- **P2, non-finite samples.** The SigMF reader rejects recordings with NaN or ±inf (tested).
- **P3:** decimation parameters are computed once per stream rather than per arrival. The fixtures' own generators are documented as a deliberate exception to the Philox rule: they must share nothing with the simulator.
- Codex found no issue in: estimator independence, the bistatic equation, emission back-dating, scan direction, Jacobian units, survey-offset keying, cubic coefficients, Gillham/SPI/X handling, Parquet determinism, the output-index formula, manifest schema 3, resolver 7, replay comparison, the dev-profile settings, iteration order and unsafe-code rules.


## Prompt 14 — Real-time pipeline and pacer (2026-12-16)

**Built**

- `iqsim_runtime::pipeline::Scheduler` runs behavior and atomic admission, ordered geometry and work-list construction, a configurable pool of CPU render workers, ordered receiver owners, pacing and required delivery. All queues, workers and out-of-order completions share one block limit. A slot returns on delivery. Offline recording and replay use the same scheduler with `Unpaced`. Manual `Pipeline::step` uses the same stage functions.
- The commit actor reserves each whole block and filter lead before passing immutable emission snapshots to geometry. Waiting admissions take priority at the next reservation. The latency budget includes acquisition skew, filter support and noise lookahead. Status separates C, behavior progress, reservation number and per-stream render progress.
- `iqsim-receiver` splits immutable stages 0–4 from the channel owner. Adjacent noise outputs accumulate together with unchanged tap order. The single owner validates each prepared block and keeps decimation history, AGC and clip counts. The CPU backend already sums all paths with checked i64 adds in one partition. Its complete sum reaches the tap once. Workers use 256-sample chunks to skip empty regions in sparse pulse trains.
- `Pacer`, `WallClock`, `Unpaced`, `RequiredSink`, timed completion and close acknowledgements, and a bounded nonblocking preview sender. SigMF flushes checked writes at each block. A late producer reports the stage, block and lateness. Underruns and delivery timeouts exit 3 and 4 respectively. Neither writes a success manifest.
- `sim run --realtime <file> --out <dir> [--threads N]` and `run_realtime`. The CLI requires an explicit pacing flag, which takes precedence over the scenario mode. Resolver 8 adds optional `[render]` durations `latency_budget` and `delivery_timeout`. Regenerated the schema. Updated README and contracts §§4, 6, 9, 11, 16 and 19.
- `run/telemetry.json` contains per-block readiness and delivery margins, stage times, four queue depths, C, sizing, preview drops, admission time and effective command delay. It is privileged and excluded from every canonical hash.

**Measurements**

The unmodified `examples/reference_modeac.toml` ran on the Apple M2 MacBook Air, release build, eight workers, two 10 MS/s ci16 channels, 12,000,000 complex samples each. The automatic budget was 101.0122 ms including 12.2 µs lookahead, with 101 blocks in flight at most. Each run released 1,200 blocks at 1 ms intervals with zero underruns or delivery timeouts.

| Run | Minimum readiness margin | Minimum required delivery margin |
| --- | ---: | ---: |
| Isolated release acceptance test | 85.995 ms | 44.501 ms |
| Release CLI recording | 89.779 ms | 44.696 ms |

- CLI mean per-block wall times were 108 µs for behavior, 284 µs for geometry, 57 µs for render and reduction, 1,113 µs for the stateless receiver on a worker, 125 µs for ordered processing and 279 µs for delivery. Workers overlap across blocks. Mean readiness margin was 101.38 ms, including blocks prepared during initial buffering.
- The CLI recorded 2.115 s overall in the manifest for 1.2 s of paced IQ. This includes scenario and table preparation, buffering, file synchronization and exports. Offline took 1.250 s overall. Both runs matched all three existing reference goldens. The real-time recording replayed successfully with three workers.
- Reproduce the host measurement with `cargo test --release --locked -p iqsim-runtime --test realtime reference_realtime -- --ignored --nocapture`. The host timing test passed separately to avoid competing with workspace CI. `cargo xtask ci` passed. Regular CI covers a shorter paced run, identical offline and paced sample, truth and export records, a partial last block, replay without telemetry, injected slow rendering, stuck delivery and close, stalled preview, insufficient latency, admission with a full pipeline, logged command replay, receiver handoff and the CLI deadline failure path.

**Decisions and deviations**

- Early runs missed block zero and then block 103 during cold pulse-table construction. The scheduler now reserves block zero and prepares nominal and initial Doppler tables from configured edges before starting the output clock. The actual fit still chooses each segment's table. No scenario parameters or golden hashes changed.
- Required block delivery defaults to 50 ms from scheduled release. An early run delivered all 1,200 blocks but the final durable file sync exceeded the same timeout. The SigMF close operation now has an independent five-second deadline. An OS call still in progress at timeout can finish later. The run fails and the scheduler stops sending work to that sink.
- Counter-indexed noise consumes no future truth event. Its extra reads count against queue capacity while C retains the signal and response horizon from prompt 11. The existing truth hashes stay valid.
- No new dependencies, internal edges, manifest schema changes or golden updates. The implementation uses standard-library threads, channels and synchronization.

**Open questions**

The 1.2 s host measurement establishes local pacing for this workload. Sustained multi-hour performance on the target T1000 host, network sink throughput and device backpressure remain for their planned validation phases. Live command persistence and transport adapters remain in prompts 15–16.

## Prompt 15: Receiver clock and streaming outputs (2026-12-18)

**What was built**

- **Receiver clocks** (`iqsim_core::oscillator`, contracts §3). An `Oscillator` with t(θ) = offset + θ − e(θ): a closed-form deterministic model (frequency offset, aging) and a frozen piecewise-linear stochastic table (random walk, GPSDO type-2 loop with a locked start) precomputed for the run span, with exact 256-bit products. `OscillatorClockMap` maps each channel's grid through the shared oscillator, so coherent channels at different rates share one error process. It has an exact inverse (`index_at_or_after(instant(n)) = n`). `ClockMap::oscillator_time_error` provides e(θ_n) for LO coupling. `SamplingClock` and `ReportedClock` (`ideal`, `independent`, `sample_counter`) are separate types. `StreamKind::ReceiverClock` = 4 (§1.5).
- **Scenario** (§11). Receiver-wide `clock`, `timestamp` and `lo` tables; sink fields `endpoint`, `consumers`, `window_blocks`, `window_bytes`, `startup_timeout`, `operation_timeout`, `mtu`, `bind`, `context_interval`, `queue_blocks`, with lint checks for each. Schema regenerated. New example `examples/streaming.toml` (lints clean, and runs end to end with `sim receive framed` and `sim receive vita`).
- **Runtime.** Resolver 9: `receiver_clocks`, `lo_coupled_uhz`, `network_sinks` (all skipped when empty). One `Arc<Oscillator>` per receiver profile. The latency budget uses each stream's clock skew bounds. The chain's stage 3 adds f_c·e(θ_n) for an oscillator-coupled LO, or a fixed µHz offset for an independent one. SigMF datetimes, framed and VITA-49 timestamps come from the reported clock. Truth keeps acquisition and reported instants apart, and the arrivals table gains `render_sample_acquisition_ps` and `render_sample_reported_ps`. Antenna ports keep the ideal map.
- **Sinks behind one interface** (`iqsim_runtime::sinks`). `BlockSink` objects (SigMF, strict framed ZMQ, VITA-49, hashing stand-ins for replay) run on the single required-delivery worker. `StreamMeta` supplies per-block first output index, reported timestamp and RF context. The preview has its own thread fed by the scheduler's existing bounded `try_send`. `RunError::Sink` is new; `sim run` exits 4 for it.
- **Strict framed ZMQ** (`iqsim_contracts::iqframe`, `iqsim_io::zmq_framed`). Protocol `IQSF` v1 with READY/ACCEPT/DATA/ACK/END/END_ACK/ERROR/CONTEXT; a ROUTER with `ROUTER_MANDATORY`, `LINGER 0`, ZMTP heartbeats and bounded HWM; per-consumer sessions and windows; cumulative ACKs; ack deadlines; END_ACK with per-stream counts and SHA-256. Any failure is permanent, a reconnect never resumes, and accepted consumers get ERROR 4. `FramedReceiver` is the reference consumer.
- **VITA-49** (`iqsim_contracts::vita49`, `iqsim_io::vita49`, profile `iqsim-vita49-v1`, §7). Codex wrote this in a separate worktree from my spec; I reviewed it, merged it and corrected the packet budget. It has a sender with context cadence and change marking, a `ContinuityChecker` that classifies in-order/gap/duplicate/reordered/count-mismatch from count, timestamp and length together (count wrap included), and a reference receiver with a strict mode. `iqsim-testtools::vita49` has an independent parser and hand-assembled packet fixtures.
- **Preview** (`iqsim_io::zmq_preview`): one PUB per channel, raw samples, non-blocking, with drop counters. `PreviewSubscriber` is a reference SUB.
- **GNU Radio adapter** (`iqsim_io::gr_bridge`, `sim bridge gnuradio`): a strict consumer that forwards one stream to a bound PUSH socket, optionally with gr-zeromq tag headers (`rx_time`, `rx_rate`, `rx_freq`; own PMT serializer).
- **CLI.** `sim receive framed <ENDPOINT> --consumer <NAME> [--out DIR]`, `sim receive vita <IP:PORT> [--strict] [--idle S]`, `sim bridge gnuradio …`.
- **Docs.** New `docs/transport.md` covers sink selection, alternatives, wire formats, startup, failure and shutdown. Contracts §§1.5, 3, 5.4, 6, 7, 9, 11 and 19.3 updated.

**Tests** (all in CI unless noted)

- Clock models (core): ideal ≡ `IdealClockMap` bit for bit; frequency error and aging; table continuity, monotonicity and seeding; GPSDO holds the error (< 150 ns, against > 25 µs free-running); coherent 10 and 8 MS/s grids give identical instants; exact inverse at knots; timestamp models; construction errors.
- Analytic, through the full pipeline (`iqsim-runtime/tests/receiver_clock.rs`): two receivers on one mast see a CW tone 1 MHz off centre. Receiver b (100 ns late, 1 ppm fast, LO coupled) differs from a by exactly Δf·(offset − yθ) − f_c·yθ (residual 4.6·10⁻⁵ cycles over a 1.09-cycle drift). A third receiver with only a +1 µs independent timestamp has identical samples and a SigMF datetime and truth label 1 µs later. A sample-counter timestamp labels oscillator time. A pulse through `OscillatorClockMap` arrives at (T − offset)/(1 − y)·F_s within 5·10⁻⁵ samples for ±10 ppm and 37 ns. Coherent 16 and 10 MS/s channels of one receiver with a random-walk oscillator agree within 3.9·10⁻⁵ cycles at their common instants, while the error departs 0.85 cycles from a line.
- Impaired-clock geolocation (prompt 13's case, `reference.rs`): a GPSDO-disciplined 0.4 ppm oscillator 40 ns late, coupled LO, sample-counter timestamps +3 µs. 12/12 fixes within budget (normalized RMS 0.68), and every decoded reply label is 2.96 µs later than in the ideal run, within 3.5 ns.
- Tap isolation re-run with receiver oscillator offset, ppm, aging, random walk with GPSDO, an independent LO and a timestamp clock. The antenna-port hash never changes. The virtual-receiver hash changes for every sampling or LO impairment, and not for the timestamp.
- Strict framed (`iqsim-io/tests/zmq_framed.rs`, 10 tests, stable over 10 consecutive runs): exact hash after the handshake with a final acknowledgement; fan-out with independent sessions; missing consumer; unknown consumer; slow consumer; disconnect; lost ACKs covered cumulatively; ACKs that stop; reconnect refused; missing END_ACK. All use protocol synchronization, with no startup sleeps.
- Runtime (`network_sinks.rs`): SigMF, strict, VITA-49 and preview carry identical samples, and replay re-hashes them. A missing consumer fails the run with no manifest. A slow consumer fails a real-time run. A stalled preview subscriber (HWM 1) never stalls required output, and whatever does arrive is whole recorded blocks in order. CLI: `sim receive framed` against `sim run` (same hash as SigMF, raw IQ equals the data file), exit 4 for a missing consumer, usage errors.
- VITA-49 (Codex, extended): codec round trips and fixtures against the independent parser; injected loss, reordering, duplicates and count wrap; strict failure; loopback round trips (these needed a socket, so I ran them here, since Codex's sandbox could not bind UDP).
- GNU Radio (`iqsim-io/tests/gnuradio.rs`, runs when GNU Radio is installed, otherwise reports a skip): real gr-zeromq blocks. The PULL source gets exact samples plus `rx_time`/`rx_rate`/`rx_freq` from the bridge, and the SUB source gets whole cf32 preview blocks. GNU Radio 3.10.12 here lacks pyzmq, which only `probe_manager` imports, so the test supplies an empty stub module.
- Lint tests for every new field and message.

**Measurements** (Apple M2 MacBook Air, release, loopback, sender and consumer in one process; `cargo test --release -p iqsim-io --test throughput -- --ignored --nocapture --test-threads 1`). Reference load: two 10 MS/s ci16 channels, 1 ms blocks (40 kB per channel block, 80 MB/s).

| Transport | Result |
| --- | --- |
| Strict framed, TCP, unpaced, window 8 / 32, ACK every block | 236–247 MB/s = **2.9–3.1× reference** |
| Strict framed, IPC, unpaced | 203–259 MB/s = 2.5–3.2× |
| Strict framed, ACK every 8th block | 240–250 MB/s (ACK count 748 vs 5997, same rate: ACKs are not the bottleneck) |
| Strict framed paced at reference, per block (both channels) | p50 305–315 µs, p99 366–635 µs, max 0.85–1.8 ms; window wait 0.1 ms in all |
| DATA→ACK round trip, window 1, TCP | p50 237 µs, p99 305–352 µs |
| Slow consumer (2 ms per 1 ms block, window 8, 20 ms deadline) | fails at block 20 after 33 ms with `AckTimeout`, as designed |
| VITA-49 paced at reference, MTU 1500 | 56 000 packets/s, 81.1 MB/s on the wire (1.38 % header and context), 100 % received, 0 gaps |
| VITA-49 paced, MTU 9000 | 10 000 packets/s, 80.2 MB/s (0.25 % overhead), 100 % received |
| VITA-49 unpaced sender, MTU 1500 | 138 MB/s = **1.7× reference**; loopback receiver kept 100 % |

- **Where the time goes.** SHA-256 runs at 342 MB/s on this machine. `sha2` uses its software path on aarch64 unless its `asm` feature is enabled. Each end hashes every byte (the END_ACK proof), so the hash is about 75 % of the paced per-block cost. On the x86_64 target, `sha2` uses SHA-NI where the CPU has it. Framing overhead is 72 bytes per block (0.18 %) and an ACK is 26 bytes.
- **Copies.** The runtime makes one LE byte copy per stream block. ZMQ copies each frame once into its message (removing two redundant payload copies in the sender changed the rate by under 5 %). Queued memory per consumer is at most `window_blocks` blocks plus the HWM. The VITA sink views the interleaved samples as pairs without copying (`as_chunks`) and does one `sendto` per packet.
- **Required headroom.** I require ≥ 2× sustained headroom for the strict sink at the reference load, to absorb jitter on a shared host, and ≥ 1.5× for VITA-49. Strict meets it (≈ 3×). VITA-49 meets it on loopback (1.7×), but a real NIC and two consumers per stream would consume most of that margin. Use MTU 9000 where the network allows. The target host still has to be measured.

**Decisions and deviations**

- **Receiver-wide clock tables.** The prompt 6 per-channel `clock`/`lo` `fixed_offset` models remain and apply on top. A receiver without the new tables keeps the ideal map and timestamps bit for bit, so no sample, truth or behavior golden changed and nothing was blessed. Only the resolved-scenario hash changes (resolver 9).
- **Ack deadlines.** In real time, a block's acknowledgement shares its delivery deadline. The window lets `deliver` return before the ACK, and the deadline is enforced at the next block and at end of stream. A matching END_ACK confirms every block. Offline uses `operation_timeout`.
- **Disconnect detection** uses `ROUTER_MANDATORY` send errors, ZMTP heartbeats and ack deadlines. A socket monitor was tried and dropped: its DISCONNECTED events also fire for rejected strangers, and they race with a clean END.
- **VITA-49 packet budget.** My spec said seven header words. The header is five (no class id), so a packet carries 363 sc16 or 181 cf32 samples at MTU 1500, not 361/180. Fixed in code, tests and docs. VITA timestamps floor the sub-ps fraction.
- **Context.** Gain is the fixed front-end gain; AGC changes are not reported. Context version stays 1. The CONTEXT message exists, but v1 never changes settings mid-run.
- **Preview** sinks are not manifest outputs. A preview sink carries exactly one stream (lint).
- Phase noise is still a stub (`PhaseNoise::None`).
- Traffic budgeting per resource (§8) for network sinks is left to `sim dry-run`.

**New dependencies**

- `zmq` 0.10.0 (MIT/Apache-2.0) in `iqsim-io` only, and as its dev-dependency for tests. It binds libzmq: ROUTER/DEALER, PUB/SUB and PUSH with `ROUTER_MANDATORY`, HWM, heartbeats, and TCP and IPC with one API. That is what the strict protocol and the GNU Radio interoperability need. Writing these in house means reimplementing ZMTP or a custom TCP framing with reconnection, backpressure and IPC, and losing gr-zeromq compatibility. `zmq-sys` 0.12.0 always builds libzmq from source via `zeromq-src` 0.2.6+4.3.4, which bundles **libzmq 4.3.4 (LGPL-3.0 with the ZeroMQ static-linking exception)**, compiled with `cc` (needs a C++ compiler; no cmake, no network). Transitive build-time crates: `system-deps`, `cfg-expr`, `target-lexicon`, `version-compare`, `pkg-config`, `heck`, `toml` 0.8 / `toml_edit` / `toml_datetime` / `serde_spanned` / `winnow` (second versions next to the existing toml 1.x), `dircpy`, `walkdir`, `same-file`, `jobserver`, `bitflags`, `smallvec`, `winapi-util`/`windows-sys` (Windows only). 22 new lockfile packages, all MIT, Apache-2.0, Unlicense or Apache-2.0-with-LLVM-exception.
- **Offline build verified.** `cargo vendor --locked` (117 crates), then `cargo build --release --offline --locked -p iqsim-cli` with the vendored source replacement and network disabled: it built `sim`, libzmq included, in 37 s.
- `iqsim-io` dev-dependency on `iqsim-testtools` (independent VITA-49 parser).
- **New internal edges:** `iqsim-cli → iqsim-io` (reference consumers and bridge) and `iqsim-cli → iqsim-core` (reported-time formatting). Both were already transitive through the runtime. `cargo xtask deps` passes.

**Review (Codex, read-only) and fixes**

Codex reviewed the finished prompt (6 P1, 11 P2, 2 P3). Each fix below has a regression test that fails when the fix is removed (checked for the two framed tests by disabling the checks).

- *Strict delivery.* A late ACK used to erase its expired record. Now an ACK or END_ACK that retires a block after its deadline fails the sink. An END_ACK before END used to be stored and to clear the window. Now it is refused, as are a second or mismatched one, which are checked on arrival. A block larger than `window_bytes` used to enter an empty window; it is now an error. ACKs are checked against what each consumer was sent, not the global count. One service pass handles at most 256 messages, so a flood cannot hold the sender past its deadlines. The framed finish keeps its own `operation_timeout` inside the shared finish deadline.
- *Reference consumer and bridge.* The consumer acknowledged a block before returning it, so the GNU Radio bridge confirmed blocks before forwarding them. Now the ACK goes out at the next call, after the caller has handled the block. Its sends have a timeout, and it lingers long enough to flush the END_ACK. A connection lost after ACCEPT now ends its session ("connection lost"), detected by a socket monitor and heartbeats. libzmq's automatic reconnect could otherwise resume the session transparently. Disabling reconnection (`RECONNECT_IVL = -1`) was tried first, but it also stops the initial connect from retrying while the simulator is not bound yet, which the runtime test caught. The bridge docs now say the guarantee ends at its PUSH queue (4 messages plus socket buffers).
- *VITA-49.* Packet and context timestamps were nominal offsets from each block's first label, about 100 ns off by the end of a 1 ms block at 100 ppm. Now each packet is labelled through the clocks at its own first sample (`Vita49Sender::send_block_clocked`). The checker's default tolerance adds 2⁻⁸ of the predicted spacing, so an impaired but lossless stream passes strict reception. A lost first data packet is now a gap, judged against the initial context's label and count 0.
- *Clocks.* An oscillator-coupled LO above 2³¹ Hz (2.147 GHz) failed to build because it used `OffsetFrequency`. The new `carrier_phase` gives an exact modular f_c·e for any carrier (tested at 2.4 GHz end to end, and at 31 GHz). The stochastic inverse now clamps its first guess to the table, which fixes `ClockSpan` at the last knot of a slow oscillator. Every oscillator table now covers the largest offset of any receiver plus 2⁻⁸ for lag: behavior records arrivals at every receiver up to the latest horizon, so one receiver's table could run out on another receiver's offset. Sample-counter labels of known samples are exact (`label_sample`); a +1 ppm label at 1 ms used to floor 1 ps early. Aging uses the full Q64.64 θ.
- *Consumer knowledge* listed `<sink>/<stream>.sigmf-data` for network sinks, which write no files. It now lists SigMF recordings only. This does not change existing goldens.
- *Reconnects (decided by the user after the review).* The protocol now requires a READY on every connection, a reconnect included. The sender counts successful ZMTP handshakes (socket monitor, a stable libzmq event) against READY messages from any peer. After ACCEPT, a new connection unannounced for 2 s fails the sink, and `finish` waits out any that is still pending. Before ACCEPT only `startup_timeout` applies, and connections still silent at ACCEPT are tolerated. The first version enforced the 2 s limit during startup too, so a consumer that connects early and announces itself after its own setup failed startup. The test `a_consumer_may_announce_itself_late_before_accept` covers that case: READY after 3 s, under a 10 s startup timeout. The operational consequences (silent ZMQ peers, matching on totals) are in `docs/transport.md`. A READY from an accepted consumer already failed the session as a reconnect. So a consumer that silently resumes over a new connection now fails the run. Before, it was confirmed as delivered, and the test `a_silent_reconnect_fails_the_sender` shows exactly that with the check disabled. Trade-off: any ZMQ peer that connects and stays silent, including a duplicate consumer name refused by the ROUTER, fails the run. Raw TCP probes do not count. Found while writing the test: a just-attached ROUTER connection becomes routable only after the sender has handled its socket a few times, so a send right after a quiet reconnect fails with `Disconnected`, which is also a failure, as it should be.
- *Not changed: trajectory horizon and tap isolation.* The trajectory horizon includes receiver clock margins, and the length of a straight-flight extension sets its node placement. So a virtual-receiver clock offset can change the discretization of an automatically extended trajectory that an antenna port also observes. This was not confirmed as a hash change. It predates this prompt: prompt 6's per-channel `fixed_offset` clocks already widen the horizon. Fixing it means building extensions on a fixed absolute grid in `iqsim-geo`, which could change trajectory goldens. See open question 5.

**Open questions**

1. **libzmq license.** The bundled 4.3.4 is LGPL-3.0 with a static-linking exception. libzmq 4.3.5 is MPL-2.0, but no `zeromq-src` release bundles it yet. Is that acceptable for distribution, or should we link a system libzmq 4.3.5 on RHEL 9 (zmq-sys can't do that today), or switch the strict sink to the plain-TCP framing behind the same interface?
2. **SHA-256 on aarch64.** Enabling `sha2`'s `asm` feature (adds `sha2-asm`, a C/assembly build) would roughly triple hashing speed on Apple silicon. It isn't needed on the x86_64 target. Should we add it for development machines?
3. **Two hashes when SigMF and a network sink share a stream.** Each sink hashes the same bytes independently. Sharing one per-stream hash would save a hash pass but couple the sinks. I left them independent.
4. **Target measurements.** Framed and VITA throughput on the T1000 host's real NIC, with the actual geolocation consumer and GNU Radio flowgraph, are still to be done.
5. **Trajectory extension and the antenna port** (review, predates this prompt). Should straight-flight extensions be built on a fixed absolute node grid, so that how far a trajectory is extended (which depends on virtual-receiver clock offsets) cannot change its discretization inside the run? Needs a check of whether any golden moves.

## Prompt 16 — Control plane, durable event log and replay (2026-12-18)

**Built**

- `iqsim-contracts::control` defines the v1 operator protocol, `CommandHandler`, `StatusProvider` and the service interface. As confirmed by the user, the envelope is `{schema_version, msg_type, client_session_id, id, payload}`. Updated contracts §§1.5, 4, 6, 7, 9, 10 and 16. `cargo xtask schema` writes [control.schema.json](control.schema.json) and the existing scenario schema. A test rejects a stale published control schema.
- `sim run --realtime … --control ENDPOINT [--telemetry ENDPOINT]` and its offline counterpart bind a mandatory ROUTER and optional operator PUB in `iqsim-control`. The CLI wires the adapter to the runtime. The run waits for Start after sink setup. [Operator examples](transport.md#operator-control) cover requests, retry and recovery. Status returns the last publication sequence, optional original ack, entity states, recent reception powers, separate render and behavior progress, C, command delay, delivery margins, failed sends and underruns.
- The scheduler serializes global ingress, semantic validation, append and sync, insertion and the bounded reply attempt with reservations. A failed reply leaves the result available by session and id. Rejected commands and duplicates also get durable records. A failed journal is fatal. The manifest identifies the complete privileged `run/events.jsonl`, including pending changes, final C and delivered output boundaries. Uncontrolled runs keep their existing format. Replay verifies hashes and preflights the journal with behavior before any render call. It restores accepted actions at their logged reservation count, effective time and ingress number. This reproduces the same immutable work inputs at a different pace. Canonical truth includes unique commands and outcomes. Wall timings and retry diagnostics stay separate.
- Scheduled behaviors support enable, disable, removal, primary power and carrier changes. Mode A squawks can change at runtime. A retune splits the transmit timeline so one receive block can contain pulse trains at both frequencies. Every train keeps its own parameters. Continuous paths split on emission-side boundaries mapped by light time. New named sources can be CW or band-limited Gaussian noise using Philox stream kind 5. Maneuvers append straight, speed or turn-to-heading primitives to a flight. The engine updates unprocessed receptions and stored arrival windows with the revised link model, preserving event identities. Already reserved jobs retain their scene and emissions.

**Decisions and deviations**

- The handler traits and schema live in contracts, concrete admission in runtime, and sockets in control, consistent with §9. There is no runtime ↔ control edge.
- Dynamic entities in v1 are emitters attached to an existing platform origin. Sensor channels, platform creation and arbitrary behavior plugins are outside this command format. Names remain reserved after removal. Stop closes admissions, drains whole blocks through the first commit horizon reaching the requested stop, and reports exclusive per-stream output indices. A started run includes at least one block. Accepted changes at or beyond final C stay pending. The configured scenario duration stays in the manifest and the drained counts are in truth and output records.
- The first scripted retune missed a delivery deadline while rebuilding pulse tables inside admission. A run now shares immutable response data by complete response key. Frequency changes and noise injection warm caches before entering admission. The actor validates again against the latest C and accepted timeline. A fitted Doppler offset distinct from the prepared nominal and initial offsets gets its own table during work-list preparation as in §19.
- No golden file changed. Replay with a log incurs a behavior preflight pass. Each admission validates the prospective timeline including already accepted future changes, which favors correctness over high command rates.

**Verification**

- The CLI integration test uses real DEALER and SUB sockets during a three-worker paced run, retunes a scheduled source after lookahead, retries an ack, recovers the result by status, applies equal-time changes in order, rejects an unknown target and stops with a future disable pending. A single-worker replay matches the recorded sample, canonical truth and export hashes. Missing and changed journal bytes, a rehashed inconsistent ingress, changed scenario bytes and an incomplete run fail. Existing replay tests cover changed and missing external assets.
- Runtime tests exercise a failed reply followed by concurrent retries and reservation, permanent removal, a retune with more than 20 ms of propagation, unchanged committed trajectory samples, valid and invalid squawks, CW addition and removal, power changes and reproducible noise. Strict decoding tests cover malformed envelopes and payloads. The 13 documented requests were decoded with the native adapter.
- `cargo xtask schema`, `cargo xtask ci` and `git diff --check` passed. Local IPC and loopback tests needed execution outside the socket-restricted sandbox.

**Dependencies**

No new packages or internal edges. All direct additions reuse pinned workspace crates with zero additional transitive packages. `schemars` 1.2.3 (MIT) in contracts derives the public schema from the Rust types to avoid manual schema drift. `serde_json` 1.0.154 (MIT or Apache-2.0) in control uses the existing typed JSON codec. `zmq` 0.10.0 (MIT or Apache-2.0) in control and as a CLI test dependency supplies native routing, socket deadlines and a real reference peer without implementing ZMTP. The vendored libzmq license and build footprint remain as recorded for prompt 15.

**Open questions**

The range tool and target-host command load have yet to be measured. Operator sockets assume a trusted interface. The cost of large command histories, cold response tables and durable sync under simultaneous full-rate delivery should be measured on the deployment machine.

## Prompt 16 review — Admission, switching and replay (2026-12-18)

**Fixes and decisions**

- Dropped empty emission intervals before preparing scenes. The regression for a CW power command at `i64::MAX` failed on block zero before the fix. Both taps now match the uncontrolled run for all ten blocks of `minimal.toml`, the power stays unchanged and the journal counts the pending command. Future requests remain valid.
- Exact retries return the original durable ack. The same session and ID with a different decoded action, parameter or requested time now returns a protocol error. It leaves the journal, original result and next ingress untouched. Replay rejects a mismatched duplicate even if it carries the original ack. Updated contracts §§4, 6 and 7 and the operator guide. The wire shapes are unchanged.
- Released the commit lock and reservation priority gate before the reply callback. Sync, final validation, in-flight link refresh and insertion remain serialized with reservations. Ordered rendering and delivery now report progress through a separate lock. Each scene revision prepares initial pulse tables once per channel and carrier per stream, since power changes share the same geometry and edge shapes. Added operator lock times to privileged telemetry (§19).
- Tightened operator-supplied power to 0–1 MW and turn bank magnitude to 0.01–60° (§7). The power ceiling reduces peak voltage at the old limit by a factor of 1,000 while allowing the reference radar powers. The bank ceiling limits the coordinated-turn lateral acceleration to about 1.73 g. This keeps admission bounded compared with simulating every future block. Geometry refinement, aggregate headroom and antenna-port clipping remain scene-dependent and can still fail at render time.
- **Declared approximation to pre-sampling filtering (§5.1).** For CW and continuous sources the tap response applies within each interval. Add, injection, enable, disable, power, retune and removal still gate the filtered segments abruptly at the retarded sample boundary. This can alias and omits the response transient. The operator guide flags the limitation for spectral measurements. A full transition model would need the response across the boundary, including its lead and tail. Scheduled pulses retain their edge tables.
- Raised the injected Gaussian peak to 6.72 for the lossless pre-filter cull (§1.5). CLI help now lists control and telemetry under both pacing modes.

**Validation and measurements**

- `cargo xtask ci` and `git diff --check` passed. The IPC and loopback tests required local socket access outside the sandbox.
- Two distinct power changes race a reservation, with ingress and effective time checked against the observed boundary. Verified journal replay reproduces all sample blocks and behavior truth. Tests also cover the released lock in a failed reply callback, command limits, the noise bound, conflicting ID reuse, replay rejection, CLI help and telemetry. The native DEALER test confirms an attempted Stop under a retune ID fails and the original ack is still recoverable.
- Run `cargo test --release --locked -p iqsim-runtime --test realtime reference_control_admission -- --ignored --nocapture` alone. The harness uses the operator handler, a synced journal, eight workers and real SigMF delivery for the 1.2 s reference scenario with two 10 MS/s channels, 1 ms blocks and default deadlines. Excluding Start, it issues 50 squawks, 48 power changes, one cold retune and one maneuver, one command per ten delivered blocks. Preparation can leave several commands due at once.
- Early attempts hit delivery timeouts during the burst after the retune. Separate progress reporting and eliminating repeated Doppler warmup across power epochs let three consecutive local arm64 release runs complete all 1,200 blocks. Across those runs the commit lock held for 5.14–5.43 ms at p50, 8.61–10.62 ms at p99 and 10.19–12.45 ms maximum. The retune took 113–135 ms including speculative preparation, of which 5.56–7.37 ms held the lock. A single admission still spans multiple block periods. The measurement excludes socket delivery and is specific to this host and storage.

**Dependencies and deviations**

No new dependencies, internal edges or golden changes. Prompt 16 made a deliberate exception to the one-crate heavy-dependency rule for `zmq` 0.10.0. Both `iqsim-io` (IQ transport) and `iqsim-control` (operator sockets) own native adapters. The CLI uses it directly only for tests. Sharing the existing pinned binding keeps the adapters independent and avoids a new dependency between them. The license and vendored build footprint remain as recorded for Prompt 15.

**Open questions**

Measure longer command histories and storage sync latency on the deployment host. Determine whether operator switching requires filtered transients for the intended spectral measurements.

## Prompt 16 review follow-up — Group commit and admission duty cap (2026-12-18)

**Measured first**

- Instrumenting admission in the release reference harness showed where the lock time goes: `sync_all` on the journal took 6.4 ms at p50 and up to 16 ms (on macOS it is a full device flush), `Changes::prepare` 0.66 ms at p50 and the write about 17 µs. The sync is required by contracts §4, so the fix had to bound how often it runs and how much of wall time admission can take, not remove it.
- A flood harness (one command per poll, as fast as admission answered) failed the unmodified reference run with `DeliveryTimeout` at block 86 after 41 commands. Admissions had priority over reservations, so back-to-back commands starved the block producer.
- The first command after Start held the lock for about 620 ms: it built the cold pulse edge tables under the lock, racing the scheduler's own warm-up. The earlier harness hid this because its first command came after ten delivered blocks.

**Built**

- **Group commit.** `CommandHandler::handle_batch` (contracts, default: one at a time) takes requests already queued. The runtime admits them in lock holds and makes one `sync_all` per hold, before releasing the lock and before any reply, so the §4 ordering is unchanged: durable before an ack, and before any stage advances across an effective time. `Session::append` now only writes and `Session::sync` makes everything written durable, including the final record at sealing. A failed sync turns that hold's acks into errors and poisons the run. A hold stops taking requests after 2 ms; the remainder use later holds.
- **Duty cap.** The next operator hold waits until the previous hold's duration has passed since it ended (`duty_cap_wait`), so admission takes at most half of wall time and reservations take the lock freely in between.
- **ZMQ adapter.** Each poll drains up to `MAX_BATCH` = 16 already queued requests without waiting, answers malformed ones immediately and passes the rest to `handle_batch`.
- **Early table warm-up.** The initial pulse tables (`prepare_tables`, shared with the scheduler) are built before the control socket is polled.
- **Telemetry.** `admission_lock_ns` is now per lock hold (one sync each). New `journal_syncs`. `admission_ns` stays per command.
- **Scene invariants.** `debug_assert!`s in `SceneBuilder::set_epoch` (no empty epoch) and before the per-block epoch filter (a continuous epoch without split points must span the whole run). With the empty-interval filter in `Changes::prepare` commented out, the `i64::MAX` regression test now panics on the assertion.

**Results (release, development Mac, reference scenario, eight workers, three runs each)**

- Flood, one request per poll: completes all 1,200 blocks with 93–94 commands; hold p50 5.7 ms, max 10–19 ms; minimum delivery margin 42 ms. The same flood failed before at block 86.
- Flood, 16 requests per poll: 225 commands in 79–81 syncs; hold p50 7.2 ms, max 12.6 ms; minimum delivery margin 43 ms.
- Scripted admission harness (100 commands at one per ten delivered blocks): 75 holds for 100 commands; hold p50 5.3–5.4 ms, max 9.8–12.5 ms. The harness now hands every due command to `handle_batch`, as the adapter does with a backlog. Sent one at a time it fell behind schedule (94 of 101 by the end of the run), because a strictly synchronous client is now limited to about one command per two hold durations.
- Trade-off: wall-clock admission latency per command rose from about 6 ms to 12 ms at p50, because of the duty-cap gap. Effective times are unaffected, since C is already ahead by the latency budget.

**Tests**

- `queued_requests_share_one_sync_and_reply_after_release`: one batch of two admissions, a conflicting id, a malformed request and a status query against a real journal file gets one reply per request, one sync for the hold, both records on disk before either ack, and the lock released during replies.
- `duty_cap_leaves_the_lock_free_for_as_long_as_it_was_held` covers the wait computation.
- The CLI test pipelines three commands over a real DEALER socket without waiting, and checks consecutive ingress numbers and that the conflicting-id hold needed no sync.
- `reference_control_flood` (ignored, release, run alone) runs both flood modes.
- `cargo xtask ci` passed.

**Open questions**

- Measure `fdatasync`-backed `sync_all` on the RHEL 9 target storage. The 2 ms hold budget and the one-half duty ratio are conservative defaults for this host, not tuned values.
- The sync-failure path (acks converted to errors) is covered by inspection only; injecting a failing sync would need a test hook in the journal.

## Prompt 17 — Libraries and templates (2026-12-19)

**Built**

- **Library items** (`iqsim_scenario::library`, contracts §20). Five kinds, each a TOML file `<root>/<kind dir>/<name>.toml` holding `schema_version = 1`, an optional `description` and one kind table: platform templates (`platforms/`, airframe, mounts and default emitters), antennas (`antennas/`), waveform presets (`waveforms/`), receiver profiles (`receivers/`) and emitter presets (`emitters/`, covering interrogator and transponder presets). A scenario references them by name: platform `template`, emitter `preset`, receiver `profile`, `[[antennas]] preset`, and bare antenna or waveform names that are neither declared nor built in.
- **Expansion on the TOML tree, before the strict parse.** `load(text, name, base, search)` merges items under the referencing tables (`toml::de::DeTable`, spans kept) and then runs the usual typed parse and `validate`, so every existing check applies to the expanded scenario. `Sources` gives each library file its own range of the span space, so a diagnostic names the file and line that supplied the value (scenario or library file). Nested references (a template's mounts naming library antennas, a preset naming a waveform preset or control antenna, a library array naming its element) resolve over repeated whole passes, at most 64. Only the final pass's diagnostics and used files count.
- **Merge rule.** The referencing table wins. Tables merge key by key. Non-empty arrays of tables with a string `name` (mounts, channels, a template's emitters) merge by name: the library's order first, then the scenario's new names. Everything else, including arrays of scalars and an empty array, is replaced, so `mounts = []` clears a template's mounts. A template's emitters become top-level emitters named `<platform>_<name>`, placed after the scenario's own. Library antennas are appended to `[[antennas]]` in order of first reference.
- **Resolution order.** Only the scenario's `[library] paths`, relative to its real directory, in order. The first root that holds the file wins. Names declared in the scenario, `isotropic` and the built-in waveforms are never looked up. Names are plain identifiers. Items cannot set their own name, position or reference key, and cannot reference files.
- **Manifest and replay** (resolver 10). Every item used is a `library_item` asset (`<kind dir>/<name>`, format `iqsim-library/1`). The resolved scenario records the items' sizes and hashes (not their paths) and the SHA-256 of the canonical expanded scenario. A run writes `run/expanded_scenario.json` and `run/library/` (a byte-copy bundle). The default replay verifies each item at its recorded path and re-expands on the scenario's paths, requiring the same asset list. So changed content, a removed file, or a new file earlier on the path (even with the same bytes) is rejected before rendering. `sim replay --library-bundle <dir>` (`replay_with`) verifies every recorded item inside `<dir>` and expands from `<dir>` only.
- **`sim new --template <name> <dir>`** (and `--list`, `--library <dir>`) instantiates scenario templates from `<root>/scenarios/`. Roots are searched in this order: `--library`, `$IQSIM_LIBRARY_PATH`, `<exe>/../share/iqsim/library`, then the workspace `library/` in development builds. Library paths and every other relative file path become absolute, and `metadata.name` becomes the directory name, by span edits that keep comments and layout. The result must lint before `<dir>/scenario.toml` is created with `create_new`. `sim lint` resolves the library too.
- **Starter library** (`library/`, with README): `generic_transport` and `generic_business_jet` templates (airframe primitives, top and bottom L-band blades on `l_band_blade`, default `xpdr` transponder); `ssr_site`; `lva_sum` and `lva_control`; `ssr_terminal` and `ssr_enroute` interrogator presets; `mode_ac_transponder`; `dual_1030_1090` and `wideband` receiver profiles; `pulse_1us`; the `terminal_area` scenario template.
- **Reference scenario converted.** `examples/reference_modeac.toml` now uses `ssr_site`, `lva_*`, `ssr_terminal`, `mode_ac_transponder` and `dual_1030_1090`. `crates/iqsim-runtime/tests/library.rs` checks that it resolves to exactly the scenario it replaced (the old file is kept as a fixture). Its sample and truth goldens are unchanged, and no golden was blessed.
- **Schema.** `schema/scenario.schema.json` now describes authored files. It has `Authored{Platform,Emitter,Receiver,Antenna}` definitions with the reference keys and partial tables that keep `name` required. The full requirements apply when the reference is absent, and so does a partial `pulse` (a waveform preset can supply it). `StandalonePlatformEmitter` requires complete emitters on a platform without a template.

**Tests**

- Scenario crate (`tests/library.rs`, 14 tests, plus a `Sources` unit test):
  - Expansion of every kind, ordering and the reported item list.
  - First root wins; declared names and built-ins are never looked up; an explicit search list.
  - The merge rule, including clearing an array.
  - Waveform presets; nested references; a template emitter name collision.
  - Diagnostics in library files (parse, unknown field, semantic check).
  - Every file-format and forbidden-key error.
  - Missing items, missing paths and non-directory paths.
  - Template instantiation, including a path that contains `'`.
  - The schema structure.
  - The whole starter library in one scenario, checking every shipped file is used.
- Runtime (`tests/library.rs`):
  - The converted reference matches the inline fixture.
  - Manifest assets match the files and the bundle copies, and the expanded hash is recorded.
  - Replay rejects changed, shadowing and removed items.
  - A bundle replays after the library breaks and also from a copy. A changed or missing bundle item is rejected, and so is a bundle linking outside itself.
  - A case-folding name collision fails the run.
- CLI (`tests/library.rs`):
  - `sim new` creates a scenario that lints, runs and replays from the library and from its bundle. A tampered bundle is rejected.
  - Errors for a non-empty directory and an unknown template.
  - `--library` precedence and `--list`.
  - `sim lint` reports errors in library files and follows symlinked scenarios like `sim run`.
- Existing test changes: `examples_lint_clean` now loads every example through the library, and `reference.rs` points its scratch copy at the workspace library.

**Codex review.** A read-only Codex review found real gaps. All are fixed, with regression tests:

- A bundle could link outside itself.
- `sim new` could truncate a file in an unreadable directory, and had a check-then-write race (now `create_new`).
- `sim lint` and `sim run` took relative library paths from different directories for a symlinked scenario.
- A template's emitters could carry `iq_file`.
- A path-like waveform name bypassed the library check.
- Templates with other relative file paths broke once copied.
- Case-folding collisions silently left an incomplete bundle.
- `u64` values above `i64::MAX` became strings in the expanded JSON.
- The schema rejected valid waveform-preset overrides and accepted nameless merge entries and incomplete standalone platform emitters.
- Integration tests lacked `#![forbid(unsafe_code)]`.

One P3 finding is open: when a library's vector (for example `lever_arm`) is merged with a scenario override of one component, an error in the library's component is reported at the merged table's span, which is in the scenario.

**Deviations**

- Emitter presets cover the plan's "interrogator presets". An interrogator or transponder preset is an emitter preset whose `behavior` selects it, so one kind serves both.
- Library items cannot reference files (pattern grids, airframe files, IQ recordings). Their base directory and bundle layout would need defining, and the starter library needs none.
- Runs search only the scenario's `[library] paths`. There is no environment or command-line search path, so the hashed scenario bytes fix the resolution. `IQSIM_LIBRARY_PATH` is used only by `sim new` to find templates.
- The reference aircraft keep inline platforms rather than `generic_transport`. The template's airframe and blade mounts would change the reference geometry and its goldens. `thermal_noise = true` stays explicit in the reference channels for the same reason.
- The JSON Schema is advisory for library references (it cannot see item contents). `sim lint` is authoritative.

**Dependencies.** None added. `iqsim-scenario` now reads library files with std. No new internal edges.

**Open questions**

- Should library files get a JSON Schema of their own (one per kind, built from the `Partial*` definitions)?
- What base directory and bundle layout should file references inside items use, if they are allowed later?
- Should shadowing (the same item in two roots) be a lint warning?
- The `jsonschema` cross-check of examples against the schema was run by hand (Python) and is not in CI.
- Should spans be kept per vector component after a merge (the open P3 finding above)?

## Prompt 18 — Full lint and dry-run (2026-12-19)

**Built**

- **Actionable diagnostics** (`iqsim_scenario::Diagnostic`). Diagnostics now have a `severity` (error or warning) and an optional `help`, rendered as `  = help: …` after the caret. An unknown reference lists the declared names of its kind (or says none are declared). A duplicate name says which kinds share the namespace. An unused mount, a bad headroom and every new advisory carry help. The scenario's MTL check now points at the MTL value, not the emitter name: `Emitter.power` and `mtl` keep their spans.
- **Advisories** (`iqsim_scenario::advise`, contracts §21.2). Warnings for:
  - unattached `[[antennas]]` entries and unused scenario mounts;
  - emitters, receivers and antenna ports without a mount (help: name the platform's mounts, or declare an explicit isotropic mount, which renders bit-identically, checked by hand on `minimal.toml`);
  - overlapping channels of one receiver (exact, in doubled µHz, with a note at the other channel);
  - values outside the cited plausibility table (`PLAUSIBILITY`: transponder power and MTL, SSR power and PRF, any emitter power, noise figure, gain), for example a 10 W transponder.

  Library shadowing (the same item in a later root) is a warning at the winning file (`Loaded::warnings`), which answers prompt 17's open question.
- **Output/resource budget** (`iqsim_scenario::budget`, contracts §8), counted block by block over one second as the sinks send it (see the review notes below for the exact VITA-49, TCP and decimation rules).
  - Per sink: payload, framing and packet overhead, and acknowledgements. Strict framed ZMQ counts 72-byte IQSF headers and ZMTP frames, TCP segmentation at a 1448-byte MSS with Ethernet framing, delayed TCP ACKs and IQSF ACKs inbound. VITA-49 counts packets at the sink's MTU with VRT, UDP, IP and Ethernet headers, plus context packets. Preview counts one message per block. Fan-out copies (one per consumer) are counted too.
  - Emitter-partition transfers (16 B per complex sample per partition), summed on named NICs, disks, USB controllers and PCIe links. `budget_with` takes the partitions prompt 21 will supply.
  - New `[[resources]] headroom` field (0–0.9, default 0.1). NICs and PCIe are checked per direction, disks and USB on the sum.
  - Per-sink and per-resource tables. Over budget is an error in real time and a warning offline; the warning gives the slow-down and flags UDP/PUB sinks that pacing cannot protect. An unknown capacity, or a sink with no resource, is unverified, with a measurement command per kind. Remedies are tailored: cf32→ci16 only for cf32 sinks, fan-out only where there are copies, "move a sink" only when several share the resource.
  - `vita49::CONTEXT_PACKET_BYTES` (60) was added to contracts.
- **`sim run --realtime` refuses a known overload** (`RunError::Budget`, exit 1) before opening sinks or creating the output directory.
- **`sim lint [--realtime|--offline] <FILE>`** prints errors, warnings, library shadowing, advisories and the budget. Summary: `FILE: ok`, `FILE: ok (N warnings)` (exit 0) or `FILE: N errors, M warnings` (exit 1).
- **`sim dry-run [--realtime|--offline] [--json] [--bin <SECONDS>] <FILE>`** (`iqsim_runtime::dry_run`, contracts §21.3).
  - Mechanism: `Pipeline::new_survey` builds work lists for every stream (with or without sinks) and `survey_step` advances behavior and builds the next block's lists without rendering.
  - Per link: band (pass/transition/stop), visible intervals in bins (path at or above the ¼ LSB cull threshold), peak power at the target plane (×|H(f_off)| for pulsed and sampled emissions, whose response lives in edge tables and kernels), peak SNR against k·T₀·F·B_n with B_n = ∫|H_rx|², and dBFS.
  - Per target: noise floor, full scale, a clip check (always-on links summed plus the strongest pulse), fit segments and splits by reason, and render cost (path-samples per second by emission kind; pulses within their extents; dense).
  - Also reported: out-of-band emitters (with the nearest target), silent in-band links (one warning per emitter channel; a transponder with no interrogator is called out), terrain coverage as a stub, and the budget.
  - Output is text, or JSON (`iqsim-dry-run/1`), with every diagnostic located and with help. The reference dry run takes about 1 s in release and 4 s in debug.
  - Sanity check: the dry run flags `rx.uplink` of the reference scenario at +0.5 dBFS (ssr_s). The rendered run counts 4 clipped ADC components there and none on `rx.downlink`.
- **`examples/streaming.toml`**: its loopback `lan` resource is now 10 Gb/s, with a comment. Its three sinks need about 1.2 Gb/s, which overloaded the 1 Gb/s it declared. Resources are not part of the resolved scenario, so no golden changed.
- **Testkit**: `assert_golden_text` / `check_text_golden_in` keep whole text goldens (`tests/golden/<name>.txt`), bless with `IQSIM_BLESS=1`, and report the first differing line.

**Tests**

- Scenario (`tests/advise.rs`, 14 tests, 5 of them review regressions):
  - Two 20 MS/s sc16 VITA-49 streams on 1 GbE: each fits alone, together exactly 1.28 Gb/s of payload plus headers, an error in real time and a warning offline.
  - Headroom and per-direction checks; fan-out ×3.
  - Unknown capacity and unmapped sinks.
  - PCIe partitions through `budget_with`.
  - The 10 W transponder; unattached antenna, mountless emitter and overlapping channels.
  - The plausibility table; headroom out of range.
- Scenario: `tests/library.rs` adds the shadowing warning; there are diagnostic unit tests for warning and help rendering, and budget unit tests.
- Runtime (`tests/dry_run.rs`, 4 review regressions): an inactive IQ file, latency admission under survey, stop-band wording, sub-millisecond times and huge bins.
- CLI (`tests/dry_run.rs`, 8 tests). Golden lint and dry-run text (`tests/golden/cli/`) for:
  - the reference scenario and the minimal example;
  - an over-budget sink (real time);
  - two sinks overloading a shared NIC (real time) and a shared disk (offline);
  - fan-out copies (offline, and real time via `--realtime`);
  - unknown capacity;
  - advisories.

  The file also tests the pacing overrides, `sim run --realtime` refusing an overload without writing, the JSON report's sections, and that every diagnostic has a help line.
- Existing tests updated:
  - `cli.rs`: dry-run is implemented; the clean-lint check uses `examples/antennas.toml`, because `minimal.toml` now has a legitimate mount warning; the new summary line; new usage errors.
  - `library.rs` (CLI): the summary line.
- No golden hash changed. Only new text goldens were added.

**Codex review.** A read-only Codex review found 3 P1, 6 P2 and several P3 issues. All but one are fixed, with regression tests (`iqsim-scenario/tests/advise.rs`, `iqsim-runtime/tests/dry_run.rs`, `iqsim-cli/tests/dry_run.rs`, budget unit tests):

- P1: the VITA-49 budget ignored the packetizer's cuts at context boundaries (two 20 MS/s streams with 5 µs contexts passed a 2 Gb/s NIC while sending 1.96 Gb/s). The budget now counts packets block by block exactly as the packetizer cuts them.
- P1: TCP segmentation assumed perfectly packed segments, which missed overloads with small blocks (a one-block window cannot coalesce). Each message now takes whole segments of its own.
- P1: the dry run took visibility and power from fitted paths, so an IQ file starting after the run showed as visible at full power. It now uses only the segments the work list keeps, mapped to emitters through `coord_source`. As a consequence, far stop-band pulses that the renderer keeps (edge transients above ¼ LSB) now show as visible with "edges only" power, for example the transponders on the reference `rx.uplink`.
- P2: the survey's extra receiver chains (streams without sinks) added noise lookahead and could reject a latency budget the run accepts. Noise lookahead now counts only streams with sinks.
- P2: decimated streams were charged a whole extra packet every block. Output counts are now exact per block (⌈bL/M⌉), averaged over one second.
- P2: IPv6 VITA-49 endpoints were budgeted with IPv4 packet sizes. The sender binds IPv4 only, so lint now rejects an IPv6 `udp://` endpoint or `bind` address, which was a run-time failure before.
- P2: needing exactly the usable rate was reported as over, through f64 rounding. The comparison now allows 10⁻⁹ relative.
- P2: partition sums were charged outbound with sink traffic. They are now inbound (device to host), and a partition over an undeclared resource is an unverified warning.
- P2 (partly): the headroom error has help, and `dry-run --json` prints a JSON object (`failed`, `error`) when loading fails.
- P3: the stop-band warning no longer claims "nothing records it" (it gives the minimum stopband attenuation); times print to the microsecond and the bin is capped at the run; `bin_ps = i64::MAX` no longer overflows; a 0 W power is checked for plausibility; front-end gain and noise-figure warnings point at the values (now spanned); a root listed twice no longer shadows itself; lint sorts its combined diagnostics; a controlled real-time run refuses an overload before it binds `--control`.

Still open from the review (P2 in part): lint errors from earlier prompts embed their fix in the message text rather than a `help:` line, and resolution failures (`RunError::Resolve`) carry no file location. Giving every one a structured help and location is a sweep across `validate.rs` and the resolver.

**Deviations**

- "Visible" means rendered above the lossless ¼ LSB cull threshold, the only visibility the renderer knows. It is far more sensitive than detection, so the SNR column is what says whether a link can be heard.
- Received power for pulses is the narrowband level ×|H(f_off)|, not the edge-table transient peak. The clip check assumes pulses of different emitters do not coincide; it is a warning, never fatal.
- Terrain coverage is a stub (`not_modeled`) until prompt 22.
- The examples keep their mountless emitters (minimal, reference transponders and others): adding mounts changes scenario bytes and the manifest goldens, and the warnings are correct. They show in the golden lint/dry-run text.
- The ZMQ preview is budgeted for one subscriber, because the publisher cannot know about more.

**Dependencies.** None added. `iqsim-cli` now uses `serde_json` as a normal dependency (already in the workspace) for `--json`. There are no new internal edges.

**Open questions**

- Should every earlier lint error get a structured `help:` line and every resolution error a location (open from the review)?
- Should the clip check model pulse coincidence (from the behavior schedule) instead of assuming none?
- Should plausibility ranges be configurable per scenario (for example `[lint] allow = ["…"]`) to silence deliberate test values?
- Should a receiver's `adc.full_scale` above its gain-referred thermal noise by too little (a starved ADC) be an advisory?
- TCP overhead assumes a 1500-byte path MTU and delayed ACKs every second segment. Jumbo frames or other ACK policies would need a resource-level MTU field.

## Prompt 19 — Packaging for air-gapped RHEL 9 (2026-12-19)

**Built**

- **`cargo xtask package [--no-rpm]`** (`xtask/src/package.rs`, contracts §22.1):
  - Runs `cargo build --release --locked --offline -p iqsim-cli` and stages `target/package/iqsim-<ver>-<target>/` as an install prefix: `bin/sim`, `share/iqsim/{library,examples,schema,gnuradio,quickstart}`, `share/doc/iqsim` (README, install, quickstart, transport, contracts, `BUILD-INFO.txt`) and `share/licenses/iqsim`.
  - The licenses directory holds `THIRD-PARTY.md`, generated from `cargo tree` for the target plus the crates that bundle C sources. It also holds each crate's license files, libzmq's `COPYING*` and libzmq's SHA-1 BSD notice.
  - Before writing anything it checks the staged binary: the exact version string with no features, templates found beside it, every shipped example linting, and dynamic libraries with no CUDA/NVIDIA/UHD and, on Linux, only base-OS libraries.
  - Then it writes a deterministic tarball (`xtask/src/tar.rs`: sorted ustar with PAX for long names, root-owned, dated to `SOURCE_DATE_EPOCH` or the last commit, `gzip -9 -n`), the RPM on Linux (`packaging/rpm/iqsim.spec` repackages the checked tree with no strip, debuginfo or build-id links) and `SHA256SUMS`.
- **`cargo xtask vendor`** (`cargo vendor --locked --versioned-dirs`). `.cargo/vendored.toml` replaces crates.io with `vendor/` and sets `net.offline`; `.cargo/internal-registry.toml` is a template for a sparse internal mirror. `/vendor` is gitignored.
- **`packaging/verify-offline-build.sh`**:
  - Builds with an empty `CARGO_HOME`, the vendored config, `--locked --offline` and dead proxies, with networking taken away by `unshare -rn` (Linux), `sandbox-exec` (macOS) or the caller (`--isolation external`, for `podman --network=none`).
  - Bounded TCP probes to three public addresses must fail inside the sandbox first.
  - The built binary then runs `--version` and a lint.
- **`cargo xtask container-test [--base IMAGE] [--jobs N]`** (skips without podman). It builds a builder image from UBI 9, the only networked step. In a `--network=none` container it runs the offline verify script and `cargo xtask package` on the read-only source. It then installs the RPM on a fresh `--network=none` base container (`rpm -i`, `rpm -V`, the scripted quickstart) and checks that the unpacked tarball finds its own library.
- **Replay bundles** (`iqsim_runtime::bundle`, contracts §22.4):
  - `sim bundle <MANIFEST> --out <DIR>` copies the manifest, the event log, the scenario and every recorded asset under `files/`, keeping their layout below the deepest common directory. Library items go under `library/`, and `bundle.json` indexes every file.
  - `sim replay --bundle <DIR>` verifies the tree and the index against the layout the manifest determines. It then resolves the scenario inside the bundle (an input guard refuses any file that is not an indexed copy before it is opened) and compares it under the recorded paths (`ResolvedScenario::map_input_paths`). Then it re-renders and compares, as plain replay does.
  - `prepare_replay`/`render_replay` split the existing replay so the bundle path reuses every check.
- **CUDA behind a feature**: `iqsim-cli` has a `cuda` feature (optional `iqsim-render-cuda`), and `sim --version` prints `(features: cuda)` when it is on. `cargo xtask deps` now also requires that the default `sim` tree has no `iqsim-render-cuda` and the `cuda` tree has it.
- **GNU Radio**: `examples/gnuradio.toml` (a strict framed sink for the bridge and a raw preview) and `packaging/gnuradio/iqsim_rx.py` (strict PULL with tags, or preview SUB; headless JSON summary or `--gui`). The bridge now waits for its PULL peer before announcing itself to the simulator (review fix, below).
- **Docs**: `docs/install.md` covers:
  - artifacts and runtime prerequisites;
  - installing from the RPM or tarball;
  - air-gapped replay with bundles;
  - building packages;
  - native build prerequisites for vendored libzmq;
  - offline source builds, the internal registry and the container test.

  `docs/quickstart.md` covers the first scenario from a template, lint, dry run, offline run with verified replay, a bundle, the strict real-time stream into GNU Radio through the bridge, the optional SUB preview, a delivery-guarantees table and exit codes. README has an Install section. Contracts §22 is new.
- **`packaging/quickstart-check.sh`** runs every quickstart step and prints `quickstart: ok`. It uses GNU Radio when it is present and the reference consumer otherwise.

**Tests**

- Runtime `tests/bundle.rs` (8 tests):
  - Relocation of every input kind (pattern grid via `..`, airframe via `./`, geoid, IQ recording), replayed after the originals are deleted and after the bundle is moved.
  - Library items.
  - Tampering: changed bytes, a forged index, a link out, a substituted manifest, format and unknown fields.
  - Refusals at bundle time: non-empty output, a changed input, IQ data through a linked directory, absolute paths, `..` above the recorded root, a stray journal.
  - Crafted scenarios naming an absolute or `..` path out of the bundle, refused before opening.
  - Exact index inventory.
- Bundle unit tests in `bundle.rs` (normalize, common root, relocation, climbing, slash paths).
- CLI: `tests/control.rs` bundles and replays a controlled run (event log included) and rejects an edited journal. `tests/quickstart.rs` runs the scripted quickstart against the development build on three free ports, with GNU Radio if found (Homebrew 3.10 venv or `IQSIM_GNURADIO_PYTHON`).
- iqsim-io: `gr_bridge` unit test checks that the bridge fails clearly without a PULL peer and proceeds with one.
- xtask unit tests: library checks, license file names, C notice extraction, the known license gaps (zmq-sys, libzmq SHA-1), tar headers, prefix/PAX splitting, multibyte PAX names (read back by system tar), unsafe paths, and artifact selection from `SHA256SUMS`.
- By hand:
  - `cargo xtask package` on macOS: tarball only, the same SHA-256 on two runs, 208 members, the extracted tree finds its library, all examples lint.
  - `verify-offline-build.sh` on macOS (sandbox-exec), with the probe confirmed to reach the network outside the sandbox.
  - GNU Radio 3.10 strict and preview flowgraphs: 4,000,000 samples, the tone at +250.000 kHz, `rx_time`/`rx_rate`/`rx_freq` tags.
  - `cargo build -p iqsim-cli --features cuda`.
  - **`cargo xtask container-test --jobs 2` passed** (podman machine, UBI 9 aarch64):
    - the offline build check inside `--network=none`;
    - the package step, where the staged check listed `libstdc++.so.6, libgcc_s.so.1, libm.so.6, libc.so.6`, and RPM AutoReq required only glibc, libgcc and libstdc++ symbols;
    - `rpm -i` and `rpm -V` on a fresh UBI 9;
    - the full quickstart with the reference consumer;
    - the relocatable tarball.

    It passed again after the review fixes below. That run rebuilt the builder image under its new hashed tag, took its artifacts from `SHA256SUMS`, checked the dynamic libraries strictly and ran the quickstart with the preview check.
- No golden hash changed.

**Codex review.** A read-only Codex review found 3 P1, 9 P2 and 5 P3 issues. All are fixed, with regression tests where testable:

- P1: bundle relocation concatenated recorded suffixes, so a `..` climbing above the recorded root read the original file outside the bundle and still passed. Such paths are now refused at bundle time and on replay (`climbs_out`).
- P1: the index did not constrain what replay opened (an unlisted symlink, a removed entry, an unindexed `library/`). Now:
  - the tree may hold only plain files and directories;
  - the index must list exactly those files;
  - every entry must be exactly what the manifest's layout determines, scenario entry included.
- P1: absolute scenario inputs were read before being rejected (a FIFO could hang replay). An input guard in the resolver (`plan::with_input_guard`/`check_input`, called by the IQ, geoid, pattern-grid and airframe readers) now refuses anything but an indexed bundle file before opening. The scenario source and each asset digest go through the same check.
- P2: non-UTF-8 bundle paths went through `display()` lossily. They are now refused explicitly.
- P2: deduplicated recorded paths skipped verifying the second path. Every distinct recorded path is now read and checked.
- P2: bundling accepted a stray journal that plain replay rejects, and any `run/<file>` journal name. Both are now refused (`run/events.jsonl` only).
- P2: assets were read whole into memory. Copying and verifying now stream through SHA-256 with a 1 MiB buffer.
- P2: the libzmq SHA-1 BSD notice was not shipped and zmq-sys had no license text. `NESTED_NOTICES` and `LICENSE_FROM` cover them, and a crate with no license text now fails the package.
- P2: the dynamic-library check vanished if `readelf`/`otool` was missing. It now fails the package, runs with `LC_ALL=C`, and an empty list is an error.
- P2: container-test could reuse a builder from another base and install stale artifacts. The builder tag now hashes the base and the Containerfile, old artifacts are removed, and the RPM and tarball come from the fresh `SHA256SUMS` with verified checksums.
- P2: the docs' connected build lacked `cargo fetch --locked`, and the air-gapped `--config` one-liner did not reach `cargo xtask package`'s own cargo calls. Fixed in `install.md`.
- P2: the bridge sent READY before GNU Radio's PULL Source connected, so a slow flowgraph start could miss the real-time delivery deadline. The bridge now waits (up to `--timeout`) for the PULL handshake before connecting to the simulator (`transport.md`, `quickstart.md`).
- P3: the PAX fallback sliced UTF-8 at byte offsets and could panic. It now uses ASCII placeholder names with the full path in the PAX record.
- P3: the leaked-bundle-path check matched any prefix text. It now matches `<files root>/` only.
- P3: the external-isolation probe overstated its guarantee and misread an unusable `/dev/tcp`. It now uses three bounded targets, fails if it cannot probe, and is described as a sanity check.
- P3: the quickstart ignored the preview's exit status and chose ports from the PID. The preview must now succeed with some samples, and the test picks free ports and retries on a bind race (`IQSIM_QS_PORTS`).
- P3: `examples/gnuradio.toml` named nonexistent scripts. Fixed.

**Deviations**

- The CUDA feature only links the placeholder `iqsim-render-cuda`; loading the driver at runtime is prompt 20, as the prompt says. `build.features` in the manifest's build identity stays empty for now (contracts §22.2).
- The "transport reference clients" ship inside `sim` (`sim receive framed|vita49|preview`, `sim bridge gnuradio`) rather than as separate programs. The GNU Radio adapter is the bridge plus `iqsim_rx.py`. No `.grc` files are shipped: the quickstart gives the GRC block settings, because GRC files pin a GNU Radio version.
- The RPM is built only on a Linux host. On macOS `cargo xtask package` writes the tarball, and `container-test` builds the RPM for the podman machine's architecture (aarch64 here, not x86_64).
- Bundles are directories, not archives; carry them with `tar`.

**Dependencies.** None added. xtask now uses `serde_json`, `sha2` and `hex`, all already workspace dependencies and vendored (Cargo.lock gains edges only). New internal edge: `iqsim-cli → iqsim-render-cuda`, optional, behind the `cuda` feature only; `cargo xtask deps` enforces that it stays out of the default build.

**Open questions**

- ~~Should `build.features` record `cuda`?~~ Answered by the user (2026-12-19): yes. The manifest's build identity records the `cuda` feature; to be implemented with prompt 20.
- ~~libzmq licensing (open since prompt 15)~~ Answered by the user (2026-12-19): the LGPL-3.0 with the static-linking exception is acceptable.
- `container-test` should be rerun on an x86_64 host for the production RPM (only aarch64 was tested here).
- Should `sim bundle` write a tarball itself (`--tar`), and should bundles carry a detached signature for transfer across the air gap?

## Prompt 20 — CUDA backend (2026-12-19)

Machine: RHEL 9.8, Intel i7-9700KF (8 cores), NVIDIA RTX 3060 (sm_86, 12 GB) and GTX 1660 SUPER (sm_75, 6 GB), driver 615.71.09 (CUDA 13.4), CUDA toolkit 13.4.92.

**Built**

- **`iqsim-render-cuda`** behind its `cuda` feature (`iqsim-cli/cuda` enables it), contracts §23:
  - `build.rs` compiles `src/kernels/iqsim.cu` into one fatbin: SASS for sm_75 and sm_86, plus compute_86 PTX. The flags are `--fmad=false -ftz=false -prec-div=true -prec-sqrt=true -Werror all-warnings`, with no fast math. It embeds the fatbin with `include_bytes!` and records its SHA-256, the toolkit release and the flags. A missing nvcc fails the build, and the message says to install CUDA 13.x or set `NVCC`/`CUDA_HOME`, and that only the build needs it. Without the feature, the crate builds without nvcc and reports `NotBuilt`.
  - The kernels port the iqsim-core arithmetic line by line:
    - the 128-bit Newton-form delay, coordinate and phase cursors (one jump to the chunk start, then 128-bit steps);
    - sincos with its table in `__constant__` memory, uploaded from the Rust table;
    - `ln`, Philox4x32-10, `radius_uniform` and Box-Muller;
    - f32 → i64 ties-even with the range check, and checked i64 adds;
    - band-limited edge tables in global memory, with the pulse-train narrowing;
    - the 6-tap Farrow resampler of IQ-file windows (`FARROW` in constant memory);
    - the amplitude Horner evaluation.

    Each thread owns a chunk of samples (default 32) and accumulates every path in i64, with no atomics. Errors report the lowest failing chunk's first failing sample, like the CPU.
  - Finalization kernels:
    - the antenna port (sc16 `round_shift` 25 with first-clip error, or cf32 ×2⁻⁴⁰);
    - the receiver chain: gain, Philox noise with its colouring taps, LO rotation by host-computed exact phases, IQ, decimation with carried history, sequential AGC, then ADC to ci16/cf32 or unquantized cf32.
  - Host side (`src/device.rs`, the only module with `unsafe`; the crate is `deny(unsafe_code)`):
    - cudarc 0.19 with `dynamic-loading`, a context and the module per device, and 4 streams in round robin;
    - a small cache of uploaded edge-table and window arenas, keyed by `Arc` identity;
    - a layout test (`offset_of!`) matching the kernels' `static_assert`s.

    Driver start-up is guarded: `is_culib_present` comes first, then `catch_unwind` around calls that panic on missing symbols, and a check for driver version ≥ 13.0.
  - Public API:
    - `probe()`, `build_info()`, `fatbin()`;
    - `CudaBackend::{new, with_chunk_len, render_sums, upload_sums, finalize_port, finalize_receiver}` and `DeviceSums::download`;
    - `impl Backend for CudaBackend`, which adds onto a copy of the caller's accumulator on the device, path by path with checked adds, exactly like the CPU backend;
    - primitive test entry points (`sincos_many`, `ln_many`, `noise_many`, `poly_many`, `round_many`);
    - `BackendRequest` (`auto|cpu|cuda|cuda:N`) and `select()`, where `Auto` falls back with the reason.
- **iqsim-receiver**: `ChainConstants`, `NoiseConstants` and `ChainHistory`, plus `ReceiverChannelState::{constants, history, check_next, lo_phases, output_span, commit_external}`. With these, a GPU finalizes a block with the state's own history. The state checks order, gap, history shape and output span, and commits atomically. CPU and GPU blocks can interleave on one channel. Stage 3 was factored into `lo_rotation` (no behavior change).
- **iqsim-render**: `RenderError::Device { code }` for a driver failure inside `Backend::render`.
- **Runtime, manifest and CLI**:
  - `RunOptions` gained `backend: Option<RunBackend>` and is no longer `Copy`. `RunOptions::with_threads(n)` replaces the struct literal in tests.
  - `render_all` runs the scheduler with that backend.
  - `register_cuda_build` adds `features: ["cuda"]` and `build.cuda {toolkit, fatbin_sha256, architectures}` to `build_identity()`. This implements the user's prompt 19 decision.
  - `BackendRecord` gained `device` and `fallback`. All new fields are omitted when absent, so the schema stays at 3 and default manifests are unchanged.
  - `sim run|replay --backend auto|cpu|cuda|cuda:N` (default `auto`) logs the device or the fallback on stderr. A malformed value exits 2; an unusable requested GPU exits 1. `sim backend [--json]` reports the build, fatbin, devices and default.
- **xtask**:
  - `gpu-test` skips without nvcc. Otherwise it runs clippy and rustdoc with the feature, the GPU equivalence tests on every device, the CLI tests with the feature, and the throughput report.
  - `package --cuda` builds the default `sim` and then `sim-cuda` (`--features cuda`), and ships **both binaries in the one `iqsim` tarball and RPM**, as the user decided (see below). The spec takes `iqsim_cuda` to list `/usr/bin/sim-cuda`. It ships the fatbin copy, extends BUILD-INFO with per-binary features, the `sim-cuda` hash, the toolkit (build time only), fatbin hash, architectures, flags and the runtime driver prerequisite, and checks the `sim-cuda` fallback with every GPU hidden.
  - `container-test --cuda` installs that RPM on a clean UBI 9 container without a driver or network. It checks that `sim` is the default build, the `sim-cuda` fallback and its manifest, replay with `sim-cuda` (and `sim` refusing it), an explicit `--backend cuda` failing, and the quickstart under `sim-cuda`.
  - `container-test` now re-vendors when `vendor/` lacks a locked crate.
  - Package licenses come from `cargo metadata --all-features`, so cudarc and libloading are included.
- **Docs**: contracts §23 is new. §1.4, §6, §9 (new edge) and §22.2 were updated. `install.md` gained a "GPU rendering with sim-cuda" section (build-time nvcc vs runtime driver, supported GPUs, `--backend`, which binary replays which run) and the `package --cuda` and `container-test --cuda` steps.

**Tests**

- `crates/iqsim-render-cuda/tests/gpu.rs` (13 tests plus the throughput test) runs on each device present and skips with a message when there is none. Bit-exact against the CPU (finalized outputs are compared byte for byte and histories bit for bit, not with float `==`):
  - sincos on every table cell and 10⁶ random phases;
  - `ln` on 4095 subnormals and 10⁶ random values;
  - 750 000 Gaussian pairs at three counter origins, one near 2⁶⁴;
  - 20 000 polynomial jumps and steps;
  - f32 → i64 rounding at ties, at the range edges and on non-finite values;
  - **3000 seeded random work lists** (10.3 M samples, 14 518 path segments; raw-sum SHA-256 `09bf49c6…`). They mix CW, pulse trains with random edge tables, IQ-file windows, partial segments, exact ties, subnormal amplitudes on a 2¹²⁷ scale, wrapping phase and near-headroom sums, on both taps, with CPU thread and chunk counts different from the GPU chunk. For each list the raw sums are compared, and so are port ci16/cf32 from the device finalizer. The `Backend` path adds onto a random existing sum;
  - GPU chunk lengths 1 to `u64::MAX` on one list;
  - overflow and out-of-range contribution errors identical per chunking, and malformed lists refused;
  - an overflow of the caller's sum reported even when a later path cancels it, with the sum left unchanged;
  - **receiver finalization over 2–5 consecutive blocks** of arbitrary lengths (not multiples of the decimation factor), with random chains (noise, free or coupled LO, IQ, decimation, AGC, ADC 2–16 bits with ci16/cf32 or unquantized), on an ideal clock and on a random-walk oscillator. Output, history, clip totals and errors match at every block, and a state alternating CPU and GPU blocks matches too;
  - out-of-order blocks, gaps and a bad `take` leave the state untouched;
  - the port's first clip index.

  Sensitivity: building the kernels with `--fmad=true` fails 6 of these tests, and `-ftz=true` fails 2 (subnormal `ln` and the random lists). So the tests detect both forbidden modes.
- `iqsim-cli/tests/backend.rs`:
  - malformed or duplicate `--backend` exits 2, an unusable GPU exits 1 before writing, and `sim backend` rejects stray arguments;
  - the CPU backend is recorded;
  - the default build has no CUDA (`--backend cuda` fails, `auto` is silent, no feature in the manifest);
  - with the feature: `CUDA_VISIBLE_DEVICES=` falls back with a message and a recorded reason, with identical output. Each GPU gives the same outputs and manifest hash as the CPU, its run replays on the CPU, and the CPU run replays on it.
- `cli.rs` checks the version string with the feature.
- `iqsim-receiver/tests/chain.rs`:
  - `commit_external` refuses out-of-order blocks, a gap, a wrong first index, a short history, an odd component count, a short output and the wrong format, without changing the state. A correct commit continues exactly like `process`;
  - `lo_phases` gives the rotation `process` applies.
- `compute-sanitizer --tool memcheck` on the render, chunking (including `chunk_len = 2⁶³`), receiver, port and error tests: 0 errors.
- xtask unit tests: package flavors and stale-vendor detection.
- By hand:
  - The reference scenario (`examples/reference_modeac.toml`, 2 × 12 M samples) on the CPU, the RTX 3060 and the GTX 1660 gives identical output hashes and the same manifest hash (`c717ced3…` for the final build). Each run replays across backends.
  - `cargo xtask package --cuda` passed: `bin/sim` and `bin/sim-cuda`, both linking only base-OS libraries.
  - `cargo xtask container-test --cuda` passed (UBI 9 x86_64, no driver). The RPM `iqsim` installs `/usr/bin/sim` and `/usr/bin/sim-cuda`. `sim-cuda backend` reports "no NVIDIA CUDA driver (libcuda.so) was found". The run falls back and records it, it replays with `sim-cuda` and `sim` refuses it, `--backend cuda` fails, and the quickstart passes with `SIM=sim-cuda`.
  - Plain `cargo xtask package` still produces only `bin/sim`, with no CUDA lines in BUILD-INFO.
  - `cargo xtask package` (default) still passed.
- No golden hash changed.

**Throughput** (`cargo xtask gpu-test`, release; Msample·path/s, i.e. output samples × paths per second; GPU times include the work-list upload and the sum download):

| block | paths | CPU 1 thread | CPU 8 threads | RTX 3060 | GTX 1660 SUPER |
| --- | --- | --- | --- | --- | --- |
| 65 536 | 16 CW | 34 | 124–210 | 735–804 | 589–601 |
| 262 144 | 64 (CW, 2 pulse trains, 4 IQ-file) | 35 | 175–269 | 2533–2605 | 1798–1821 |
| 1 048 576 | 64 (CW, 3 pulse trains, 1 IQ-file) | 34 | 174–261 | 2728–2735 | 1115–1134 |

The ranges span two `gpu-test` runs. The 8-thread CPU figure moved by up to 1.7× between them, while the single-thread and GPU figures held within 10%. On dense blocks the RTX 3060 is about 10–16× the 8-core CPU, and the GTX 1660 SUPER 4–10×.

End to end, the sparse reference scenario is *slower* on the GPU: 2.55 s against 1.78 s on 8 CPU threads (two runs each). The runtime calls `Backend::render` once per (stream, block) work list, from 8 workers, with a synchronous upload, launch and download each time. The work is a few pulse edges per block, so launch and transfer latency dominate. The kernels pay off on dense blocks (many paths, long blocks, IQ-file sources). Scheduling, batching and device-resident finalization belong to prompt 21.

**Deviations**

- **Device finalization is implemented and tested but not yet scheduled by the runtime.** The pipeline uses `CudaBackend` as a `Backend` (raw sums downloaded and finalized on the host). Prompt 21's multi-GPU scheduler is where channels get owning GPUs and partitions get reduced. `finalize_receiver`/`finalize_port` are the API it will call.
- **LO phases are computed on the host.** The exact modular phase goes through the `ClockMap` trait object (oscillator knot tables, arbitrary maps), and the u64 per sample is uploaded: 8 B per sample of H2D. Porting each ClockMap to the device would duplicate it. Revisit if PCIe budgets matter (prompt 21 budgets PCIe, §8).
- **AGC is one sequential device thread**, because the recurrence is serial. It is correct, but slow on long blocks. The CPU does the same work.
- **New internal edge `iqsim-render-cuda → iqsim-receiver`** (contracts §9), so the device finalizer shares the one channel state and constants. `cargo xtask deps` needed no change (render-cuda's dependents are still only the CLI).
- The fatbin also carries **compute_86 PTX**, so sm_89/9.x GPUs work by JIT. 7.0/7.2/8.0 devices have no image and fall back.
- `--backend` defaults to `auto` in both builds. In the default build `auto` is the CPU, silently, so existing commands are unchanged.

**Dependencies**

- **cudarc 0.19.10** (MIT OR Apache-2.0): optional, `iqsim-render-cuda`'s `cuda` feature only, `default-features = false` with `std`, `driver`, `nvrtc` (types only, to load a fatbin image; nvrtc itself is never loaded), `dynamic-loading` and `cuda-13000`. Its build script does no system lookup with a version feature set, and nothing downloads. Rewriting the driver API bindings in-house (several hundred `extern` declarations plus loading) would be more unsafe code to own. cudarc is the most widely used Rust CUDA host crate.
- **libloading 0.9.1** (ISC): cudarc's only new transitive dependency (`cfg-if` and `windows-link` were already locked).
- Both vendor cleanly. Default-build Cargo.lock gains only these entries.
- Dev and build: `sha2` (build-dependency, fatbin hash) and `libm` (tests), both already in the workspace.

**Codex review.** A read-only Codex review (static, about 10 minutes) found 1 P1, 3 P2 and 1 P3. All are fixed, with regression tests:

- P1: a huge `chunk_len` (e.g. 2⁶³) made `tid · chunk` wrap in the render kernel. The extra threads of the first block then wrote past the one-entry error array and raced on the accumulators. The kernel now drops threads past ⌈len/chunk⌉ before multiplying. Tests use chunk lengths up to `u64::MAX` and a one-sample list at 2⁶³, and memcheck is clean.
- P2: the ADC kernel computed `q << shift` on negative codes, which is undefined behavior in C++17 (it happened to match). It is now `q · 2^shift`.
- P2: `Backend::render` summed from zero and then added to the caller's accumulator, so an overflow that a later path cancelled went unreported, unlike the CPU. The device now starts from the caller's accumulator (`iq_render`'s `accumulate` flag) and leaves it unchanged on failure. The random-list test now renders onto random existing sums, and a dedicated test covers the cancelling case.
- P2: `commit_external` accepted an odd component count (`Samples::len` rounds down) and the wrong `Samples` variant. It now requires the configured format and exactly 2·count components. Receiver tests cover each refusal.
- P3: final outputs and histories were compared with float `PartialEq`, so −0.0 against +0.0 would have passed. They are now compared byte for byte (`samples_bytes`, `history_bits`).

**Open questions**

- Should the runtime default to `cpu` instead of `auto` in a CUDA build, given that sparse scenarios are slower on the GPU until prompt 21 batches work? `auto` follows the prompt's "fall back at startup" wording.
- `iqsim-cli/tests/quickstart.rs` failed once during `cargo xtask ci`. In step 6 the consumer "did not acknowledge stream 0 block 0 by its deadline": a wall-clock delivery deadline, missed while the whole workspace's tests ran in parallel. The test passed alone and in the full CI rerun. Should the quickstart test widen its delivery timeout, or run serially?
- ~~One RPM with both binaries, or a separate `iqsim-cuda` that conflicts with `iqsim`?~~ Answered by the user (2026-12-19): **one RPM carrying both binaries**. Implemented: `package --cuda` adds `bin/sim-cuda` to the `iqsim` package. The first version of this prompt built a separate, conflicting `iqsim-cuda` package, and that has been removed.

## Prompt 21 — Multi-GPU partitioning and benchmark (2026-12-19)

Machine: as prompt 20 (RHEL 9.8, i7-9700KF, RTX 3060 sm_86 12 GB and GTX 1660 SUPER sm_75 6 GB, driver CUDA 13.4). The 4× T1000 target host was not available. `docs/performance.md` says how to measure it.

**Built** (contracts §24)

- **Devices (`iqsim_render::device`).**
  - `RenderDevice` is the one interface for the CPU backend (`CpuDevice`), a CUDA GPU and a CUDA stream of a GPU. Its methods: `render_resident` (raw sums kept on the device), `render_raw`, `upload`, `finalize_port`, `finalize_receiver`. `DeviceDesc` holds id, kind, physical device, name and reported memory.
  - `Assignment` is parts (device, weight) plus a finalizer (`Host` or `Device(d)`), and it is validated.
  - `split_work` groups paths by emission and balances them greedily by Σ segment length per weight, using exact integer comparison. Each part retains the full tables and the original indices.
  - `reduce_exact` does checked i64 adds. An overflow is an error.
  - `render_assigned` renders the parts concurrently with scoped threads, reduces on the host, and places the sum on the finalizer (uploaded to a device, or kept on the host). A whole stream that its finalizer renders stays resident.
  - The free functions `finalize_port`/`finalize_receiver` finalize wherever the sums are.
  - New `RenderError::Assignment`.
- **Synthetic workloads (`iqsim_render::synthetic`).** These are deterministic dense blocks (whole-block CW, plus 1 in 8 an IQ-file window through the Farrow kernel) and sparse blocks (four short pulses per path). They are valid and stay well inside the headroom proof. `sim bench` and the equivalence harness use them.
- **CUDA (`iqsim-render-cuda`).**
  - `impl RenderDevice for CudaBackend`.
  - `on_stream(i)` gives a device pinned to one CUDA stream, sharing the context, module and caches (id `cuda:N/sI`). `streams()` and `memory()` (`cuMemGetInfo`) are new.
  - `DeviceSums` carries its ordinal. A finalizer refuses another GPU's sums, and the trait path moves them first (`with_local`).
  - `parse_devices` and `open_devices`: `auto` opens every usable GPU and otherwise falls back with the reason; a list opens exactly what it names.
- **Runtime.**
  - **`partition`**:
    - the planner (`PartitionPolicy` auto, channels or split; `FinalizePolicy` owner or host): whole channels first; a split only when no device can carry a channel and the added transfers overload no new resource;
    - load estimates from emitter duty;
    - the memory plan from reported device memory (4 GiB when unknown);
    - per-assignment PCIe transfers;
    - `[[devices]]` declarations;
    - `plan_run`.
  - **Pipeline and scheduler**: `DeviceSet` and `run_with_devices`.
    - Antenna-port blocks are finalized where their sums are, in the parallel compute stage.
    - Receiver blocks are finalized in the ordered stage, through the stream's one `ReceiverChannelState`, on the host or the designated device.
    - The window depth is capped by the memory plan.
  - **`offline`**: `RunBackend` now carries a device list and the two policies.
    - `record` plans the opened devices and refuses a real-time run whose budget, device transfers included, has an error, before anything is opened.
    - Replay plans its own devices.
    - The manifest records devices, assignments and `max_inflight_blocks`.
  - **Dry run**: a "Devices" section and JSON `devices` (plan over the scenario's `[[devices]]`), with the transfers in the budget.
  - **`bench`**: per-device throughput on dense and sparse work (resident, and with download), H2D/D2H copy rates of a block of sums, and margins at 10 and 100 MS/s.
- **Sinks benchmark (`iqsim_io::bench`, written by a Codex subagent and reviewed here).** All four sinks run paced at a given rate over loopback or a temp directory. It reports bytes, ACK bytes and messages, copies, overhead, delivery and margin percentiles, late blocks, the unpaced rate and the consumer's loss count.
- **Scenario and budget.**
  - `[[devices]]` (name `cpu`/`cuda:N`, PCIe `resources`, measured `path_rate`).
  - `[[resources]] via` (a shared root behind a link), with lint rules: name, duplicates, cpu without resources, PCIe-only, positive rate, unknown `via`, `via` cycles.
  - `DeviceTraffic` with `TransferKind` (partition, sums, output, finalize).
  - `budget_with(…, transfers)` charges each transfer and each sink on every resource of its `via` chain (`crossed`).
  - `Budget.partitions` became `transfers`. The dry-run JSON key `partitions` became `transfers`.
- **CLI.**
  - `--backend auto|<list of cpu, cuda, cuda:N>`, `--partition auto|channels|split` and `--finalize owner|host` on run, replay and bench.
  - `sim bench [--out FILE] [--no-sinks] [--block N] [--repeats N] [--sink-blocks N]` prints a summary and writes the JSON report.
  - The default build accepts `cpu`/`auto` only, as before.
- **Docs.** Contracts §24 is new. §8 (device transfers, `via`), §9 (new edge), §23.2 and §23.4 (auto opens every GPU, device finalization scheduled) and the contents list were updated. `docs/performance.md` is new. `schema/scenario.schema.json` was regenerated.

**Tests**

- `iqsim-render/tests/device.rs` (5) and the shared harness `tests/support/hetero.rs`:
  - Three CPU devices with different threads and chunk lengths, across whole, host-finalized, split 2-way and 3-way (unequal weights), split device-finalized, and render-here-finalize-there assignments.
  - Each is compared against an unsplit render and the CPU chain. That covers 4 consecutive blocks of varying length (the last partial), for 4 full receiver chains (noise, coupled LO, IQ, decimation by 3, AGC on and off, a clipping 12-bit ADC, ci16 and cf32) on ideal and perturbed clocks, and antenna ports in ci16 and cf32.
  - Raw sums, output bytes, history bits and clip totals are compared. The harness asserts that the ADC really clipped.
  - Also tested: emissions never split, weight balance, deterministic splits, overflow as an error, malformed assignments, empty partitions.
- `iqsim-render-cuda/tests/multi.rs` (gpu-test): the same harness on two streams of the RTX 3060, the CPU and the GTX 1660 SUPER, with 9 assignments. These include two streams of one GPU, GPU + CPU finalized on the GPU or the host, a CPU sum finalized on a GPU, all devices together, and a second GPU finalizing a sum from all of them. 40 blocks, 1873 clips: all bit-exact.
- `iqsim-runtime/tests/devices.rs`:
  - A 12-block scenario (a full receiver chain, a plain channel and an antenna port; CW and pulsed emitters) split over 2 and 3 CPU devices, or placed by channel, matches the plain run's output, truth and deterministic manifest hashes and replays on the plain CPU.
  - GPU-kind test devices check three cases: the real-time refusal of 76.8 Gb/s of partitions through a 64 Gb/s shared root (before any output), the same run offline matching the CPU, and refusal of a 270 MiB device.
- `iqsim-runtime/tests/dry_run.rs`: a declared-device plan, output transfers of 3.2 Gb/s per 100 MS/s stream, and an undersized root as a real-time error.
- `iqsim-scenario/tests/advise.rs`:
  - The `via` chains through a shared root carry both links and a NIC's VITA traffic, and the root (not the links) overloads.
  - Real time errors and offline warns.
  - Every new lint error has a help line.
- `iqsim-cli/tests/backend.rs`:
  - Bad `--partition`/`--finalize`/lists exit 2.
  - `sim bench` writes a valid CPU report.
  - With the feature, `cpu,cuda:0,cuda:1` under split (host and owner), channels, and `auto` match the CPU hashes and replay on the CPU, and the bench measures every GPU with copy rates.
- Unit tests: planner (8), memory, the bench JSON, the synthetic lists.
- `cargo xtask ci` and `cargo xtask gpu-test` pass. No golden hash changed.
- By hand: the reference scenario's manifest hash `c6815a41…` is identical on `cpu`, `cuda:0`, `auto` (both GPUs, owner finalization), `cpu,cuda:0,cuda:1`, and `cpu,cuda:0,cuda:1 --partition split`.

**Measurements** (this machine, release, `sim bench --repeats 5 --sink-blocks 100`; details in `docs/performance.md`):

| | dense 64 paths | sparse 512 paths | H2D | D2H |
| --- | --- | --- | --- | --- |
| CPU 8 workers | 3.2·10⁸ | 7.9·10⁸ | – | – |
| RTX 3060 | 2.3·10⁹ | 3.9·10¹⁰ | 9.5 GB/s | 5.6 GB/s |
| GTX 1660 SUPER | 1.1·10⁹ | 2.8·10¹⁰ | 2.9 GB/s | 2.0 GB/s |

Sinks at 100 MS/s sc16:

- `zmq_preview` kept up.
- `sigmf` to /tmp, `zmq_framed` over loopback with one ACK per block, and `vita49` over loopback were late on every block: unpaced 268, 233 and 166 MB/s against the 400 MB/s needed.
- At 10 MS/s all four kept up, except 22 late VITA blocks out of 100.

End to end, the sparse reference scenario takes 1.8 s on 8 CPU threads, 2.0 s on `cuda:0`, 2.3 s on `cpu,cuda:0,cuda:1` and 2.6 s on `auto` (both GPUs).

**Deviations**

- **`auto` opens every usable GPU, and not the CPU as well.** The CPU joins only when listed (`--backend cpu,cuda:0,…`). The prompt says a device "can be a GPU or the CPU backend", and this lets you choose. The default keeps CPU workers free for behavior, geometry and sinks.
- **The planner uses declared or default throughput, not live measurement.** `path_rate` comes from `[[devices]]` (copied from `sim bench`), otherwise 3·10⁷ per CPU worker or 10⁹ per GPU. This keeps plans reproducible and the dry run equal to the run. Assignments never change output.
- **The load estimate is duty-based** (always-on 1, pulses and Mode A/C by duty). Placement only needs an ordering and rough sizes. The dry run's path-count estimate is more precise, but it needs geometry that the run's planner does not have before rendering.
- **The dry run plans `auto`/`owner` over the declared devices.** It has no `--partition`/`--finalize` options, and memory is unknown, so it plans at 4 GiB.
- **Device transfers are charged only to resources a `[[devices]]` entry names.** An opened GPU with no declaration adds no PCIe traffic to the budget, and is not reported as unverified. The prompt 18 rule "unknown is unverified" applies to resources, and a device without a declaration has no resource identity.
- **Splitting over CUDA streams of one GPU is supported (`on_stream`) but never planned automatically.** `--backend` names devices, not streams. The streams form is for tests and future batching.
- **Port blocks finalize in the compute stage and receiver blocks in the ordered stage.** A port block has no carried state, so it can finalize as soon as its sums exist. Receiver blocks must go in block order through one state.
- **New internal edge `iqsim-render → iqsim-receiver`** (contracts §9). The device interface finalizes through the one `ReceiverChannelState`. receiver depends only on core, units and contracts, so no cycle can form, and `cargo xtask deps` needed no rule change.
- The sink benchmark's framed pass sends a zero-sample DATA message after each paced group. This forces the sender to process the last payload ACK before the timer stops. Its header and ACK are counted (documented in the module).

**Dependencies**: none new. Cargo.lock gains only the iqsim-render → iqsim-receiver entry.

**Open questions**

- **Sparse scenarios are still slower on GPUs** (above). Each work list is still a synchronous upload, launch and download per (stream, block), and AGC is one device thread. Should `auto` include the CPU and let the planner keep low-load streams there? Or should GPU work be batched per block across streams, which is a larger scheduler change?
- At 100 MS/s, the file sink (/tmp on this machine), the strict framed sink (one ACK per block) and VITA-49 over loopback could not sustain 400 MB/s here. On the target host, should the strict sink allow a deeper ACK window, and should recordings go to a declared fast volume? Measure there first.
- The quickstart step-6 delivery timeout flaked once more during `cargo xtask ci` (see prompt 20). It passed alone 3 of 3 times and in the CI rerun.

## Prompt 21 review fixes (2026-12-19)

Reviewed the findings against 04cef8b. The following changes supersede the original prompt 21 entry where it describes device declarations and benchmark measurements.

**File safety and benchmarks**

- Removed recursive cleanup of the CLI’s PID-based directory. The SigMF recorder exclusively creates its own child under the supplied parent and retries collisions. A regression keeps a prior recording in the colliding child. A separate CLI check pre-created both the old PID directory and the first candidate child with marker files, ran the benchmark and verified both files survived with no extra directories.
- Enforced `MAX_BLOCK_LEN` before workload generation. Synthetic phases now cover the band. Switched the benchmark from SplitMix64 to the project’s Philox streams to honor the repository invariant. For each workload a single golden CPU render checks both resident and host paths on every device. The test suite includes a device returning zeros.
- Timed synchronized H2D and D2H copies using preallocated buffers, outside initialization and verification. Both directions report their channel limits. Sink rates use actual elapsed time and accepted bytes. Preview reports sender rejection separately from framing overhead and consumer loss.
- Repeated the release benchmark on the RTX 3060 and GTX 1660 SUPER with eight CPU workers, five repeats and 100 sink blocks. H2D/D2H were 5.80/4.07 and 2.66/2.86 GB/s respectively. All four sinks met the 10 MS/s deadlines in this run. At 100 MS/s only the preview publisher met its deadlines. See `docs/performance.md` for the measurements.

**Planning, admission and execution**

- Lint and dry-run share declared-device placement and budget diagnostics. The CLI holds a single `PreparedRun` across control and telemetry binding. It checks memory and all transfers before binding, prints aggregate warnings to stderr, and keeps host diagnostics outside the manifest. The offline test checks the named shared root and 1.33× slowdown.
- Charge each transfer once on the union of its PCIe routes. The dry-run JSON uses `budget.transfers[].resources` in place of the singular field. Unknown routes preserve traffic and warn with the device, stream, rate and configuration step. Scenario declarations require canonical ordinals. Editing a declaration changes source and manifest identity while resolved and output hashes stay independent of it.
- The planner returns an error on invalid dimensions and loads. Automatic splits compare overloaded resource names against a complete whole-channel baseline, including later streams in each projection. Pulse duty uses i128 for the duration sum. The resolver rejects the review’s maximum pulse width when computing trajectory coverage, so the boundary test sets it directly on a resolved plan.
- Revised contracts §§8 and 24. The old fixed per-sample estimate omitted variable device buffers. The planner reserves stage-1 windows at maximum upsampling, per-part scratch for concurrent streams sharing each physical GPU, the overlapping ordered receiver stage, and resident sums. It bounds retained CUDA edge tables. A pre-upload check and the dry-run survey compare actual lists, including full arenas, to the reservation. Memory refusal has its own `devices.memory_error` diagnostic. This conservative plan can refuse a workload that would fit with fewer or shared windows. Dynamic work exceeding its reservation fails before that block uploads.
- Split rendering validates the original list before allocation and checks component counts. It assigns whole emissions in first appearance order by current weighted load. The regression checks repeated CW, pulse and continuous segments and the full path multiset. The CLI and runtime share a five-CW plus pulser fixture with both taps, a full receiver chain and a partial final block. Dry-run tests verify exact owners, per-link rates and the shared root. Both new integration crates forbid unsafe code.
- CUDA probing isolates failed ordinals. Direct tests cover same-GPU producer-stream finalization, foreign GPU rejection and migration through the trait. The hardware equivalence run covered 40 blocks with 174 clipped components and six split assignments.

**Dependencies and open questions**

No new dependencies, graph edges, lockfile or golden changes. Regenerated the scenario schema for the corrected identity documentation. The four-card T1000 host still needs its own capacity and sustained real-time measurements.

**Verification**

Both `cargo xtask ci` and `cargo xtask gpu-test` passed, including 3000 randomized work lists on the development GPUs, the multi-device harness, CLI device admission before control binding, and replay on the CPU. No golden files were blessed.

## Prompt 22 — Terrain data (2026-12-19)

**What was built**

- **iqsim-terrain** (was a stub), contracts §25:
  - `dted`: in-house DTED Level 0/1/2 reader (UHL, DSI, ACC, records, checksums, zone-dependent longitude spacing; every UHL/DSI field cross-checked, WGS84 and MSL required).
  - `geotiff`: GeoTIFF elevation reader. The container goes through the `tiff` crate; GeoKeys, tiepoint, pixel scale, raster type, vertical CRS and `GDAL_NODATA` are parsed in-house. Geographic WGS84 only. Vertical MSL (EGM96, EGM2008, generic MSL) or ellipsoidal, or deferred to `[terrain] vertical_datum`.
  - `index`: a sorted recursive directory scan that reads headers only, with selection by bounds (positive-area overlap) and per-tile SHA-256. A damaged tile is an error, not silently skipped.
  - `cache`: an in-memory tile cache with an LRU byte limit that re-hashes each file on every load.
  - `terrain`: tile priority (finer first, then path); bilinear `elevation`; the bicubic Catmull-Rom `surface` with per-metre first and second derivatives (neighbour tiles on the same lattice fill the stencil, otherwise linear extrapolation); `profile` with documented slerp sampling at most `resolution_m` apart; `TerrainGround` (implements `iqsim_geo::trajectory::Ground`).
  - `synth`: synthetic DTED and GeoTIFF writers. Every terrain test generates its tiles; no binary tiles are checked in.
- **iqsim-geo**:
  - `Ground::height_m` is now fallible.
  - New `Ground::surface`, `is_flat` and `resolution_m`.
  - Ground platforms over a non-flat ground follow the surface: the climb channel becomes the AGL offset, speed is measured along the surface, and nodes and RK4 steps are limited to `resolution_m / v_max`. The formulas are in the `flight` module docs.
  - `FlatGround` keeps the prompt 8 code path, so no existing trajectory changed by a bit.
  - Appends over terrain keep earlier instants bit-identical.
- **iqsim-scenario**: `[terrain]` (`path`, optional `bounds`, `vertical_datum`, `cache_mib`) with lint checks. Library templates rewrite a relative `terrain.path` like other file paths. Schema regenerated.
- **iqsim-runtime** (`terrain` module):
  - Resolution scans through the input guard, selects and hashes the tiles, and builds the `Terrain`.
  - `world.terrain` records `smooth_earth` or the tile list with format, level, spacing, extent and datums.
  - The `SMOOTH_EARTH_WARNING` manifest warning marks the explicit fallback.
  - Each selected tile is a `terrain_tile` asset (`terrain/<rel>`, format `dted0/1/2` or `geotiff`, metadata JSON with geometry, CRS, vertical datum and the geoid identity for MSL tiles).
  - `map_input_paths` covers the directory and the tiles. Resolver version 10 → 11.
  - Static AGL positions, AGL track points, ground platforms and runtime appends (`pipeline/changes.rs`) all use the run's ground (`ResolvedScenario::ground`).
  - Replay names the terrain when re-resolution selects different tiles.
  - Bundles carry the selected tiles. A bundle's terrain directory counts as bundled when it canonically holds indexed files.
- **Dry run**: the terrain section reports status (`smooth_earth` or `loaded`), source, formats, bounds, finest spacing, tiles, and per-platform coverage of positions sampled at bin starts and the run end. A platform outside coverage or over void posts gets a warning. Text and JSON.
- **Tests**:
  - iqsim-terrain:
    - DTED: literal header offsets, all levels and zones, voids and negative heights, and every violation rejected.
    - GeoTIFF: area and point rasters, tiled, nodata and NaN, all sample types, Deflate and LZW, unsupported georeferencing rejected.
    - Index, selection and guard.
    - Bilinear queries and DTED edge continuity.
    - The surface through posts, finite-difference derivatives and C1 across tile edges.
    - Priority, the ellipsoid datum, the geoid and the default vertical datum.
    - Cache eviction and verification, profiles, and `TerrainGround`.
  - iqsim-geo `tests/ground.rs`: following an analytic surface (< 2 mm), AGL route changes, appends, errors off the surface, and aircraft unaffected.
  - iqsim-runtime `tests/terrain.rs`:
    - Validation table "Replay inputs": a modified, removed or newly selected tile is rejected before rendering, and an added tile outside the bounds is ignored.
    - Asset records and metadata.
    - AGL statics and a ground vehicle following terrain.
    - Bundle replay with the original directory deleted.
    - Error messages.
  - iqsim-cli: the golden `cli/dry_run_terrain` and JSON checks.

**Golden changes (blessed)**: the nine `tests/golden/cli/dry_run_*.txt` files change in one line each: "Terrain coverage: not modeled (…)" becomes "Terrain coverage: smooth Earth (…)". New: `cli/dry_run_terrain.txt`. No sample, truth or manifest golden changed. Runs without `[terrain]` render the same bits. Their manifests gain the smooth-Earth warning and `world.terrain`, under resolver 11.

**Deviations**

- **Tiles are read into memory, not memory-mapped** (user decision this session). Mapping needs `unsafe`, which AGENTS.md forbids in iqsim-terrain, and a mapped file can change after its hash is checked. Tiles are read into owned buffers on first use, verified against the resolution-time SHA-256 on every load, and evicted LRU under `cache_mib`. Eviction changes timing only.
- **Two interpolants.** Point elevations and profiles are bilinear, as the prompt asks. The ground that platforms follow and AGL heights use a bicubic Catmull-Rom surface. Bilinear is only C0 across cells, and a C0 surface gives a ground vehicle unbounded accelerations at every cell edge. Catmull-Rom passes through every post, so the two agree at posts and differ by a fraction of the local relief inside a cell. Prompt 23 should decide which one line of sight uses (probably the bilinear profile).
- **The flight remains C2, but the surface is only C1.** The vehicle tracks the surface within the node spacing. The test shows < 2 mm at 1/16-wavelength spacing. At a tile edge with no same-lattice neighbour, the stencil extrapolates and the surface is C0 there.
- **Commanded speed is along the surface** (3-D speed with the vertical rate of the terrain included), not horizontal speed. That matches an odometer and keeps flat-ground behaviour unchanged.
- **The geoid's slope is not differentiated** in the surface derivatives (it is below 10⁻⁴, against terrain slopes of 10⁻² and more). Heights include N exactly.
- **Selection is by `bounds` or the whole directory.** It is not derived from platform positions, which would need the trajectories, which need the terrain. A platform leaving coverage is a resolution error for AGL heights and ground platforms, and a dry-run warning otherwise.
- **No example scenario with `[terrain]`.** Examples must lint clean and run, and no binary tiles are checked in. The CLI test generates a terrain directory beside a copy of `examples/minimal.toml`.

**New dependencies**

- `tiff` 0.11.3 (MIT), iqsim-terrain only, `default-features = false, features = ["deflate", "lzw"]`.
  - What it does: decodes the TIFF container (IFDs, strips and tiles, compression, predictors, sample formats).
  - Why not in-house: a correct TIFF decoder with Deflate and LZW is several thousand lines, while the GeoTIFF-specific part (the keys) is small and is done in-house.
  - Transitive (all pure Rust, vendor cleanly, no build-time network): flate2 1.1.11 (MIT/Apache), miniz_oxide 0.9.1 (MIT/Zlib/Apache), adler2 2.0.1, crc32fast 1.5.6, simd-adler32 0.3.10 (MIT), weezl 0.1.12, quick-error 2.0.1, and the existing half and zerocopy.
  - `zlib-rs` 0.6.10 (Zlib) is in `Cargo.lock` as an optional flate2 backend but is not built.
  - No JPEG, WebP or fax decoders.
- iqsim-terrain also uses the existing workspace `sha2`, `hex` and `libm` (and `proptest` as a dev-dependency). iqsim-cli gains `iqsim-terrain` as a dev-dependency (test tile generation). No new internal edges.

**Open questions**

- Prompt 23: should line of sight and diffraction sample the bilinear profile (the prompt's queries) or the bicubic ground surface? And should ground platforms' antennas then sit on the bicubic surface while the LOS terrain is bilinear?
- Should `[terrain]` also accept a list of directories or a tile manifest file, for large DTED holdings where a recursive scan reads thousands of headers? A scan currently reads every recognised header, even outside the bounds.
- GeoTIFF vertical CRSs beyond EGM96, EGM2008, generic MSL and WGS84 3D are refused. Is any other datum needed (e.g. NAVD88 with its own geoid)?
- Dry-run coverage samples only at bin starts, so a short excursion between samples is missed. A run still fails safely at resolution for AGL and ground platforms.

## Prompt 22 review fixes (2026-12-19)

A Codex review (read-only) of the prompt 22 working tree reported 17 findings. All were fixed, and each fix has a regression test. The review found no ordinary replay path that accepts a changed, removed or newly selected tile.

**Readers**

- **GeoTIFF:**
  - GeoKeys stored in the double and ASCII parameter tags are now only range-checked, never copied. Before, many keys over one range could allocate gigabytes from a small file.
  - Rasters are capped at 2²⁸ posts, and samples decode straight into the grid with no extra `Vec<f64>`.
  - Nodata now compares in the sample type: floats use GDAL's cast-to-type rule (`-9999.1` and `-3.4028235e38` now match Float32 samples), and integers need an exact i128 match.
  - Non-finite heights and heights beyond ±100 km are refused.
  - A vertical scale or offset (`ScaleZ` not 0 or 1, or a nonzero tie K or Z) is refused instead of misread.
  - Int64 and UInt64 samples are supported, as the docs already claimed.
  - Synth gained the `I64` and `U64` sample types and a `vertical` transform field.
- **DTED:** accuracy fields parse with padding on either side. The synthetic writer now emits the specification's right-justified `"  NA"`.

**Selection, cache and bundles**

- **Selection:** each tile is read once to take both its SHA-256 and its header information, which must equal the scan's. A same-size replacement with a different header between scan and selection is refused (`index::info_from_bytes`).
- **Cache loads:**
  - Every load re-derives the header from the verified bytes and compares all of it (datums, CRS, details), not only the geometry.
  - Every load passes the run's input check (`InputCheck`, `Terrain::with_input_check`), lazy loads and reloads after eviction included.
  - The runtime's input guard is now `Arc<dyn Fn + Send + Sync>`, and the terrain keeps it for the whole run.
- **Bundles:** a terrain directory equal to the bundle's files root relocates, because `Relocation::rest` now accepts the root itself.

**Queries**

- **Tile lookup** (`first_containing`) searches every whole-degree bucket within the 10⁻⁹° edge tolerance and both representations of longitudes near ±180°. A point at 30° that arrives as 29.999999999999996° after a radian round trip now finds its tile. Tiles across the antimeridian supply each other's stencil posts, so the surface is C1 across ±180°.
- **Profiles:**
  - Sampling uses the polar radius of curvature a/√(1−e²), an upper bound on every normal-section radius, so every chord is at most the step. The Gaussian radius gave 100.29 m chords at a 100 m step on the equator.
  - Counts are capped at 2²⁴ points with checked arithmetic.

**Ground following** (iqsim-geo)

- **Short pieces:** following pieces use the actual displacement (`Piece::hermite_exact`). The short-piece formula assumes smooth motion and left 5.3 mm position jumps at knots over a surface with a curvature jump; the test confirms this when the fix is reverted. Very short pieces now carry acceleration rounding noise instead (about 6·10⁻² m/s² at 1 ms). FlatGround still uses `Piece::hermite` (bit-identical).
- **Infeasible AGL rate:** a negative discriminant (no horizontal speed gives the commanded speed at that AGL rate on that slope) is now an error. Before, it was clamped to 0, which gave a wrong speed and a vanishing denominator. That denominator is √disc.
- **Route shooting:** uses the physical horizontal speed taken from the end velocity, not the AGL-rate channel. The first guess uses the faster of the start and waypoint speeds. A trial that leaves the terrain is shortened towards the shortest legal leg and retried; the accepted leg always lies on the terrain. Aircraft and flat-ground routes are unchanged.

**Dry run**: coverage instants are now integer picoseconds from the bin width in blocks. Summing float seconds could count the end twice.

**Tests added**
- iqsim-terrain:
  - Nodata, sample and vertical-transform checks; 64-bit types; oversized GeoKey references.
  - DTED accuracy justification.
  - Whole-degree edges after radian round trips, and the antimeridian.
  - Profile chord bound at the equator and the pole, and the count cap.
  - A same-size header change between scan and selection; the input check on loads and reloads.
- iqsim-geo:
  - Knot continuity of short pieces over a kinked surface.
  - An infeasible AGL rate.
  - A 45° route.
  - An accelerating leg near the terrain edge.
- iqsim-runtime:
  - A bundle with `path = "."`.
  - 11 coverage samples for a 1 s run in 100 ms bins.
- iqsim-scenario: `[terrain]` lint checks, and template terrain paths.

**Not changed:** no golden hashes, dependencies or graph edges. Contracts §22.4 and §25 were updated.

**Open questions**: none beyond the prompt 22 entry. Bilinear vs bicubic for line of sight remains for prompt 23.

## Prompt 23 planning (2026-12-19)

Split propagation work into 12 sessions in [prompt_23_prompts.md](../prompt_23_prompts.md). Implementation starts with 23a, the independent Python P.526 reference. The LOS interpolation choice remains open for 23b and the optional ITM integration decision for 23k. No simulator, contract, dependency or golden changes.

The document checks passed. `cargo xtask ci` stopped in the CLI quickstart test outside the sandbox. The reference consumer missed the acknowledgement deadline for stream 0, block 0, also reproduced with the isolated quickstart test.

## Prompt 23a — Independent P.526 diffraction reference (2026-12-19)

**What was built** (Python only; no Rust, contract, schema, dependency or golden changes)

- `tests/reference/p526_reference.py`: a standalone generator, standard library only (Python ≥ 3.9). It was written from **ITU-R P.526-16 (11/2025)**, the edition in force, which supersedes P.526-15. The text was read from the ITU PDF.
- **Method (chosen at plan approval).** §4.4 cascaded obstacles in the **knife-edge limit** (R = 0, so T(m,n) = 0, as noted after eq. 36). P.526-16 has no Deygout method. The method consists of:
  - the stretched string (eq. 44, aₑ = k × 6371 km) and 250 m grouping;
  - vertices from Attachment 1 (eqs 107–115) and h from eq. 116;
  - ν from eq. 26 and J from eq. 31, with J = 0 for ν ≤ −0.78;
  - sub-path losses from Attachment 2 (eqs 124–129);
  - the C_N correction (eqs 45–48).
- **Not chosen:** §4.4 with eq. 123 cylinder radii, and the §4.5.1 Bullington method.
- **Fixtures:** 25 named fixtures in `tests/reference/p526/` (one JSON file each plus `index.json` with SHA-256 values, 212 KB in all). Each holds:
  - millimetre-exact inputs;
  - `raw_loss_db`, `obstructed` and `applied_loss_db`;
  - a full breakdown of intermediate values, for diagnosing a mismatch in 23c.
- **Cases covered:**
  - clear (raw 0; and a partly blocked Fresnel zone, raw 2.53 dB but not applied);
  - grazing (exact, and ±5 mm);
  - single edges (hand case, shallow, deep, 60 km with curvature, the same geometry at 100 MHz, 1030 MHz and 10 GHz);
  - a k = 4/3 / k = 1 pair that flips obstruction;
  - a grouped broad ridge (eq. 112a vertex);
  - equal and unequal double edges at several spacings;
  - the 200 m (grouped) / 300 m (separate) threshold;
  - three ridges;
  - a partly obstructed sub-path;
  - irregular spacing;
  - a smooth convex surface (eq. 112b vertex).
- Frequencies range from 100 MHz to 10 GHz.
- `tests/reference/test_p526_reference.py`: 18 unittest self-tests.
- `tests/reference/README.md`: edition, sections, equations, conventions, the hand check and the regeneration commands.

**Conventions recorded for 23b and 23c** (README "Conventions")

- **Units:** metres and Hz, with λ = 299 792 458 / f.
- **Distances:** along the path from the transmitter, starting at 0 and strictly increasing.
- **Heights:** terrain heights above the datum, **without curvature**; curvature is applied once, inside the method, through aₑ. The phase-centre heights replace the first and last profile heights.
- **aₑ:** explicit in each fixture. `null` means flat Earth (two fixtures).
- **Ties:** in the stretched string they go to the farthest sample, so **grazing counts as clear**.
- **Raw versus applied:** the method's raw result is stored separately from the simulator's decision to apply it only when the path is obstructed. A clear ray has unity gain, so the loss jumps by about 6.03 dB at the line-of-sight boundary.

**Checks**

- **Hand case:** λ = 1 m, d₁ = 4 km, d₂ = 6 km, h = 20 m give ν = 1/√3 and J = 10.903 dB. The generator gives 10.9030 dB.
- **Self-tests:**
  - Boersma eq. (8) against Simpson quadrature (≤ 10⁻⁷).
  - Two clean edges against §4.3 eqs 39/40 (10⁻⁹ dB).
  - Curvature applied once: a curved profile against a flat profile carrying the bulge agrees to 7·10⁻¹⁵ dB; applying the bulge twice changes the result by more than 1 dB.
  - The tie and grouping rules, rejection of invalid input, raw versus applied, coverage, and frequency dependence.
- **Regeneration:** generating into two separate directories gave identical results (`diff -r` empty; `index.json` SHA-256 `53578287…58f0` both times). Both also match the checked-in fixtures, and `check` reports a match.
- `cargo xtask ci` passed (exit 0). Nothing in Rust changed, so this only confirms the tree is clean.

Commands:

```sh
python3 -I -m unittest discover -s tests/reference -p 'test_*.py' -v        # 18 tests OK
python3 -I tests/reference/p526_reference.py generate --out tests/reference/p526
python3 -I tests/reference/p526_reference.py check
```

**Deviations**

- **R = 0 instead of the eq. 123 cylinder radius** (user decision). The design says "multiple knife-edge", and the recommendation states that eq. 32 then reduces to knife-edge diffraction.
- **J from eq. 31, not the exact eq. 30.** Section 4.2 allows eq. 31. The difference reaches **0.12 dB** (ν ≈ 4.6), which is above the 0.1 dB budget, so 23c must use eq. 31 too.
- **Sub-path enhancement clipped.** J = 0 for ν ≤ −0.78 means L″ ≥ 0, which Attachment 2 permits. This also avoids counting the separately modelled ground reflection twice.
- **Readings of points the text leaves open:**
  - L″ = 0 when p > q (an empty range), as well as when p = q.
  - Terminal samples use the phase-centre heights in the Attachment 2 p/q restriction.
  - d₁ and d₂ are inter-vertex distances along the profile (Fig. 13), while h comes from eq. 116 (relative to w and z).
  - For flat Earth, the eq. 112a condition θ·aₑ ≥ d_xy becomes θ > 0.

**Results worth noting**

- `adjacent_points_300m_separate` gives 24.3 dB against 12.2 dB for the grouped 200 m case. That is the cascaded C_N correction's known pessimism for close edges, faithful to §4.4. It is the reason for the 250 m grouping rule.
- With DTED Level 1/2 spacing, broad ridges always group (eq. 112a/b vertices), so 23c must implement the multipoint vertex, not only single-point edges.

**Open questions**

- **23b:** confirm that grazing counts as clear for line of sight (matching the reference tie rule), or record a different rule and its effect on the fixtures' `obstructed` flag.
- **23b/23c:** should the simulator ever apply the raw loss on clear paths (whole-path sub-path loss, which is continuous across the line-of-sight boundary) instead of unity? The design and 23c say unity, which leaves a 6 dB step at every crossing.
- Should `cargo xtask ci` also run the Python self-tests and `check`? That would make python3 a CI requirement (it is present on RHEL 9 as platform python). 23a was told to make no Rust changes, so xtask is unchanged.

## Prompt 23b — Propagation decisions and line of sight (2026-12-19)

**What was built**

- **Decisions** (contracts §26.1; the `project_plan.md` Terrain paragraph). Prompt 22's open question is resolved.
  - **Interpolation:** line of sight and diffraction use the bilinear `Terrain::profile`. The bicubic surface stays for AGL heights and ground following. Bilinear never rises above a cell's posts, so it cannot create false ridge obstructions, and the two interpolants agree at every post.
  - **Datum:** WGS84 ellipsoid heights for both phase centres and terrain.
  - **Sampling:** the existing slerp profile (default step `resolution_m`; 100 m on the smooth Earth). The minimum is taken over interior samples only.
  - **Curvature:** the P.526 / 23a effective-Earth convention, applied once. aₑ = k·R_α, with R_α the WGS84 normal-section radius in the path azimuth at the midpoint. k must be finite and positive, default 4/3.
  - **Grazing:** clear (minimum clearance ≥ 0).
  - **Endpoints:** the terminals' own ground samples are never obstacles. Each phase centre's height above its ground sample is reported, and there is no guard zone.
  - **Gaps:** void or uncovered samples take the smooth-Earth height (the ellipsoid) and are counted. A missing terrain configuration reports `Coverage::SmoothEarth` instead.
  - **Short links:** visible, with no minimum.
  - The smooth-Earth warning is unchanged.
- **iqsim-terrain:**
  - New `los` module: `clearance`, `LosParams`, `Clearance`, `Coverage`, `PathProfile`, `PathSample`, `GroundSource`, `DEFAULT_K_FACTOR` and `SMOOTH_EARTH_STEP_M`.
  - The returned `PathProfile` follows the 23a fixture convention (distances, ellipsoid heights without curvature, terminal heights, aₑ, a per-sample clearance and source), which is the input 23c needs.
  - Endpoints are put in canonical order first, so swapping them gives bit-identical visibility and clearances.
  - New error variant `TerrainError::Query`.
  - The slerp path sampling moved out of `Terrain::profile` into a shared `sample_path`. A digest of profile output over four paths was identical before and after the move. That temporary test is removed; the existing profile tests still pass.
- No runtime, scenario or schema changes. Runtime wiring belongs to 23f and 23g.

**Tests**

- iqsim-terrain unit tests: R_α equals M (north-south) and N (east-west) within 10⁻⁷, √(MN) for zero length, and is symmetric; invalid k and step are refused.
- `tests/los.rs`, 9 tests, all on synthetic GeoTIFF tiles from `synth`:
  - A clear path, and a ridge that masks it. Every interior clearance matches the analytic terrain, ray and bulge to within 2·10⁻⁴ m.
  - A raised endpoint restores visibility.
  - Grazing at ±1 cm.
  - The smooth-Earth horizon √(2aₑh₁) + √(2aₑh₂) at 0.99 and 1.01 of its distance, for k = 4/3, 1 and 2. A 65 km link is visible only with k = 4/3.
  - k = 1 against the straight ECEF segment's lowest ellipsoid height, found independently: they agree to **0.8 mm**, with a 1 cm tolerance. Applying the bulge twice would be off by about 20 m.
  - Vertical, 30 m and coincident links.
  - Void and outside gaps are counted and filled; a link beyond the horizon over uncovered ground stays blocked; the smooth-Earth status is distinct from uncovered samples.
  - Determinism and reciprocity.
  - Invalid k, step, phase centre and antipodal endpoints.
- `cargo xtask ci` passed (exit 0): format, clippy with `-D warnings`, every test, rustdoc with `-D warnings`, and the dependency graph.

**Deviations**

- **aₑ = k·R_α instead of P.526's k × 6371 km.** It is within 0.3 % of the true local curvature (0.8 mm at k = 1 on 33 km). The 23a fixtures carry aₑ explicitly, so 23c is unaffected.
- **Small-angle model for all rays.** For steep rays (an aircraft close to a ground station) the clearance is vertical, and the ray's slope errs by about h/R, roughly 0.8 m at 1 km from the station for a ray climbing at 0.5 to 10 km altitude. This is documented, and such rays rarely pass close to terrain.

**Open questions**

- **23c:** on the smooth Earth, or over long smooth gaps, the knife-edge method sees one long grouped obstruction (the 23a `smooth_dish_112b` fixture). Its loss is far below spherical-Earth diffraction (P.526 §3) for paths well beyond the horizon. Should 23c accept that, cap it, or add §3 later?
- **Gap fill at the ellipsoid:** over seas or coastal voids the sea surface is at the geoid N (up to ±100 m), not at h = 0. The fill could use the run's geoid when one is configured. It is kept at the ellipsoid for now, to match the existing smooth-Earth convention.
- **Performance (for 23g):** a 300 km link at DTED Level 2 spacing samples about 10,000 points per query. Geometry-rate evaluation may need caching or a coarser step for long links.
- From 23a, still open: whether `cargo xtask ci` should run the Python reference checks.
