<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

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
