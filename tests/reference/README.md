# Independent P.526 diffraction reference

`p526_reference.py` is a standalone Python generator for expected multiple knife-edge diffraction losses. It was written from the text of the ITU-R recommendation before any prompt 23 Rust code existed, and it shares nothing with the simulator. The Rust implementation (prompt 23c) must reproduce every fixture in `p526/` within **0.1 dB**. That is the "Diffraction" row of the validation table in `project_plan.md`.

- **Language and dependencies:** Python 3.9 or later, standard library only (no numpy or scipy). It runs offline on a stock RHEL 9 `python3`.
- **Inputs to the generator:** none outside this directory. Every profile is built in the generator from arithmetic only (triangles, parabolas and fixed steps; no `exp` or trigonometry), then rounded to the millimetre.

## Source

**Recommendation ITU-R P.526-16 (11/2025), "Propagation by diffraction"**, the edition in force when this was written (approved 2025-11-02). It supersedes P.526-15 (10/2019).

- §4.1 to §4.4 have the same content in both editions, but equation numbers in the Annex 1 attachments differ.
- Every number below is from **P.526-16**.

| Item | P.526-16 reference |
| --- | --- |
| Fresnel integrals (self-test only) | §2.7, eqs (6)–(10), Boersma coefficients |
| Knife-edge parameter ν | §4.1, eq. (26) |
| Exact J(ν) (self-test only) | §4.1, eq. (30) |
| J(ν) used by the method | §4.1, eq. (31) |
| Rounded obstacle, R → 0 limit | §4.2, eq. (32) and the note after eq. (36) |
| Double isolated edges (self-test only) | §4.3, eqs (39), (40) |
| Stretched string, a_e = k × 6371 km, 250 m grouping | §4.4, eq. (44) |
| Total loss and spreading correction C_N | §4.4, eqs (45)–(48) |
| Diffraction angle and vertex | Annex 1, Attachment 1 §1, eqs (107)–(115) |
| Obstacle height h | Attachment 1 §2, eq. (116) |
| Sub-path losses L″ | Attachment 2, eqs (124)–(129) |

## Method: §4.4 cascaded obstacles, knife-edge limit

P.526-16 has no Deygout method. The **multiple knife-edge** method implemented here is §4.4 ("Multiple isolated cylinders") with every cylinder radius R = 0. Then T(m, n) = 0 and each obstacle loss L′ᵢ is the knife-edge loss J(νᵢ) (§4.2: "as R tends to zero, T(m,n) also tend to zero. Thus, equation (32) reduces to knife-edge diffraction"). This is the one deliberate departure from §4.4 as written, which takes R from Attachment 1 eq. (123). Prompt 23a's plan approval chose this option over §4.4 with cylinders and over the §4.5.1 Bullington method.

Steps, all in SI units (metres, Hz, radians):

1. **Profile heights.** The method uses the terrain heights with the first and last replaced by the transmitter and receiver phase-centre heights (§4.4: "the first and last being the heights of the transmitter and receiver above sea level"). λ = 299 792 458 / f.
2. **Stretched string (eq. 44).**
   - From string point s, the next string point is the sample i > s with the greatest e = (hᵢ − hₛ)/dₛᵢ − dₛᵢ/(2aₑ).
   - **Ties go to the farthest sample**, so a sample exactly on a ray (grazing) is not a string point.
3. **Grouping.** Intermediate string points that are consecutive profile samples no more than **250 m** apart (≤) form one obstruction. Terminals are never grouped. Each obstruction is characterised by profile indices w, x, y, z (§4.4, Fig. 14).
4. **Vertex (eqs 107–115).**
   - A single-point obstruction has its vertex at x (eqs 111, 114).
   - A multipoint obstruction uses eq. (112a) when θ·aₑ ≥ d_xy and eq. (112b) otherwise, then eq. (115).
   - With flat Earth (aₑ = ∞), the eq. (112a) condition becomes θ > 0.
5. **Height (eq. 116):** h = h_v + d_wv·d_vz/(2aₑ) − (h_w·d_vz + h_z·d_wv)/d_wz.
6. **Distances.** d₁ and d₂ are the inter-vertex distances to the previous and next vertex, or terminal (Fig. 13, s₁ and s₂), measured along the profile. They must be positive, otherwise the profile is rejected as degenerate.
7. **Edge loss.** νᵢ follows eq. (26), and L′ᵢ = J(νᵢ).
8. **Sub-paths (Attachment 2).**
   - L″(w x) is taken for the first obstruction, and L″(y z) for every obstruction.
   - A path with no obstruction uses the whole path (u = 0, v = n − 1).
   - The p/q restriction, eqs (124)–(129) and ν = −C_F·√2 are applied as written. Ties in the minimum keep the sample nearest u.
   - L″ = 0 when p = q (as written) and also when p > q (an empty range).
   - In the restriction, terminal samples use the phase-centre heights (step 1).
9. **Spreading correction.** C_N follows eqs (46)–(48), with s₁ = (s₁)₁ in eq. (47). For one obstruction C_N = 1. For two it equals the §4.3 correction L_c of eq. (39).
10. **Total (eq. 45):** L_d = Σ L′ᵢ + L″(w x)₁ + Σ L″(y z)ᵢ − 20 log₁₀ C_N.

### J(ν)

The method uses **eq. (31)** for ν > −0.78 and **0 for ν ≤ −0.78**. This is the convention §4.5.1 states after eq. (52).

- Eq. (31) gives 0.004 dB at −0.78, so J is continuous and never negative.
- For the same reason, L″ never carries a sub-path enhancement (Attachment 2 allows clipping it at zero). That also avoids counting the ground reflection twice: the simulator models it as its own path (prompts 23d to 23e).
- **Eq. (31) is not the exact J.** It differs from eq. (30) by up to **0.12 dB** (at ν ≈ 4.6), which is more than the 0.1 dB budget. The Rust implementation must use eq. (31) too. The self-tests measure the difference.

### Raw result versus the simulator's decision

Each fixture stores three results:

- `raw_loss_db`: the method's result. It is non-zero for a clear path whose first Fresnel zone is partly obstructed: a whole-path sub-path loss.
- `obstructed`: true when the string has at least one intermediate point, so line of sight is blocked under the tie rule above.
- `applied_loss_db`: `raw_loss_db` when obstructed, otherwise 0.

The design applies diffraction loss only to obstructed links, so a clear direct ray has unity gain. The loss therefore jumps by about J(0) ≈ 6.03 dB at the line-of-sight boundary, which prompt 23h turns into an explicit split. Grazing counts as clear. Prompt 23b must adopt the same grazing rule or record the difference.

## Conventions for consumers of the fixtures

| Quantity | Convention |
| --- | --- |
| `distance_m` | Distance from the transmitter along the path, metres. Strictly increasing, starts at 0, the last value is the path length. Spacing need not be uniform. The method uses horizontal distances and small-angle geometry (§4.4: valid below about 5°). |
| `terrain_height_m` | Terrain height above the datum at each sample, metres, **with no Earth-curvature correction**. Curvature is applied once, inside the method, through aₑ (eqs 44, 108–110, 115, 116, 128). The end values are the terrain under the terminals. They do not enter the result (step 1), but they are kept so the profile is complete. |
| `tx_height_m`, `rx_height_m` | Phase-centre heights above the same datum, metres. |
| `frequency_hz` | Carrier frequency, Hz. |
| `effective_earth_radius_m` | aₑ in metres, equal to `k_factor` × 6 371 000 (§4.4). `null` means flat Earth (no curvature), used only by `grazing_exact_flat` and `single_edge_hand`. A consumer may pass aₑ = +∞, because d/(2aₑ) then evaluates to 0. |
| Inputs | Millimetre decimals. The JSON text is exactly the value the generator used. |
| Results | Shortest round-trip doubles (Python `repr`). |

The `breakdown` object records every intermediate value, for diagnosing a mismatch in Rust:

- the string points;
- for each obstruction: w, x, y, z, the vertex rule, the vertex distance and height, h, d₁, d₂, ν and the loss;
- for each sub-path: u, v, p, q, the critical sample, ν and the loss;
- the spreading correction in dB.

## Fixtures

`p526/index.json` lists every fixture with its SHA-256 and results.

| ID | Case |
| --- | --- |
| `clear_wide` | Clear, first Fresnel zone free: raw 0. |
| `clear_fresnel_partial` | Clear line of sight, partly obstructed Fresnel zone: raw > 0, applied 0. |
| `grazing_exact_flat` | A sample exactly on the ray (exact in binary): a tie, so clear. Raw = J(0). |
| `grazing_clear_5mm` / `grazing_blocked_5mm` | k = 4/3, ridge top about 5 mm below or above the curved-Earth ray. |
| `single_edge_hand` | The hand check below. |
| `single_edge_100mhz` / `_1030mhz` / `_10ghz` | The same geometry; only the frequency changes. |
| `single_edge_shallow` / `single_edge_deep` | Small ν at 1090 MHz; deep shadow at 3 GHz. |
| `single_edge_long_curved` | 60 km, where the Earth bulge (about 47 m) dominates. |
| `k_factor_4_3_clear` / `k_factor_1_blocked` | The same profile: clear with k = 4/3, obstructed with k = 1. |
| `broad_ridge_30m` | A rounded ridge at 30 m spacing: a grouped obstruction with the eq. (112a) vertex. |
| `double_edge_equal_wide` / `_close` | Two similar edges 8 km and 2 km apart. |
| `double_edge_unequal` / `_unequal_3ghz` | A dominant edge and a minor edge. |
| `adjacent_points_200m_grouped` / `_300m_separate` | The 250 m grouping rule. The separate case shows the cascaded correction's known pessimism for close edges (24.3 dB against 12.2 dB grouped), faithful to the text. |
| `multi_ridge_3` | Three edges at 90 m spacing (like DTED Level 1). |
| `multi_ridge_subpath` | Two edges with a hill partly obstructing the sub-path between them. |
| `irregular_spacing` | Non-uniform spacing from 37 to 210 m. |
| `smooth_dish_112b` | A long grouped obstruction over a smooth convex surface: the eq. (112b) vertex. |

The generator checks each fixture's structural claims as it writes it: obstruction state, number of edges, vertex rules and sub-path loss. It refuses to write a fixture that does not exercise its case.

## Hand check (`single_edge_hand`)

- **Setup:** flat Earth, f = 299.792458 MHz, so λ = 1 m exactly. The path is 10 km with samples every 1 km, terminals at 100 m, a single 120 m sample at 4 km, and all other terrain at 0.
- **Geometry:** h = 120 − 100 = 20 m, d₁ = 4000 m, d₂ = 6000 m.
- **ν** = 20 · √(2 · (1/4000 + 1/6000)) = 20 / √1200 = 1/√3 = 0.57735.
- **J** = 6.9 + 20 log₁₀(√(0.47735² + 1) + 0.47735) = 6.9 + 20 log₁₀(1.58543) = 6.9 + 4.0029 = **10.903 dB**.
- **Other terms:** the sub-paths clear their Fresnel zones by more than 2.5 F₁ (ν < −3.5, so L″ = 0), and C_N = 1 for one edge. Total = 10.903 dB. The generator gives 10.9030 dB.

## Self-tests

Run from the repository root:

```sh
python3 -I -m unittest discover -s tests/reference -p 'test_*.py' -v
```

They cover:

- **Knife-edge loss:**
  - the hand case;
  - J(0) = 6.0329 dB;
  - continuity at the −0.78 cutoff, and monotonic J;
  - Boersma eq. (8) against Simpson quadrature of eqs (7a)/(7b) (≤ 10⁻⁷);
  - eq. (31) against eq. (30): the worst difference lies between 0.1 and 0.13 dB.
- **The method:**
  - two clean edges against §4.3 eqs (39)/(40), to 10⁻⁹ dB;
  - curvature applied once: a curved profile equals a flat-Earth profile carrying the bulge, to about 10⁻¹⁴ dB, while applying the bulge twice changes the result by more than 1 dB;
  - the tie rule;
  - the 250 m grouping threshold (250 m grouped, 250.5 m separate);
  - terminal heights replacing the profile ends;
  - rejection of invalid input (distances not increasing or not starting at 0, mismatched lengths, a single sample, f ≤ 0, aₑ ≤ 0 or infinite, non-finite values).
- **Fixtures:**
  - the checked-in fixtures match a fresh generation byte for byte;
  - two generations are identical;
  - the stored inputs reproduce the stored results bit for bit;
  - raw versus applied;
  - coverage (every case class, all three vertex rules, at least 3 edges, at least 5 frequencies);
  - frequency alone changes the obstructed loss;
  - the k-factor pair.

## Regenerating

```sh
# Write the fixtures (after an intentional change to the generator):
python3 -I tests/reference/p526_reference.py generate --out tests/reference/p526

# Verify that the checked-in fixtures match the generator (exit status 1 on any difference):
python3 -I tests/reference/p526_reference.py check

# Reproducibility check: two separate directories must be identical.
python3 -I tests/reference/p526_reference.py generate --out /tmp/p526-a
python3 -I tests/reference/p526_reference.py generate --out /tmp/p526-b
diff -r /tmp/p526-a /tmp/p526-b
```

- The output is deterministic: there are no timestamps, key order is fixed, and floats use the shortest round-trip form.
- The results depend only on IEEE double arithmetic, `sqrt` and `log10`. A different C library could change the last bit of `log10`, which is many orders of magnitude below the 0.1 dB budget. On a given machine the output is byte-identical.
- Change a fixture only by changing the generator, never by editing the JSON, and never to fit the Rust results.

# Independent atmospheric delay reference

`atmosphere_reference.py` generates the fixtures in [`atmosphere/`](atmosphere/README.md) for prompt 29 (contracts §32), in the same way: Python standard library only, written from the published formulas, sharing nothing with the simulator. `crates/iqsim-geo/tests/atmosphere.rs` compares the Rust models with them.

```
python3 -I tests/reference/atmosphere_reference.py check
python3 -I -m unittest discover -s tests/reference -p 'test_atmosphere_reference.py'
```

# Independent GPS broadcast reference

`gnss_reference.py` computes satellite orbits, clocks and whole LNAV subframes from the RINEX files in `examples/gnss/`, written from the text of IS-GPS-200N (1 August 2022) without sight of the simulator's code. Arithmetic is 50-digit decimal, standard library only. Fixtures, conventions and commands are in [`gnss/README.md`](gnss/README.md).

- `crates/iqsim-geo/tests/gnss_reference.rs` compares every raw parameter, orbit and clock (the "GPS orbit and clock" row of the validation table, limit 1 mm).
- `iqsim_runtime::gnss::tests` compares all 102 subframes word for word.
