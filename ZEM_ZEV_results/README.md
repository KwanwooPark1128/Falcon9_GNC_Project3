# Original ZEM/ZEV targeting results

These figures and tables are preserved from the original branch at `4136ef2`, using the older targeting-only scorer. They do not establish physical-landing success under the current contact/pose criteria. The identity summary below has `first_contact_time_s: null` and ends 0.00749 m above ground. Use [the integration handoff](../docs/project3/HANDOFF.md) to produce current results.

Under that legacy score, identity passed and 10/20 synthetic-navigation runs passed. All 20 ended within 2 m and 19 within 2 m/s.

Design, settings and limits: [docs/project3/ZEM_ZEV.md](../docs/project3/ZEM_ZEV.md). Code: [project3/zem_zev.py](../project3/zem_zev.py).

## At a glance

| Run | Legacy targeting pass | Position error | Speed error | Max actual tilt (limit 30°) | Fuel |
|---|---|---|---|---|---|
| Native, identity navigation | Yes | 0.05 m | 0.47 m/s | 29.38° | 6,677 kg |
| Native, synthetic_eskf, seeds 0–19 | 10/20 | 0.16–1.61 m (all < 2 m) | 0.40–2.30 m/s (19 < 2 m/s) | 28.57–29.77° | 6,647–6,681 kg |

Score rule: at t = 33 ± 0.01 s, ‖r‖ ≤ 2 m, ‖v‖ ≤ 2 m/s, no earlier ground contact, and every path/force/tilt/descent check passes.

| ESKF failure | Runs | Meaning |
|---|---|---|
| `no_early_contact`, `fixed_terminal_epoch` | 8 | Touched ground 0.01–0.14 s before 33 s, otherwise within 2 m / 2 m/s. Team question D2 |
| `monotonic_descent` | 1 | Small upward speed in the last second (seed 2) |
| `terminal_velocity` | 1 | 2.30 m/s, mostly east (seed 19); see the seed-19 figure |

Per-seed numbers: [eskf_seeds.csv](eskf_seeds.csv). Full nominal score: [nominal_identity_summary.json](nominal_identity_summary.json).

## Figures

**Nominal run, identity navigation.** Thrust stays between the dashed engine limits; the requested and actual tilt stay under 30°. ZEM and ZEV go to zero at 33 s. The law's raw command hits a limit only in the first 2.4 s (tilt cone) and the final 0.1 s tick.

![Nominal identity run](figures/zem_zev_nominal_identity.png)

**ESKF, all 20 seeds.** Green passes, red fails. Every terminal position is inside the 2 m circle; one horizontal velocity is outside 2 m/s. Bars show how early each run touched the ground; the dashed line is the 0.01 s tolerance.

![ESKF seeds 0-19](figures/zem_zev_eskf_seeds.png)

**Worst ESKF case, seed 19.** In the last 3 s the requested tilt rises to the cone to stop an eastward drift, but the actual thrust follows slowly (pointing reference slews at 2 deg/s, team question D1), so 2.3 m/s remains.

![ESKF seed 19](figures/zem_zev_nominal_eskf.png)

## Reproduce

From the repository root in bash, after `python -m pip install -e ".[dev,optimization]"`:

```console
python -m project3.native --method zem_zev --navigation identity --output results/p3_zem_identity
for s in $(seq 0 19); do python -m project3.native --method zem_zev --navigation synthetic_eskf --seed $s --output results/p3_zem_eskf/seed$s; done
python -m project3.plot_zem_zev --nominal results/p3_zem_identity --nominal-eskf results/p3_zem_eskf/seed19 --seeds results/p3_zem_eskf
```

Generated on 2026-11-30 from branch `Dev-Ryu_ZEM/ZEV` (law commit `3ffc466`), Windows 11, Python 3.14. Each native run takes about 4 s. Same seed gives the same result.
