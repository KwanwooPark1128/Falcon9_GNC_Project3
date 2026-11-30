# Integration handoff

Owners: Anand and Philipp jointly own navigation, simulator integration, scenario design and repeated testing. Jaehyun owns ZEM/ZEV; Kwanwoo owns optimization and final review of both laws.

## Included code

- Jaehyun's fixed-epoch ZEM/ZEV implementation, settings, diagnostics, tests and original figures.
- Optimization guidance with the preserved fixed 33 s comparison and a separate optimized-time policy.
- Philipp's paired scenario runner, navigation checks, resumable campaigns and aggregate analysis.
- One shared scoring path for native runs and campaigns, including actual contact and touchdown pose.

Initial conditions, sensor noise, physical limits, the positive powered-thrust floor and the 33 s comparison are unchanged. Guidance receives navigation estimates. Mass remains an explicitly ideal auxiliary channel; scenarios can apply a mass-estimate error without changing truth.

The course brief (p. 5) requires fixed-terminal-time powered-descent optimization in the Baseline; free-final-time optimization is Advanced. It does not prescribe 33 s or require an identical fixed time for both laws. The 33 s comparison is a project choice; the ±0.25 s contact tolerance follows the [correlated sensor-state budget](CONTACT_TIMING.md).

The fixed laws share an estimate-only terminal coast guard. The simulator can observe contact until 34 s while the guidance target stays 33 s. Actual contact outside 33 ± 0.25 s fails; observation-window completion is not success. The positive engine floor applies while powered, and any recorded cutoff must produce actual engine shutdown.

## Start

```console
python -m pip install -e ".[dev,optimization]"
python -m project3 audit
python -m project3 verify
python -m project3.campaign --list
```

Run both laws with identical conditions and seeds on the fixed comparison:

```console
python -m project3.campaign --name fixed_nominal --cases A_eskf --methods zem_zev optimization --seeds 0 5 --workers 1 --full-logs
python -m project3.analysis results/campaigns/fixed_nominal
python -m project3.campaign --name fixed_smoke --smoke --methods zem_zev optimization --workers 1 --full-logs
python -m project3.analysis results/campaigns/fixed_smoke
```

A completed episode is not necessarily a successful landing. Inspect `score.passed`, contact quality, every failed check and solver/deadline failures. A completed campaign can contain failed landings; failures remain in its denominator and output files.

## Separate optimized-time experiment

ZEM/ZEV implements the fixed policy. Keep optimization's event-terminated experiment separate:

```console
python -m project3.benchmark --time-policy optimized --navigation synthetic_eskf --repeats 5 --first-seed 0 --output results/optimized_benchmark.json
python -m project3.campaign --name optimized_nominal --cases A_eskf --methods optimization --time-policy optimized --seeds 0 5 --workers 1
python -m project3.analysis results/campaigns/optimized_nominal
```

Do not compare these success rates as if the termination policies were identical. Mixed-policy campaigns and analyses are rejected. Optimized mode preserves the 33 s reference in a separate comparison; it requires actual cutoff followed by safe contact. Authorized engine-off coast does not violate the powered-thrust floor or imply a 90° thrust-direction jump.

## Outputs and reproducibility

Each episode writes `manifest.json`, `problem.json`, `summary.json` and, when completed, `series.npz`. `--full-logs` adds guidance records, sensor/navigation telemetry and resolved truth/sensor/filter/onboard configurations. Manifests record both laws' settings and implementation fingerprints; changing either law invalidates cached results. Metrics use the saved problem rather than today's default configuration.

Analysis produces `analysis/episodes.csv`, `summary_by_case.json` and `comparison.md`. Pairing checks include scenario inputs and seed. Saturation fractions use each law's diagnostic flags; requested, pointing-limited and actual forces remain distinct.

```console
python -m project3.campaign --name fixed_nominal --verify-serial 5
```

The repeatability audit retains exact trajectory comparisons, numerical differences and pass-level changes. Online planning has explicit wall-clock failure budgets, so record machine/load and inspect fallback diagnostics when differences occur. Use one worker for deadline evidence. `--final` requires a clean checkout, configured seed ranges and `--workers 1`.

## Work remaining for Anand and Philipp

1. Run the nominal paired comparison and confirm that failures are classified consistently.
2. Run `python -m project3.nav_check --seeds 20 --ins-comparison --output results/nav_check`; retain estimation errors and consistency metrics.
3. Extend from the smoke subset to the existing B/C/D/E scenario groups without changing ranges or limits after seeing outcomes.
4. Check repeatability, aggregate failed checks and prepare paired tables/figures. Return law-specific failures to the corresponding owner.

The original ZEM/ZEV figures and 10/20 result were generated on the older targeting-only scorer at `4136ef2`. In particular, its identity example ended above ground without contact. They are historical evidence, not validation under the current contact/pose criteria. Preserve the originals and use newly generated summaries for current conclusions.

## Checks

```console
python -m ruff check project3 tests/project3
python -m pytest project3/tests tests/project3 tests/test_synthetic_eskf.py tests/sim/test_multirate.py tests/sim/test_timing_contract.py tests/sim/test_success_semantics.py tests/gnc/test_allocation.py -q
```

Algorithm details: [ZEM/ZEV](ZEM_ZEV.md), [optimization](OPTIMIZATION.md). Shared boundaries and provenance: [problem](PROBLEM.md), [sources](SOURCES.md). Detailed scenario and verification work packages remain in [Plan 1](PLAN_1_INTEGRATION.md) and [Plan 2](PLAN_2_VERIFICATION.md).
