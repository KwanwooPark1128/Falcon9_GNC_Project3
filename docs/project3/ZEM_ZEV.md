# ZEM/ZEV guidance

Owner: Jaehyun. The fixed-time law uses navigation estimates, the shared nonlinear model and the original 33 s epoch. [HANDOFF.md](HANDOFF.md) contains paired campaign commands.

## Vertical braking

At each 0.1 s update, τ = max(33 − t, 0.1 s).

ZEM = rₜ − (r̂ + v̂τ + ½gτ²), ZEV = vₜ − (v̂ + gτ).

a = 6 ZEM/τ² − 2 ZEV/τ, and F = m̂(a − aᴅ).

The vertical channel retains this terminal law. Gravity enters once through the zero-effort prediction. Drag feedforward uses the common atmosphere, drag coefficient and area.

## Horizontal steering

Position and velocity targeting alone allow nonzero terminal horizontal acceleration. That can demand a tilted vehicle at touchdown. The horizontal channel therefore tracks a fifth-degree position reference with zero terminal acceleration:

rᵣ(t₀) = r̂(t₀), vᵣ(t₀) = v̂(t₀), aᵣ(t₀) = a₀;
rᵣ(33) = rₜ, vᵣ(33) = vₜ, aᵣ(33) = 0.

The initial acceleration matches the configured initial nose direction, the initial vertical thrust request and estimated drag. The first navigation observation initializes the reference. No truth state is read. [horizontal_reference.py](../../project3/horizontal_reference.py) solves these boundary equations analytically in normalized time. This steering construction and its settings are project design choices; it is not a published Falcon 9 trajectory or evidence for choosing 33 s.

ZEM/ZEV corrects tracking error using a bounded prediction horizon:

τ꜀ = min(18 s, max(33 − t, 8 s)).

δr = rᵣ − r̂, δv = vᵣ − v̂;
δZEM = δr + δvτ꜀, δZEV = δv.

aₕ = aᵣ + 6 δZEM/τ꜀² − 2 δZEV/τ꜀.

Here aᵣ is the reference velocity increment divided by the upcoming command-hold duration. This accounts for the 0.1 s force hold. The finite horizon bounds the amplification of late navigation noise. It does not change the mission endpoint or add time optimization.

## Limits and settings

[config/zem_zev.json](../../project3/config/zem_zev.json) contains designed controller settings:

| Setting | Value | Purpose |
|---|---:|---|
| Tilt margin | 1.5° | Command cone of 28.5° inside the shared 30° limit |
| Minimum vertical time to go | 0.1 s | One guidance period |
| Horizontal tracking horizon | 8–18 s | Bounded late steering gains |
| Drag compensation | Enabled | Compensate the declared common drag model |

The shared force limiter adds vertical thrust to satisfy the positive engine floor and cone before limiting maximum magnitude. A small lateral correction therefore remains small when vertical feedback requests subminimum thrust. The adapter still applies the shared 2°/s pointing-reference limit.

Both fixed-time laws use [landing_guard.py](../../project3/landing_guard.py). In the final second, it first reduces throttle when a positive powered force can retain descent through the next hold. Only unavoidable ascent at minimum thrust can trigger an irreversible safe-coast cutoff. The energy check includes two posterior standard deviations. Otherwise shutdown occurs at 33 s. The simulator observes at most 1 s beyond that target; contact outside the [budgeted ±0.25 s window](CONTACT_TIMING.md) fails.

Diagnostics retain the original terminal ZEM/ZEV, raw force and acceleration, saturation flags and settings hash. `tracking_horizon_s` identifies the separate horizontal tracking horizon. Raw force diagnostics describe the implemented shaped command.

## Validation

```console
python -m unittest discover -s project3/tests -v
python -m project3.campaign --name fixed_nominal --cases A_eskf --methods zem_zev optimization --seeds 0 5 --workers 1 --full-logs
python -m project3.analysis results/campaigns/fixed_nominal
```

The horizontal-tracking figure in the report (Section 2.4) is reproduced from the full-log diagnostics episode:

```console
python -m project3.campaign --cases A_eskf --methods zem_zev --name latex_diagnostics --seeds 0 1 --full-logs --workers 1
python -m project3.plot_zem_zev_tracking results/campaigns/latex_diagnostics/A_eskf/zem_zev/seed_0 ZEM_ZEV_results/figures/zem_zev_tracking
```

Actual contact, position, speed, pose, path limits and every full guidance call below 0.1 s are required. The common contact window is 33 ± 0.25 s, as derived in [CONTACT_TIMING.md](CONTACT_TIMING.md). Sensor height uncertainty can still cause early or late contact. Recorded shutdown permits zero force only after its cutoff; powered minimum thrust remains positive, and actual shutdown is checked. A targeting-only or unit-test pass is not a successful physical landing. Historical figures in ZEM_ZEV_results use an older controller/scorer and are not current validation.

Boundary conditions and provenance: [PROBLEM.md](PROBLEM.md), [SOURCES.md](SOURCES.md).
