# Contact-time acceptance

The planned terminal epoch remains **33 s**. Actual first contact must lie in **[32.4, 33.6] s**, using a common **±0.6 s** window for both laws. Initial conditions, sensors, guidance/control clocks, minimum powered thrust and all position/speed/pose/path limits are unchanged. The optimization still targets the original terminal state at 33 s; this window changes evaluation only.

## Literature and project choices

| Source | What it supports | What is chosen here |
|---|---|---|
| [Blackmore (2017)](https://www.nationalacademies.org/read/23659/chapter/10), “Small Margin for Error”, pp.35–36; “Recent Advances”, pp.37–39 | Precise vertical position/velocity control, upright touchdown and disturbance dispersions | A contact-time uncertainty budget; Blackmore supplies no ±0.6 s value |
| [Zaragoza Prous et al. (2025)](https://doi.org/10.3390/aerospace12020111), §4.2.1 | Terminal position/velocity margins of 2 m and 2 m/s | Retain the existing project norms and additional contact limits; no timing number is taken from this paper |
| [NIST, Expanded uncertainty and coverage factors](https://physics.nist.gov/cuu/Uncertainty/coverage.html) | Expanded uncertainty U = ku and the interpretation of coverage factors | Use k = 3 as an engineering reserve; it is not a 99.7% mission-success claim |

The numerical window is a derived **project criterion**, not a published Falcon 9 requirement. It was fixed from the inputs below before rerunning the paired verification. Observed contact times and pass counts do not enter its calculation.

## Sensor uncertainty budget

The unchanged [sensor configuration](../../configs/gnc/navigation/synthetic_eskf.yaml) specifies radar height σ = 0.5 m at 20 Hz, IMU acceleration σ = 0.08 m/s² per 100 Hz sample, GNSS position/velocity σ = 2.5 m / 0.15 m/s, and accelerometer-bias process noise 0.0005. These are inherited research-demo assumptions, not Falcon 9 flight specifications.

[contact_timing.py](../../project3/contact_timing.py) propagates a three-state vertical covariance model: height, Up velocity and accelerometer bias. Initial position/velocity covariance uses one GNSS observation. Bias standard deviation 0.1 m/s² matches the existing ESKF initializer. Thereafter only IMU propagation and radar updates are used; subsequent GNSS aiding is omitted. The propagation uses discrete IMU sample noise and the Joseph covariance update.

We choose 10 s of radar aiding and take the maximum standard deviation during seconds 9–10 of that covariance calculation. Rounded upward to 0.01 SI units:

| Quantity | Covariance calculation | Adopted budget |
|---|---:|---:|
| Height standard deviation σₕ | 0.110074 m | 0.12 m |
| Vertical-speed standard deviation σᵥ | 0.055544 m/s | 0.06 m/s |
| Expanded height error bₕ = 3σₕ | — | 0.36 m |
| Expanded speed error bᵥ = 3σᵥ | — | 0.18 m/s |

The 10 s aiding duration and rounding are declared design assumptions in [contact_timing.json](../../project3/config/contact_timing.json). This reduced covariance model omits attitude coupling; it is not asserted to bound every full ESKF scenario. Verification must also inspect at least 10 s of radar availability and the full ESKF posterior envelope during the final second against 0.12 m / 0.06 m/s. Stress scenarios with outages or model mismatch require separate validity checks, not automatic widening of the common window.

## Nonlinear time sensitivity and clock allowance

Dividing height error by terminal speed is singular at the zero-speed target. Instead, use a local constant-acceleration sensitivity model around terminal braking.

The guard cannot cut off before t = 32 s. Minimum mass flow, using the conservative effective-force floor and minimum ambient pressure in the corridor, is 180.041639 kg/s. Therefore total mass during the final second is at most:

M = 36079 − 32 × 180.041639 = 30317.667547 kg.

With the unchanged 30° force cone and surface gravity, a conservative powered vertical deceleration is:

aₘᵢₙ = Fₘᵢₙ cos(30°)/M − g = 4.802281 m/s².

Upward drag during descent is omitted from this lower bound. The local timing allowance Δtᵤ solves:

½aₘᵢₙΔtᵤ² − bᵥΔtᵤ = bₕ,

Δtᵤ = [bᵥ + √(bᵥ² + 2aₘᵢₙbₕ)]/aₘᵢₙ = 0.426498 s.

Add one complete period from each existing clock as a conservative allowance for held commands, control execution, navigation update age and contact integration:

Δt꜀ = 0.1 + 0.02 + 0.01 + 0.001 = 0.131 s.

The total is 0.557498 s. Rounding upward to a 0.1 s guidance interval gives **0.6 s**. This sum is an engineering sensitivity budget, not a rigorous closed-loop reachability bound or a statistical certification. Actual contact and every unchanged physical landing condition remain mandatory.

## Reproduce

```console
python -m project3.contact_timing
python -m project3.campaign --name fixed_contact_window --cases A_eskf --methods zem_zev optimization --seeds 0 5 --workers 1 --full-logs
python -m project3.analysis results/campaigns/fixed_contact_window
python -m project3.contact_timing --campaign results/campaigns/fixed_contact_window
```

Use one worker and set OPENBLAS_NUM_THREADS, OMP_NUM_THREADS and MKL_NUM_THREADS to 1 before starting Python, as in native CI. This controls numerical-library threading; it does not alter the 0.1 s deadline. The first command checks that the independently derived window matches [benchmark.json](../../project3/config/benchmark.json). It reads no simulation outcomes. The last command checks the full ESKF posterior/error envelope and radar availability from the new logs. Reports retain actual contact time, signed error from 33 s and the configured tolerance. Contact outside the window, no contact, an unsafe landing or a guidance deadline miss remains a failure. The 34 s observation horizon does not extend the accepted contact window.
