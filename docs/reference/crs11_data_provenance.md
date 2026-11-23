# Provenance of the public CRS-11 dataset

This legacy data review was recorded on 5 November 2026 against Telemetry-Data commit `b245d3b81aa36b7941ec10f3f4b508999d106a6d`.

**Altitude and speed were extracted from numbers displayed in the webcast.** The provider's description and contemporary digit-recognition code were inspected. The trajectory was not reconstructed from the rocket's apparent size or motion in the video. The full local file has not been checked frame by frame against the original webcast, and its exact generation version, options, and manual corrections remain unknown.

## Evidence inspected

| Source | Finding |
|---|---|
| [Pinned README](https://github.com/shahar603/Telemetry-Data/blob/b245d3b81aa36b7941ec10f3f4b508999d106a6d/README.md) | Describes raw data as approximately 30 fps webcast extraction and analysed data as channels calculated from raw data. |
| [extract.py, 4 June 2017](https://github.com/shahar603/SpaceXtract/blob/c5e01a0c4c5b0c3fa061ad28dcdf0bbd52567173/extract.py) | Crops digit regions, applies grayscale/threshold processing, matches digit templates, and interprets decimal points and units. |
| [Contemporary get_telemetry.py](https://github.com/shahar603/SpaceXtract/blob/c5e01a0c4c5b0c3fa061ad28dcdf0bbd52567173/get_telemetry.py) | Iterates through frames, advances time using FPS, rejects recognition failures/abrupt speed changes, and saves JSON. |
| [Contemporary CRS-11 file](https://github.com/shahar603/SpaceXtract/blob/c5e01a0c4c5b0c3fa061ad28dcdf0bbd52567173/CRS-11/CRS-11%20raw.json) | 13,088 samples, ending at T+455.004 s. It differs from the current file, so that code cannot be claimed to reproduce the current file exactly. |
| [Stage-1 file, 11 March 2018](https://github.com/shahar603/Telemetry-Data/blob/9019f96ceead37e56db52de4c88ca4221282b80d/SpaceX%20CRS-11/JSON/stage1%20raw.json) | Byte-identical to the local 13,489-sample file ending at T+464.630 s. |

The [official webcast](https://www.youtube.com/watch?v=JuZBOUMsYws) and [aerial landing video](https://www.youtube.com/watch?v=GrP3jHuLQ9o) identify the original event. The webcast was unavailable during the review, so no frame-by-frame verification was performed. The [NASA mission overview](https://www.nasa.gov/wp-content/uploads/2018/07/spacex_crs-11_mission_overview.pdf) and [launch record](https://www.nasa.gov/blogs/spacestation/2017/06/03/dragon-launches-to-station-cygnus-departs-sunday/) identify the mission; planned times were not treated as measured event times.

## Extraction process

1. Streamlink/OpenCV reads video frames and crops the displayed time, speed, altitude, and units.
2. Grayscale and threshold processing precede `cv2.matchTemplate` digit recognition. Recognized digits are assembled in position order, including decimal points and units.
3. Speeds displayed in km/h are divided by 3.6. The contemporary `rtnd()` function truncates decimal digits rather than rounding.
4. Frame timestamps are constructed from a launch-time reference and FPS. Every fractional timestamp is not an independently recognized display value or sensor timestamp.
5. Recognition failures and implausible speed changes are rejected before saving `{time, velocity, altitude}`. The contemporary speed-rate threshold was 55 m/s²; whether the current file used the same options is unknown.

For example, the local sample `{time: 372.004, velocity: 1260.277, altitude: 47.5}` is numerically consistent with truncating 4537 / 3.6 to three decimal places. This does not verify a corresponding frame displaying 4537 or establish 0.001 m/s accuracy.

## Interpretation limits

Video resolution, compression, digit transitions, recognition, and timestamp construction can introduce errors. The approximately 0.033 s interval is an extraction frequency, not an independent sensor measurement period. Internal sensor, navigation, and broadcast processing/delay are unknown. The dataset cannot separate the contributions of disturbances, sloshing, or sensor noise.

Vertical/horizontal velocity, acceleration, flight-path angle, downrange, and dynamic pressure in `analysed.json` are calculated channels, not GPS, attitude, or pressure-sensor records. Without a source-video hash, per-row frame mapping, and complete correction log, the display values cannot be certified individually. The legacy [observation comparison policy](crs11_flight_reference.md) therefore scores raw altitude and total speed. Project 3's explicitly adopted processed initial geometry is documented separately in the [common problem](../project3/PROBLEM.md).

## Other datasets inspected

These stage-1 datasets were inspected at the same pinned version but were not adopted for the legacy comparison. Using them requires separate source preservation and quality checks.

| Dataset | Samples / T+ range [s] / maximum gap [s] | Assessment |
|---|---|---|
| [CRS-12](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/SpaceX%20CRS-12/JSON) | 13,684 / 0–480.079 / 1.469 | Additional flight candidate. The first recovery sample with displayed zero altitude still has speed 32.222 m/s. |
| [NROL-76](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/NROL-76/JSON) | 16,371 / 0–557.823 / 1.001 | Requires an independent time mapping. The first recovery sample with displayed zero altitude still has speed 90 m/s. |
| [CRS-13](https://github.com/shahar603/Telemetry-Data/tree/b245d3b81aa36b7941ec10f3f4b508999d106a6d/SpaceX%20CRS-13/JSON) | 912 / 422.755–453.753 / 0.267 | Covers only a late segment, unsuitable as one reference for all five legacy phases. |

Raw-file SHA-256 values recorded during that review:

```text
CRS-12  9b0b7c588c0d81753cb3d5ea139b57af03869bfbb6caeb55f0806beeddac1616
NROL-76 b5316dba05fd735de71f90baacf8489c553ef3638008a97d7853e8e71da40647
CRS-13  674a4639f671a60de6bb2b75e7e6b19554b8953c206da160dec39f6fecf630db
```

[Launch Dashboard API documentation](https://github.com/shahar603/Launch-Dashboard-API) was inspected as a possible future route; no live service response was used. NASA's [Morpheus/ALHAT](https://ntrs.nasa.gov/citations/20170009170) and [NDL](https://ntrs.nasa.gov/citations/20160011576) tests concern landing instrumentation, but the inspected distribution pages did not provide raw time histories. They involve other vehicles and were not adopted as direct Falcon 9 comparison data.
