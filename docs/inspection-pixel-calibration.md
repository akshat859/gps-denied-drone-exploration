# Inspection LiDAR calibration after Series 02

**The fresh 4108 simulation with both pixel corrections and corner
matching qualified.** It completed 24/24 sections and confirmed
1,776/1,788 cells (99.33%). Eleven reference cells remained blocked
and one unknown. No cell was falsely marked free and no route proposal
was unsafe. Minimum extra clearance was 0.236 m and maximum path error
was 0.023 m. Median mapping and planning time was 7.02 s.

The independent clock and pose checks matched all 11,055 pose sends
to the PX4 log. The vehicle landed and disarmed without GPS fusion.
The local archive is `output/gazebo/calibrated-corners-audit/coverage-4108`.
The flight used the Series 02 timing limits and the 1 ms switch interval.
This is one comparison flight. Clock interruptions in the earlier
comparisons remain unresolved and repeatability remains open.

## Same-scan comparison

Replaying the Series 01 mapper on the nine Series 02 recordings that
reached mapping produced the same confirmed cells at all 206 checkpoints.
The proposed paths differed at 28 checkpoints. The recorded vehicle did
not follow those alternative paths, so this comparison isolates mapping
on fixed observations. Reverting the mapper alone cannot recover these maps.

## Pixel selection

The nominal horizontal ring decoded as +2.22 × 10⁻¹⁶ radians. That residual
selects the opposite depth pixel at the middle of a 128-pixel cubemap face.
Similar rounding at cardinal bearings projected the rear duplicate columns
in different directions. The simulator candidate snaps components below
10⁻¹⁴ in magnitude to zero before sampling a 128-pixel face. The view
predictor and mapper share this projection.

The offline range audit sampled every sixth scan from the seven complete
Series 02 flights. It used simulator poses within 10 ms, excluded cube
face ties and compared returns above 0.5 m and below the sensor maximum.
Only pairs of predictions at least 20 mm apart counted. The azimuth
correction was closer on 56,834 of 57,044 measurements. The elevation
correction was closer on 4,211 of 4,242. These are separate comparisons
against the previous mapper. Reference geometry is for scoring only.

For ambiguous short returns without a normal or an existing match, the
candidate also checks for two independently observed planes. Both require
at least eight scans of the exact face tile and an incidence of at least
0.2. The first crossing must lie in its supported tile. The hit is assigned
to that tile and clearing still stops short of the measured range.

## A rejected configuration

Correcting azimuth and corner attribution alone improved the seven
Series 02 final maps by 1–12 cells. Two reached 1,771 or more. That
configuration failed a new simulation check and is excluded from live
options. Its 4104 comparison stopped in hover after a 113.85 ms clock
receipt gap. The 4108 comparison stopped after 20 sections with a
121.89 ms gap and recorded a false-free cell.

At 80.0, 81.6 and 81.8 simulated seconds, the horizontal 147° channel
returned about 9 m. Its immediate neighbors saw similarly distant returns,
so the existing depth-edge guard did not truncate the ray. The projected
height crossed the interior of occupied cell (3, 10, 4). Three such
observations briefly classified it free before later hits blocked it.
The previous mapper also failed at checkpoint 2 on this recording.
The corrected elevation removed these crossings. The new recording is
required by the calibrated preflight, including all 20 checkpoints.

## Full correction

The corrected candidate passed 950 chronological checkpoints from 42
recordings, with no false-free cells and 919 safe proposals. Minimum
extra clearance was 0.234 m. The table compares final confirmed cells
on the seven complete recordings of each series. Replays cannot qualify
a flight or change either series score.

| Seed | Series 01 recorded | Corrected | Series 02 recorded | Corrected |
|---|---:|---:|---:|---:|
| 4101 | 1,771 | 1,771 | — | — |
| 4102 | 1,774 | 1,773 | 1,756 | 1,749 |
| 4103 | 1,734 | 1,724 | — | — |
| 4104 | — | — | 1,765 | 1,769 |
| 4106 | 1,769 | 1,773 | 1,761 | 1,766 |
| 4107 | 1,766 | 1,771 | 1,754 | 1,760 |
| 4108 | — | — | 1,768 | 1,763 |
| 4109 | 1,773 | 1,773 | 1,751 | 1,763 |
| 4110 | 1,774 | 1,773 | 1,768 | 1,767 |

## Reproduction

Run in Bash from the repository root with the simulation archives available.
The replay output directory must be new.

```bash
root=output/gazebo
runs=("$root"/reference-series-02/{4102,4104,4106,4107,4108,4109,4110}/flight)
python3 -m gazebo.audit_pixel_rays --azimuth "${runs[@]}"
python3 -m gazebo.audit_pixel_rays "${runs[@]}"
python3 -m gazebo.check_floor_junction --above-floor --buffered --calibrated-corners \
  "$root/calibrated-replay-new" "$root"/fast-mapping-audit-2026-12-09/_fast_mapping_geometry.*.so
```

The opt-in capture uses the same flags and matching replay directory
with the Series 02 motion and simulator inputs. The separate
`--level-ray` option isolates elevation for diagnostic comparisons.
