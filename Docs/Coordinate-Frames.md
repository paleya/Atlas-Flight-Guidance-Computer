# Atlas reference frames and coordinate conversions

Atlas uses two right-handed body frames. **Positive longitudinal roll is positive Y in the MARC drawing and dashboard, and positive X in the onboard estimator.** The estimator quaternion takes an X-nose body vector into pad North-East-Down (NED). Its published angular-rate record already uses MARC axes. The table below identifies which convention to use before doing any arithmetic.

This reference covers the Rev. 0.1 mounting, recorder schema 1, ground station, post-flight reconstruction and supplied CAD load data. Brackets give components in order. All rotations below act on column vectors. A position needs an origin, an attitude needs a source and destination frame, and a moment needs a point about which it is taken.

## Find the frame for a record

| Record or output | Axes or reference | What the numbers mean |
| --- | --- | --- |
| `lsm6`, `adxl375`, `mmc5983`, `gyro_bias` | Native chip axes | Counts. The bias record uses LSM6 gyro axes. |
| Dashboard **Body-frame sensor readings** | MARC body, X span, Y nose, Z fin normal | Nominal mounted specific force (m/s²), angular rate (°/s), angular acceleration (°/s²), gyro bias (°/s) or field (µT). |
| `bno_accel`, `bno_gyro`, `bno_mag`, `bno_rotation` | SH-2 report axes and rotation reference | Raw ADC components or a scalar-last Q14 quaternion. The log omits the hub orientation and tare. |
| `gnss`, `nav_track`, `location`, `last_location` | WGS 84 latitude/longitude and receiver height | Full NAV-PVT supplies ellipsoid and MSL heights. Compact location/track rows carry MSL. Velocity, when present, is NED **at the fix**. `apogee_report` also uses receiver-local NED at its recorded fix when `velocity_valid=1`. |
| `estimated_state` | Fixed pad NED for position/velocity. X-nose body → pad NED for attitude. | Position in mm, velocity in mm/s, Hamilton quaternion in millionths. `valid` qualifies the state. `origin_set` separately qualifies its geographic anchor. |
| `estimated_motion`, `estimated_polar` | Fixed pad NED | Position, velocity and linear acceleration. Cartesian values and polar magnitudes divide by 1,000 for SI. Angles divide by 1,000,000 for radians. Pair by `sample_us32`. |
| `estimated_angular` | MARC body on the wire | `wx/wy/wz` are angular rates in µrad/s. `ax/ay/az` are **angular** accelerations in µrad/s². Honor `valid` and `derivative_valid`. Longitudinal rate is `wy_urad_s`. |
| `roll_control.rate_urad_s` | Estimator body X | Longitudinal angular rate in µrad/s. Its positive direction agrees with MARC Y. |
| Default estimates CSV | Fixed East-North-Up (ENU) at the first accepted 3D fix | `position_*`, `velocity_*`, `acceleration_*` use m, m/s, m/s². Their direction angles use degrees. `filtered_msl_m` has a separate vertical reference. |
| Optional `pad_*` CSV columns | Fixed NED at the first accepted fix labeled `on-pad` | Filtered GNSS/pressure replay. The first pad position and velocity are zero. Later segments retain that geographic origin. |
| Dashboard ground track | Approximate east/north from the first plotted valid fix | Two-dimensional display coordinates in metres. The plot computes its own origin and projection. |
| CAD/CFD force and moment components | Fixed axes of the nominal fin drawing | Forces in N. Moments in N·m about the specified CG. The `_new` suffix identifies the moment reference point. |

[Recorder field names](../Core/record.c) · [Onboard record writer](../Sensors/motion.c) · [Ground-station decoding](<../Ground Station/onboard.mjs>) · [Replay column definitions](../Logging/FORMAT.md#reconstructed-values)

## The two body frames

| Physical direction | MARC / CAD drawing (`M`) | Estimator body (`B`) |
| --- | --- | --- |
| Reference fin root → tip | +X | +Y |
| Tail → nose | +Y | +X |
| Out of the component-side drawing, toward the viewer | +Z | −Z |

In the drawing, span points right and nose points up the page. Each frame defines its own +Z as +X × +Y. The estimator header calls its third axis “down.” That axis is fixed to the vehicle. Its direction relative to geographic Down changes with attitude.

```
B from M     [xB, yB, zB] = [yM, xM, −zM]
M from B     [xM, yM, zM] = [yB, xB, −zB]
```

Call this map `S`. The swap and the sign reversal together preserve handedness (`det S = +1`). Applying it twice recovers the original vector. It applies to rates, fields, specific forces, and loads expressed at the same physical point. For example, a MARC angular rate of `[2, 7, −3] °/s` becomes `[7, 2, 3] °/s` in estimator body axes. Changing the units to rad/s requires a separate multiplication by π/180.

**CAD moments.** At the same CG, `[Mx, My, Mz]B = [My_new, Mx_new, −Mz_new]CAD`. The same axis map applies to force. If a moment was originally measured about another point O, first express all quantities in the same axes and use `M_CG = M_O − r_(O→CG) × F`. The supplied `M*_new` components already include this shift. The dataset gives the CG as `[0, 0.66, 0] m` in its CAD coordinates. The fit fixes angle of attack and sideslip at zero and supplies CAD-axis loads. GNSS measures velocity over ground. Recovering air-relative velocity would also require wind in the same frame and epoch.

[Board drawing conventions](../Core/BOARD.md#body-axes) · [Estimator body definition](<../State Estimation/eskf.h>) · [CAD axes and moment reference](<../Control Algorithm/fin_load_equations.txt>)

## From a sensor package to the body

Here `[x,y,z]` is a signed native vector. For MMC counts, subtract 131072 from **each** native component first. For the inverse column, `[X,Y,Z]` denotes a vector already in estimator body axes, before unit or calibration changes.

| Device and quantity | Native → MARC | Native → estimator body | Estimator body → native axes |
| --- | --- | --- | --- |
| LSM6DSV16B accelerometer and gyro | `[−y, x, z]` | `[x, −y, −z]` | `[X, −Y, −Z]` |
| ADXL375 accelerometer | `[y, −x, z]` | `[−x, y, −z]` | `[−X, Y, −Z]` |
| MMC5983MA signed field after SET | `[−x, −y, z]` | `[−y, −x, −z]` | `[−Y, −X, −Z]` |
| BNO085 vector **known to be in default package axes** | `[−y, x, z]` | `[x, −y, −z]` | `[X, −Y, −Z]` |

**Units and calibration.** LSM6 acceleration uses `0.000488 × 9.80665 m/s²` per count and ADXL375 uses `0.049 × 9.80665 m/s²` per count. LSM6 gyro uses `0.07 °/s` per count. MMC uses `100/16384 µT` per centered count. For example, MMC raw `[131072, 147456, 131072]` gives native `[0, 100, 0] µT`, MARC `[0, −100, 0] µT` and estimator body `[−100, 0, 0] µT` before magnetic calibration.

The estimator applies each accelerometer's axis-specific `(mounted_SI − offset) × scale`, then subtracts its estimated body-frame bias when computing linear acceleration. Magnetic correction is `softIron × (mounted_µT − hardIron)`. The dashboard body table uses nominal mounting and sensitivity. Its gyro-rate row can use the separate stationary chip-bias record. Offsets, scales and the soft-iron matrix in the repository default to zero offsets and identity gains. Schema 1 carries no per-vehicle mounting identifier. A different installation requires its mounting rotation.

**BNO085 attitude.** Divide `[i_q14, j_q14, k_q14, real_q14]` by 16384. A scalar-first library takes the decoded values as `[real, i, j, k]`. This changes storage order only. To compare a hub attitude to `estimated_state`, identify the report's device axes `H`, its world reference `W`, the direction of its reported rotation and its tare. For a verified device-to-world matrix, the composition is `R(N←B) = R(N←W) R(W←H) R(H←B)`. Transpose the report matrix if it describes the reverse direction. The nominal package row alone cannot supply these factors for a saved SH-2 report. The onboard estimator obtains its own attitude from the LSM6 and magnetic alignment.

[Nominal package orientations](../Core/BOARD.md#sensor-mounting-in-the-drawing) · [Firmware mounting and scaling](<../State Estimation/navigation.c>) · [Calibration coefficients](<../State Estimation/airframe_calibration.h>) · [Dashboard projections](<../Ground Station/body-axes.mjs>) · [SH-2 record encoding](../Sensors/bno_reports.c) · [CEVA tare guide](https://www.ceva-ip.com/wp-content/uploads/BNO080-BNO085-Tare-Function-Usage-Guide.pdf)

## Attitude and acceleration in pad NED

Decode `q = [qw_ppm, qx_ppm, qy_ppm, qz_ppm] / 10⁶` from a valid `estimated_state`. Normalize the nonzero quaternion after decoding to remove wire quantization. Using Hamilton multiplication (⊗) and quaternion conjugation (*), the same physical vector has components

```
Body → NED     [0, vN] = q  ⊗ [0, vB] ⊗ q*
NED → body     [0, vB] = q* ⊗ [0, vN] ⊗ q
MARC → NED     vN = R(q) S vM
NED → MARC     vM = S R(q)ᵀ vN
```

`R(q)` is the rotation in `eskf_rotation`. Its columns are the three estimator-body axes expressed in NED. The quaternions `q` and `−q` encode the same attitude. A change of body convention composes rotations. Swapping the quaternion's x and y fields as if the quaternion were a three-vector gives the wrong attitude.

For a point with a measured body offset `rB` from the navigation reference point, its pad coordinates are `pN + R(q) rB`. The axis maps alone do not locate the GNSS antenna, IMU, or CAD origin relative to one another. Exact comparisons at different physical points require their measured offsets.

**Attitude angles.** Atlas alignment composes yaw, pitch, roll as `Rz(ψ) Ry(θ) Rx(φ)`, with positive yaw from North toward East. For this convention, using 1-based row and column indices, `φ = atan2(R32,R33)`, `θ = atan2(−R31,hypot(R11,R21))`, and `ψ = atan2(R21,R11)` away from vertical pitch. The inverse uses the same ordered rotations. At pitch ±90° the nose is vertical and yaw and roll cannot be recovered individually. A body gyro reports angular-velocity components. In general those components differ from the time derivatives of the three Euler angles.

**North reference.** GNSS tangent axes use geodetic North. The estimator initializes yaw from the calibrated horizontal magnetic field plus site declination, east positive. Thus `heading_true = heading_magnetic + declination`, wrapped to the desired interval. The configured default is zero, so initial yaw follows magnetic North where the site's declination is nonzero. Receiver `headMot` / CSV `course_deg` describes horizontal **motion** over ground. An object can move east while its nose points north. A stationary or exactly vertical velocity has no horizontal course defined by that vector.

**Specific force.** With mounted specific force `fB`, estimated accelerometer bias `ba` and `g = 9.80665 m/s²`, Atlas reports `aN = R(q)(fB − ba) + [0,0,g]`. The inverse corrected specific force is `fB − ba = R(q)ᵀ(aN − [0,0,g])`. For a stationary, supported sensor with identity attitude, corrected specific force is `[0,0,−g]` and NED linear acceleration is zero. As an independent sign check, `q = [√½,0,0,√½]` maps body +X to East. Its conjugate maps East back to body +X.

[Quaternion arithmetic, leveling and declination](<../State Estimation/eskf.c>) · [Linear and angular kinematics](<../State Estimation/kinematics.c>) · [Configured declination](<../State Estimation/airframe_calibration.h>)

## Geographic position and velocity

The NEO-M9N reports geodetic latitude `φ` (north positive), longitude `λ` (east positive), ellipsoid height `h`, and mean-sea-level height `H`. In NAV-PVT the payload order is **longitude, latitude** at byte offsets 24 and 28. Divide by 10⁷ for degrees. Ellipsoid height and MSL height at offsets 32 and 36 divide by 1,000 for metres. The three signed velocities at offsets 48, 52 and 56 divide by 1,000 for m/s in receiver-local NED. Use radians inside trigonometric functions.

### WGS 84 geodetic and Earth-centered Earth-fixed coordinates

ECEF has its origin at Earth's center of mass. +X meets the equator at 0° longitude, +Y at 90° east, and +Z points toward the terrestrial North Pole. For WGS 84 use `a = 6378137 m`, `e² = 0.0066943799901413165` and ellipsoid height `h`. Define `ν = a / √(1 − e² sin²φ)`.

```
X = (ν + h) cosφ cosλ
Y = (ν + h) cosφ sinλ
Z = (ν(1 − e²) + h) sinφ
```

For the reverse conversion near Earth's surface, set `ρ = hypot(X,Y)`, `λ = atan2(Y,X)` and start `φ = atan2(Z,ρ(1−e²))`. Recompute `ν` from the current latitude and update `φ = atan2(Z + e²ν sinφ, ρ)` until latitude converges. Then `h = ρ cosφ + Z sinφ − a √(1−e² sin²φ)`. At a pole (`ρ=0`, `Z≠0`), latitude is ±90° and `h = |Z| − a√(1−e²)`. Longitude there requires a chosen meridian for the local horizontal axes. As a check, geodetic `(0°,0°,0 m)` gives ECEF `[6378137,0,0] m`.

### ECEF and a local tangent frame

At a specified geodetic origin, form these three **row** vectors in ECEF components. Up is the ellipsoid normal. Away from the equator and poles it differs from the radial direction from Earth's center.

```
East   e = [−sinλ,        cosλ,       0]
North  n = [−sinφ cosλ,  −sinφ sinλ,  cosφ]
Up     u = [ cosφ cosλ,   cosφ sinλ,  sinφ]
```

Stack the rows `[e; n; u]` for the ECEF→ENU matrix, or `[n; e; −u]` for ECEF→NED. Write `A₀` for the chosen matrix at the origin and `r₀` for that origin's ECEF position. Each row is unit length and the rows are perpendicular, so the transpose is the inverse.

| Conversion | Position of a point | Same Earth-relative velocity vector |
| --- | --- | --- |
| ECEF → local | `p₀ = A₀ (r − r₀)` | `v₀ = A₀ vECEF` |
| Local → ECEF | `r = r₀ + A₀ᵀ p₀` | `vECEF = A₀ᵀ v₀` |
| Local frame 1 → local frame 2 | `p₂ = A₂ (r₁ − r₂ + A₁ᵀ p₁)` | `v₂ = A₂ A₁ᵀ v₁` |

Here `r₁` and `r₂` are the ECEF **origins** of frames 1 and 2. For a NAV-PVT velocity, take `A₁` at the current fix in NED and `A₂` at the fixed origin in the desired row order. Velocities only need the rotation. For post-flight acceleration, Atlas first expresses both velocities in the same fixed ENU basis, then differences them over their GNSS time interval. A missing or unsuitable interval leaves the derivative empty. Offline code subtracts ECEF positions in double precision. Firmware uses integer geodetic differences and stable trigonometric differences, including wrapped longitude, to preserve small pad displacements in float.

**Same-origin shortcut.** Only when the origin and local axes coincide geographically, `[N,E,D] = [ENU_y, ENU_x, −ENU_z]` and `[E,N,U] = [NED_y, NED_x, −NED_z]` for a position. For a free vector the shortcut needs matching local directions. For example, if the first replay fix is 10 m below the pad at the same latitude/longitude, the pad itself is `[0,0,10] m` in that first-fix ENU and `[0,0,0] m` in pad NED. Swapping axes alone would give the wrong pad position.

[Receiver NAV-PVT layout](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf#page=142) · [ESA geodetic and Cartesian conversions](https://gssc.esa.int/navipedia/index.php/Ellipsoidal_and_Cartesian_Coordinates_Conversion) · [ESA tangent-frame rotations](https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates) · [Firmware geographic conversion](<../State Estimation/navigation.c>) · [Replay geographic conversion](<../State Estimation/reconstruct.py>)

### Which fix defines the origin

| Source | Rule for zero position | Consequence for comparison |
| --- | --- | --- |
| Onboard pad NED | First fix accepted by `nav_origin_set` while On-Pad. The firmware requires fix type 3, an OK fix, valid LLH and positive reported horizontal, vertical and speed accuracies, among its range checks. | Alignment can succeed before the geographic anchor exists. User-supplied `INITIAL` position/velocity seeds change the state at alignment while the geographic origin stays at the accepted fix. |
| Default replay ENU | First accepted full NAV-PVT in any phase. Replay accepts fix types 3 or 4 with valid flags, ranges and time of week. | A calibration fix can be the origin. Keep its ellipsoid height to recover absolute coordinates. |
| Optional pad replay NED | First replay-accepted fix whose row is labeled `on-pad`. | Rows before it have empty pad fields. The filter can differ from the onboard estimate even when both use the same pad. |
| Dashboard track | First valid plotted position in the selected history. | `east ≈ 111320 Δlon cosφ₀`, `north ≈ 111320 Δlat`, in metres. Differences are in degrees, Δlon wraps into [−180°,180°), and cos uses φ₀ in radians. The display omits height. |

To compare tracks, express positions at the same time, in the same basis, using the same surveyed or recorded origin. Reprojection aligns coordinate conventions. The onboard filter, pad replay filter and GNSS-only reconstruction can still give different physical estimates.

[Onboard anchor and seeds](<../State Estimation/onboard.c>) · [Offline origin and filter](<../State Estimation/pad_ned.py>) · [Dashboard projection](<../Ground Station/plots.mjs>)

## Vertical references

| Quantity | Positive direction and conversion | Reference Atlas actually uses |
| --- | --- | --- |
| Ellipsoid height `h` and MSL height `H` | Up. For a given fix, geoid separation `N_g = h − H`, so `h = H + N_g`. | The receiver reports both. ECEF uses `h`. A compact MSL-only row needs the applicable separation or ellipsoid height for an exact conversion. |
| Onboard height above pad | Up is `−pD`. Upward speed in pad axes is `−vD`. | Fixed pad tangent plane. Local MSL estimate ≈ `H_pad − pD`. Converting a distant point to geodetic height requires the ECEF inverse and local geoid separation. “AGL” in the dashboard means height above the pad reference, with no terrain correction. |
| Recorded relative pressure height | `44330 (1 − (P/P₀)^0.19029496)` metres, up positive. | `ms5611.relative_mm` and `height.relative_mm` use the flight observer's reference. It retains an explicit reference or takes the pad pressure median on entry. `relative_valid` qualifies the measurement. |
| ESKF and optional pad-replay pressure observation | `D_baro = (287.05 T₀ / g) ln(P/P₀)` metres, down positive. A pressure drop gives negative Down. | ESKF takes pressure and temperature at alignment. Pad replay takes its first qualifying on-pad pressure/temperature pair. `T₀` is in kelvins and the pressure units must match. |
| Default replay vertical filter | `filtered_msl_m` and `filtered_up_m_s` use up positive. | Pressure height is anchored to the first overlapping GNSS MSL/pressure pair, using the 44330 m formula above plus the anchor's MSL height. |
| HIL altitude | The scenario input `altitude_msl_mm` is MSL. | HIL uses a separate synthetic input for its scenario. The main navigation records continue to describe the real estimator. |

For example, a pad at 420 m MSL and an estimated `pD = −35 m` give 35 m above the pad and approximately 455 m MSL near the pad. The ellipsoid height still requires the geoid separation.

[Observer pressure height](<../Flight State Control/phase.c>) · [ESKF pressure equation](<../State Estimation/eskf.c>) · [Offline pressure models](<../State Estimation/reconstruct.py>) · [Pad pressure reference](<../State Estimation/pad_ned.py>) · [HIL scenario input](<../Control Algorithm/hil.c>)

## Cartesian vectors and polar angles

For a pad-NED vector `[n,e,d]`, let `s = hypot(n,e)`. Azimuth `α` is clockwise from North toward East. Elevation `ε` is positive above the horizontal. These angles describe the direction of the selected position, velocity or acceleration vector.

```
Forward     r = hypot(s,d)       α = atan2(e,n)         ε = atan2(−d,s)
Inverse     n = r cosε cosα      e = r cosε sinα        d = −r sinε
```

For ENU, take east and north from their named fields and substitute `u` for `−d`. The inverse ENU order is `[r cosε sinα, r cosε cosα, r sinε]`. A NED velocity `[3,4,−12] m/s` is ENU `[4,3,12] m/s` at the same location, with speed 13 m/s, azimuth 0.927295 rad (53.130°) and elevation 1.176005 rad (67.380°).

| Edge case | Onboard record and dashboard | Default replay CSV |
| --- | --- | --- |
| West in the horizontal plane | Signed `atan2` gives −π/2 rad. | Azimuth wraps to 270° in [0°,360°). |
| Zero or near-zero magnitude | At `r ≤ 10⁻⁶` both angles use `INT32_MIN` (−2147483648) on the wire. The dashboard displays missing values. | At `r ≤ 10⁻⁹` both angle fields are empty. |
| Nonzero vertical vector | Elevation is ±π/2. The wire azimuth may contain the result of `atan2(0,0)`. The dashboard leaves azimuth blank when both recorded horizontal components are zero, including when it derives angles from the Cartesian row. | Azimuth is empty when `s ≤ 10⁻⁹`. A vertical vector above the magnitude threshold has elevation ±90°. |

[Firmware angle computation](<../State Estimation/kinematics.c>) · [Wire sentinel and component order](../Sensors/motion.c) · [Dashboard polar fallback](<../Ground Station/onboard.mjs>) · [Replay angles](<../State Estimation/reconstruct.py>)
