# Control bench test

Goal: show on the bench, without flying, that the whole control path works on Atlas, and that the processor has the time to run it. The path is:

- real sensors → EKF → attitude/ADRC control → CFD allocation → four servos.

There are **no flight stages**.

## 1. On the laptop first

```sh
sh "Control Algorithm/tests/run_tests.sh"
```

The run must end with `fin control tests passed`. It also prints the bench tables used below.

## 2. The bench firmware

This repository has no board platform yet (drivers, RTOS, PWM). The flashable image is therefore built from the original firmware, which compiles these same files:

- Repository: <https://github.com/Amigoyith/Atlas-Flight-Guidance-Computer>, branch `fin-tab-control`.
- Preset: `FinGroundTest`.

What the `FinGroundTest` image does:

1. **Servos stiff at 0°** once outputs are permitted (sensors running, servo rail in range).
2. **Pad fin check**, 2 s later: fin 0, 1, 2, 3 in turn go to **+5° for 1.5 s** each. This checks order and direction.
3. **EKF alignment:** 1 s with the rocket still, nose up.
4. **ARMED:** control runs continuously, using:
   - the EKF estimate, with the airspeed replaced by **100 m/s** (the real one on the bench is 0, and the CFD starts at 50 m/s);
   - pitch/yaw active, so tilting exercises the four-fin allocation;
   - the observer's disturbance cancellation off. Without air the tabs cannot move the rocket, so it would only wind up. The tabs therefore follow the current rate and tilt and do not integrate.

Everything goes to the ground station over LoRa, and to the SD card (`FLTnnnn.BIN`) at 10 Hz.

## 3. Setup

- **Safety:** pyro loads disconnected, J5 open, hands and cables clear of the tabs.
- **Hardware:** Atlas in the rocket in its flight orientation. Four fin servos on PCB PWM 7, 8, 1, 2. Battery on.
- **Ground station:** a second Atlas with an RFD900x (Bringup or ServoBench image). The laptop dashboard comes from the original repository: **Start Atlas Dashboard.cmd → Remote Atlas → Flight state**.
- **Build and flash,** in the original repository (PowerShell, STM32 bundle on PATH as in its `docs/GROUND_TEST.md`):

  ```powershell
  cmake --preset FinGroundTest
  cmake --build --preset FinGroundTest
  # BOOT0 high, USB-C, then:
  & "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe" -c port=USB1 -d build\FinGroundTest\Atlas.hex -v
  ```

  Release BOOT0 and power-cycle. **Flight program** must say **GROUND TEST**.

## 4. Procedure and pass criteria

Keep the rocket **nose-up and still** at power-on: the EKF learns the nose axis from gravity.

| # | Step | Pass |
|---|---|---|
| 1 | Power on, keep still | Tabs stiff at 0°; **EKF** row reaches `aligned` |
| 2 | Pad fin check | The moving tab steps **counterclockwise** around the rocket (seen from above), and each tab's **trailing edge moves counterclockwise** |
| 3 | Wait | `control ARMED`; **Fin tabs** `ACTIVE`, all within ±0.3°; EKF tilt σ under 2° |
| 4 | Turn the rocket slowly **counterclockwise** (from above) about its long axis | Roll rate positive; **all four tabs equal and positive**, trailing edges moving the same way as the turn; size as below |
| 5 | Turn it **clockwise** | All four negative |
| 6 | Stop, hold upright | Tabs back to 0° |
| 7 | Tip the nose about 2° toward **fin 1**, hold | **Fins 0 and 2** deflect in opposite directions (about 5°); fins 1 and 3 near 0 |
| 8 | Tip toward **fin 0** | **Fins 1 and 3** deflect in opposite directions; fins 0 and 2 near 0 |
| 9 | Read **Moment requested** and **Moment from CFD** while turning steadily | They agree unless SATURATED |
| 10 | Read **Control compute** | Step, probe and EKF worst all far below 10000 µs |

Expected deflection at 100 m/s (from the host test):

| Turn rate | 10 °/s | 30 °/s | 60 °/s | 90 °/s | 180 °/s |
|---|---|---|---|---|---|
| All four tabs | 0.5° | 1.5° | 3.1° | 4.9° | 10° (limit) |

| Nose tipped toward fin 1 | 1° | 2° | 5° |
|---|---|---|---|
| Fin 0 / fin 2 | −2.2° / +2.2° | −4.9° / +4.8° | −10° / +10° |

**If something is wrong:**

| Symptom | Cause | Fix (original repository, `App/flight/atlas_flight_app.c`) |
|---|---|---|
| Step 2: wrong order | Channel order | Reorder `flight_channel[]` |
| Step 2: a tab moves clockwise | Servo direction | Flip its `flight_direction[]` |
| Step 4: all tabs wrong, step 2 right | Roll-rate sign (gyro or mounting) | Stop and report; do not flip servos |
| Step 7 moves fins 1/3 instead of 0/2 | IMU axis toward fin 0 is wrong | Set `flight_fin0_axis_imu` |
| Tabs creep at rest | EKF aligned while moving | Power-cycle; keep still |

## 5. Compute stress

Build preset `ComputeStress`, which runs 100 full control steps every 10 ms (bench only).

| Check | Pass |
|---|---|
| Probe ×100 worst | Under 10000 µs |
| **Control step** worst | Under 10000 µs |
| Late 100 Hz cycles | None in the errors row |

Probe cycles ÷ 100 = the cost of one full control step (480 cycles = 1 µs).

## Results sheet

| Step | Result | Initials |
|---|---|---|
| Image shows GROUND TEST; EKF aligned | | |
| Pad fin check: order CCW; directions PWM 7 / 8 / 1 / 2 | | |
| Armed, tabs at rest (°), EKF tilt σ | | |
| CCW turn: roll sign, tab signs, deflection at ~30 °/s | | |
| CW turn: roll sign, tab signs | | |
| Tilt toward fin 1: pair that moved, deflection | | |
| Tilt toward fin 0: pair that moved | | |
| Requested vs CFD moment agree | | |
| Compute worst: step / probe / EKF (µs) | | |
| Stress: probe ×100 worst, control step worst | | |
