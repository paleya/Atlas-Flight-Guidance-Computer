# Control ground test

Goal: show on the ground that the control algorithm works on Atlas once it is activated.

- The tabs must move the right way, by the right amount, for a real rotation measured by the real gyro.
- The processor must have the time to run it.

There are **no flight stages** and **no state estimation**. Control is armed after calibration, and its inputs come from the sensor stand-in (see [State Estimation](../State%20Estimation/readme_state_estimation.md#stand-in-which-sensor-gives-which-input)).

## What the test firmware does

This new repository has no board platform yet (drivers, RTOS, PWM). The flashable image is therefore built from the original firmware repository. It compiles the same control, CFD and stand-in files that are in this branch.

- Repository: <https://github.com/Amigoyith/Atlas-Flight-Guidance-Computer>, branch `fin-tab-control`
- Preset: `FinGroundTest`

On power-up:

1. **Servos stiff at 0°** once outputs are permitted (all sensors running, servo rail in range).
2. **Direction check:** 2 s later, every tab goes to **+5° for 2 s**, then back to 0°.
3. **Calibration:** the stand-in averages the gyro bias and the "up" direction over still samples. After 2 s still, control is **ARMED** and calibration freezes.
4. **Control runs continuously** at 100 Hz, with these inputs:

   | Input | Comes from |
   |---|---|
   | Roll rate | LSM6DSV16B gyro along the nose axis |
   | Altitude | MS5611 pressure altitude |
   | Airspeed | Fixed 100 m/s (the real airspeed on the bench is 0, and the CFD starts at 50 m/s) |

   **Integral gain is 0.** The tabs cannot change the spin on the bench, because there is no air, so an integrator would only wind up. The response is proportional: deflection follows the spin rate.

Everything goes to the ground station over LoRa and to the SD card (`FLTnnnn.BIN`) at 10 Hz.

## Setup

- **Safety:** pyro loads disconnected, J5 open, hands and cables clear of the tabs.
- **Hardware:** Atlas in the rocket (or on a fixture) in its flight orientation, with the four fin servos on PCB PWM 7, 8, 1 and 2. Battery on.
- **Ground station:** a second Atlas with an RFD900x running Bringup or ServoBench. The laptop dashboard comes from the original repository: **Start Atlas Dashboard.cmd → Remote Atlas → Flight state**.
- **Build and flash** (in the original repository, PowerShell, STM32 bundle on PATH as in its `docs/GROUND_TEST.md`):

  ```powershell
  cmake --preset FinGroundTest
  cmake --build --preset FinGroundTest
  # BOOT0 high, USB-C, then:
  & "$env:LOCALAPPDATA\stm32cube\bundles\programmer\2.23.0\bin\STM32_Programmer_CLI.exe" -c port=USB1 -d build\FinGroundTest\Atlas.hex -v
  ```

  Release BOOT0 and power-cycle. The dashboard's **Flight program** row must say **GROUND TEST**.

## Procedure and pass criteria

Keep the rocket **nose-up and still** at power-on. The nose axis is learned from gravity, so it must point up during calibration.

| # | Step | Pass |
|---|---|---|
| 1 | Power on, keep still | Tabs stiff at 0°; **Flight program**: `GROUND TEST · … not armed yet` |
| 2 | Direction check (about 2 s after the servos stiffen) | From above, every tab's **trailing edge moves counterclockwise** to +5° for 2 s. Write down any tab that moves clockwise |
| 3 | Wait | **Flight program**: `GROUND TEST · no flight stages · control ARMED`; **Fin tabs**: `ACTIVE · 0.00 °` (within ±0.2°) |
| 4 | Turn the rocket slowly **counterclockwise** (seen from above) about its long axis | **Roll rate** positive. All four tabs deflect **positive**, so their trailing edges move counterclockwise, the same way as the turn. The size follows the table below |
| 5 | Turn it **clockwise** | Roll rate negative, all tabs deflect the other way |
| 6 | Stop turning | Tabs return to 0° (no integrator) |
| 7 | Tilt it without turning about the long axis | Tabs stay near 0° (only roll is controlled) |
| 8 | Read **Roll moment requested / from CFD** while turning steadily | The two values agree (the CFD inverse is exact) unless the tabs are at ±10° (**SATURATED**) |
| 9 | Read **Control compute (480 MHz)** | Worst well under 10000 µs; note the cycles |

Expected deflection at 100 m/s (same numbers as the host test prints):

| Turn rate | 10 °/s | 30 °/s | 60 °/s | 90 °/s | 180 °/s |
|---|---|---|---|---|---|
| Deflection, all four tabs | 0.4° | 1.25° | 2.7° | 4.3° | 10° (limit) |

**If a tab moves the wrong way** (step 2 or 4): flip its servo sign (`flight_direction[]` in the original repository's `App/flight/atlas_flight_app.c`, i.e. `servo_us_per_deg[i]`), rebuild and repeat. If the **whole set** moves the wrong way in step 4 but right in step 2, the roll-rate sign is wrong (gyro axis or mounting). Stop and report it; do not flip the servos.

**If the tabs creep at rest:** the gyro bias was learned while the rocket moved. Power-cycle and keep it still for the first few seconds.

## Compute

The **Control compute** row shows two measurements:

- the real control step (cycles: last and worst);
- the "probe": full CFD control steps run on a scratch copy every 10 ms, timed with the Cortex-M7 cycle counter (480 cycles = 1 µs).

For a stress test, build the original repository's `ComputeStress` preset (100 probe steps every 10 ms; bench only).

| Check | Pass |
|---|---|
| Probe ×100 worst | Under 10000 µs |
| **Control step** worst | Under 10000 µs |
| Late 100 Hz cycles | None in the errors row |

Probe cycles ÷ 100 = the cost of one full control step.

## Results sheet

| Step | Result | Initials |
|---|---|---|
| Image shows GROUND TEST | | |
| Direction check: PWM 7 / 8 / 1 / 2 (CCW / CW) | | |
| Armed, tabs at rest (°) | | |
| CCW turn: roll rate sign, tab direction | | |
| CW turn: roll rate sign, tab direction | | |
| Deflection at about 30 °/s (°) | | |
| Tilt only: tabs (°) | | |
| Requested vs CFD moment agree | | |
| Control compute worst (cycles) | | |
| Stress: probe ×100 worst (cycles), control step worst (µs) | | |
