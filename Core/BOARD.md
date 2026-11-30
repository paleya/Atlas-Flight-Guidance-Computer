# Rev. 0.1 board integration

The board reference is the locally supplied `Atlas-Flight-Guidance-Computer/Atlas.ioc`, its Rev. 0.1 hardware summary, and its sensor bring-up notes. The new pin configuration is editable in CubeMX. [Atlas.ioc](Board/Atlas.ioc)

| Device | Bus and pins | Recorder behavior |
| --- | --- | --- |
| LSM6DSV16BTR | SPI3, CS PG10, INT1 PG2 | 960 Hz accel and gyro, ±16 g and ±2000 °/s, chip temperature. INT1 timestamps wake the high-priority motion/estimation task. |
| ADXL375BCCZ | SPI2, CS PG12 | ±200 g, 1,600 Hz device output. The recorder reads the latest ready XYZ once per observed 960 Hz IMU cycle in FIFO bypass mode and counts reads with an overrun flag. |
| MMC5983MA | SPI2, CS PG11 | Automatic set/reset, 18-bit XYZ counts, 5 ms conversion service, periodic temperature conversion |
| BNO085 | I²C1 PB8/PB9, 7-bit 0x4A, reset PB13, H_INTN PG0 | Raw accelerometer, gyro, magnetometer, rotation quaternion, and report quality |
| MS561101BA03-50 | I²C1, 7-bit 0x77 | Factory PROM with CRC4, D1/D2, compensated pressure and temperature; alternating 10 ms conversions target 50 Hz |
| NEO-M9N | USART1 PB14/PB15, 38400 8N1 | RAM-only AIR4 dynamic model, 10 Hz NAV-PVT / GPS-aligned rising PPS; NMEA disabled. CFG-VALSET ACK/NAK checked and unacknowledged requests retried every 5 s. |
| GNSS PPS | PA15, TIM2 CH1 | Hardware capture on a 1 MHz 32-bit counter. Capture, edge count and IMU cycle counter are logged. |
| Four KST servos | PCB PWM3/J21=PE9, PWM4/J6=PE11, PWM5/J15=PE13, PWM6/J16=PE14 | TIM1 CH1–4, 3003 us common frame, neutral 1520 us. Current configuration inhibits autonomous output pending measured servo directions. Flight and HIL share the approved mirrored CFD model. |
| RFD900x | USART3 PD8/PB11, 57600 8N1 | Transparent serial. Pair and match modem settings separately. |
| SD card | SDMMC1 PC8–PC12, PD2, active-low detect PD3 | 4-bit transfers, polling SD block driver, a single FatFs owner |
| Laptop | USB FS PA11/PA12, VBUS divider on PA9 | Both self-powered roles sample PA9 as a GPIO input with no internal pull. The serial task checks host power before attaching CDC and tears down the device when power disappears. |
| Buzzer | TIM15 CH1/CH2, PE5/PE6 | 150 ms pulse every 3 seconds in Calibration and Landed, every 750 ms On-Pad. Calibration also supports a bounded manual tone. |
| RunCam Split 4 V2 | UART4, PD0 RX_EXT and PD1 TX_EXT, AF8, 115200 8N1 | Recorder-only device discovery and recording commands on the external UART. |
| Pyro 1–5 | Active-high gates PD9–PD13 | TIM4 update DMA to GPIOD BSRR, DMA1 Stream1, two hardware edges separated by 200 ms. Configurable population/trigger, default unused. |

The RFD900x uses frequency hopping and GFSK modulation in the 902–928 MHz range. The directory name `LoRa` follows the specified project layout. The NEO-M9N reports heading of motion, which is distinct from airframe attitude. [RFDesign x-series datasheet](https://files.rfdesign.com.au/Files/documents/x%20Series%20Datasheet%20V2.0.pdf) · [u-blox integration manual](https://content.u-blox.com/sites/default/files/NEO-M9N_Integrationmanual_UBX-19014286.pdf)

## Fin and servo orientation

Look from the nose toward the tail. The normal to the Atlas board that points toward the PWM 3 fin defines 0° at 12 o'clock. Mounting angles increase clockwise around the airframe in 90° steps. At each of the four servos, a clockwise turn of the crown turns the horn clockwise in this top view.

![Top view of the fin and servo pairs. PWM 3 is at 12 o'clock (0°), PWM 4 at 3 o'clock (90°), PWM 5 at 6 o'clock (180°), and PWM 6 at 9 o'clock (270°).](../Docs/fin-servo-orientation.svg)

The ground station reads these assignments and the crown-to-horn direction from the recorder's boot record. [Boot record fields](../Logging/FORMAT.md#fin-mounting-in-the-boot-record)

## Body axes

Atlas uses a fixed, right-handed body frame. An ordered body vector has components **[X, Y, Z]**. The reference is the fin's nominal plane.

| Body axis | Positive physical direction | Component-side view in the Atlas Sensor Orientation drawing |
| --- | --- | --- |
| +X | Outward from the reference fin root toward its tip, along the span perpendicular to the body centerline | Right |
| +Y | Along the body centerline from tail to nose | Up the page |
| +Z | Normal to the reference fin plane, in the direction +X × +Y | Out of the page toward the viewer |

Positive angular motion follows the right-hand rule. The **Y component** of a body angular-velocity vector is the longitudinal roll rate.

### Sensor mounting in the drawing

The corner marks below refer to page 1 of *Atlas Sensor Orientation* viewed from the component side. The third column traces each **positive sensor axis into the body frame**. The fourth gives the resulting **body components** for a signed sensor vector `[x, y, z]`. These are nominal mounting directions for the illustrated layout.

| Device | Corner mark on drawing | Native +x, +y, +z point along | Body [X, Y, Z] | Basis for interpretation |
| --- | --- | --- | --- | --- |
| LSM6DSV16BTR accel and gyro | Lower right | +Y, −X, +Z | `[-y, x, z]` | [ST, Fig. 4, top-view sensing axes](https://www.st.com/resource/en/datasheet/lsm6dsv16b.pdf#page=9) |
| ADXL375BCCZ accel | Lower right | −Y, +X, +Z | `[y, -x, z]` | Atlas-specified mounting directions. [Analog Devices, Fig. 3, package axes](https://www.analog.com/media/en/technical-documentation/data-sheets/ADXL375.PDF#page=6) |
| MMC5983MA field after SET | Upper left | −X, −Y, +Z | `[-x, -y, z]` | [MEMSIC, p. 9, marking and field polarity](https://www.memsic.com/Public/Uploads/uploadfile/files/20220119/MMC5983MADatasheetRevA.pdf#page=9) |
| BNO085 default package frame | Upper right | +Y, −X, +Z | `[-y, x, z]` for **package-frame vectors** | [CEVA, Fig. 4-1, default axes](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf#page=40) |

The BNO085 hub can reorient its outputs. Atlas records its raw ADC reports and its SH-2 rotation report in transmitted order `[i, j, k, real]`. The configured orientation and tare are absent from this log format, so the dashboard identifies those records as SH-2 reports. MS5611 pressure and temperature are scalars. GNSS velocity uses North–East–Down. [CEVA, sensor outputs and orientation](https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf#page=30)

The application keeps raw vectors in the chip frames. The gyro bias record is a diagnostic estimate in native axes from 96 quiet samples. It restarts during calibration on operator request. The ESKF separately aligns from 2,000 stationary On-Pad samples and converts into `[Yold,Xold,-Zold]`, giving **X nose, Y right/fin span, Z completing the right-handed frame**. Its mounting maps and calibration parameters are documented in [ESKF implementation](<../State Estimation/IMPLEMENTATION.md>). Accelerometer scale calibration and magnetic hard/soft-iron calibration still require measurements of the assembled unit. The dashboard can also zero relative pressure height or accept an explicit pressure reference.

## ADC measurements

ADC1 runs a ten-rank 16-bit DMA scan. ADC3 reads VREFINT and die temperature independently. The recorder always keeps completed ADC1 raw counts. The rail conversion uses the MCU factory VREFINT calibration. A clipped channel or an unqualified supply reference produces a scaled field of `-1`.

| Rank | Pin | Channel | Nominal divider multiplier |
| --- | --- | --- | --- |
| 1 | PA0 | 3.3 V | 2 |
| 2 | PC0 | 8.4 V | 59/19 |
| 3 | PC1 | 5 V | 2 |
| 4 | PF11 | Protected input | 758/83 |
| 5 | PA1 | Continuity supply sense | 46/5 |
| 6–10 | PA2, PA3, PA4, PA6, PC4 | Continuity sense 1–5 | 57/10 |

Calibration compares the four supplies with inclusive voltage limits. The 3.3 V channel uses 3.2–3.4 V, the 8.4 V channel uses 8.3–8.5 V, the 5 V channel uses 4.9–5.1 V and protected input uses 14–17 V. Three consecutive scans in the same band establish low, in-range or high. Clipping, loss of reference and a gap over 500 ms invalidate the affected check. The dashboard displays stale checks when fresh scans stop.

The continuity classifier runs on the nominal 50 Hz ADC service. It requires three consecutive qualifying scans and a sensed armed feed of 10–18 V. Readings at or below 20% of that supply indicate open; at or above 80% indicate closed. Intermediate, clipped, unpowered or >150 ms stale measurements are unknown. Acquisition spanning a gate transition is discarded for continuity. While a low-side gate conducts its drain is near ground, so continuity is explicitly unknown during the pulse. A retry needs a fresh qualified closed reading acquired at least 20 ms after turn-off. These are provisional voltage thresholds requiring known open/resistive fixture measurements on the fitted board.

The reference J5 safety link is in the physical armed feed; its voltage proxy is ADC PA1. The available mapping has no separate digital switch contact. Software arming, fresh supply and configured-channel continuity are additional interlocks. The pulse engine uses a 10 kHz TIM4 counter (PSC=23999, ARR=1999) and two normal-mode DMA writes: SET the selected PD9–13 gates, then RESET all gates 200 ms later. The falling edge does not depend on task scheduling or the DMA completion interrupt. DMA errors remove GPIO drive and latch a fault. `Interface/pyro_hw.c` owns TIM4/DMA1 Stream1 and these pins; do not add a second owner in CubeMX. The RGB LED remains unused on this hardware revision.

## Camera recording

Atlas polls the RunCam device information and checks the response CRC and feature bits. It requests recording on entry to On-Pad and standby on recovery. Dedicated start/stop commands get priority and can retry after a UART timeout. If the installed firmware only offers its shutter button, use the calibration control to confirm the observed **video standby** or **recording** state. Atlas then sends one toggle when a change is needed. A camera disconnect or a timed-out toggle clears the assumed mode. The status distinguishes a UART response, an operator-confirmed mode, and a completed command transmission. Checking that the camera saved a readable clip requires its card. [RunCam device protocol](https://support.runcam.com/hc/en-us/articles/360014537794-RunCam-Device-Protocol) · [STM32H743 alternate functions](https://www.st.com/resource/en/datasheet/stm32h743zi.pdf)

## Kernel and timing

CubeMX 6.17 generated FreeRTOS with CMSIS-RTOS v2; the IOC now declares seven application tasks including deployment. TIM7 drives the HAL millisecond clock, SysTick drives FreeRTOS, and TIM2 timestamps IMU, PPS and BNO transport events. The clock tree uses an 8 MHz HSE and 32.768 kHz LSE. CPU frequency is 480 MHz and HCLK is 240 MHz, using VOS0 and four flash wait states on revision-V H743 silicon. TIM2/TIM15 prescalers are 239 to preserve the 1 MHz counters. PLL2/PLL3 peripheral clock frequencies retain their previous values. D-cache is disabled. The application links statics and ADC/pyro DMA buffers into AXI SRAM.

| Task | CMSIS priority | Stack bytes | Sole owner |
| --- | --- | ---: | --- |
| motion | High | 3584 | Both sensor SPI buses, ESKF prediction/local updates, roll control and PWM commands |
| pyro | Above normal +1 | 3072 | Per-channel deployment state and TIM4/DMA pulse requests |
| gnss | Above normal | 3072 | UART1 input stream, UBX parser and preemptible GNSS replay |
| environment | Normal | 6144 | Both I²C1 devices |
| defaultTask | Normal | 4096 | Supervisor, ADC, sounder and watchdog |
| radio | Normal | 5632 | Radio/USB framing, commands, recorder camera UART and ground bridge |
| storage | Below normal | 6144 | SDMMC, FatFs and the current log file |

UART, PPS and sensor interrupt handlers collect bytes, edges or timestamps. PPS capture has IRQ priority 0. IMU INT1 timestamps at priority 1 and pends a software-only TIM6/DAC interrupt at priority 5 to wake the motion task without calling FreeRTOS above its syscall ceiling. TIM6/DAC peripherals stay disabled. TIM1 updates run at priority 2 and guard against stale servo commands. Bus transactions, file writes and CSV formatting run in tasks. Pressure/GNSS producers post bounded mailboxes. Background replay copies snapshots and commits retained history under bounded task-switch locks, while its matrix arithmetic remains preemptible by motion.

A failed motion device is reported; blocking motion-device resets happen only during pad setup and are inhibited once the flight observer confirms Boost. Missed IMU samples invalidate navigation and neutralize control until a new pad setup/alignment. A missing card leaves acquisition running. Failure of a supervised task to check in eventually stops watchdog refresh. The estimator reports worst motion/replay service duration and missed-sample counts; physical timing and load measurements remain necessary. See [roll control and timer ownership](<../Control Algorithm/IMPLEMENTATION.md>).

Missing ADXL/MMC devices retry with the primary setup every 2 seconds in Calibration,
except during HIL. Blocking BNO boot/configuration is Calibration-only; On-Pad is
rejected while a blocking calibration owner is active. A failed BNO is not repeatedly
restarted on the shared barometer bus after Calibration. Primary SPI failures continue
to publish invalid-estimator reports and service neutral/manual outputs even if DRDY
edges continue. These paths are exercised with scripted task-loop tests.

NMI, HardFault, memory/bus/usage faults, HAL errors, RTOS assertions, allocation failure
and detected task-stack overflow enter `Core/fault.c`: disable TIM1 pulse drive, remove
PD9–13 gate drive, and stop TIM4 requests without HAL/RTOS waits. Existing gate pulldowns
and actual servo signal-loss behavior need board verification; signal shutdown is not
proof that a servo moves to neutral. The independent watchdog remains the reset mechanism.

The M9 AIR4 setting is the available high-dynamic receiver profile, not a guarantee
of GNSS tracking during the specified high-g boost. The receiver's default portable
model is unsuitable for the intended vertical speed. See [u-blox dynamic models](https://content.u-blox.com/sites/default/files/NEO-M9N_Integrationmanual_UBX-19014286.pdf#page=11)
and [configuration key/value definitions](https://content.u-blox.com/sites/default/files/u-blox-M9-SPG-4.04_InterfaceDescription_UBX-21022436.pdf).

CubeMX owns `Core/Board`. The application hooks live in the generated FreeRTOS initialization, USB CDC receive callback, and SPI2 pin setup. `Control Algorithm/servo_pwm.c` separately owns TIM1 and PE9/11/13/14; do not add competing Cube initialization for those outputs. Its short publication masks interrupts while UDIS protects all four preloads from partial hardware transfer. The board-local CMake file includes `../application.cmake`. That shared source list serves both firmware roles. SD initialization is deferred to the storage owner so that a missing card can be retried after boot.

## Measurements on a fitted board

DMA1's memory port can access AXI SRAM and its peripheral port can access AHB4
GPIO registers. This is the bus path used by the pyro words/BSRR transfer; TCM
is deliberately excluded. [ST RM0433, Table 3](https://www.st.com/resource/en/reference_manual/rm0433-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=104)

| Measurement | How to read the result |
| --- | --- |
| Recording rate and write latency | In one recorder file, subtract two `sd.file_bytes` values and divide by the elapsed uptime in seconds. This is the application's confirmed byte rate at that acquisition load. `batch_bytes`, `sync_ms`, and `peak_sync_ms` describe write stalls. Compare changes in `health.log_drops` over the same interval. A maximum sequential card rate requires a separate physical throughput measurement. |
| Card interruption | After reinsertion, check for a new numbered segment and advancing synced row counts. Read both segments to distinguish duplicated rows from gaps. After an actual power cut, read back the last complete rows from the card. |
| Sensor and ADC calibration | Use the raw chip readings and stationary gyro report alongside an independent orientation or voltage reference. The GNSS detail view exposes the receiver's reported uncertainties. |
| Paired transport | Compare the recorder SD file with the ground mirror for the same timestamps and phase. Monitor framing, queue-drop and modem counters separately from expected phase-based radio decimation. |

## Device references

[ST LSM6DSV16B](https://www.st.com/resource/en/datasheet/lsm6dsv16b.pdf) · [Analog Devices ADXL375](https://www.analog.com/media/en/technical-documentation/data-sheets/ADXL375.PDF) · [MEMSIC MMC5983MA](https://www.memsic.com/Public/Uploads/uploadfile/files/20220119/MMC5983MADatasheetRevA.pdf) · [TE MS5611-01BA03](https://www.farnell.com/datasheets/2917208.pdf) · [CEVA SH-2](https://github.com/ceva-dsp/sh2) · [ST H7 SDMMC application note](https://www.st.com/resource/en/application_note/dm00525510-getting-started-with-stm32h7-series-sdmmc-host-controller-stmicroelectronics.pdf)
