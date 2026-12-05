"""Build the source-backed Atlas flight behavior reference using python-docx.

Run with the Codex bundled Python. Render the resulting DOCX before delivery.
This changes documentation only; flight firmware and configuration are untouched.
"""
from pathlib import Path
from hashlib import sha256
import json

from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'output' / 'docx'
QA = ROOT / 'build' / 'flight-reference-qa'
OUT.mkdir(parents=True, exist_ok=True)
QA.mkdir(parents=True, exist_ok=True)
doc = Document()
sec = doc.sections[0]
sec.page_width, sec.page_height = Inches(8.5), Inches(11)
sec.top_margin = sec.bottom_margin = Inches(0.65)
sec.left_margin = sec.right_margin = Inches(0.75)
sec.footer_distance = Inches(0.28)

for name in ['Normal', 'Title', 'Subtitle', 'Heading 1', 'Heading 2', 'Heading 3', 'Caption', 'List Bullet']:
    st = doc.styles[name]
    st.font.name = 'Calibri'
    st.font.color.rgb = RGBColor(0, 0, 0)
    st.font.size = Pt(11)
    st.paragraph_format.space_after = Pt(6)
    st.paragraph_format.line_spacing = 1.06
    st.paragraph_format.widow_control = True
    rpr = st.element.get_or_add_rPr()
    for color in rpr.findall(qn('w:color')):
        for attr in ['themeColor', 'themeTint', 'themeShade']:
            color.attrib.pop(qn('w:' + attr), None)
    ppr = st.element.find(qn('w:pPr'))
    if ppr is not None:
        for border in list(ppr.findall(qn('w:pBdr'))):
            ppr.remove(border)
doc.styles['Title'].font.size = Pt(25)
doc.styles['Title'].font.bold = True
doc.styles['Title'].paragraph_format.space_after = Pt(9)
doc.styles['Subtitle'].font.size = Pt(11)
doc.styles['Subtitle'].paragraph_format.space_after = Pt(10)
for name, size in [('Heading 1', 17), ('Heading 2', 12.5), ('Heading 3', 11)]:
    doc.styles[name].font.size = Pt(size)
    doc.styles[name].font.bold = True
    doc.styles[name].paragraph_format.space_before = Pt(10 if name != 'Heading 1' else 0)
    doc.styles[name].paragraph_format.space_after = Pt(5)
    doc.styles[name].paragraph_format.keep_with_next = True
doc.styles['Caption'].font.size = Pt(9.5)
doc.styles['Caption'].font.italic = False
doc.styles['List Bullet'].paragraph_format.space_after = Pt(4)

footer = sec.footer.paragraphs[0]
footer.alignment = WD_ALIGN_PARAGRAPH.RIGHT
r = footer.add_run('MARC  |  22 November 2026  |  ')
r.font.size = Pt(9)
field = OxmlElement('w:fldSimple')
field.set(qn('w:instr'), 'PAGE')
footer._p.append(field)
doc.core_properties.title = 'Atlas Flight States Estimation and Control Reference'
doc.core_properties.subject = 'Current firmware behavior and control flow'
doc.core_properties.author = 'MARC'
doc.core_properties.keywords = 'Atlas, ESKF, flight states, roll control, CFD, HIL'


def p(text, style=None):
    return doc.add_paragraph(text, style)


def h(text, level=2):
    return doc.add_heading(text, level)


def bullet(text):
    return p(text, 'List Bullet')


def page(title):
    doc.add_page_break()
    h(title, 1)


def table(headers, rows, widths):
    t = doc.add_table(rows=1, cols=len(headers))
    t.alignment = WD_TABLE_ALIGNMENT.CENTER
    t.autofit = False
    for col, width in zip(t.columns, widths):
        col.width = Inches(width)
    props = t._tbl.tblPr
    borders = OxmlElement('w:tblBorders')
    for edge in ['top', 'left', 'bottom', 'right', 'insideH', 'insideV']:
        b = OxmlElement('w:' + edge)
        for k, v in [('val', 'single'), ('sz', '4'), ('color', 'D9D9D9')]:
            b.set(qn('w:' + k), v)
        borders.append(b)
    props.append(borders)
    for ri, values in enumerate([headers] + list(rows)):
        cells = t.rows[0].cells if ri == 0 else t.add_row().cells
        row = t.rows[ri]
        pr = row._tr.get_or_add_trPr()
        pr.append(OxmlElement('w:cantSplit'))
        if ri == 0:
            pr.append(OxmlElement('w:tblHeader'))
        for ci, text in enumerate(values):
            c = cells[ci]
            c.width = Inches(widths[ci])
            c.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            cp = c._tc.get_or_add_tcPr()
            sh = OxmlElement('w:shd')
            sh.set(qn('w:fill'), '243B50' if ri == 0 else ('F1F4F6' if ri % 2 == 0 else 'FFFFFF'))
            cp.append(sh)
            margins = OxmlElement('w:tcMar')
            for side in ['top', 'bottom', 'left', 'right']:
                m = OxmlElement('w:' + side)
                m.set(qn('w:w'), '65' if side in ('top', 'bottom') else '90')
                m.set(qn('w:type'), 'dxa')
                margins.append(m)
            cp.append(margins)
            para = c.paragraphs[0]
            para.paragraph_format.space_after = Pt(0)
            para.paragraph_format.space_before = Pt(0)
            para.paragraph_format.line_spacing = 1.0
            run = para.add_run(text)
            run.font.size = Pt(10)
            run.bold = ri == 0
            run.font.color.rgb = RGBColor(255, 255, 255) if ri == 0 else RGBColor(0, 0, 0)
    p('').paragraph_format.space_after = Pt(0)
    return t


# Structured, editable Office Math. Subscripts, powers and fractions are real
# OMML elements rather than text approximations. Word rendering is checked.
def mt(text):
    run = OxmlElement('m:r')
    t = OxmlElement('m:t')
    t.set(qn('xml:space'), 'preserve')
    t.text = str(text)
    run.append(t)
    return run


def group(tag, parts):
    node = OxmlElement('m:' + tag)
    if not isinstance(parts, (list, tuple)):
        parts = [parts]
    for part in parts:
        node.append(mt(part) if isinstance(part, str) else part)
    return node


def sub(base, index):
    node = OxmlElement('m:sSub')
    node.append(group('e', base))
    node.append(group('sub', index))
    return node


def sup(base, power):
    node = OxmlElement('m:sSup')
    node.append(group('e', base))
    node.append(group('sup', power))
    return node


def frac(a, b):
    node = OxmlElement('m:f')
    node.append(group('num', a))
    node.append(group('den', b))
    return node


def eq(*parts):
    para = doc.add_paragraph()
    para.paragraph_format.space_before = Pt(3)
    para.paragraph_format.space_after = Pt(7)
    para.paragraph_format.keep_together = True
    omath = group('oMath', parts)
    para._p.append(omath)
    return para


p('Atlas Flight States Estimation\nand Control Reference', 'Title')
p('MARC flight computer and ground station\nCurrent firmware behavior  |  22 November 2026', 'Subtitle')
p('Atlas estimates the rocket’s motion onboard, uses several sensors to confirm flight stages, and permits automatic roll control during eligible Coast conditions. This reference explains what each stage does, how the estimator and controller exchange data, and which settings determine whether the fins move. It complements the separate flight and ground station startup guides.')
p('The native IMU loop is 960 Hz. Automatic roll currently remains neutral because the four flight servo directions are unset. The controller is implemented, but physical calibration, timing and flight performance still require validation. The tables below describe its current behavior, including these conditions.')
table(['Flight state', 'Estimator and fin behavior', 'Other main actions'], [
    ('Calibration', 'Raw sensing; normal ESKF awaits On-Pad. Manual servo tests or HIL are available.', 'Start SD logging; diagnostics, setup commands and slow heartbeat.'),
    ('On-Pad', 'Stationary alignment, then prediction and fusion. Fins neutral.', 'Watch for launch; request camera recording; fast heartbeat.'),
    ('Boost', 'Continue prediction and fusion. Fins neutral.', 'Confirm burnout; transmit flight data; continue logging.'),
    ('Coast', 'Continue fusion. Roll control only when all gates pass.', 'Confirm apogee; continue camera, logging and telemetry.'),
    ('Apogee', 'Brief recorded event; active roll ends.', 'Publish peak report; make configured recovery events eligible.'),
    ('Descent', 'Continue fusion. Fins neutral.', 'Monitor recovery thresholds and landing evidence.'),
    ('Landed', 'Automatic roll off; PWM disabled except a test lease.', 'Finish SD log; location updates; slow heartbeat.'),
    ('Recovered', 'Automatic roll off; PWM disabled.', 'Request camera stop; stop telemetry and heartbeat.')
], [1.0, 3.0, 3.0])
p('Reading order: flight stages on pages 2–4; sensors and estimation on pages 5–8; roll control and actuators on pages 9–11; recovery and HIL on pages 12–13; timing, calibration and source references on pages 14–15.', 'Caption')

page('Flight preparation and On Pad')
h('Calibration')
p('Power-on selects Calibration. The flight image initializes its sensor services, communications, power and continuity measurements, camera interface and actuator services. It attempts to open a new SD log and publishes raw measurements, device status and diagnostic records. A 150 ms, 4.8 kHz heartbeat is requested about every 3 seconds.')
p('The normal ESKF is not aligned yet. Automatic sensor setup checks communications and configures devices; the stationary gyro diagnostic is separate from the later ESKF alignment. “Calibrate sensors” restarts setup and diagnostics. It does not fit or save accelerometer scale factors, magnetic iron corrections, mechanical servo directions or trims.')
p('The dashboard can synchronize objective time, zero or seed the next estimate, request camera and buzzer actions, issue short manual servo commands, configure recovery channels, or start HIL. Most configuration commands are restricted to Calibration. Recovery arming and channel configuration are explicit operator actions. HIL excludes normal servo and setup commands and inhibits deployment.')
h('Entering On Pad')
p('“Enter on-pad” must reach the flight computer through the radio path from the ground station. The command requires three valid pressure samples, a recent pressure observation no older than 1.5 seconds, and no blocking calibration worker. HIL must be stopped. This command is not a comprehensive all-systems-ready check; the ESKF has not completed its On-Pad alignment at this point.')
h('On Pad')
p('The ESKF now collects 2,000 consecutive quiet IMU samples, approximately 2.08 seconds at 960 Hz. Movement or excessive sample variance restarts collection. Fresh pressure and magnetic data are required. The first valid 3D GNSS fix in this state anchors the geographic origin. Once aligned, prediction and measurement corrections run continuously; the first valid On-Pad quaternion becomes the roll reference.')
p('All four fin channels request 1520 µs neutral. Camera recording is requested, subject to camera protocol support and known mode. The buzzer cadence increases to approximately 750 ms. Telemetry emphasizes position, motion, pressure, rails, continuity and health. Configuration access narrows; time synchronization remains available in On-Pad.')
p('Launch detection uses selected, bias-corrected axial specific force plus corroborating GNSS, barometer, attitude and estimated velocity. A single acceleration spike cannot leave On-Pad. If alignment or required evidence is missing, the observer remains On-Pad. There is no automatic transition back to Calibration in the normal flight sequence.')
p('Sources: Core/runtime.c; Flight State Control/phase.c; LoRa/link.c; Interface/buzzer.c; Interface/camera.c; State Estimation/onboard.c.', 'Caption')

page('Boost and Coast')
h('Confirming launch')
p('The motion loop first detects axial specific force greater than 2.5 g, or 24.516625 m/s², for at least 20 ms of consecutive valid samples. A processing gap greater than 3 ms breaks the run. The resulting launch evidence remains available for up to 1.5 seconds so the slower sensors can corroborate it.')
p('The observer evaluates pressure arrivals and smooths motion/height trends with a 150 ms time constant. Launch and apogee require estimated motion no older than 100 ms and a valid 3D GNSS fix no older than 1 second. A trend gap over 250 ms restarts transition persistence. The conditions are combined with AND logic.')
p('All of the following must then remain true for at least 40 ms:')
bullet('The recent launch evidence and valid estimated motion are present.')
bullet('A fresh 3D GNSS fix shows more than 2 m MSL rise from the On-Pad fix and Down velocity below −1 m/s.')
bullet('Median barometric height exceeds 3 m above its reference, and smoothed ESKF Down velocity is below −3 m/s.')
bullet('The nose direction has a Down projection below −0.25, establishing a generally upward launch orientation.')
h('Boost')
p('Boost represents confirmed powered ascent. Prediction, barometer and magnetic correction, and delayed GNSS fusion continue. The accelerometer selector can switch to the high-g sensor without changing the gyro source. The observer tracks peak upward speed and barometric height. SD logging, camera recording requests and flight telemetry continue. The periodic heartbeat is silent.')
p('The current flight-stage policy keeps every fin neutral throughout Boost. This supersedes the earlier proposal to enable control in both Boost and Coast. Control is not enabled simply because speed exceeds 20 m/s.')
h('Confirming burnout and entering Coast')
p('Burnout is inferred from motion rather than an assumed motor duration. All of these smoothed conditions must persist for at least 150 ms: axial specific force below 1 g; Down acceleration above 1 m/s²; Down velocity below −3 m/s; and upward speed more than 1 m/s below its recorded Boost peak. Together they indicate continued ascent with declining speed and low thrust evidence.')
h('Coast')
p('Coast enables eligibility for roll stabilization. Actual actuation additionally requires a fresh valid estimate, a roll reference, valid channel calibration, acceptable sample timing, speed at least 20 m/s, Down velocity below −5 m/s, and a supported invertible CFD response. The supplied model further requires a conditioned speed of at least 50 m/s and 100–1400 m MSL.')
p('As vertical ascent slows to 5 m/s or less, the controller neutralizes the fins even while the observer still reports Coast. This control cutoff is separate from confirmed apogee. Current unset flight servo signs also keep the fins neutral throughout Coast.')
p('Sources: Flight State Control/phase.c; Core/runtime.c; Control Algorithm/roll.c and roll_flight.c.', 'Caption')

page('Apogee Descent Landed and Recovered')
h('Apogee confirmation')
p('Apogee is a confirmed event after the physical vertical-velocity zero crossing. From Coast, the observer requires valid estimated motion and a fresh 3D GNSS fix, with all of the following held for at least 200 ms:')
bullet('Smoothed Down velocity above 0.5 m/s and Down acceleration above −2 m/s².')
bullet('Smoothed barometric climb rate below 0.5 m/s, with median height more than 1 m below the recorded peak.')
bullet('GNSS Down velocity above zero and GNSS MSL altitude at least 0.5 m below its recorded peak.')
bullet('Finite attitude evidence and angular-rate magnitude below 20 rad/s. Nose-down attitude and zero horizontal speed are not required.')
p('The runtime publishes an Apogee phase event and a peak report, then immediately publishes Descent. There is no prolonged Apogee dwell. The report contains the peak barometric height and, when available, recent GNSS velocity. It is not a retrospectively interpolated ESKF estimate of the exact peak. Configured apogee deployment uses the latched event, so it does not depend on catching the brief phase value.')
h('Descent')
p('The ESKF, sensor acquisition, camera request, logging and flight telemetry continue. Fin commands remain neutral. Recovery channels may act at confirmed apogee or a configured descending barometric height, subject to their arming, continuity and power conditions. Landing observation begins.')
p('Landed requires at least 20 seconds of quiet raw IMU data, stable pressure height and fresh advancing GNSS epochs. The barometric height range must stay within 2.5 m. GNSS speed must be no more than 1.5 m/s, horizontal displacement within 5 m and MSL change within 5 m of the landing-window reference. GNSS accuracy limits are 5 m horizontal, 8 m vertical and 1 m/s speed. Missing or unstable evidence restarts the window; landing does not require a particular absolute altitude.')
h('Landed')
p('Automatic deployment is disarmed. New ordinary flight log rows stop; queued data and the landing event are flushed before the flight file closes. Location telemetry continues at up to one update per 2 seconds, with an explicitly aged last-known location if needed. The slow heartbeat resumes. Camera recording remains requested until Recovered.')
p('Servo PWM outputs are disabled unless a bounded Landed manual-test lease is active. Signal removal is not proof that a servo releases mechanical holding torque. Sensor services and any still-valid estimator continue; landing itself does not power them off.')
h('Recovered')
p('A radio command from the ground station changes Landed to Recovered. Automatic telemetry, heartbeat and servo output stop; the camera receives a standby request. The MCU remains powered and services continue until power is removed. A command acknowledgement is distinct from continuing telemetry. The normal sequence does not restart from Recovered without a reset.')
p('Sources: Flight State Control/phase.c; Core/runtime.c; LoRa/link.c; Control Algorithm/roll_flight.c; Logging/storage.c.', 'Caption')

page('Sensors frames and estimated quantities')
table(['Sensor', 'Estimator role', 'Current acquisition target'], [
    ('LSM6DSV16BTR', 'Primary angular velocity and low-g specific force.', '960 Hz DRDY; ±16 g and ±2000°/s.'),
    ('ADXL375BCCZ', 'High-g specific force when the low-g range is near saturation.', '1.6 kHz sensor ODR; read each IMU cycle; ±200 g.'),
    ('MMC5983MA', 'Initial heading and subsequent magnetic-vector attitude correction.', 'Serviced every 5 ms, with occasional temperature reads.'),
    ('MS5611', 'Pressure altitude correction and pad pressure/temperature reference.', 'Alternating conversions target about 50 Hz pressure updates.'),
    ('NEO-M9N and PPS', 'Position and velocity correction, geographic origin and measurement epoch timing.', '10 Hz NAV-PVT requested; 1 Hz PPS.'),
    ('BNO085', 'Auxiliary raw data and fused orientation for logging/comparison. Not fused by this ESKF.', 'Configured SH-2 reports; no automatic ESKF fallback.')
], [1.27, 3.33, 2.4])
h('Three coordinate conventions')
p('Navigation uses a fixed launch-pad North-East-Down frame. Position and velocity are relative to that origin; positive Down points toward the ground. Estimated height above the pad is minus Down position. The intended North reference requires the configured magnetic declination; its current zero default leaves initial heading referenced to magnetic North.')
p('The estimator body frame uses X toward the nose, Y along the reference fin span, and Z completing the right-handed triad. The MARC/CAD convention instead has Y along the body. The mounting conversion is body = [CAD Y, CAD X, −CAD Z]. CAD longitudinal My therefore corresponds to estimator-body roll Mx. Raw logs retain their original chip/dashboard conventions.')
h('What the 15 states mean')
p('The nominal estimate stores position (3), velocity (3), a unit attitude quaternion (4), gyro bias (3) and accelerometer bias (3): 16 numbers. The quaternion has only three independent rotational degrees of freedom. Its small attitude error therefore has three components, giving the filter a 15-component error state and a 15 × 15 covariance matrix.')
p('The quaternion maps body vectors to navigation coordinates. Bias states represent slowly changing sensor offsets; they are estimated jointly through measurement correlations. Linear acceleration and angular acceleration are derived outputs, not additional independent ESKF states. Discrete flight stage is determined by a separate observer.')
p('Sources: State Estimation/IMPLEMENTATION.md; eskf.h; navigation.c; kinematics.c; Sensors/bno_reports.c.', 'Caption')

page('Alignment and inertial prediction')
h('Establishing the initial estimate')
p('On-Pad alignment averages 2,000 quiet LSM samples. Mean gyro output initializes gyro bias; the gravity direction establishes tilt. The calibrated magnetic field establishes heading and a local reference vector and norm. Pressure and temperature establish the barometric baseline. Position, velocity and accelerometer bias start at zero unless the operator supplied position/velocity seeds. Those seeds do not move the GNSS geographic origin.')
p('Alignment rejects large acceleration departures from gravity, excessive rotation and excessive per-axis sample variance. It requires a magnetic observation younger than 100 ms and pressure younger than 200 ms. HIL is the only mode that permits this alignment while the flight stage remains Calibration.')
h('Selecting and correcting the inertial input')
p('Sensor mounting transforms and configured offsets/scales first convert raw measurements to body-frame SI units. The selector switches to ADXL acceleration above 14.5 g of LSM magnitude and returns only below 13.5 g. This hysteresis prevents chatter. ADXL use increases acceleration process noise. A required but unavailable fresh high-g sample causes prediction failure.')
eq('ω = ', sub('ω', 'm'), ' − ', sub('b', 'g'), '      f = ', sub('a', 'm'), ' − ', sub('b', 'a'))
p('Here ω is corrected body angular velocity and f is corrected specific force. The gyro remains the LSM gyro through the accelerometer handoff. Gravity is not removed by simply subtracting 1 g from one fixed sensor axis.')
h('Propagating the state')
eq(sub('q', 'k+1'), ' = normalize(', sub('q', 'k'), ' ⊗ Exp(ω Δt))')
eq(sup('a', 'N'), ' = R(', sub('q', 'k'), ') f + [0, 0, 9.80665]ᵀ')
eq(sub('v', 'k+1'), ' = ', sub('v', 'k'), ' + ', sup('a', 'N'), ' Δt')
eq(sub('p', 'k+1'), ' = ', sub('p', 'k'), ' + ', sub('v', 'k'), ' Δt + ', frac('1', '2'), sup('a', 'N'), sup('Δt', '2'))
p('Exp converts a rotation vector to a unit quaternion; ⊗ denotes quaternion multiplication. The firmware uses the orientation at the start of the step and constant acceleration over that short interval. Despite the earlier specification’s “trapezoidal” label, this is not endpoint-averaged acceleration integration. Measured timer intervals, typically 1.042 ms, determine Δt.')
p('Sources: State Estimation/eskf.c; onboard.c; navigation.c; airframe_calibration.h.', 'Caption')

page('Measurement corrections and uncertainty')
h('How an error state corrects the estimate')
p('IMU integration is fast but accumulates drift. When a slower observation arrives, the ESKF compares it with a prediction from the current state. The covariance P records uncertainty and coupling between position, velocity, attitude and biases; Q adds uncertainty from sensor noise and bias drift. Larger measurement noise gives that observation less influence.')
eq(sub('P', 'pred'), ' = F P ', sup('F', 'T'), ' + Q')
eq('y = z − h(x)      S = H P ', sup('H', 'T'), ' + R')
eq('K = P ', sup('H', 'T'), sup('S', '−1'), '      δx = K y')
p('The residual y is the observed-minus-predicted difference. F propagates small errors; H describes measurement sensitivity to those errors; R is measurement-noise covariance; K is the Kalman gain. Implementation uses Cholesky solves instead of explicitly inverting S.')
p('Velocity and attitude process-noise increments scale with Δt squared; bias random-walk increments scale with Δt. The acceleration and gyro coefficients are per-sample variances in this implementation. Measured noise densities must be converted using sensor bandwidth before they replace these defaults.')
h('Barometer')
p('The MS5611 supplies pressure and temperature. The filter computes height using the isothermal hypsometric relation and the temperature captured on the pad, then compares negative height with Down position. Through covariance coupling, the correction can also adjust velocity and biases.')
eq(sub('h', 'baro'), ' = ', frac([sub('R', 'air'), sub('T', '0')], 'g'), ' ln(', frac(sub('P', '0'), 'P'), ')')
p('Here P is current pressure, P₀ and T₀ are pad pressure and temperature in kelvins, and Rair is 287.05 J/(kg·K).')
p('Default altitude variance is 4 m². Above 260 m/s it is multiplied by 1 + 25 × ((speed − 260)/40)². At 300 m/s the multiplier is 26, reducing pressure influence where static-port disturbances are expected. These noise settings remain calibration defaults.')
h('Magnetometer and GNSS')
p('The MMC field is corrected for configured hard- and soft-iron errors, then compared with the pad reference field rotated into the body frame. A norm change greater than 10 µT rejects the update before the statistical gate. A field disturbance can still alter direction without a large norm change; this gate does not replace assembled-airframe calibration.')
p('GNSS supplies six observations: three pad-NED positions and three velocities. Receiver hAcc, vAcc and sAcc become measurement variances after SI conversion and small positive floors. GNSS course is motion direction, not an independent airframe heading measurement. PPS supplies timing, not position or attitude.')
p('Sources: State Estimation/eskf.c; navigation.c. The separate flight observer uses a different pressure-height approximation, described on page 14.', 'Caption')

page('Delayed GNSS validity and output records')
h('Accepting and applying corrections')
p('Each correction passes a normalized innovation squared test, comparing the residual with predicted uncertainty. The 99 percent thresholds are 6.634897 for the one-dimensional barometer, 11.344867 for the three-dimensional magnetic field, and 16.811894 for the six-dimensional GNSS update. A rejected observation leaves the live state unchanged.')
p('Accepted corrections use a Joseph-form covariance update. Position, velocity and biases receive additive corrections; the attitude receives a small right-multiplied quaternion rotation and is normalized. The small error is reset and covariance is projected into the corrected attitude coordinates. Symmetry and positive definiteness are checked before a candidate state is committed. Filter and control arithmetic use 32-bit float.')
h('Correcting the past and replaying to the present')
p('The 64-slot history retains nominal states, covariance, timestamps, IMU inputs and local barometer/magnetometer observations. At 960 Hz its oldest-to-newest span is about 65.6 ms. A PPS capture and a fully resolved whole-second NAV-PVT arrival within 65 ms establish the GNSS clock relationship. Fractional-second fixes use their own iTOW offsets.')
p('A GNSS epoch must match a retained IMU timestamp within 1.5 ms. The background worker corrects that historical state, then replays the cached IMU and local observations toward the present, in batches of at most eight predictions. Live inertial estimation continues during this work. Once replay catches up, corrected history and state are committed together. Expired, future, duplicate or unsuitable epochs are not fused; there is no fractional-step interpolation.')
h('What downstream code receives')
p('The motion loop publishes a coherent estimate and validity status for the controller. Derived outputs include NED linear acceleration, bias-corrected body angular rate, and angular acceleration obtained from a 20 Hz filtered derivative. Polar outputs contain vector magnitude, azimuth and elevation; direction is invalid for a near-zero vector. Cartesian and polar records describe the same underlying quantities.')
p('Estimate, motion and status log records are generally generated at 10 Hz even though prediction runs at 960 Hz. Radio delivery is further selected and rate-limited by flight stage. A slow display refresh therefore does not imply a slow estimator.')
h('Failure behavior')
p('A missed IMU register sample or prediction failure latches the estimate invalid until a fresh setup/alignment. Control requests neutral and raw acquisition/logging continue. A rejected barometer, magnetic or GNSS measurement alone need not invalidate prediction. There is no automatic switch to BNO085 orientation. Missing GNSS or invalid motion can prevent the observer from confirming launch or apogee; the software provides no independent estimator-failure recovery decision.')
p('Sources: State Estimation/navigation.c; replay_async.c; onboard.c; kinematics.c; eskf.c.', 'Caption')

page('The roll feedback controller')
h('From orientation error to angular acceleration')
p('The implemented controller stabilizes rotation about the rocket’s longitudinal axis. It does not command pitch, yaw, a target ground location, or a full six-component force/moment trajectory. It runs immediately after each fresh estimator step. Automatic flight uses the observer’s Coast state; it does not infer a competing flight stage inside the controller.')
p('The first valid On-Pad orientation is stored as the reference. The firmware computes the relative quaternion and extracts its twist about body X. This avoids subtracting Euler roll angles near vertical pitch, where that subtraction becomes singular. Euler roll is retained only as a diagnostic.')
eq(sub('q', 'e'), ' = ', sup(sub('q', 'NB'), '*'), ' ⊗ ', sub('q', 'ref'))
eq(sub('e', 'φ'), ' = wrap(2 atan2(', sub('q', 'e,x'), ', ', sub('q', 'e,w'), '))')
p('The star denotes quaternion conjugation. The wrapped error is a signed angle in radians. Changing the sign of either unit quaternion does not change the physical result. A degenerate 180-degree swing about a perpendicular axis has no defined body-X twist; the controller neutralizes rather than inventing an error.')
eq(sub('p', 'corr'), ' = ', sub('ω', 'm,x'), ' − ', sub('b', 'g,x'))
eq(sub('α', 'cmd'), ' = ', sub('K', 'p'), sub('e', 'φ'), ' − ', sub('K', 'd'), sub('p', 'corr'), ' + ', sub('K', 'i'), sub('I', 'φ'))
p('The proportional term restores the reference roll orientation. The derivative term uses the measured, bias-corrected gyro rate directly to damp rotation; it does not numerically differentiate an Euler angle. The integral term can compensate persistent trim error, but its default gain is zero.')
table(['Parameter', 'Current value', 'Meaning'], [
    ('Natural frequency', '12 rad/s', 'Sets the desired nominal response speed.'),
    ('Damping ratio', '0.80', 'Sets the nominal response damping.'),
    ('Kp and Kd', '144 s⁻² and 19.2 s⁻¹', 'Kp = frequency squared; Kd = 2 × damping × frequency.'),
    ('Ki and integral bound', '0 s⁻³; ±1 rad·s', 'Optional Ki is bounded by 0.1 × frequency cubed.'),
    ('Roll inertia', '0.18 kg·m²', 'Estimated constant; wet and dry values are equal.')
], [1.45, 2.0, 3.55])
p('For illustration, a +10-degree roll error at zero roll rate and zero integral requests about +25.13 rad/s². With the current inertia this becomes +4.52 N·m total moment, or +1.13 N·m per fin before inversion. Nonzero rate, model authority, travel and slew limits alter the final command. The gains describe an idealized plant, not a measured guarantee of settling time.')
p('Sources: Control Algorithm/roll.c; roll_flight.c; roll.h.', 'Caption')

page('Moment calculation and mirrored CFD inversion')
h('Converting acceleration into total moment')
eq(sub('M', 'x,cmd'), ' = ', sub('I', 'xx'), sub('α', 'cmd'))
p('The code supports linear wet-to-dry inertia interpolation over a configured burn duration. Current wet and dry inertia are both 0.18 kg·m² and burn duration is unknown, represented by zero. Therefore inertia is constant. An optional total-vehicle aerodynamic damping callback can subtract the modeled signed damping moment; no such coefficients are configured.')
h('Using the supplied equations correctly')
p('The supplied six equations are forward load polynomials: deflection, speed and MSL altitude produce forces and moments. The controller must invert the appropriate moment equation numerically. Because CAD Y is longitudinal, the roll fit is My_new. The other five components remain available for diagnostics; they are not simultaneously inverted for multi-axis guidance. Moments already include the supplied CG shift.')
p('Each fit describes one fin. The controller divides total demanded roll moment by four exactly once. Every fin then receives the same aerodynamic roll-angle demand, with electrical mounting direction applied later. Polynomial evaluation converts deflection to degrees internally; control interfaces use radians.')
h('The approved mirror assumption')
eq('A(d,V,h) = |P(d,V,h) − P(0,V,h)|      d ≥ 0')
eq('A(', sub('d', 'mag'), ',V,h) = |', sub('M', 'x,cmd'), '| / 4')
eq(sub('δ', 'fin'), ' = sign(', sub('M', 'x,cmd'), ') ', sub('d', 'mag'), frac('π', '180'), '      f(−M) = −f(M)')
p('P here denotes the single-fin My polynomial; d and its solved magnitude are in degrees, while δfin is in radians. Subtracting the fitted neutral intercept makes zero requested moment produce zero fin deflection. The negative side is the mirrored positive response for every current flight and HIL control path; the controller never evaluates the original polynomial at a negative angle.')
p('The data were sampled only at positive 1–30 degrees. The extension to zero and the negative mirror are approved modeling assumptions. At each environment point, the entire 0–30-degree branch must be monotonic. The implementation checks derivative extrema, then uses 24 bounded bisection iterations. An ambiguous branch produces neutral. A moment beyond a valid branch’s authority clamps to an endpoint and marks saturation.')
h('Altitude speed and wind assumptions')
p('Flight control first clamps estimated AGL to 0–2200 m and speed to 20–320 m/s. It then adds the captured pad MSL altitude. The adapter requires the conditioned speed to be 50–320 m/s and MSL height to be 100–1400 m. A missing pad origin or unsupported point inhibits control. Thus the fit does not cover all of a 2,000 m AGL flight; values above the outer clamps use the clamp boundary.')
p('CFD expects true airspeed, while flight currently supplies ESKF ground-speed magnitude. There is no wind estimator. The source fit also assumes zero angle of attack and sideslip; four-fin superposition and the mirrored response require airframe validation.')
p('Sources: Control Algorithm/cfd.c; cfd_coefficients.inc; fin_load_equations.txt; roll.c.', 'Caption')

page('Fin allocation actuator limits and shutdown')
h('Allocating four channels')
p('Positive aerodynamic deflection on each fin is defined as producing positive body-X roll. The four fins share this demand. A measured electrical sign converts that convention to each servo’s mounting direction; the aerodynamic convention alone does not determine whether a particular PWM pulse must grow or shrink.')
eq(sub('δ', 'servo,i'), ' = ', sub('s', 'i'), sub('K', 'link,i'), sub('δ', 'fin'), ' + ', sub('trim', 'i'))
table(['PCB output', 'Connector and pin', 'Timer'], [
    ('PWM3', 'J21  PE9', 'TIM1 CH1'),
    ('PWM4', 'J6  PE11', 'TIM1 CH2'),
    ('PWM5', 'J15  PE13', 'TIM1 CH3'),
    ('PWM6', 'J16  PE14', 'TIM1 CH4')
], [1.45, 3.25, 2.3])
p('Current linkage ratios are 1:1, fin travel is ±30 degrees, and trims are zero. All four flight signs are still zero, an invalid/unconfigured value. Measured +1 or −1 signs must be placed in flight_roll_init before automatic flight control can activate. HIL session signs do not change this persistent firmware configuration.')
h('Travel saturation and conditional integration')
p('The allocator limits fin demand about mechanical trim, then applies each horn’s travel bound and the electrical/PWM limits. Horn travel cannot exceed ±50 degrees. If any channel clamps, or the CFD request exceeds available moment, the common integrator freezes. Otherwise it accumulates error × Δt for the next tick, within its bound. The present command uses the previous integral. Slew limiting by itself does not freeze integration.')
h('Slew and PWM')
p('Each channel approaches its clamped demand at the configured loaded rate. The default is 6.98 rad/s, about 0.00727 rad per 960 Hz step. The optional 8.4 V profile is 7.85 rad/s; it is not selected automatically from measured rail voltage.')
eq(sub('PWM', 'i'), ' = clamp(1520 + ', frac('500', '0.872665'), sub('δ', 'out,i'), ', 1000, 2000) µs')
p('TIM1 sends a 3003 µs period, about 333 Hz. Four CCR values are written with preload enabled and update transfer temporarily disabled so they latch together. Control runs faster than physical PWM frames. The 2000 µs cap corresponds to +48 degrees under this mapping; the default ±30-degree fin limit is tighter.')
h('Neutral and loss of fresh commands')
p('An ineligible state, invalid estimate/timing, unknown sign, missing reference or model failure clears the integral and requests 1520 µs on every channel. Neutral bypasses trim and slew and reaches the output on a timer update. A stale-command guard detects sample age over 4 ms; frame timing can extend physical neutralization to roughly 10 ms after the last fresh command. Fatal CPU/RTOS handling disables actuator drive rather than guaranteeing a neutral mechanical position. No servo position feedback is fitted.')
p('Sources: Control Algorithm/roll.c; roll_flight.c; servo_pwm.c; Core/fault.c.', 'Caption')

page('Recovery events and continuity supervision')
h('Channel configuration and arming')
p('The ground interface configures each of five channels as disabled, manual, apogee, or descending-altitude mode. Configuration is RAM-only and allowed in Calibration while disarmed. At reset channels start disabled and unarmed. Population is represented by enabled channel modes; continuity does not automatically enable or arm a channel.')
p('Software arming requires Calibration, at least one enabled channel, closed continuity on every enabled channel, and a healthy idle hardware engine with fresh supply evidence. The physical J5 safety link remains a separate electrical condition. The firmware senses the switched supply rather than receiving a dedicated digital safety-switch position.')
h('Automatic trigger conditions')
p('An apogee channel becomes pending after the latched apogee report while the phase is Apogee or Descent. A descending-altitude channel must first observe valid height above its configured threshold, then observe height at or below that threshold after confirmed apogee. This prevents a threshold above the entire flight from firing immediately at apogee.')
p('The altitude source is the observer’s smoothed barometric height, no older than 200 ms, relative to its local pressure reference. It is not GNSS MSL altitude or the HIL scenario height. Each channel triggers once. Manual requests are limited to Calibration; no automatic channel triggers in On-Pad, Boost or Coast.')
h('Requested pulse sequence')
table(['Step', 'Output state', 'Continuation condition'], [
    ('1', 'Pulse for 0.2 s', 'Channel is pending and qualified continuity is closed.'),
    ('2', 'Off for at least 0.5 s', 'Fresh post-pulse continuity remains closed.'),
    ('3', 'Pulse for 0.2 s', 'Second qualified attempt.'),
    ('4', 'Off for at least 1.0 s', 'Fresh post-pulse continuity remains closed.'),
    ('5', 'Pulse for 0.2 s', 'Third and final attempt; no unbounded retries.')
], [0.5, 2.1, 4.4])
p('Hardware timer/DMA scheduling bounds each pulse. Task delay can lengthen the off intervals. Continuity is not observable while the low-side output is on, so sensing is blanked during pulses and around switching edges. A retry requires a qualified scan at least 20 ms after turn-off. Open continuity stops further attempts; unknown continuity at a retry deadline also stops.')
h('What continuity and power evidence mean')
p('Three successive 50 Hz ADC scans qualify a switched feed in the 10–18 V range. A drain at or below 20 percent of feed is open; at or above 80 percent is closed; intermediate values are unknown. Feed loss or staleness, a hardware fault, disarm, Landed, Recovered, or HIL inhibition cancels firing activity. Electrical continuity does not prove parachute deployment or mechanical separation.')
p('Sources: Flight State Control/pyro.c; Interface/pyro_service.c; pyro_hw.c; continuity.c; Core/REQUIREMENTS.md.', 'Caption')

page('Hardware in the loop from the ground station')
h('What this mode exercises')
p('HIL lets an operator set speed and altitude MSL, then rotate the physical airframe while the real estimator and servos respond. It reuses the production roll gains, constant inertia, shared mirrored CFD inverse, allocation, travel limits and PWM driver. It is a controller-and-actuator bench test; aerodynamic forces are not physically reproduced or numerically fed back into the attitude estimate.')
p('The flight computer remains in Calibration. HIL owns a separate controller instance and substitutes a private position/velocity scenario with Down position equal to negative scenario altitude and Down velocity equal to negative scenario speed. Its private control phase is Coast. The actual ESKF position/velocity, logged sensor data, real flight state and deployment evidence remain unchanged.')
h('How the session works')
bullet('Start in Calibration, with deployment disarmed and idle. Set scenario speed and MSL altitude, a travel cap, and four explicit PWM3–6 signs in the dashboard.')
bullet('Starting HIL resets the real estimator and permits stationary alignment in Calibration. Hold the airframe still for 2,000 valid samples with fresh magnetic and pressure data. A GNSS geographic origin is not required for this scenario.')
bullet('The first valid real attitude becomes the reference. Rotate the airframe to test angle correction; the real bias-corrected gyro contributes damping. “Capture current orientation” replaces the reference without recalibrating gyro bias.')
bullet('Adjust the virtual environment within the supported model domain. The default dashboard travel cap is 10 degrees; it may be set up to 30 degrees. Raw requested fin telemetry can exceed the cap; conditioned servo target/output fields show the enforced result.')
bullet('Stop ends the session and resets bench alignment. Normal On-Pad alignment is required afterward. Session signs/settings do not qualify or permanently configure flight servo signs.')
h('Leases and exclusions')
p('A session lasts at most 2 seconds without renewal. The dashboard sends 500 ms keepalives while fresh reports from its own session arrive. Only the initiating input port with the session token can change or renew that session. It is not automatically reacquired after loss. Stop is accepted from either port, including while another acknowledgement is pending.')
p('Motion faults, phase exit, reset or timeout cancel HIL. The ordinary stale-PWM guard remains active. HIL refuses to start with armed or busy deployment and blocks arming/firing throughout the session; previous arming is never restored on exit. Normal manual-servo, zero, initial-state, setup and On-Pad commands are excluded while HIL is active.')
h('Interpreting the result')
p('A supported 200 m/s and 700 m MSL scenario is suitable for observing the implemented mapping, but the board’s measured signs and calibration still determine physical correctness. Symmetric positive and negative roll errors should request opposite aerodynamic fin angles. No command acknowledgement proves the fin moved. There is no wind, six-degree-of-freedom trajectory, or modeled vehicle response closing the HIL loop; the operator’s hand supplies the physical attitude motion.')
p('Sources: Control Algorithm/hil.c; roll_flight.c; cfd.c; State Estimation/onboard.c; Ground Station/station.mjs.', 'Caption')

page('Scheduling telemetry and operating limits')
h('Execution on the flight computer')
table(['Work', 'Trigger or service rate', 'Execution arrangement'], [
    ('PPS capture', '1 Hz', 'TIM2 hardware capture; highest interrupt priority.'),
    ('IMU motion path', '960 Hz', 'DRDY timestamps and wakes a high-priority task; acquisition, prediction, local corrections, roll control and PWM publication.'),
    ('Servo output', 'About 333 Hz', 'Common TIM1 frame transfer; independent freshness guard.'),
    ('Pressure and field', 'About 50 Hz / 5 ms service', 'Asynchronous acquisition; local updates owned by the motion task.'),
    ('GNSS replay', '10 Hz fixes requested', 'Lower-priority work, at most eight replay steps per service call.'),
    ('Recovery service', '1 ms polling target', 'Dedicated task; pulse edges owned by timer/DMA.'),
    ('Storage and interfaces', 'Buffered and periodic', 'Lower-priority SD, radio, camera and supervisory work.')
], [1.38, 1.42, 4.2])
p('The DRDY interrupt does not execute the entire matrix filter. It timestamps the edge and defers work legally into FreeRTOS. Filter/control steps use static storage. GNSS replay remains preemptible during matrix work, but its final history commit can copy about 62 KiB under a task-switch lock. That lock and the complete motion path still need board timing measurements; the earlier 55 µs/180 µs budgets are targets, not measured results.')
h('Logging and telemetry are separate')
p('Flight SD logging starts in Calibration, uses a new create-only file, and carries uptime plus accepted objective UTC on each record. UTC is zero until accepted from the laptop/radio command. At Landed the queued flight data are finalized and the flight file closes. The ground image can independently mirror received records to its own SD card.')
p('Radio scheduling publishes only new records and uses phase-specific minimum intervals. Calibration offers broad diagnostics. On-Pad sends GNSS at up to 5 Hz, estimated motion/polar/angular/status at up to 4 Hz, and selected rails/continuity/health at up to 2.5 Hz. In-flight GNSS and estimated motion are up to 5 Hz; pressure height and deployment status are up to 2 Hz. Landed location is up to 0.5 Hz. Recovered stops telemetry. These are scheduling ceilings, subject to link capacity and source freshness.')
h('Three different height quantities')
p('The ESKF uses a pad-temperature hypsometric pressure correction for its NED position. The flight observer separately uses a three-sample pressure median, a standard-atmosphere height formula and 150 ms trend smoothing. Its height drives phase evidence, peak reporting and descending recovery thresholds. CFD uses MSL altitude formed from the controller’s clamped ESKF AGL plus pad MSL. An explicit observer pressure reference or starting-state seed can make these quantities differ; their labels and datums must be kept distinct.')
p('Sources: State Estimation/IMPLEMENTATION.md; Control Algorithm/IMPLEMENTATION.md; Core/runtime.c; LoRa/link.c; Logging/storage.c.', 'Caption')

page('Calibration status and source map')
h('Current configuration and remaining measurements')
table(['Item', 'Current status', 'Practical consequence'], [
    ('Flight servo directions', 'All four unset, represented by zero.', 'Automatic roll remains neutral until measured signs are compiled in.'),
    ('Accelerometer and magnetic calibration', 'Zero offsets, identity scales/matrix; declination zero.', 'Pad alignment does not replace assembled-unit calibration or a true-North reference.'),
    ('Inertia and motor timing', 'Estimated constant 0.18 kg·m²; unknown burn time.', 'Observer detects burnout. No measured inertia schedule is active.'),
    ('CFD response', 'Positive-only source, neutral-relative mirror approved for control.', 'Supported environment and monotonicity remain mandatory; negative and near-zero response are assumptions.'),
    ('Servo response and timing', 'Software limits and timer logic implemented.', 'Loaded rate, sign, center, synchronization and deadline need measurements on the fitted hardware.'),
    ('Recovery phase evidence', 'Launch/apogee depend on fresh GNSS and valid motion.', 'Missing required evidence can delay or prevent transitions and automatic deployment.')
], [1.5, 2.35, 3.15])
p('The documented software audit passed host checks and produced both firmware roles. That establishes software behavior under the tested conditions; the current record contains no physical boot, actuator, continuity-load, or flight validation. Use the startup guides for installation and bench calibration. Reset returns to Calibration and loses RAM-only session, time, seed and recovery configuration.')
h('Where the behavior is implemented')
table(['Repository location', 'Responsibility'], [
    ('Flight State Control/phase.c\nCore/runtime.c', 'Evidence filters, stage transitions, phase records and log lifecycle.'),
    ('State Estimation/eskf.c\nonboard.c and navigation.c', 'Filter math, input selection/alignment, live integration and history.'),
    ('State Estimation/replay_async.c\nkinematics.c', 'Delayed GNSS correction and derived motion outputs.'),
    ('Control Algorithm/roll.c\nroll_flight.c and cfd.c', 'Feedback law, flight gates, configuration and mirrored moment inversion.'),
    ('Control Algorithm/servo_pwm.c\nhil.c', 'Synchronized PWM, stale-command guard and HIL session ownership.'),
    ('Flight State Control/pyro.c\nInterface/pyro_service.c', 'Deployment sequencing, event inputs and hardware service boundary.'),
    ('LoRa/link.c\nLogging/storage.c\nInterface/camera.c and buzzer.c', 'Commands, telemetry selection, SD lifecycle and phase-based interfaces.')
], [3.3, 3.7])
p('Companion references: Docs/Flight-Computer-Startup.md; Docs/Ground-Station-Startup.md; Docs/System-Audit.md; Core/REQUIREMENTS.md; State Estimation/IMPLEMENTATION.md; Control Algorithm/IMPLEMENTATION.md.', 'Caption')

output = OUT / 'Atlas-Flight-States-Estimation-and-Control.docx'
doc.save(output)
sources = [
    'Flight State Control/phase.c', 'Core/runtime.c', 'State Estimation/eskf.c',
    'State Estimation/onboard.c', 'State Estimation/navigation.c',
    'State Estimation/replay_async.c', 'State Estimation/kinematics.c',
    'State Estimation/airframe_calibration.h', 'Control Algorithm/roll.c',
    'Control Algorithm/roll_flight.c', 'Control Algorithm/cfd.c',
    'Control Algorithm/servo_pwm.c', 'Control Algorithm/hil.c',
    'Flight State Control/pyro.c', 'Interface/pyro_service.c',
    'Interface/continuity.c', 'Interface/camera.c', 'Interface/buzzer.c',
    'LoRa/link.c', 'Logging/storage.c', 'Core/REQUIREMENTS.md',
]
manifest = {'document': str(output), 'as_of': '2026-11-22',
            'sources': {name: sha256((ROOT / name).read_bytes()).hexdigest() for name in sources}}
(QA / 'source-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
print(output)
print(f'{len(doc.paragraphs)} paragraphs; {len(doc.tables)} tables; 15 planned pages')
