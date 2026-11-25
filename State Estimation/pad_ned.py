"""Pad-relative position and velocity estimates at recorded GNSS epochs."""

import numpy as np
from scipy.linalg import cholesky, qr, solve_triangular


STATE_COLUMNS = [
    f"pad_{quantity}_{axis}_{unit}"
    for quantity, unit in (("position", "m"), ("velocity", "m_s"))
    for axis in ("north", "east", "down")
]
COLUMNS = [
    *STATE_COLUMNS, "pad_down_sigma_m", "pad_segment_start",
    "pad_gnss_nis", "pad_gnss_accepted", "pad_baro_down_m",
    "pad_baro_nis", "pad_baro_accepted",
]
I3 = np.eye(3, dtype=np.float32)
I6 = np.eye(6, dtype=np.float32)
CHI2_99_GNSS = np.float32(16.811894)  # Six scalar observations
CHI2_99_BARO = np.float32(6.634897)   # One scalar observation


def covariance_factor(*factors):
    """Return a lower factor of the sum of the input covariances via QR."""
    stacked = np.hstack(factors)
    upper, = qr(stacked.T, mode="r")
    return upper[:stacked.shape[0]].T


class PadNedReplay:
    """Six-state constant-velocity fit to archived GNSS and pressure readings."""

    def __init__(self, accel_psd):
        self.accel_psd = np.float32(accel_psd)
        self.origin = None
        self.axes = None
        self.state = None
        self.root = None  # P = root @ root.T
        self.reference_pa = None
        self.scale_height_m = None
        self.pending_pressure = None

    def record_pressure(self, ms, phase, pressure_pa, temperature_centi_c):
        """Queue a pressure observation, or clear it when pressure is excluded."""
        if pressure_pa is None:
            self.pending_pressure = None
            return
        if self.reference_pa is None:
            if phase != "on-pad":
                return
            try:
                centi_c = int(temperature_centi_c)
            except (TypeError, ValueError):
                return
            if not -4000 <= centi_c <= 8500:
                return
            temp_k = np.float32(273.15) + np.float32(centi_c) / np.float32(100)
            self.reference_pa = pressure_pa
            self.scale_height_m = np.float32(287.05) * temp_k / np.float32(9.80665)
            return
        self.pending_pressure = ms, pressure_pa

    def _predict(self, dt):
        dt = np.float32(dt)
        transition = I6.copy()
        transition[:3, 3:] = I3 * dt
        # Integrated white acceleration for one [position, velocity] pair.
        noise = np.array([[dt * dt / np.float32(3), dt / np.float32(2)],
                          [dt / np.float32(2), 1]], dtype=np.float32)
        noise *= self.accel_psd * dt
        noise_root = np.kron(cholesky(noise, lower=True), I3)
        self.state = transition @ self.state
        self.root = covariance_factor(transition @ self.root, noise_root)

    def _measure(self, observed, model, noise_root, threshold):
        projected = model @ self.root
        innovation_root = covariance_factor(projected, noise_root)
        residual = observed - model @ self.state
        whitened = solve_triangular(innovation_root, residual, lower=True)
        nis = whitened @ whitened
        if nis > threshold:
            return float(nis), 0

        weighted = solve_triangular(innovation_root, projected, lower=True)
        gain = solve_triangular(innovation_root, weighted @ self.root.T, lower=True, trans="T").T
        self.state += gain @ residual
        # Joseph form: these two factors contribute (I-KH)P(I-KH)' and KRK'.
        self.root = covariance_factor((I6 - gain @ model) @ self.root, gain @ noise_root)
        return float(nis), 1

    def record_fix(self, ms, phase, position_ecef, local_enu, velocity_ecef, pvt, dt):
        first = self.origin is None
        if first:
            if phase != "on-pad":
                return {}
            self.origin = np.asarray(position_ecef, dtype=np.float64)
            east, north, up = local_enu
            self.axes = np.array([north, east, -np.asarray(up)], dtype=np.float64)
            self.pending_pressure = None

        # Subtract Earth-scale coordinates before rounding the local metres.
        position = self.axes @ np.subtract(position_ecef, self.origin)
        velocity = self.axes @ velocity_ecef
        observed = np.concatenate((position, velocity)).astype(np.float32)
        horizontal = max(0.5, pvt["hacc"])
        vertical = max(0.5, pvt["vacc"])
        speed = max(0.1, pvt["speed_acc"])
        noise_root = np.diag(np.array([horizontal, horizontal, vertical, speed, speed, speed],
                                      dtype=np.float32))
        start = first or dt is None
        values = {"pad_segment_start": int(start)}
        if start:
            self.state = observed.copy()
            if first:
                self.state[3:] = 0  # Stationary pad origin
            self.root = noise_root
        else:
            self._predict(dt)
            values["pad_gnss_nis"], values["pad_gnss_accepted"] = self._measure(
                observed, I6, noise_root, CHI2_99_GNSS)

        if self.pending_pressure is not None:
            pressure_ms, pressure_pa = self.pending_pressure
            self.pending_pressure = None
            if 0 <= ms - pressure_ms <= 1500:
                ratio_change = np.float32(pressure_pa - self.reference_pa) / np.float32(self.reference_pa)
                down = self.scale_height_m * np.log1p(ratio_change)
                values["pad_baro_down_m"] = float(down)
                values["pad_baro_nis"], values["pad_baro_accepted"] = self._measure(
                    np.array([down]), I6[2:3], np.array([[3]], dtype=np.float32), CHI2_99_BARO)

        values.update(zip(STATE_COLUMNS, map(float, self.state)))
        values["pad_down_sigma_m"] = float(np.sqrt(self.root[2] @ self.root[2]))
        return values
