"""Envelope model for the Ping360, using organized Gazebo first-hit rays."""

from functools import lru_cache
import math

import numpy as np


AZIMUTH_SAMPLES = 401  # Includes both endpoints, spaced one motor step apart.
ELEVATION_SAMPLES = 13
ELEVATION_LIMIT_DEG = 18.75
MIN_RANGE = 0.75
MAX_RANGE = 50.0
SOUND_SPEED = 1500.0  # Matches the default Ping Viewer setting.
DEFAULTS = {
    'concrete_reflectivity': 0.85,
    'bed_reflectivity': 0.12,
    'diffuse_fraction': 0.42,
    'specular_exponent': 12.0,
    'roughness_rms_m': 0.007,
    'absorption_db_per_m': 0.23,  # One-way freshwater approximation at 750 kHz.
    'spreading_exponent': 3.0,  # Two-way power loss for distributed returns.
    'echo_scale': 390.0,
    'volume_backscatter': 0.00023,
    'ringdown_level': 85.0,
    'ringdown_decay_m': 0.14,
    'receiver_noise': 1.8,
    'speckle_contrast': 0.48,
    'seed': 360,
}


def sample_spacing(period):
    return SOUND_SPEED * period * 25e-9 / 2


def tangent(points, distance, axis, angular_step):
    """Use the nearer same-surface neighbor at an occlusion boundary."""
    before = points - np.roll(points, 1, axis=axis)
    after = np.roll(points, -1, axis=axis) - points
    if axis == 0:
        before[0] = np.nan
        after[-1] = np.nan
    before_length = np.linalg.norm(before, axis=-1)
    after_length = np.linalg.norm(after, axis=-1)
    use_after = np.isfinite(after_length) & (
        ~np.isfinite(before_length) | (after_length < before_length))
    lengths = np.where(use_after, after_length, before_length)
    result = np.where(use_after[..., None], after, before)
    result[lengths > np.maximum(0.025, 6 * distance * angular_step)] = np.nan
    return result


class Ping360Acoustics:
    def __init__(self, **parameters):
        self.config = DEFAULTS | parameters
        for name, value in self.config.items():
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'ping360_acoustics.{name} must be finite and nonnegative')
        for name in ('diffuse_fraction', 'speckle_contrast'):
            if self.config[name] > 1:
                raise ValueError(f'ping360_acoustics.{name} must be at most 1')
        self.rng = np.random.default_rng(self.config['seed'])
        az_step = 360 / (AZIMUTH_SAMPLES - 1)
        az_offsets = np.arange(-2, 3)
        el = np.linspace(-ELEVATION_LIMIT_DEG, ELEVATION_LIMIT_DEG, ELEVATION_SAMPLES)
        # Gaussian two-way power pattern. The quoted beamwidths are modeled
        # as full widths at half power, with their shoulders also sampled.
        weights = np.exp(-4 * np.log(2) * (
            (el[:, None] / 25)**2 + (az_offsets * az_step / 2)**2))
        self.weights = weights / weights.sum()
        centers = (200 - np.arange(400)) * ((AZIMUTH_SAMPLES - 1) // 400)
        # Viewer aligns raw angle 200 to forward and angles increase clockwise.
        # Column zero of the organized cloud starts at -pi.
        self.columns = (centers[:, None] + az_offsets
                        + (AZIMUTH_SAMPLES - 1) // 2) % (AZIMUTH_SAMPLES - 1)
        self.frame = None

    def update(self, points):
        """Cache ranges and incidence-dependent surface scattering once per frame."""
        if points.shape != (ELEVATION_SAMPLES, AZIMUTH_SAMPLES, 3):
            return False
        # The last azimuth duplicates the first and must not get extra weight.
        points = points[:, :-1].astype(np.float32, copy=True)
        with np.errstate(invalid='ignore'):
            distance = np.linalg.norm(points, axis=-1)
            hit = np.isfinite(distance) & (distance < MAX_RANGE) & (distance > 0)
            points[~hit] = np.nan
            along = tangent(points, distance, 1, 2 * np.pi / points.shape[1])
            across = tangent(points, distance, 0, np.radians(
                2 * ELEVATION_LIMIT_DEG / (ELEVATION_SAMPLES - 1)))
            normal = np.cross(along, across)
            normal_length = np.linalg.norm(normal, axis=-1)
            usable = normal_length > 1e-9
            incidence = np.full_like(distance, 0.22)
            incidence[usable] = np.abs(
                np.einsum('ij,ij->i', normal[usable], points[usable])
                / (normal_length[usable] * distance[usable]))
            vertical = np.zeros_like(distance)
            vertical[usable] = np.abs(normal[..., 2][usable]) / normal_length[usable]

        cfg = self.config
        cosine = np.clip(incidence, 0, 1)
        diffuse = cfg['diffuse_fraction']
        scattering = diffuse * cosine + (1 - diffuse) * cosine**cfg['specular_exponent']
        # GPU lidar has no material IDs. Up/down-facing facets use a bed-like
        # coefficient by slope, with concrete-like returns on side faces.
        reflectivity = cfg['concrete_reflectivity'] + (
            cfg['bed_reflectivity'] - cfg['concrete_reflectivity']) * vertical**4
        self.frame = np.where(hit, distance, np.inf), reflectivity * scattering
        return True

    @lru_cache(maxsize=24)
    def receiver(self, duration, period, count):
        step = sample_spacing(period)
        ranges = step * np.arange(count)
        # Rectangular pulse's matched envelope has a response width c*tau/2
        # at half amplitude. Approximate it with a Gaussian; add roughness in
        # quadrature as a distribution of unresolved scattering distances.
        pulse_width = SOUND_SPEED * duration * 1e-6 / 2
        sigma = math.hypot(pulse_width / (2.355 * math.sqrt(2)), self.config['roughness_rms_m'])
        sigma = math.hypot(sigma, step / math.sqrt(12))
        radius = min(count - 1, math.ceil(3 * sigma / step))
        kernel = np.exp(-0.5 * (step * np.arange(-radius, radius + 1) / sigma)**2)
        # Limit the kernel to one trace and retain the correct center when a
        # long pulse is combined with very short sampling intervals.
        return step, ranges, kernel

    def profile(self, angle, gain, duration, period, frequency, count):
        cfg = self.config
        step, ranges, kernel = self.receiver(duration, period, count)
        analog_gain = (0.72, 1.0, 1.55)[gain]
        absorption = cfg['absorption_db_per_m'] * (frequency / 750)**2
        sensitivity = math.exp(-math.log(2) * ((frequency - 750) / 100)**2)
        signal = np.zeros(count)
        visible = np.ones(count)
        if self.frame is not None:
            columns = self.columns[angle]
            distance, scattering = (field[:, columns] for field in self.frame)
            hit = distance < count * step

            # Stop each illuminated path at its first hit. Prefix integration
            # leaves shadows in the volume backscatter, not in receiver noise.
            stops = np.minimum(count - 1, np.floor(distance[hit] / step).astype(int))
            visible -= np.cumsum(np.bincount(stops, weights=self.weights[hit], minlength=count))
            returns = hit & (distance >= MIN_RANGE)
            r = distance[returns]
            power = (self.weights[returns] * scattering[returns]
                     * (5 / r)**cfg['spreading_exponent'] * 10**(-2 * absorption * r / 10))
            bins = r / step
            lower = bins.astype(int)
            fraction = bins - lower
            signal += np.bincount(lower, power * (1 - fraction), minlength=count)[:count]
            signal += np.bincount(lower + 1, power * fraction, minlength=count + 1)[:count]

        # Volume represented by a range bin grows with its thickness.
        # The coefficient is referenced to the default 10 m / 1200-bin trace.
        volume = cfg['volume_backscatter'] * (step / sample_spacing(444)) * np.clip(visible, 0, 1)
        # Finite near-field gain prevents extrapolating far-field spreading
        # to the face of the transducer.
        volume *= (5 / np.maximum(ranges, 3))**1.5 * 10**(-2 * absorption * ranges / 10)
        signal += volume
        # Partial, unit-mean intensity speckle; pulse integration correlates
        # adjacent bins. The emitted energy grows with transmit duration.
        contrast = cfg['speckle_contrast']
        if contrast:
            signal *= (1 - contrast) + contrast * self.rng.exponential(size=count)
        spread = np.convolve(signal, kernel, mode='full')
        start = len(kernel) // 2
        envelope = np.sqrt(spread[start:start + count] * (duration / 53)**0.5)
        envelope[ranges < MIN_RANGE] = 0
        noise = self.rng.rayleigh(cfg['receiver_noise'], count)
        ringdown = 0
        if cfg['ringdown_decay_m']:
            ringdown = cfg['ringdown_level'] * np.exp(-ranges / cfg['ringdown_decay_m'])
        samples = analog_gain * (sensitivity * (cfg['echo_scale'] * envelope + ringdown) + noise)
        return np.clip(np.rint(samples), 0, 255).astype(np.uint8).tobytes()
