"""GCC-PHAT direction of arrival for the Kinect v1 4-mic linear array.

Pure NumPy: no ``rclpy`` and no ``sounddevice`` import, so the maths can be
unit-tested without audio hardware. The array is linear along the Kinect's
x axis, so only the azimuth in [-90, +90] degrees is observable (a linear
array cannot separate +theta from 180-theta).
"""

from __future__ import annotations

from typing import Sequence, Tuple

import numpy as np

# Mic centres along the array axis, in metres.
MIC_POSITIONS: Tuple[float, ...] = (-0.113, 0.036, 0.076, 0.113)

SPEED_OF_SOUND = 343.0  # m/s, dry air at ~20 degC
DEFAULT_SAMPLE_RATE = 16000

# A single microphone pair saturates (|tau| == d/c) over a wide azimuth band,
# so a pair's peak only counts as evidence when it is not clipped.
EDGE_FRACTION = 0.98


def mic_pairs(num_mics: int = 4) -> list:
    """All unordered microphone pairs."""
    return [(i, j) for i in range(num_mics) for j in range(i + 1, num_mics)]


def _to_float_frames(audio_chunk: np.ndarray) -> np.ndarray:
    """Normalise int16/float input to float64 frames shaped (samples, mics)."""
    data = np.asarray(audio_chunk)
    if data.ndim == 1:
        data = data.reshape(-1, 1)
    if data.ndim != 2:
        raise ValueError('audio_chunk must be 1-D or 2-D, got shape %r'
                         % (audio_chunk.shape,))
    data = data.astype(np.float64)
    # sounddevice hands us int16 for the Kinect array; scale to [-1, 1] so the
    # energy gate means the same thing for both dtypes.
    if np.issubdtype(np.asarray(audio_chunk).dtype, np.integer):
        data /= 32768.0
    return data


def _rms(frames: np.ndarray) -> float:
    if frames.size == 0:
        return 0.0
    return float(np.sqrt(np.mean(np.square(frames))))


def _gcc_phat(sig_a: np.ndarray, sig_b: np.ndarray, nfft: int) -> np.ndarray:
    """Phase transform cross-correlation of two frames (length nfft).

    The returned array is indexed by lag from ``-max_lag`` to ``+max_lag``
    samples; a positive lag means ``sig_b`` receives the wavefront later than
    ``sig_a``.
    """
    spec_a = np.fft.rfft(sig_a, n=nfft)
    spec_b = np.fft.rfft(sig_b, n=nfft)
    cross = np.conj(spec_a) * spec_b
    magnitude = np.abs(cross)
    # Whitening: drop bins that carry no phase information instead of
    # amplifying their noise.
    cross = np.where(magnitude > 1e-12,
                     cross / np.where(magnitude > 1e-12, magnitude, 1.0),
                     0.0 + 0.0j)
    corr = np.fft.irfft(cross, n=nfft)
    # Negative lags live at the end of the irfft output; roll them to the front
    # so index 0 is -max_lag and index max_lag is zero delay.
    return np.concatenate((corr[-_max_lag(nfft):], corr[:_max_lag(nfft) + 1]))


def _max_lag(nfft: int) -> int:
    return nfft // 2


def estimate_doa(audio_chunk: np.ndarray,
                 sample_rate: int = DEFAULT_SAMPLE_RATE,
                 mic_positions: Sequence[float] = MIC_POSITIONS,
                 c: float = SPEED_OF_SOUND,
                 min_energy: float = 0.005) -> Tuple[float, float, float]:
    """Estimate the broadband azimuth of arrival of the dominant source.

    Returns ``(azimuth_degrees, confidence, rms_energy)`` with azimuth in
    [-90, +90] and confidence in [0, 1]. Silence (rms below ``min_energy``)
    yields ``(0.0, 0.0, rms)``.
    """
    frames = _to_float_frames(audio_chunk)
    rms = _rms(frames)
    if frames.shape[0] < 4 or frames.shape[1] < 2 or rms < min_energy:
        return 0.0, 0.0, rms

    positions = np.asarray(mic_positions, dtype=np.float64).ravel()
    num_mics = min(frames.shape[1], positions.size)
    if num_mics < 2:
        return 0.0, 0.0, rms
    frames = frames[:, :num_mics]
    positions = positions[:num_mics]

    sample_rate = float(sample_rate)
    # Round the chunk up to the next power of two: faster FFTs, same signal.
    nfft = int(2 ** np.ceil(np.log2(frames.shape[0])))
    max_lag = _max_lag(nfft)
    lag_axis = np.arange(-max_lag, max_lag + 1, dtype=np.float64) / sample_rate

    azimuths = np.arange(-90.0, 90.0 + 0.5, 1.0)
    sin_grid = np.sin(np.deg2rad(azimuths))

    pair_scores = np.zeros((0, azimuths.size), dtype=np.float64)
    valid_pairs = 0
    for i, j in mic_pairs(num_mics):
        spacing = abs(positions[j] - positions[i])
        if spacing <= 0.0:
            continue
        tau_max = spacing / c
        if tau_max * sample_rate >= max_lag:
            continue  # unresolvable: the delay wraps around the correlation

        sig_a = frames[:, i]
        sig_b = frames[:, j]
        if _rms(sig_a) <= 0.0 or _rms(sig_b) <= 0.0:
            continue

        corr = _gcc_phat(sig_a, sig_b, nfft)
        window = np.abs(lag_axis) <= tau_max
        if not np.any(window):
            continue
        lags = lag_axis[window]
        values = corr[window]
        peak = float(np.max(values))
        if peak <= 0.0:
            continue
        tau_hat = float(lags[int(np.argmax(values))])

        # A source at +theta reaches the larger-x microphone first, so the
        # delay of j relative to i is -(spacing/c)*sin(theta).
        tau_model = -(spacing / c) * sin_grid
        # Normalise each pair to unit peak, then weight by spacing squared: the
        # 0.04 m inner pair localises far worse than the 0.226 m array ends.
        shape = np.exp(-0.5 * ((tau_hat - tau_model) * sample_rate) ** 2)
        shape = shape / float(np.max(shape))
        candidate = ((spacing / c) ** 2) * shape
        # A peak pinned to the edge of the resolvable window says nothing about
        # which side of the array the source is on.
        if abs(tau_hat) >= EDGE_FRACTION * tau_max:
            candidate *= 0.25
        pair_scores = np.vstack([pair_scores, candidate])
        valid_pairs += 1

    if valid_pairs == 0:
        return 0.0, 0.0, rms

    fused = pair_scores.sum(axis=0)
    fused = np.where(fused > 0.0, fused, 0.0)
    total = float(fused.sum())
    if not np.isfinite(total) or total <= 0.0:
        return 0.0, 0.0, rms

    posterior = fused / total
    best = int(np.argmax(posterior))
    azimuth = float(azimuths[best])

    # Sub-bin refinement from the neighbours of the peak.
    if 0 < best < azimuths.size - 1:
        left = float(posterior[best - 1])
        centre = float(posterior[best])
        right = float(posterior[best + 1])
        denom = left - 2.0 * centre + right
        if denom != 0.0:
            shift = 0.5 * (left - right) / denom
            if abs(shift) <= 1.0:
                azimuth = float(np.clip(azimuth + shift, -90.0, 90.0))

    # Confidence = how much more of the fused correlation energy sits inside
    # the array's angular main lobe than a sourceless (flat) field would put
    # there. A linear array resolves roughly one sample of delay, which maps to
    # `main_lobe_half_width_deg` for the widest pair.
    widest = float(np.max(positions) - np.min(positions))
    lobe_rad = np.arcsin(np.clip(1.0 / (sample_rate * widest / c), 0.0, 1.0))
    half_width = float(np.clip(np.rad2deg(lobe_rad), 2.0, 20.0))
    in_lobe = np.abs(azimuths - azimuth) <= half_width
    uniform_mass = float(in_lobe.sum()) / float(azimuths.size)
    lobe_mass = float(posterior[in_lobe].sum())
    if uniform_mass >= 1.0:
        confidence = 0.0
    else:
        confidence = (lobe_mass - uniform_mass) / (1.0 - uniform_mass)

    # A quiet field is intrinsically less trustworthy than a loud one.
    confidence *= float(np.clip(rms / (10.0 * min_energy), 0.0, 1.0))
    return azimuth, float(np.clip(confidence, 0.0, 1.0)), rms
