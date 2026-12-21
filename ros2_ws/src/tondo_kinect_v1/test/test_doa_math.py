"""Unit tests for the GCC-PHAT direction-of-arrival maths.

Pure NumPy: no Kinect, no PortAudio and no ``rclpy`` are needed, so these run
in a plain Python environment.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from tondo_kinect_v1 import doa_math
from tondo_kinect_v1.doa_math import (
    DEFAULT_SAMPLE_RATE,
    EDGE_FRACTION,
    MIC_POSITIONS,
    SPEED_OF_SOUND,
    estimate_doa,
    mic_pairs,
)

SAMPLE_RATE = 16000
NUM_SAMPLES = 2048
SEED = 20261221

# A 1-sample delay error maps to ~5 degrees for the widest mic pair, and the
# estimator only interpolates between its 1 degree grid points.
MAX_ANGLE_ERROR_DEG = 4.0
KNOWN_ANGLES = (-60.0, -45.0, -30.0, -20.0, -10.0, 0.0, 10.0, 20.0, 30.0, 45.0, 60.0)


def delayed_array(azimuth_deg: float,
                  amplitude: float = 0.3,
                  num_samples: int = NUM_SAMPLES,
                  sample_rate: int = SAMPLE_RATE,
                  positions=MIC_POSITIONS,
                  seed: int = SEED) -> np.ndarray:
    """Broadband source arriving from ``azimuth_deg`` at a linear mic array.

    A plane wave from +theta reaches the largest-x microphone first, so mic k
    carries the source delayed by ``-p_k * sin(theta) / c`` seconds. Delaying in
    the frequency domain keeps that exact at fractional samples.
    """
    generator = np.random.default_rng(seed)
    source = generator.standard_normal(num_samples) * np.hanning(num_samples)
    source *= amplitude / float(np.max(np.abs(source)))

    spectrum = np.fft.rfft(source)
    omega = 2.0 * np.pi * np.arange(spectrum.size) / num_samples
    sin_theta = math.sin(math.radians(azimuth_deg))
    channels = []
    for position in positions:
        delay_samples = -position * sin_theta / SPEED_OF_SOUND * sample_rate
        channels.append(np.fft.irfft(
            spectrum * np.exp(-1j * omega * delay_samples), n=num_samples))
    return np.stack(channels, axis=1)


def as_int16(chunk: np.ndarray) -> np.ndarray:
    """Scale float frames in [-1, 1] down to the dtype PortAudio delivers."""
    return np.clip(chunk * 32767.0, -32768.0, 32767.0).astype(np.int16)


# --------------------------------------------------------------- module contract
def test_array_geometry_and_constants():
    assert len(MIC_POSITIONS) == 4
    assert list(MIC_POSITIONS) == sorted(MIC_POSITIONS)
    assert DEFAULT_SAMPLE_RATE == 16000
    assert SPEED_OF_SOUND == pytest.approx(343.0)
    assert 0.0 < EDGE_FRACTION < 1.0


def test_mic_pairs_are_the_unordered_pairs():
    assert mic_pairs(4) == [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)]
    assert mic_pairs(2) == [(0, 1)]
    assert mic_pairs(1) == []
    assert all(i < j for i, j in mic_pairs(6))
    assert len(mic_pairs(6)) == 15


def test_gcc_phat_peak_sits_at_the_true_lag():
    """Locks the sign convention the whole estimator is built on.

    ``sig_b`` is ``sig_a`` delayed by +d samples, so the correlation must peak
    at +d: a positive lag means b heard the wavefront later than a.
    """
    source = (np.random.default_rng(7).standard_normal(NUM_SAMPLES)
              * np.hanning(NUM_SAMPLES))
    spectrum = np.fft.rfft(source)
    omega = 2.0 * np.pi * np.arange(spectrum.size) / NUM_SAMPLES
    max_lag = NUM_SAMPLES // 2
    lag_axis = np.arange(-max_lag, max_lag + 1)

    for true_lag in (-8, -3, 0, 3, 8):
        delayed = np.fft.irfft(
            spectrum * np.exp(-1j * omega * true_lag), n=NUM_SAMPLES)
        correlation = np.asarray(
            doa_math._gcc_phat(source, delayed, NUM_SAMPLES))
        assert correlation.size == 2 * max_lag + 1
        assert int(lag_axis[int(np.argmax(correlation))]) == true_lag


# ------------------------------------------------------------------- estimation
@pytest.mark.parametrize('azimuth', KNOWN_ANGLES)
def test_recovers_known_broadband_azimuths(azimuth):
    estimated, confidence, energy = estimate_doa(
        delayed_array(azimuth), sample_rate=SAMPLE_RATE)
    assert abs(estimated - azimuth) <= MAX_ANGLE_ERROR_DEG
    assert 0.0 <= confidence <= 1.0
    assert energy > 0.0


@pytest.mark.parametrize('azimuth', (-45.0, -15.0, 15.0, 45.0))
def test_sign_follows_the_array_convention(azimuth):
    estimated, _, _ = estimate_doa(delayed_array(azimuth), sample_rate=SAMPLE_RATE)
    assert estimated * azimuth > 0.0


def test_broadside_source_estimates_zero_degrees():
    estimated, confidence, _ = estimate_doa(
        delayed_array(0.0), sample_rate=SAMPLE_RATE)
    assert abs(estimated) <= 1.0
    assert confidence > 0.2


@pytest.mark.parametrize('azimuth', (15.0, 30.0, 45.0))
def test_estimate_is_symmetric_about_broadside(azimuth):
    plus, _, _ = estimate_doa(delayed_array(azimuth), sample_rate=SAMPLE_RATE)
    minus, _, _ = estimate_doa(delayed_array(-azimuth), sample_rate=SAMPLE_RATE)
    assert abs(plus + minus) <= 0.5


def test_estimate_increases_with_the_true_azimuth():
    estimates = [estimate_doa(delayed_array(angle), sample_rate=SAMPLE_RATE)[0]
                 for angle in KNOWN_ANGLES]
    assert all(low < high for low, high in zip(estimates, estimates[1:]))


def test_confidence_is_bounded_and_sharpest_at_broadside():
    broadside = estimate_doa(delayed_array(0.0), sample_rate=SAMPLE_RATE)[1]
    off_axis = estimate_doa(delayed_array(60.0), sample_rate=SAMPLE_RATE)[1]
    assert 0.0 <= off_axis <= broadside <= 1.0


def test_confidence_needs_a_coherent_source_not_just_energy():
    """Uncorrelated noise per channel carries no directional evidence."""
    noise = np.random.default_rng(3).standard_normal((NUM_SAMPLES, 4)) * 0.2
    _, incoherent, _ = estimate_doa(noise, sample_rate=SAMPLE_RATE)
    _, coherent, _ = estimate_doa(delayed_array(0.0), sample_rate=SAMPLE_RATE)
    assert 0.0 <= incoherent < coherent <= 1.0


def test_confidence_saturates_at_one_and_never_exceeds_it():
    quiet = estimate_doa(delayed_array(20.0, amplitude=0.05))[1]
    loud = estimate_doa(delayed_array(20.0, amplitude=1.0))[1]
    assert 0.0 < quiet < loud <= 1.0


@pytest.mark.parametrize('sample_rate', (8000, 16000, 32000))
def test_tracks_the_sample_rate_it_is_given(sample_rate):
    estimated, _, _ = estimate_doa(
        delayed_array(20.0, sample_rate=sample_rate), sample_rate=sample_rate)
    assert abs(estimated - 20.0) <= 5.0


@pytest.mark.parametrize('num_samples', (256, 1024, 2048, 4096))
def test_handles_other_chunk_lengths(num_samples):
    estimated, _, _ = estimate_doa(
        delayed_array(-35.0, num_samples=num_samples), sample_rate=SAMPLE_RATE)
    assert abs(estimated + 35.0) <= 5.0


def test_endfire_source_stays_in_range_with_the_right_sign():
    """Near +/-90 deg a one-sample delay error spans many degrees of azimuth."""
    for azimuth in (-85.0, 85.0):
        estimated, confidence, _ = estimate_doa(
            delayed_array(azimuth), sample_rate=SAMPLE_RATE)
        assert -90.0 <= estimated <= 90.0
        assert estimated * azimuth > 0.0
        assert 0.0 <= confidence <= 1.0


def test_returns_the_rms_energy_of_the_int16_chunk():
    chunk = as_int16(delayed_array(15.0, amplitude=1.0))
    _, _, energy = estimate_doa(chunk, sample_rate=SAMPLE_RATE)
    expected = float(np.sqrt(np.mean(np.square(chunk.astype(np.float64))))) / 32768.0
    assert energy == pytest.approx(expected, rel=1e-9)


def test_int16_input_is_scaled_like_float_input():
    frames = delayed_array(10.0, amplitude=1.0)
    from_float, _, energy_float = estimate_doa(frames, sample_rate=SAMPLE_RATE)
    from_int16, _, energy_int16 = estimate_doa(as_int16(frames),
                                               sample_rate=SAMPLE_RATE)
    assert from_float == pytest.approx(from_int16, abs=0.5)
    assert energy_int16 == pytest.approx(energy_float, rel=1e-3)


def test_survives_a_dead_microphone_channel():
    chunk = delayed_array(-20.0)
    chunk[:, 2] = 0.0
    estimated, confidence, _ = estimate_doa(chunk, sample_rate=SAMPLE_RATE)
    assert abs(estimated + 20.0) <= 5.0
    assert 0.0 <= confidence <= 1.0


def test_two_channel_subset_of_the_array_still_localises():
    """Only the first two positions are used, a much shorter baseline."""
    estimated, confidence, _ = estimate_doa(
        delayed_array(-20.0)[:, :2], sample_rate=SAMPLE_RATE)
    assert abs(estimated + 20.0) <= 6.0
    assert 0.0 <= confidence <= 1.0


def test_extra_channels_beyond_the_array_are_ignored():
    chunk = delayed_array(-20.0)
    padded = np.concatenate((chunk, chunk[:, :2]), axis=1)
    assert padded.shape[1] == 6
    assert estimate_doa(padded, sample_rate=SAMPLE_RATE)[0] == pytest.approx(
        estimate_doa(chunk, sample_rate=SAMPLE_RATE)[0])


def test_custom_microphone_geometry():
    five_mic = (-0.100, -0.050, 0.0, 0.050, 0.100)
    chunk = delayed_array(25.0, positions=five_mic)
    assert chunk.shape[1] == 5
    estimated, confidence, _ = estimate_doa(
        chunk, sample_rate=SAMPLE_RATE, mic_positions=five_mic)
    assert abs(estimated - 25.0) <= 5.0
    assert 0.0 <= confidence <= 1.0


# ------------------------------------------------------------------- edge cases
def test_silence_returns_zero_azimuth_and_confidence():
    azimuth, confidence, energy = estimate_doa(
        np.zeros((NUM_SAMPLES, 4), dtype=np.int16))
    assert (azimuth, confidence, energy) == (0.0, 0.0, 0.0)


def test_low_energy_below_the_gate_is_rejected():
    azimuth, confidence, energy = estimate_doa(
        delayed_array(30.0, amplitude=0.002))
    assert energy < 0.005
    assert (azimuth, confidence) == (0.0, 0.0)


def test_energy_just_above_the_gate_is_still_estimated():
    azimuth, confidence, energy = estimate_doa(
        delayed_array(30.0, amplitude=0.05))
    assert energy > 0.005
    assert abs(azimuth - 30.0) <= 5.0
    assert 0.0 < confidence < 1.0


def test_min_energy_gate_is_configurable():
    chunk = delayed_array(25.0, amplitude=0.05)
    _, _, energy = estimate_doa(chunk)
    assert estimate_doa(chunk, min_energy=energy * 2.0) == (0.0, 0.0, energy)
    assert estimate_doa(chunk, min_energy=energy * 0.5)[0] != 0.0


def test_single_channel_audio_has_no_direction():
    loud = np.random.default_rng(1).standard_normal(NUM_SAMPLES) * 0.5
    azimuth, confidence, energy = estimate_doa(loud)
    assert (azimuth, confidence) == (0.0, 0.0)
    assert energy > 0.0


def test_chunk_shorter_than_four_samples_is_rejected():
    assert estimate_doa(np.full((3, 4), 0.5)) == (0.0, 0.0, 0.5)


def test_ragged_input_raises_value_error():
    with pytest.raises(ValueError, match='1-D or 2-D'):
        estimate_doa(np.zeros((8, 4, 2)))


def test_array_with_no_separable_pair_returns_zero():
    chunk = delayed_array(20.0)
    azimuth, confidence, energy = estimate_doa(
        chunk, mic_positions=(0.0, 0.0, 0.0, 0.0))
    assert (azimuth, confidence) == (0.0, 0.0)
    assert energy > 0.0


def test_geometry_with_a_single_position_returns_zero():
    azimuth, confidence, energy = estimate_doa(
        delayed_array(20.0), mic_positions=(0.0,))
    assert (azimuth, confidence) == (0.0, 0.0)
    assert energy > 0.0
