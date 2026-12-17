#! /usr/bin/env python3
""" Tests for the notch filter analysis, using a simulated flight

The simulation creates a gyro signal with motor lines, filters it like PX4 does
(notches that follow the ESC RPM, then a low-pass) and drops samples like a
logger that cannot keep up.

Run with: python3 app/tests/test_notch_analysis.py (or pytest)
"""
import os
import sys

import numpy as np
from scipy.signal import butter, lfilter

sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../plot_app'))

# pylint: disable=wrong-import-position, invalid-name, too-many-locals, too-many-arguments
import notch_analysis as na

SAMPLE_RATE = 811.
ESC_RATE = 200.


def _notch_chain(signal, time, esc_time, esc_hz, harmonics, bandwidth, minimum, active):
    """ time-varying notches like VehicleAngularVelocity (direct form I biquads) """
    motors = esc_hz.shape[0]
    count = motors * harmonics
    b = np.tile([1., 0., 0.], (count, 1))
    a = np.tile([1., 0., 0.], (count, 1))
    x1 = np.zeros(count)
    x2 = np.zeros(count)
    y1 = np.zeros(count)
    y2 = np.zeros(count)
    out = np.empty_like(signal)
    esc_index = np.searchsorted(esc_time, time, side='right') - 1
    last = -1
    for n, sample in enumerate(signal):
        if not active[n]:
            out[n] = sample
            x1[:] = x2[:] = y1[:] = y2[:] = sample
            last = -1
            continue
        if esc_index[n] != last:
            last = esc_index[n]
            k = 0
            for motor in range(motors):
                for frequency in na.esc_rpm_notch_frequencies(
                        esc_hz[motor, max(last, 0)], harmonics, bandwidth, minimum):
                    coefficients = na.notch_coefficients(SAMPLE_RATE, frequency, bandwidth)
                    if coefficients is None:
                        b[k], a[k] = [1., 0., 0.], [1., 0., 0.]
                    else:
                        b[k], a[k] = coefficients
                    k += 1
        value = sample
        for k in range(count):
            result = b[k, 0] * value + b[k, 1] * x1[k] + b[k, 2] * x2[k] \
                - a[k, 1] * y1[k] - a[k, 2] * y2[k]
            x2[k], x1[k] = x1[k], value
            y2[k], y1[k] = y1[k], result
            value = result
        out[n] = value
    return out


def simulate(duration=60., notch_intervals=((30., 60.),), harmonics=3, bandwidth=20.,
             line_amplitudes=(0.05, 0.15), keep=0.35, motors=4, seed=1, landed_until=3.,
             hover=140., logger_rate=None, variation=1.):
    """ create the LogData of a flight

    :param notch_intervals: when the ESC RPM notch is on [s]
    :param line_amplitudes: amplitude of the vibration at 1x, 2x, ... the motor speed [rad/s]
    :param keep: fraction of the samples that end up in the log (dropped at random)
    :param hover: typical motor speed [Hz]
    :param variation: scales how much the motor speeds change and differ
    :param logger_rate: if set, the log gets the latest sample at this rate [Hz], like
                        the PX4 logger does
    """
    rng = np.random.default_rng(seed)
    n = int(duration * SAMPLE_RATE)
    time = np.arange(n) / SAMPLE_RATE

    # motor speeds: hover around 140 Hz, slowly varying, each motor a bit different
    esc_time = np.arange(0., duration, 1. / ESC_RATE)
    common = hover + variation * (25. * np.sin(2. * np.pi * esc_time / 7.)
                                  + 10. * np.sin(2. * np.pi * esc_time / 1.9))
    esc_hz = np.array([common + variation * (
        6. * np.sin(2. * np.pi * esc_time / (2.3 + motor) + motor) + 4. * (motor - 1.5))
                       for motor in range(motors)])
    esc_hz[:, esc_time < landed_until] *= 0.3
    phase = 2. * np.pi * np.cumsum(np.array([np.interp(time, esc_time, hz) for hz in esc_hz]),
                                   axis=1) / SAMPLE_RATE

    active = np.zeros(n, dtype=bool)
    for start, end in notch_intervals:
        active |= (time >= start) & (time < end)
    low_b, low_a = butter(2, 180. / (SAMPLE_RATE / 2.))

    gyro = np.empty((3, n))
    for axis in range(3):
        motion = lfilter(*butter(2, 4. / (SAMPLE_RATE / 2.)), rng.normal(0., 6., n))
        raw = motion + rng.normal(0., 0.02, n)
        for harmonic, amplitude in enumerate(line_amplitudes):
            for motor in range(motors):
                raw += amplitude * (1. - 0.3 * axis) * np.sin((harmonic + 1) * phase[motor]
                                                              + rng.uniform(0., 6.28))
        filtered = _notch_chain(raw, time, esc_time, esc_hz, harmonics, bandwidth, 25., active)
        gyro[axis] = lfilter(low_b, low_a, filtered)

    # the logger drops samples
    kept = np.flatnonzero(rng.random(n) < keep) if keep < 1. else np.arange(n)
    if logger_rate:
        kept = np.unique(np.floor(np.arange(0.3, duration * logger_rate - 1.) / logger_rate
                                  * SAMPLE_RATE).astype(int))
    start_us = 5e6
    changes = []
    for start, end in notch_intervals:
        changes.append((start_us + start * 1e6, 'IMU_GYRO_DNF_EN', 1))
        if end < duration:
            changes.append((start_us + end * 1e6, 'IMU_GYRO_DNF_EN', 0))
    params = {'IMU_GYRO_DNF_EN': 0, 'IMU_GYRO_DNF_BW': bandwidth, 'IMU_GYRO_DNF_HMC': harmonics,
              'IMU_GYRO_DNF_MIN': 25., 'IMU_GYRO_CUTOFF': 180.}
    return na.LogData(start_us + time[kept] * 1e6, gyro[:, kept],
                      esc_time=start_us + esc_time * 1e6, esc_hz=esc_hz, params=params,
                      param_changes=changes, filter_rate=SAMPLE_RATE,
                      landed=(np.array([start_us, start_us + landed_until * 1e6]),
                              np.array([1, 0])))


def _report(analysis):
    for entry in analysis.configurations:
        print('  %s: %-45s %5.1f s' % (entry.label, entry.config.describe(), entry.duration))
        for harmonic in analysis.harmonics:
            verdict, text, _ = analysis.verdict(entry, harmonic)
            print('     %ix  line %s dB  -> %s: %s' % (
                harmonic, np.round(analysis.line_level(entry, harmonic), 1), verdict, text))


def test_sample_grid():
    """ the sample clock is found in data with gaps """
    rng = np.random.default_rng(0)
    index = np.flatnonzero(rng.random(50000) < 0.35)
    dt, found, fill = na.sample_grid(index * 1233. + rng.normal(0., 20., len(index)))
    assert abs(dt - 1233e-6) < 1e-7
    assert np.array_equal(found, index - index[0])
    assert abs(fill - 0.35) < 0.01


def test_notch_response():
    """ the notch is deep at its centre and 3 dB down at the edges of its bandwidth """
    response = np.abs(na.notch_bank_response(SAMPLE_RATE, [(140., 20.)], [140., 130.3, 150.3, 40.]))
    assert response[0] < 1e-6
    assert abs(20. * np.log10(response[1]) + 3.) < 0.5
    assert abs(20. * np.log10(response[2]) + 3.) < 0.5
    assert response[3] > 0.99


def test_notch_toggled_in_flight():
    """ A/B within one flight: lines are found without the notch and reported as removed """
    analysis = na.Analysis([simulate()])
    _report(analysis)
    off, on = analysis.configurations
    assert off.config.esc_rpm is None and on.config.esc_rpm == (20., 3, 25.)
    assert analysis.matched
    assert analysis.harmonics[:2] == [1, 2]
    for harmonic in (1, 2):
        assert np.all(analysis.line_level(off, harmonic)[:2] > na.LINE_PRESENT)
        assert analysis.verdict(off, harmonic)[0] == na.VERDICT_INFO
        assert analysis.verdict(on, harmonic)[0] == na.VERDICT_WORKING
        assert np.all(analysis.reduction(on, off, harmonic) > na.REDUCTION_GOOD)


def test_full_rate_log():
    """ same with a log without gaps """
    analysis = na.Analysis([simulate(keep=1.)])
    _report(analysis)
    on = analysis.configurations[1]
    assert analysis.logs[0].spectra.fill > 0.99
    assert all(analysis.verdict(on, harmonic)[0] == na.VERDICT_WORKING for harmonic in (1, 2))


def test_logger_rate():
    """ a log written by a logger at 285.7 Hz: frequencies above 143 Hz fold down """
    data = simulate(logger_rate=285.7, hover=75., variation=0.4)
    analysis = na.Analysis([data])
    _report(analysis)
    spectra = analysis.logs[0].spectra
    assert abs(spectra.alias_rate - 285.7) < 1.
    assert abs(spectra.alias(190.) - 95.7) < 1.
    off, on = analysis.configurations
    # 1x at 55..95 Hz is seen directly, 2x at 110..190 Hz is folded above 143 Hz
    for harmonic in (1, 2):
        assert off.harmonics[harmonic]['observable'] > 0.5
        assert np.all(analysis.line_level(off, harmonic)[:2] > na.LINE_PRESENT)
        assert analysis.verdict(on, harmonic)[0] == na.VERDICT_WORKING


def test_logger_rate_hides_line():
    """ 2x the motor speed next to the logger rate folds into the motion of the vehicle """
    analysis = na.Analysis([simulate(logger_rate=285.7, hover=142., variation=0.4)])
    _report(analysis)
    on = analysis.configurations[1]
    assert on.harmonics[2]['observable'] < 0.5
    assert analysis.orders is None
    assert analysis.verdict(on, 1)[0] == na.VERDICT_WORKING


def test_notch_not_covering_second_harmonic():
    """ with one harmonic configured the second line stays and is not blamed on the notch """
    analysis = na.Analysis([simulate(harmonics=1)])
    _report(analysis)
    on = analysis.configurations[1]
    assert analysis.verdict(on, 1)[0] == na.VERDICT_WORKING
    assert analysis.verdict(on, 2)[0] == na.VERDICT_INFO
    assert 'motor line' in analysis.verdict(on, 2)[1]


def test_notch_enabled_but_not_filtering():
    """ the parameter says on, the signal says otherwise """
    data = simulate(notch_intervals=())
    data.param_changes = [(5e6 + 30e6, 'IMU_GYRO_DNF_EN', 1)]
    analysis = na.Analysis([data])
    _report(analysis)
    on = analysis.configurations[1]
    assert on.config.esc_rpm is not None
    assert analysis.verdict(on, 1)[0] == na.VERDICT_FAILING
    assert analysis.verdict(on, 2)[0] == na.VERDICT_FAILING


def test_two_logs():
    """ A/B between two flights """
    off = simulate(duration=30., notch_intervals=(), seed=2)
    on = simulate(duration=30., notch_intervals=((0., 30.),), seed=3)
    on.params['IMU_GYRO_DNF_EN'] = 1
    on.param_changes = []
    analysis = na.Analysis([on, off])
    _report(analysis)
    assert [entry.log for entry in analysis.configurations] == [0, 1]
    first = analysis.configurations[0]
    assert analysis.verdict(first, 2)[0] == na.VERDICT_WORKING
    assert analysis.verdict(first, 2)[2] is analysis.configurations[1]


def test_single_configuration_with_notch():
    """ without a reference the notch shows up as a dip in the noise """
    data = simulate(duration=30., notch_intervals=((0., 30.),), line_amplitudes=(0.05, 0.15))
    data.params['IMU_GYRO_DNF_EN'] = 1
    data.param_changes = []
    analysis = na.Analysis([data])
    _report(analysis)
    assert len(analysis.configurations) == 1
    assert analysis.verdict(analysis.configurations[0], 1)[0] in (na.VERDICT_WORKING,
                                                                  na.VERDICT_UNKNOWN)
    assert analysis.verdict(analysis.configurations[0], 1)[0] != na.VERDICT_FAILING


def test_setup_checks():
    """ problems that can be read from the parameters """
    data = simulate(duration=20., notch_intervals=())
    data.params['IMU_GYRO_DNF_EN'] = 2
    analysis = na.Analysis([data])
    findings = na.check_setup(analysis.logs[0], analysis.configurations[0])
    assert any('gyro_fft module' in text for severity, text in findings if severity == 'error')
    assert analysis.configurations[0].config.fft is None

    data = simulate(duration=20., notch_intervals=((0., 20.),))
    data.params['IMU_GYRO_DNF_EN'] = 1
    data.param_changes = []
    analysis = na.Analysis([data])
    findings = na.check_setup(analysis.logs[0], analysis.configurations[0])
    assert any('Harmonic 3 is above half the gyro sample rate' in text for _, text in findings)
    delay = na.added_delay(analysis.configurations[0].config, SAMPLE_RATE, [140.] * 4)
    assert 0.0005 < delay < 0.005


def test_fft_mode():
    """ onboard FFT peaks are compared with the motor lines """
    data = simulate(duration=30., notch_intervals=(), keep=1., variation=0.3)
    data.params.update({'IMU_GYRO_DNF_EN': 2, 'IMU_GYRO_FFT_EN': 1, 'IMU_GYRO_FFT_MAX': 150.})
    # the FFT follows 3 of the 4 motors at 1x on all axes, and nothing at 2x
    data.fft_time = data.esc_time[::10]
    data.fft_peaks = np.tile(data.esc_hz[:3, ::10], (3, 1, 1))
    analysis = na.Analysis([data])
    entry = analysis.configurations[0]
    assert entry.config.fft is not None and entry.config.esc_rpm is None
    assert np.all(analysis.fft_tracking(entry, 1) > 0.7)
    assert np.all(analysis.fft_tracking(entry, 2) < 0.05)
    findings = na.check_setup(analysis.logs[0], entry)
    assert any('tracks 3 peaks per axis' in text for _, text in findings)
    # the lines are still there, but with the FFT it is not known where a notch should be
    assert analysis.verdict(entry, 1)[0] == na.VERDICT_INFO


def test_same_flight():
    """ a log compared with a copy of itself is recognised """
    from notch_analysis_plots import same_flight  # pylint: disable=import-outside-toplevel
    first = simulate(duration=20., notch_intervals=())
    assert same_flight(first, simulate(duration=20., notch_intervals=()))
    assert not same_flight(first, simulate(duration=20., notch_intervals=(), seed=2))
    assert not same_flight(first, simulate(duration=21., notch_intervals=()))


def test_slow_log_is_rejected():
    """ a log at 50 Hz cannot show motor vibrations """
    time = np.arange(0., 20., 0.02) * 1e6
    try:
        na.Analysis([na.LogData(time, np.zeros((3, len(time))))])
        assert False
    except na.NotchAnalysisError as error:
        assert 'high-rate logging' in str(error)


if __name__ == '__main__':
    for name, function in sorted(globals().items()):
        if name.startswith('test_'):
            print(name)
            function()
    print('all passed')
