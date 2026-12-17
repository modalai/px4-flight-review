""" Analysis of the PX4 gyro notch filters (static and dynamic) from a flight log

The PX4 gyro filter chain (sensors/vehicle_angular_velocity, PX4 v1.18) is:

  raw gyro -> ESC RPM notches (per motor and harmonic)
           -> FFT notches (3 peaks per axis, from sensor_gyro_fft)
           -> static notches (IMU_GYRO_NF0/NF1) -> low-pass (IMU_GYRO_CUTOFF)
           -> vehicle_angular_velocity

Neither the raw gyro nor the state of the notches is logged by default, so
this module only looks at the filtered output and answers two questions:

- how much noise is left at each multiple of the motor speed, compared to the
  noise next to it (a peak means a motor line gets through, a dip means that
  a notch removes more than just the line), and
- how that changes between filter configurations, either within one flight
  (parameters changed in flight) or between flights.

The logged vehicle_angular_velocity often has gaps (the logger drops samples).
The samples are put on the grid of the original sample clock and the spectrum
is computed with the missing samples masked out. This keeps frequencies up to
half the original rate visible, at the price of a higher noise floor.
"""
from collections import namedtuple

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view
from scipy.ndimage import maximum_filter1d, minimum_filter1d, uniform_filter1d

# pylint: disable=invalid-name, too-many-locals, too-many-instance-attributes
# pylint: disable=too-many-arguments, too-few-public-methods
# pylint: disable=unnecessary-lambda-assignment, too-many-return-statements

AXES = ('Roll', 'Pitch', 'Yaw')

NOTCH_PARAMS = (
    'IMU_GYRO_DNF_EN', 'IMU_GYRO_DNF_BW', 'IMU_GYRO_DNF_HMC', 'IMU_GYRO_DNF_MIN',
    'IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW', 'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW',
    'IMU_GYRO_CUTOFF', 'IMU_GYRO_FFT_EN', 'IMU_GYRO_FFT_MIN', 'IMU_GYRO_FFT_MAX',
    'IMU_GYRO_FFT_LEN', 'IMU_GYRO_FFT_SNR')

DNF_ESC_RPM = 1
DNF_FFT = 2

MIN_SAMPLE_RATE = 180.     # [Hz] below this there is nothing to see
WINDOW_LENGTH = 0.3        # [s] length of one spectrum
DETREND_LENGTH = 0.05      # [s] the motion below ~10 Hz is removed
MIN_FREQUENCY = 10.        # [Hz] lowest frequency that is shown
LINE_MIN_FREQUENCY = 30.   # [Hz] below this a motor line is hidden by the motion of the vehicle
SETTLE_TIME = 0.5          # [s] ignored after a parameter change
MIN_CONFIG_TIME = 3.       # [s] minimum flight time to report a configuration
MIN_MOTOR_FREQUENCY = 20.  # [Hz] motors slower than this count as stopped
MOTOR_BIN = 8.             # [Hz] bin size to compare at equal motor speeds
MAX_HARMONICS = 4
STRONG_HARMONICS = 3      # lines that are kept out of the neighbourhood of other lines
STEADY_SPREAD = 8.         # [Hz] a motor may change this much within one spectrum
LINE_PAD = 3.              # [Hz] added on both sides of a motor line
FLANK_GAP = 6.             # [Hz] between a motor line and its neighbourhood
FLANK_WIDTH = 20.          # [Hz] neighbourhood on each side
ORDER_STEP = 0.02
CLEAN_ITERATIONS = 24
PATTERN_THRESHOLD = 0.05  # regular sampling pattern: power of its strongest frequency
CLEAN_THRESHOLD = 8.   # a line has to be this much above the median to be removed

# thresholds [dB] used for the verdicts
LINE_PRESENT = 6.
LINE_ABSENT = 2.
DIP_PRESENT = -2.
REDUCTION_GOOD = 6.
REDUCTION_NONE = 3.

BANDS = ((10., 30.), (30., 60.), (60., 100.), (100., 150.), (150., 250.), (250., 400.),
         (400., 1000.))


class NotchAnalysisError(Exception):
    """ raised if the log cannot be analysed, the message is shown to the user """


def notch_coefficients(sample_rate, frequency, bandwidth):
    """ biquad coefficients of the PX4 NotchFilter (math::NotchFilter::setParameters)

    :return: (b, a) or None if PX4 would disable the filter
    """
    if sample_rate <= 0. or frequency <= 0. or bandwidth <= 0. or \
            frequency >= sample_rate / 2.:
        return None
    alpha = np.tan(np.pi * bandwidth / sample_rate)
    beta = -np.cos(2. * np.pi * frequency / sample_rate)
    a0_inv = 1. / (alpha + 1.)
    return (np.array([a0_inv, 2. * beta * a0_inv, a0_inv]),
            np.array([1., 2. * beta * a0_inv, (1. - alpha) * a0_inv]))


def notch_bank_response(sample_rate, notches, frequencies):
    """ complex frequency response of several notch filters in series

    :param notches: list of (frequency, bandwidth)
    """
    z = np.exp(-2j * np.pi * np.asarray(frequencies, dtype=float) / sample_rate)
    response = np.ones(len(z), dtype=complex)
    for frequency, bandwidth in notches:
        coefficients = notch_coefficients(sample_rate, frequency, bandwidth)
        if coefficients is not None:
            b, a = coefficients
            response *= (b[0] + b[1] * z + b[2] * z * z) / (a[0] + a[1] * z + a[2] * z * z)
    return response


def esc_rpm_notch_frequencies(motor_hz, harmonics, bandwidth, minimum):
    """ notch centre frequencies PX4 uses for one motor
    (VehicleAngularVelocity::UpdateDynamicNotchEscRpm) """
    freq_min = max(minimum, bandwidth)
    return [max(motor_hz * (h + 1), freq_min + h * 0.5 * bandwidth) for h in range(harmonics)]


class FilterConfig(namedtuple('FilterConfig', ['esc_rpm', 'fft', 'static', 'cutoff'])):
    """ the part of the parameters that changes the gyro filtering

    esc_rpm: None or (bandwidth, harmonics, minimum frequency)
    fft: None or (minimum frequency, maximum frequency, length, snr)
    static: tuple of (frequency, bandwidth)
    cutoff: low-pass cutoff frequency
    """
    __slots__ = ()

    @classmethod
    def from_params(cls, params, fft_available=True):
        """ :param fft_available: False if the log has no sensor_gyro_fft data, then
                                  the FFT notches cannot do anything """
        get = lambda name, default=0.: float(params.get(name, default))
        enabled = int(get('IMU_GYRO_DNF_EN'))
        esc_rpm = None
        if enabled & DNF_ESC_RPM:
            harmonics = int(np.clip(get('IMU_GYRO_DNF_HMC', 3), 1, 10))
            esc_rpm = (get('IMU_GYRO_DNF_BW', 15.), harmonics, get('IMU_GYRO_DNF_MIN', 25.))
        fft = None
        if enabled & DNF_FFT and fft_available:
            fft = (get('IMU_GYRO_FFT_MIN', 30.), get('IMU_GYRO_FFT_MAX', 150.),
                   int(get('IMU_GYRO_FFT_LEN', 512)), get('IMU_GYRO_FFT_SNR', 10.))
        static = tuple((get('IMU_GYRO_NF%i_FRQ' % i), get('IMU_GYRO_NF%i_BW' % i, 20.))
                       for i in range(2)
                       if get('IMU_GYRO_NF%i_FRQ' % i) > 0.
                       and get('IMU_GYRO_NF%i_BW' % i, 20.) > 0.)
        return cls(esc_rpm, fft, static, get('IMU_GYRO_CUTOFF', 40.))

    def describe(self, with_cutoff=False):
        """ short text for tables and legends """
        parts = []
        if self.esc_rpm:
            parts.append('ESC RPM notch (%i harmonic%s, %g Hz wide)' % (
                self.esc_rpm[1], '' if self.esc_rpm[1] == 1 else 's', self.esc_rpm[0]))
        if self.fft:
            parts.append('FFT notch (%g–%g Hz)' % (self.fft[0], self.fft[1]))
        if not parts:
            parts.append('Dynamic notch off')
        for frequency, bandwidth in self.static:
            parts.append('static notch %g Hz (%g Hz wide)' % (frequency, bandwidth))
        if with_cutoff:
            parts.append('low-pass %g Hz' % self.cutoff if self.cutoff > 0. else 'no low-pass')
        return ', '.join(parts)

    def notches_harmonic(self, harmonic):
        """ True if the ESC RPM notches are set up for this multiple of the motor speed """
        return self.esc_rpm is not None and harmonic <= self.esc_rpm[1]


class LogData:
    """ what the analysis needs from one log, as plain arrays

    :param gyro_time: timestamp_sample of vehicle_angular_velocity [us]
    :param gyro: angular velocity [rad/s], shape (3, N)
    :param esc_time, esc_hz: motor speeds [us], [Hz] with shape (motors, M), or None
    :param params: parameters at the start of the log
    :param param_changes: list of (timestamp [us], name, value)
    :param filter_rate: [Hz] rate the filters run at (the gyro sample rate), or None
    :param landed: (timestamps [us], flags) of the land detector, or None
    :param fft_time, fft_peaks: sensor_gyro_fft [us], [Hz] with shape (3, peaks, K), or None
    :param name: shown if several logs are compared
    """
    def __init__(self, gyro_time, gyro, esc_time=None, esc_hz=None, params=None,
                 param_changes=(), filter_rate=None, landed=None, fft_time=None,
                 fft_peaks=None, name=''):
        self.gyro_time = np.asarray(gyro_time)
        self.gyro = np.asarray(gyro, dtype=float)
        self.esc_time = None if esc_time is None else np.asarray(esc_time, dtype=float)
        self.esc_hz = None if esc_hz is None else np.atleast_2d(np.asarray(esc_hz, dtype=float))
        self.params = dict(params or {})
        self.param_changes = sorted((change for change in param_changes
                                     if change[1] in NOTCH_PARAMS), key=lambda c: c[0])
        self.filter_rate = filter_rate
        self.landed = landed
        self.fft_time = None if fft_time is None else np.asarray(fft_time, dtype=float)
        self.fft_peaks = None if fft_peaks is None else np.asarray(fft_peaks, dtype=float)
        self.name = name

    @property
    def fft_available(self):
        """ True if the onboard FFT published peaks """
        return self.fft_peaks is not None and self.fft_peaks.shape[-1] > 0 and \
            bool(np.any(self.fft_peaks > 0.))


def sample_grid(timestamps):
    """ find the sample clock behind timestamps that may have gaps

    :param timestamps: [us], increasing
    :return: (sample time [s], index of each timestamp on the grid, fraction of the
              grid that has a sample)
    """
    t = np.asarray(timestamps, dtype=np.float64) * 1e-6
    d = np.diff(t)
    if len(d) < 500 or np.any(d <= 0.):
        raise NotchAnalysisError('Not enough angular velocity data in this log.')
    normal = d < 20. * np.median(d)
    # the shortest intervals are a few steps of the sample clock (not always a
    # single one): take the longest step that all intervals are a multiple of
    shortest = np.median(d[d <= 1.3 * np.percentile(d, 0.5)])
    for divisor in range(1, 9):
        dt = shortest / divisor
        multiple = d[normal] / dt
        if np.percentile(np.abs(multiple - np.rint(multiple)), 95) < 0.2:
            dt = d[normal].sum() / np.rint(multiple).sum()
            break
    else:
        # no common clock (timestamps with jitter): take them as evenly spaced
        dt = np.median(d)
    steps = np.maximum(1., np.rint(d / dt))
    index = np.concatenate(([0], np.cumsum(steps))).astype(np.int64)
    return dt, index, len(t) / (index[-1] + 1.)


def _remove_lines(frames, mask, window, top, iterations=CLEAN_ITERATIONS):
    """ take the strongest sine waves out of data with gaps (CLEAN algorithm)

    Gaps spread the power of a strong line over all frequencies, which hides
    weaker lines and the noise floor. Removing the strong lines from the samples
    one by one, and adding their power back at their frequency, avoids that.

    :param frames: (windows, samples), zero where a sample is missing
    :param mask: 1 where a sample is present
    :param top: highest frequency to look for lines, as a fraction of the sample rate
    :return: (frames without the lines, power of the lines with shape (windows, frequencies))
    """
    count, n_win = frames.shape
    pad = 4
    residual = frames * mask
    present = np.maximum(mask.sum(axis=1), 1.)
    lines = np.zeros((count, n_win // 2 + 1))
    sample = np.arange(n_win)[None, :]
    rows = np.arange(count)
    for _ in range(iterations):
        spectrum = np.fft.rfft(residual * window, n=pad * n_win, axis=1)
        power = spectrum.real ** 2 + spectrum.imag ** 2
        power[:, :pad] = 0.
        peak = np.argmax(power[:, :min(int(top * pad * n_win), power.shape[1] - pad)], axis=1)
        significant = power[rows, peak] > CLEAN_THRESHOLD * np.median(power[:, pad::pad], axis=1)
        if not np.any(significant):
            break
        angle = 2. * np.pi * peak[:, None] / (pad * n_win) * sample
        cos = np.cos(angle) * mask
        sin = np.sin(angle) * mask
        # least squares fit of a*cos + b*sin to the samples that are there
        cc = (cos * cos * window).sum(axis=1)
        ss = (sin * sin * window).sum(axis=1)
        cs = (cos * sin * window).sum(axis=1)
        rc = (residual * cos * window).sum(axis=1)
        rs = (residual * sin * window).sum(axis=1)
        det = cc * ss - cs * cs
        ok = significant & (det > 1e-6 * present ** 2)
        det = np.where(ok, det, 1.)
        a = np.where(ok, (rc * ss - rs * cs) / det, 0.)
        b = np.where(ok, (rs * cc - rc * cs) / det, 0.)
        residual = residual - a[:, None] * cos - b[:, None] * sin
        # put the power of the sine wave back at its frequency
        position = peak / pad
        lower = np.minimum(position.astype(int), n_win // 2 - 1)
        fraction = position - lower
        amplitude = 0.5 * (a * a + b * b)
        np.add.at(lines, (rows, lower), amplitude * (1. - fraction))
        np.add.at(lines, (rows, lower + 1), amplitude * fraction)
    return residual, lines


def _alias_rate(mask, sample_rate, fill):
    """ the rate above which frequencies cannot be told apart

    The PX4 logger does not write every sample of a topic: it runs at its own
    rate (280 Hz by default) and takes the latest sample each time. The samples
    in the log are then nearly evenly spaced at that rate, and a frequency f
    looks almost the same as f +- the logger rate, like with any sampling. If
    the samples are missing at random instead, the full sample rate is usable.

    :param mask: 1 for each sample of the sample clock that is in the log
    :return: [Hz]
    """
    if fill > 0.98:
        return sample_rate
    n = min(4096, len(mask) // 4 * 2)
    blocks = mask[:len(mask) // n * n].reshape(-1, n)
    blocks = blocks[blocks.sum(axis=1) > 0.5 * fill * n][:200]
    if len(blocks) == 0:
        return sample_rate
    spectrum = np.abs(np.fft.rfft(blocks * np.hanning(n), axis=1)) ** 2
    pattern = (spectrum / spectrum[:, :1]).mean(axis=0)
    pattern[:int(5. * n / sample_rate) + 1] = 0.
    if pattern.max() < PATTERN_THRESHOLD:
        return sample_rate
    return fill * sample_rate


class Spectra:
    """ spectra of the angular velocity over time (short overlapping windows)

    Attributes: time [us] (centre of each window), frequency [Hz],
    psd [(rad/s)^2/Hz] with shape (3, windows, frequencies) and NaN where there
    is not enough data, sample_rate [Hz] of the clock behind the samples, fill
    (fraction of the samples that are in the log), alias_rate [Hz] (see
    _alias_rate), window [s]
    """
    def __init__(self, timestamps, gyro, window_length=WINDOW_LENGTH):
        timestamps = np.asarray(timestamps, dtype=np.float64)
        keep = np.concatenate(([True], np.diff(timestamps) > 0.))
        timestamps = timestamps[keep]
        dt, index, self.fill = sample_grid(timestamps)
        self.sample_rate = 1. / dt
        if self.sample_rate * self.fill < MIN_SAMPLE_RATE:
            raise NotchAnalysisError(
                'The angular velocity is only logged at %.0f Hz, which is too slow to see motor '
                'vibrations. Enable high-rate logging (SDLOG_PROFILE).' %
                (self.sample_rate * self.fill))

        n = index[-1] + 1
        mask = np.zeros(n)
        mask[index] = 1.
        n_win = 2 * int(round(window_length / dt / 2.))
        hop = max(1, n_win // 4)
        if n < 4 * n_win:
            raise NotchAnalysisError('The log is too short for a noise analysis.')
        self.alias_rate = _alias_rate(mask, self.sample_rate, self.fill)
        self.window = n_win * dt
        window = np.hanning(n_win + 1)[:-1]
        starts = np.arange(0, n - n_win + 1, hop)
        self.time = timestamps[0] + (starts + n_win / 2.) * dt * 1e6
        self.frequency = np.fft.rfftfreq(n_win, dt)

        # remove the slow motion of the vehicle: with gaps in the data it would
        # leak into all frequencies
        smooth = int(round(DETREND_LENGTH / dt))
        mean_filter = lambda v: uniform_filter1d(uniform_filter1d(v, smooth, mode='nearest'),
                                                 smooth, mode='nearest')
        weight = np.maximum(mean_filter(mask), 1e-9)
        with np.errstate(divide='ignore', invalid='ignore'):
            sinc = np.sinc(self.frequency * smooth * dt) / np.sinc(self.frequency * dt)
        highpass_gain = np.maximum(1. - sinc ** 2, 0.3) ** 2

        mask_frames = sliding_window_view(mask, n_win)[::hop]
        present = mask_frames.sum(axis=1)
        norm = (mask_frames * window ** 2).sum(axis=1)
        valid = (present >= 0.2 * n_win) & (present >= 16)
        # noise above the Nyquist frequency folds into the frequencies below it
        scale = np.where(valid, 2. / self.alias_rate / np.maximum(norm, 1e-9), np.nan)

        self.psd = np.empty((3, len(starts), len(self.frequency)))
        dense = np.zeros(n)
        for axis in range(3):
            dense[:] = 0.
            dense[index] = np.asarray(gyro[axis], dtype=float)[keep]
            dense[index] -= (mean_filter(dense) / weight)[index]
            frames = sliding_window_view(dense, n_win)[::hop]
            for begin in range(0, len(starts), 1000):
                block = slice(begin, begin + 1000)
                residual = frames[block]
                lines = 0.
                if self.fill < 0.98:
                    residual, lines = _remove_lines(residual, mask_frames[block], window,
                                                    self.nyquist / self.sample_rate)
                spectrum = np.fft.rfft(residual * window, axis=1)
                self.psd[axis, block] = ((spectrum.real ** 2 + spectrum.imag ** 2) *
                                         scale[block, None] + lines / self.frequency[1]) / \
                    highpass_gain
        self.psd[:, ~valid] = np.nan

    @property
    def nyquist(self):
        """ highest frequency that can be told apart from lower ones [Hz] """
        return self.alias_rate / 2.

    @property
    def top(self):
        """ highest frequency that is used [Hz] """
        return 0.97 * self.nyquist

    def alias(self, frequency):
        """ where a frequency of the vehicle shows up in this log [Hz] """
        frequency = np.asarray(frequency, dtype=float)
        for rate in (self.sample_rate, self.alias_rate):
            frequency = np.abs(frequency - rate * np.round(frequency / rate))
        return frequency


def _window_statistics(time, values, centres, half_width):
    """ mean, minimum and maximum of values(time) within centre +- half_width """
    step = np.median(np.diff(time))
    size = max(1, int(round(2. * half_width / step)))
    stats = []
    for filtered in (uniform_filter1d(values, size, mode='nearest'),
                     minimum_filter1d(values, size, mode='nearest'),
                     maximum_filter1d(values, size, mode='nearest')):
        stats.append(np.interp(centres, time, filtered))
    return stats


class Configuration:
    """ flight time with one filter configuration

    Attributes: label ('A', 'B', ...), log (index of the log), config
    (FilterConfig), intervals (list of (start, end) [us]), windows (indices into
    the spectra of the log), weights (per window, for averaging at matched motor
    speeds), duration [s]
    """
    def __init__(self, log, config, with_fft_data):
        self.label = ''
        self.log = log
        self.config = config
        self.with_fft_data = with_fft_data
        self.intervals = []
        self.windows = np.zeros(0, dtype=int)
        self.weights = np.zeros(0)
        self.duration = 0.
        self.psd = None          # (3, frequencies)
        self.orders = None       # (3, orders)
        self.band_rms = None     # (3, bands) [rad/s]
        self.harmonics = {}      # harmonic -> dict(line, floor, observable)
        self.motor_range = None  # (5%, median, 95%) of the motor speed [Hz]


class LogAnalysis:
    """ spectra, motor speeds and filter configurations of one log """
    def __init__(self, data, index=0):
        self.data = data
        self.index = index
        self.spectra = Spectra(data.gyro_time, data.gyro)
        centres = self.spectra.time
        half = self.spectra.window * 1e6 / 2.

        self.motor_mean = self.motor_min = self.motor_max = None
        self.motor_each = self.motor_spread = None
        self._distance = {}
        if data.esc_hz is not None and data.esc_hz.shape[1] > 10:
            spinning = data.esc_hz.max(axis=1) > MIN_MOTOR_FREQUENCY
            if np.any(spinning):
                stats = [_window_statistics(data.esc_time, hz, centres, half)
                         for hz in data.esc_hz[spinning]]
                self.motor_each = np.array([s[0] for s in stats])
                self.motor_spread = np.array([s[2] - s[1] for s in stats])
                self.motor_mean = self.motor_each.mean(axis=0)
                self.motor_min = np.min([s[1] for s in stats], axis=0)
                self.motor_max = np.max([s[2] for s in stats], axis=0)
                outside = (centres < data.esc_time[0]) | (centres > data.esc_time[-1])
                for values in (self.motor_mean, self.motor_min, self.motor_max):
                    values[outside] = np.nan
                self.motor_each[:, outside] = np.nan

        self.flying = self._flying(centres, half)
        self.configurations = self._configurations(centres, half)

    @property
    def has_motor_speed(self):
        """ True if the log has ESC RPM feedback """
        return self.motor_mean is not None

    def _flying(self, centres, half):
        flying = np.any(np.isfinite(self.spectra.psd[0]), axis=1)
        if self.has_motor_speed:
            with np.errstate(invalid='ignore'):
                flying &= self.motor_min > MIN_MOTOR_FREQUENCY
        if self.data.landed is not None and len(self.data.landed[0]) > 0:
            landed_time, landed = self.data.landed
            index = np.clip(np.searchsorted(landed_time, centres - half, side='right') - 1,
                            0, len(landed) - 1)
            index_end = np.clip(np.searchsorted(landed_time, centres + half, side='right') - 1,
                                0, len(landed) - 1)
            in_air = (np.asarray(landed)[index] == 0) & (index == index_end)
            if np.any(in_air & flying):
                flying &= in_air
        return flying

    def config_at(self, params):
        """ FilterConfig for a set of parameters of this log """
        return FilterConfig.from_params(params, self.data.fft_available)

    def _configurations(self, centres, half):
        params = dict(self.data.params)
        changes = [(float(centres[0] - half), None, None)] + list(self.data.param_changes) + \
            [(float(centres[-1] + half + 1), None, None)]
        configurations = {}
        for (start, name, value), (end, _, _) in zip(changes[:-1], changes[1:]):
            if name is not None:
                params[name] = value
            config = self.config_at(params)
            settle = SETTLE_TIME * 1e6 if name is not None else 0.
            inside = (centres - half >= start + settle) & (centres + half <= end) & self.flying
            if not np.any(inside):
                continue
            entry = configurations.setdefault(
                config, Configuration(self.index, config, self.data.fft_available))
            if entry.intervals and entry.intervals[-1][1] == start:
                entry.intervals[-1] = (entry.intervals[-1][0], end)
            else:
                entry.intervals.append((start, end))
            entry.windows = np.concatenate((entry.windows, np.flatnonzero(inside)))
        hop = self.spectra.window / 4.
        result = []
        for entry in configurations.values():
            entry.duration = len(entry.windows) * hop
            if entry.duration >= MIN_CONFIG_TIME:
                result.append(entry)
        return result

    def line_frequency(self, harmonic):
        """ where the motor lines of a harmonic are in this log [Hz], (motors, windows) """
        return self.spectra.alias(harmonic * self.motor_each)

    def _line_distance(self, harmonic):
        """ distance of each used frequency to the edge of the nearest motor line of a
        harmonic [Hz], negative inside the line, shape (windows, frequencies) """
        if harmonic not in self._distance:
            spectra = self.spectra
            frequency = spectra.frequency[self.used][None, None, :]
            centre = self.line_frequency(harmonic)[:, :, None]
            half = (LINE_PAD + harmonic * self.motor_spread / 2.)[:, :, None]
            # a line next to 0 Hz or to the Nyquist frequency is mirrored there
            distance = np.minimum(np.abs(frequency - centre), np.minimum(
                frequency + centre, np.abs(2. * spectra.nyquist - frequency - centre))) - half
            self._distance[harmonic] = np.fmin.reduce(distance, axis=0)
        return self._distance[harmonic]

    @property
    def used(self):
        """ the frequencies of the spectra that are used (boolean) """
        return (self.spectra.frequency >= MIN_FREQUENCY) & \
            (self.spectra.frequency <= self.spectra.top)

    def _half_width(self, harmonic):
        """ half the width of each motor line [Hz], (motors, windows) """
        return LINE_PAD + harmonic * self.motor_spread / 2.

    def harmonic_masks(self, harmonic):
        """ which frequencies belong to a motor line and to its neighbourhood

        :return: (line, flank, observable, local): line and flank are boolean with
                 shape (windows, used frequencies), observable tells for each window
                 if the line can be measured and local if the flank is next to it
        """
        own = self._line_distance(harmonic)
        centre = self.line_frequency(harmonic)
        half = self._half_width(harmonic)
        with np.errstate(invalid='ignore'):
            line = own <= 0.
            others = np.zeros(own.shape, dtype=bool)
            conflict = np.zeros(own.shape[0], dtype=bool)
            for other in range(1, STRONG_HARMONICS + 1):
                if other == harmonic:
                    continue
                others |= self._line_distance(other) <= 0.
                # folded lines can cross each other: they cannot be told apart then
                gap = np.abs(centre[:, None, :] - self.line_frequency(other)[None, :, :]) - \
                    half[:, None, :] - self._half_width(other)[None, :, :]
                conflict |= (gap <= 0.).any(axis=(0, 1))
            # the noise next to the line; further away if other lines are in the
            # way (folded lines can fill much of the spectrum)
            free = ~others & (own > FLANK_GAP)
            flank = free & (own <= FLANK_GAP + FLANK_WIDTH)
            local = flank.sum(axis=1) >= 2
            for width in (2.5 * FLANK_WIDTH, np.inf):
                crowded = flank.sum(axis=1) < 2
                flank[crowded] = (free & (own <= FLANK_GAP + width))[crowded]
            # not if it folds down into the motion of the vehicle
            observable = np.all(centre >= LINE_MIN_FREQUENCY, axis=0) & \
                ~conflict & (line.sum(axis=1) >= 2) & (flank.sum(axis=1) >= 2)
            # a motor line is only sharp while the motor speed is steady
            observable &= np.nanmax(self.motor_spread, axis=0) <= STEADY_SPREAD
        return line, flank, observable, local


def _match_motor_speeds(logs, configurations):
    """ set the weights of the windows such that all configurations are averaged
    over the same motor speeds

    :return: True if that was possible
    """
    for entry in configurations:
        entry.weights = np.ones(len(entry.windows))
    if len(configurations) < 2 or not all(log.has_motor_speed for log in logs):
        return False
    bins = [np.floor(logs[entry.log].motor_mean[entry.windows] / MOTOR_BIN).astype(int)
            for entry in configurations]
    common = None
    for entry_bins in bins:
        values, counts = np.unique(entry_bins, return_counts=True)
        usable = set(values[counts >= 3])
        common = usable if common is None else common & usable
    weights = []
    for entry_bins in bins:
        values, inverse, counts = np.unique(entry_bins, return_inverse=True, return_counts=True)
        weight = np.where(np.isin(values, list(common)), 1. / counts, 0.)[inverse]
        weights.append(weight)
    hop_seconds = [logs[entry.log].spectra.window / 4. for entry in configurations]
    if not common or min((weight > 0).sum() * hop
                         for weight, hop in zip(weights, hop_seconds)) < MIN_CONFIG_TIME:
        return False
    for entry, weight in zip(configurations, weights):
        entry.weights = weight
    return True


def _weighted_mean(values, weights):
    """ mean over the first axis, ignoring NaN """
    weights = weights.reshape((-1,) + (1,) * (values.ndim - 1)) * np.isfinite(values)
    total = weights.sum(axis=0)
    with np.errstate(invalid='ignore', divide='ignore'):
        return np.where(total > 0., np.nansum(values * weights, axis=0) / total, np.nan)


class Analysis:
    """ noise analysis of one or several logs

    :param logs: list of LogData, the first one is the main log

    Attributes: logs (list of LogAnalysis), configurations (all logs, labelled),
    frequency / orders (x axes of the averaged spectra), matched (True if the
    configurations are compared at the same motor speeds), harmonics (list of
    the motor speed multiples that can be seen)
    """
    def __init__(self, logs):
        self.logs = [LogAnalysis(data, index) for index, data in enumerate(logs)]
        self.configurations = [entry for log in self.logs for entry in log.configurations]
        if not self.configurations:
            raise NotchAnalysisError(
                'No flight time found in the log (at least %g seconds with the same filter '
                'parameters are needed).' % MIN_CONFIG_TIME)
        for number, entry in enumerate(self.configurations):
            entry.label = chr(ord('A') + number) if number < 26 else str(number)
        self.matched = _match_motor_speeds(self.logs, self.configurations)

        top = min(log.spectra.top for log in self.logs)
        step = min(log.spectra.frequency[1] for log in self.logs)
        self.frequency = np.arange(MIN_FREQUENCY, top, step)
        self.bands = [(low, min(high, self.frequency[-1])) for low, high in BANDS
                      if low < self.frequency[-1] - 10.]
        self.has_motor_speed = all(log.has_motor_speed for log in self.logs)
        self.orders = None
        self.harmonics = []
        if self.has_motor_speed:
            slowest = np.nanmin([np.nanpercentile(log.motor_mean[entry.windows], 5)
                                 for log in self.logs for entry in log.configurations])
            highest = min(MAX_HARMONICS + 0.6, top / slowest)
            if highest >= 1.5:
                self.orders = np.arange(0.3, highest, ORDER_STEP)
        for entry in self.configurations:
            self._average(entry)
        if self.has_motor_speed:
            self.harmonics = [h for h in range(1, MAX_HARMONICS + 1)
                              if any(self.measurable(entry, h)
                                     for entry in self.configurations)]

    def _average(self, entry):
        log = self.logs[entry.log]
        spectra = log.spectra
        psd = spectra.psd[:, entry.windows]
        weights = entry.weights
        mean = np.array([_weighted_mean(psd[axis], weights) for axis in range(3)])
        entry.psd = np.array([np.interp(self.frequency, spectra.frequency, mean[axis])
                              for axis in range(3)])
        step = spectra.frequency[1]
        entry.band_rms = np.array([[
            np.sqrt(np.sum(mean[axis, (spectra.frequency >= low) & (spectra.frequency < high)])
                    * step) for low, high in self.bands] for axis in range(3)])
        if not log.has_motor_speed:
            return
        motor = log.motor_mean[entry.windows]
        entry.motor_range = tuple(np.nanpercentile(motor[weights > 0], [5, 50, 95]))
        self._average_lines(entry, log, psd[:, :, log.used], weights, step)
        if self.orders is None:
            return

        # spectrum over multiples of the motor speed
        position = self.orders[None, :] * motor[:, None] / step
        inside = position < len(spectra.frequency) - 1.5
        lower = np.clip(np.floor(position), 0, len(spectra.frequency) - 2).astype(int)
        fraction = position - lower
        entry.orders = np.empty((3, len(self.orders)))
        for axis in range(3):
            resampled = np.take_along_axis(psd[axis], lower, axis=1) * (1. - fraction) + \
                np.take_along_axis(psd[axis], lower + 1, axis=1) * fraction
            resampled[~inside] = np.nan
            entry.orders[axis] = _weighted_mean(resampled, weights)

    @staticmethod
    def _average_lines(entry, log, psd, weights, step):
        """ power in each motor line and in the frequencies next to it """
        for harmonic in range(1, MAX_HARMONICS + 1):
            line, flank, observable, local = (
                mask[entry.windows] for mask in log.harmonic_masks(harmonic))
            used = observable & (weights > 0)
            centre = log.line_frequency(harmonic)[:, entry.windows][:, weights > 0]
            result = {'observable': used.sum() / max(1, (weights > 0).sum()),
                      'time': used.sum() * log.spectra.window / 4.,
                      'line': np.full(3, np.nan), 'floor': np.full(3, np.nan),
                      'local': local[used].mean() if np.any(used) else 0.,
                      'true': harmonic * np.array(entry.motor_range),
                      'seen': np.nanpercentile(centre, [5, 50, 95])}
            if np.any(used):
                for axis in range(3):
                    values = np.nan_to_num(psd[axis][used])
                    line_power = (values * line[used]).sum(axis=1) * step
                    flank_density = np.nanmedian(np.where(flank[used], values, np.nan), axis=1)
                    floor_power = flank_density * line[used].sum(axis=1) * step
                    result['line'][axis] = np.average(line_power, weights=weights[used])
                    result['floor'][axis] = np.average(floor_power, weights=weights[used])
            entry.harmonics[harmonic] = result

    @staticmethod
    def measurable(entry, harmonic):
        """ True if there is enough steady flight to measure this motor line """
        return entry.harmonics[harmonic]['time'] >= MIN_CONFIG_TIME

    def notch_expected(self, entry, harmonic):
        """ True if the ESC RPM notches are set up for this harmonic and PX4 can run
        them most of the time (it switches a notch off above half the gyro rate) """
        if not entry.config.notches_harmonic(harmonic):
            return False
        log = self.logs[entry.log]
        if not log.data.filter_rate or not log.has_motor_speed:
            return True
        used = entry.windows[entry.weights > 0]
        return np.nanmean(harmonic * log.motor_mean[used] < log.data.filter_rate / 2.) > 0.5

    def line_level(self, entry, harmonic):
        """ power of a motor line relative to the noise next to it [dB], per axis """
        result = entry.harmonics[harmonic]
        with np.errstate(invalid='ignore', divide='ignore'):
            return 10. * np.log10(result['line'] / result['floor'])

    def reference(self, entry, harmonic):
        """ the configuration to compare with: one that does not notch this harmonic """
        candidates = [other for other in self.configurations
                      if other is not entry and not self.notch_expected(other, harmonic)
                      and other.config.fft is None
                      and self.measurable(other, harmonic)]
        if not candidates:
            return None
        return max(candidates, key=lambda other: (other.log == entry.log, other.duration))

    def reduction(self, entry, reference, harmonic):
        """ how much less power the motor line has than in the reference [dB], per axis """
        with np.errstate(invalid='ignore', divide='ignore'):
            return 10. * np.log10(reference.harmonics[harmonic]['line'] /
                                  entry.harmonics[harmonic]['line'])

    def verdict(self, entry, harmonic):
        """ one of the VERDICT_* constants with an explanation

        :return: (verdict, text, reference configuration or None)
        """
        if not self.measurable(entry, harmonic):
            return VERDICT_UNKNOWN, 'cannot be measured in this log', None
        level = self.line_level(entry, harmonic)
        worst = int(np.nanargmax(level))
        expected = self.notch_expected(entry, harmonic)
        maybe = entry.config.fft is not None
        reference = self.reference(entry, harmonic) if (expected or maybe) else None

        if not expected and not maybe:
            if level[worst] >= LINE_PRESENT:
                return VERDICT_INFO, 'motor line, %.0f dB above the noise next to it (%s)' % (
                    level[worst], AXES[worst].lower()), None
            return VERDICT_INFO, 'no motor line', None

        # a dip is only meaningful compared to the noise right next to the line
        dip = entry.harmonics[harmonic]['local'] > 0.7 and np.nanmin(level) <= DIP_PRESENT \
            and level[worst] < LINE_PRESENT
        if reference is not None:
            reference_level = self.line_level(reference, harmonic)
            reduction = self.reduction(entry, reference, harmonic)
            with_line = reference_level >= LINE_PRESENT
            if np.any(with_line):
                smallest = np.nanmin(reduction[with_line])
                left = np.nanmax(level[with_line])
                if smallest >= REDUCTION_GOOD and left < LINE_PRESENT:
                    return VERDICT_WORKING, 'line removed, %.0f dB less than in %s' % (
                        smallest, reference.label), reference
                if smallest < REDUCTION_NONE:
                    return (VERDICT_FAILING if expected else VERDICT_INFO), \
                        'line not reduced (%+.0f dB compared to %s)' % (
                            -smallest, reference.label), reference
                return VERDICT_PARTLY, 'line reduced by %.0f dB compared to %s, %.0f dB ' \
                    'remain above the noise next to it' % (smallest, reference.label,
                                                           max(left, 0.)), reference
            # no clear line to remove, but less noise there: only counts if the noise
            # next to it did not drop as well (with gaps in the data the noise floor
            # follows the strongest lines)
            with np.errstate(invalid='ignore', divide='ignore'):
                specific = reduction - 10. * np.log10(reference.harmonics[harmonic]['floor'] /
                                                      entry.harmonics[harmonic]['floor'])
            if np.nanmax(specific) >= REDUCTION_GOOD:
                return VERDICT_WORKING, 'noise at this frequency %.0f dB lower than in %s' % (
                    np.nanmax(specific), reference.label), reference
        if dip and reference is not None:
            # the reference tells how much of the dip is the shape of the noise itself
            dip = np.nanmin(level - self.line_level(reference, harmonic)) <= DIP_PRESENT - 1.
        if dip:
            return VERDICT_WORKING, 'notch visible as a %.0f dB dip in the noise' % \
                -np.nanmin(level), reference
        if level[worst] >= LINE_PRESENT and reference is None:
            return (VERDICT_FAILING if expected else VERDICT_INFO), \
                'motor line still %.0f dB above the noise next to it (%s)' % (
                    level[worst], AXES[worst].lower()), reference
        if reference is not None:
            return VERDICT_UNKNOWN, 'no motor line in %s either, nothing to remove' % \
                reference.label, reference
        return VERDICT_UNKNOWN, 'no motor line visible; compare with the notch switched off ' \
            'to see if there was one', None

    def fft_tracking(self, entry, harmonic, tolerance=8.):
        """ fraction of the time the onboard FFT has a peak on each motor's line, per axis

        :return: array of 3 fractions, or None without FFT data
        """
        log = self.logs[entry.log]
        data = log.data
        if not data.fft_available or not log.has_motor_speed:
            return None
        centres = log.spectra.time[entry.windows]
        index = np.clip(np.searchsorted(data.fft_time, centres) - 1, 0, len(data.fft_time) - 1)
        peaks = data.fft_peaks[:, :, index]                               # (3, peaks, W)
        lines = harmonic * log.motor_each[:, entry.windows]               # (motors, W)
        with np.errstate(invalid='ignore'):
            hit = np.abs(peaks[:, :, None, :] - lines[None, None, :, :]) <= tolerance
        return hit.any(axis=1).mean(axis=(1, 2))


VERDICT_WORKING = 'working'
VERDICT_PARTLY = 'partly'
VERDICT_FAILING = 'failing'
VERDICT_UNKNOWN = 'unknown'
VERDICT_INFO = 'info'


def added_delay(config, sample_rate, motor_hz, frequency=30.):
    """ delay the notch filters add to the rate loop at a (low) frequency [s]

    :param motor_hz: typical speed of each motor [Hz]
    """
    notches = list(config.static)
    if config.esc_rpm:
        bandwidth, harmonics, minimum = config.esc_rpm
        for hz in motor_hz:
            notches += [(f, bandwidth) for f in
                        esc_rpm_notch_frequencies(hz, harmonics, bandwidth, minimum)]
    if not notches or not sample_rate:
        return 0.
    phase = np.angle(notch_bank_response(sample_rate, notches, [frequency]))[0]
    return -phase / (2. * np.pi * frequency)


def check_setup(log, entry):
    """ list of (severity, text) with problems of a filter configuration that
    can be seen from the parameters and the logged data, severity is 'error',
    'warning' or 'note' """
    findings = []
    data = log.data
    params = data.params
    enabled = int(params.get('IMU_GYRO_DNF_EN', 0))
    for start, name, value in data.param_changes:
        if name == 'IMU_GYRO_DNF_EN' and any(a <= start < b for a, b in entry.intervals):
            enabled = int(value)
    config = entry.config
    filter_rate = data.filter_rate

    if enabled & DNF_FFT and not data.fft_available:
        if 'IMU_GYRO_FFT_EN' not in params:
            findings.append(('error', 'FFT mode is selected (IMU_GYRO_DNF_EN bit 1) but this '
                             'firmware has no IMU_GYRO_FFT_* parameters: the gyro_fft module is '
                             'not part of the build, so no FFT notch can run.'))
        elif not int(params.get('IMU_GYRO_FFT_EN', 0)):
            findings.append(('error', 'FFT mode is selected (IMU_GYRO_DNF_EN bit 1) but '
                             'IMU_GYRO_FFT_EN is 0, so no FFT notch can run.'))
        else:
            findings.append(('error', 'FFT mode is selected but the log has no sensor_gyro_fft '
                             'data: the FFT did not run or found no peaks.'))
    if config.esc_rpm and not log.has_motor_speed:
        findings.append(('error', 'ESC RPM mode is selected (IMU_GYRO_DNF_EN bit 0) but the log '
                         'has no ESC RPM feedback (esc_status). Without it PX4 switches the '
                         'notches off after 3 seconds.'))
    if config.esc_rpm and log.has_motor_speed:
        bandwidth, harmonics, minimum = config.esc_rpm
        gaps = np.diff(data.esc_time) * 1e-6
        if np.max(gaps) > 3.:
            findings.append(('warning', 'The ESC RPM feedback has a gap of %.1f s. PX4 switches '
                             'the notches off if it gets no RPM for 3 s.' % np.max(gaps)))
        rate = 1. / np.median(gaps)
        if rate < 20.:
            findings.append(('note', 'ESC RPM is logged at %.0f Hz only. PX4 may get it faster, '
                             'but the motor lines drawn here are coarse.' % rate))
        motor = log.motor_max[entry.windows]
        if filter_rate:
            for harmonic in range(1, harmonics + 1):
                above = np.nanmean(harmonic * motor >= filter_rate / 2.)
                if above > 0.02:
                    findings.append((
                        'warning', 'Harmonic %i is above half the gyro sample rate (%.0f Hz) '
                        'for %.0f%% of the time. PX4 switches a notch off there, and vibration '
                        'at that frequency folds down to a lower one.' % (
                            harmonic, filter_rate / 2., 100. * above)))
        parked = np.nanmean(log.motor_min[entry.windows] < max(minimum, bandwidth))
        if parked > 0.05:
            findings.append(('note', 'A motor is slower than IMU_GYRO_DNF_MIN for %.0f%% of the '
                             'time; its notches then stay parked at the minimum frequency.' %
                             (100. * parked)))
    if config.fft and log.has_motor_speed:
        fft_min, fft_max = config.fft[0], config.fft[1]
        low, _, high = entry.motor_range
        if high > fft_max:
            findings.append(('warning', 'The motors reach %.0f Hz but the onboard FFT only looks '
                             'up to IMU_GYRO_FFT_MAX = %g Hz, so it cannot find the motor lines '
                             'above that.' % (high, fft_max)))
        if low < fft_min:
            findings.append(('note', 'The motors go down to %.0f Hz, below IMU_GYRO_FFT_MIN = '
                             '%g Hz.' % (low, fft_min)))
        if log.motor_each.shape[0] > data.fft_peaks.shape[1]:
            findings.append(('note', 'The FFT tracks %i peaks per axis, the vehicle has %i '
                             'motors: when the motors run at different speeds not every motor '
                             'line gets a notch.' % (data.fft_peaks.shape[1],
                                                     log.motor_each.shape[0])))
    if config.fft and filter_rate:
        length = config.fft[2]
        findings.append(('note', 'Each onboard FFT covers %.2f s of data (%i samples at %.0f Hz) '
                         'and its notches are %.0f Hz wide: expect them to lag when the throttle '
                         'changes quickly.' % (length / filter_rate, length, filter_rate,
                                               np.clip(filter_rate / length, 8., 30.))))
    return findings
