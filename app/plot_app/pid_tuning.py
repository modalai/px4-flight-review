""" System identification and gain suggestions for the multicopter rate controller.

The vehicle is identified from the logged rate setpoint and angular rate (the
signals that the step response plots of pid_analysis use) and the gains that
were flown: a model of the vehicle is fitted such that, in closed loop with
these gains, it reproduces the measured frequency response from the setpoint
to the rate. With the model, gains for another rise time and the step response
they should give can be computed.

The model is not fitted to the step response of pid_analysis.Trace, because
that one does not settle at the right level: it is deconvolved from windows of
1 s, which is too short for the low frequencies of the step-like setpoints.
The fit uses 1 to 40 Hz, where the dynamics of the vehicle show.

Model of one axis, from the normalized torque setpoint to the angular rate
[rad/s] as it is logged (so it includes the gyro low-pass filter):

    plant(s) = k * exp(-tau*s) / ((s + damping) * (tm*s + 1))

k: angular acceleration per unit torque setpoint [rad/s^2], tm: time constant
of the actuators [s], tau: dead time [s], damping: aerodynamic damping of the
rotation [1/s] (0: the torque only works against the inertia).

Rate controller (PX4 RateControl, gains already multiplied with MC_*RATE_K):

    torque = kp*(sp - rate) + ki/s*(sp - rate) - kd*s*rate + kff*sp

The derivative uses its own low-pass filter (IMU_DGYRO_CUTOFF) instead of the
gyro one (IMU_GYRO_CUTOFF).

Everything is evaluated in the frequency domain, where the dead time is exact.
"""

# the short names are the symbols of the formulas above
# pylint: disable=invalid-name

from collections import namedtuple

import numpy as np
from scipy import signal
from scipy.optimize import least_squares

# time grid for the step responses of the model
STEP_DT = 0.001
STEP_N = 2048
_STEP_W = 2. * np.pi * np.fft.rfftfreq(STEP_N, STEP_DT)
STEP_TIME = np.arange(STEP_N) * STEP_DT

# frequencies for the stability margins [rad/s]
_MARGIN_W = 2. * np.pi * np.logspace(-1.5, np.log10(400.), 4000)

# suggested gains: integral time (kp/ki) as a multiple of the rise time. The
# loop has two integrators (vehicle and controller), so a step always
# overshoots a little: about 4% with this factor.
# With damping, the vehicle alone does not reach the setpoint: the integral
# has to do the rest, and does it in time if its time is 1/damping at most
INTEGRAL_TIME_FACTOR = 15.

# rating of suggested gains: (name, max. peak sensitivity, min. delay margin [s])
RATINGS = [('robust', 1.6, 0.020), ('moderate', 2.0, 0.010), ('aggressive', 2.5, 0.005)]


def _lowpass2(w, cutoff_hz):
    """ frequency response of a 2nd-order Butterworth low-pass (PX4 LowPassFilter2p) """
    if cutoff_hz <= 0:
        return np.ones_like(w, dtype=complex)
    s = 1j * w / (2. * np.pi * cutoff_hz)
    return 1. / (s * s + np.sqrt(2.) * s + 1.)


# rate controller gains, already multiplied with MC_*RATE_K
Gains = namedtuple('Gains', ['kp', 'ki', 'kd', 'kff'], defaults=[0.])


class RateLoop:
    """ model of one axis: vehicle and the filters of the controller """

    def __init__(self, k, tm, tau, gyro_cutoff=0., dgyro_cutoff=0., damping=0.):
        self.k = k
        self.tm = tm
        self.tau = tau
        self.damping = damping
        self.gyro_cutoff = gyro_cutoff
        self.dgyro_cutoff = dgyro_cutoff

    def responses(self, w, gains):
        """ frequency responses for the frequencies w [rad/s]. The gains may be
        arrays that broadcast against w.
        :return: (closed loop from setpoint to rate, open loop)
        """
        w = np.where(w == 0, 1e-9, w) # the limit, as the integrators are infinite at 0
        jw = 1j * w
        plant = self.k * np.exp(-jw * self.tau) / ((jw + self.damping) * (jw * self.tm + 1.))
        d_filter = _lowpass2(w, self.dgyro_cutoff) / _lowpass2(w, self.gyro_cutoff)
        feedback = gains.kp + gains.ki / jw + gains.kd * jw * d_filter
        from_setpoint = gains.kp + gains.ki / jw + gains.kff
        open_loop = plant * feedback
        return plant * from_setpoint / (1. + open_loop), open_loop

    def analyze(self, gains):
        """ step response and robustness of the closed loop. The gains may be
        arrays of shape (..., 1)
        :return: dict with
            stable: whether the closed loop is stable
            sensitivity: peak of |1/(1+L)|: 1 / distance of the open loop to
                         the critical point -1 (the smaller the more robust)
            step: step response at STEP_TIME (last axis), only meaningful if stable
            rise_time [s], overshoot [0..]: see step_metrics()
        """
        closed_loop, open_loop = self.responses(_STEP_W, gains)
        step = np.cumsum(np.fft.irfft(closed_loop, n=STEP_N, axis=-1), axis=-1)
        ret = 1. + open_loop[..., 1:]
        # Nyquist: the phase of 1+L starts between -180 and 0 deg at low
        # frequencies (L has up to 2 integrators and lags behind) and ends at
        # 0, where L vanishes. A stable loop gets there without a turn around
        # the origin
        phase = np.unwrap(np.angle(ret), axis=-1)
        stable = (phase[..., 0] < 0) & (np.abs(phase[..., -1]) < np.pi / 2)
        rise_time, overshoot = step_metrics(step, closed_loop[..., 0].real)
        return {'stable': stable, 'sensitivity': np.max(1. / np.abs(ret), axis=-1),
                'step': step, 'rise_time': rise_time, 'overshoot': overshoot}

    def margins(self, gains):
        """ stability margins of the loop (scalar gains)
        :return: dict with phase_margin [deg], gain_margin [dB],
                 delay_margin [s], crossover [Hz]: where the open loop gain
                 falls to 1, bandwidth [Hz]: where the closed loop from the
                 setpoint to the rate falls to -3 dB (NaN if it does not)
        """
        w = _MARGIN_W
        closed_loop, open_loop = self.responses(w, gains)
        mag = np.abs(open_loop)
        phase = np.unwrap(np.angle(open_loop))
        if phase[0] > 0:
            phase -= 2. * np.pi
        result = {'phase_margin': np.inf, 'gain_margin': np.inf,
                  'delay_margin': np.inf, 'crossover': np.nan, 'bandwidth': np.nan}
        below = np.nonzero(np.abs(closed_loop) < np.sqrt(0.5))[0]
        if len(below) > 0 and below[0] > 0:
            result['bandwidth'] = w[below[0]] / (2. * np.pi)
        for i in np.nonzero((mag[:-1] - 1.) * (mag[1:] - 1.) < 0)[0]:
            frac = (1. - mag[i]) / (mag[i + 1] - mag[i])
            w_c = w[i] + frac * (w[i + 1] - w[i])
            margin = np.pi + phase[i] + frac * (phase[i + 1] - phase[i])
            if np.rad2deg(margin) < result['phase_margin']:
                result['phase_margin'] = np.rad2deg(margin)
                result['crossover'] = w_c / (2. * np.pi)
            result['delay_margin'] = min(result['delay_margin'], margin / w_c)
        for i in np.nonzero((phase[:-1] + np.pi) * (phase[1:] + np.pi) < 0)[0]:
            frac = (-np.pi - phase[i]) / (phase[i + 1] - phase[i])
            mag_c = mag[i] + frac * (mag[i + 1] - mag[i])
            if mag_c < 1.: # how much the gain can be raised
                result['gain_margin'] = min(result['gain_margin'], -20. * np.log10(mag_c))
        return result


def step_metrics(step, final_value=1.):
    """ rise time (10% to 90% of the final value) [s] and overshoot [0..] of
    step responses at STEP_TIME (last axis). The rise time is NaN if 90% are
    not reached """
    def first_crossing(level):
        above = step >= level[..., None]
        idx = np.argmax(above, axis=-1)
        reached = np.any(above, axis=-1) & (idx > 0)
        idx = np.where(reached, idx, 1)
        y1 = np.take_along_axis(step, idx[..., None], axis=-1)[..., 0]
        y0 = np.take_along_axis(step, idx[..., None] - 1, axis=-1)[..., 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            crossing = (idx - 1 + (level - y0) / (y1 - y0)) * STEP_DT
        return np.where(reached, crossing, np.nan)

    final_value = np.asarray(final_value, dtype=float)
    rise_time = first_crossing(0.9 * final_value) - first_crossing(0.1 * final_value)
    overshoot = np.max(step[..., :STEP_N // 2], axis=-1) / final_value - 1.
    return rise_time, np.maximum(overshoot, 0.)


class IdentificationError(Exception):
    """ the vehicle model could not be identified """


def frequency_response(time, setpoint, rate, f_min=1., f_max=40.):
    """ measured frequency response from the setpoint to the rate, from
    averaged spectra (Welch) in bands of about 8% of the frequency

    :param time: equally spaced sample times [s]
    :return: dict with arrays: f [Hz], response (complex), coherence [0..1],
             rel_std: standard deviation of the response relative to its magnitude
    """
    sample_rate = (len(time) - 1) / (time[-1] - time[0])
    segment_len = int(min(4. * sample_rate, len(time) // 4))
    if segment_len < 2. * sample_rate:
        raise IdentificationError('the log is too short')
    f_max = min(f_max, 0.4 * sample_rate)
    args = {'fs': sample_rate, 'nperseg': segment_len, 'noverlap': segment_len // 2,
            'window': 'hann', 'detrend': 'constant'}
    f, power_setpoint = signal.welch(setpoint, **args)
    _, power_rate = signal.welch(rate, **args)
    _, cross_power = signal.csd(setpoint, rate, **args)
    num_segments = (len(time) - segment_len // 2) // (segment_len - segment_len // 2)

    result = {'f': [], 'response': [], 'coherence': [], 'rel_std': []}
    start = np.searchsorted(f, f_min)
    while start < len(f) and f[start] <= f_max:
        end = min(max(start + 1, np.searchsorted(f, f[start] * 1.08)), len(f))
        band_setpoint = np.mean(power_setpoint[start:end])
        band_rate = np.mean(power_rate[start:end])
        band_cross = np.mean(cross_power[start:end])
        if band_setpoint <= 0 or band_rate <= 0:
            raise IdentificationError('no rate setpoints')
        coherence = min(np.abs(band_cross)**2 / (band_setpoint * band_rate), 0.999)
        # overlapping Hann segments are not independent: about 0.6 of them count
        averages = 0.6 * num_segments * (end - start)
        result['f'].append(np.mean(f[start:end]))
        result['response'].append(band_cross / band_setpoint)
        result['coherence'].append(coherence)
        result['rel_std'].append(np.sqrt((1. - coherence) / (coherence * 2. * averages)))
        start = end
    return {key: np.array(value) for key, value in result.items()}


def identify(time, setpoint, rate, gains, gyro_cutoff=0., dgyro_cutoff=0.):
    """ fit the model of the vehicle to the rate setpoint and the rate (both
    in the same unit, at the equally spaced times [s]), flown with the given gains

    :return: dict with
        loop: RateLoop
        std: standard deviations of the fitted parameters, dict with k, tm,
             tau, damping and delay (of tm + tau, which is known better than
             its parts)
        coherence: mean coherence between setpoint and rate up to 8 Hz, 0 to
                   1: how much of the rate is a response to the setpoint (and
                   not noise, wind, ...)
        measured: the frequency_response() that was fitted
    :raises IdentificationError: if there is no model, or none to rely on
    """
    if gains.kp <= 0:
        raise IdentificationError('the P gain is 0')
    if not (np.all(np.isfinite(setpoint)) and np.all(np.isfinite(rate))):
        raise IdentificationError('the data is invalid')
    measured = frequency_response(time, setpoint, rate)
    coherence = np.mean(measured['coherence'][measured['f'] <= 8.])
    if coherence < 0.6:
        raise IdentificationError(
            'the rate does not follow the setpoint closely enough (coherence {:.0f}%): '
            'there is too little setpoint activity on this axis'.format(coherence * 100))
    w = 2. * np.pi * measured['f']
    weights = 1. / np.maximum(measured['rel_std'], 0.02)

    def model(k, tm, tau, damping):
        return RateLoop(k, tm, tau, gyro_cutoff, dgyro_cutoff, damping)

    def errors(loop):
        """ weighted relative errors of the model, real and imaginary parts """
        error = (loop.responses(w, gains)[0] / measured['response'] - 1.) * weights
        return np.concatenate([error.real, error.imag], axis=-1)

    # coarse search for the starting points: the crossover k*kp, tm, tau and damping
    grid = np.array(np.meshgrid( # pylint: disable=too-many-function-args
        np.logspace(np.log10(2.), np.log10(300.), 14) / gains.kp,
        [0.003, 0.01, 0.02, 0.04, 0.08, 0.15],
        [0.002, 0.008, 0.016, 0.03, 0.06],
        [0., 5., 15.], indexing='ij')).reshape(4, -1, 1)
    loops = model(grid[0], grid[1], grid[2], grid[3])
    cost = np.sum(errors(loops)**2, axis=-1)
    cost[~loops.analyze(gains)['stable']] = np.inf

    def residuals(params):
        loop = model(np.exp(params[0]), *params[1:])
        # the vehicle flew with these gains: keep away from models that are
        # unstable or close to it
        analysis = loop.analyze(gains)
        penalty = max(analysis['sensitivity'] - 4., 0.) if analysis['stable'] else 10.
        return np.append(errors(loop), penalty * np.sqrt(len(w)))

    best = None
    for start in np.argsort(cost)[:5]:
        if not np.isfinite(cost[start]):
            break
        fit = least_squares(residuals, [np.log(grid[0, start, 0]), *grid[1:, start, 0]],
                            bounds=([-np.inf, 1e-4, 0., 0.], [np.inf, 0.5, 0.2, 40.]),
                            x_scale=[1., 0.02, 0.02, 5.])
        if best is None or fit.cost < best.cost:
            best = fit
    if best is None:
        raise IdentificationError('no stable model fits the data')
    loop = model(np.exp(best.x[0]), *best.x[1:])
    if not loop.analyze(gains)['stable']:
        raise IdentificationError('no stable model fits the data')

    # the errors are in units of their standard deviation: a perfect model
    # leaves a variance of 1. More means that the model does not explain it all
    jacobian = best.jac[:-1]
    variance = max(2. * best.cost / max(len(best.fun) - 5, 1), 1.)
    covariance = variance * np.linalg.pinv(jacobian.T @ jacobian)
    std = np.sqrt(np.diag(covariance))
    std = {'k': loop.k * std[0], 'tm': std[1], 'tau': std[2], 'damping': std[3],
           'delay': np.sqrt(max(covariance[1, 1] + covariance[2, 2] + 2. * covariance[1, 2], 0.))}

    # a vehicle that reacts within less than 3 ms does not exist: such a model
    # only fits something that it cannot describe
    delay = loop.tm + loop.tau
    if delay < 0.003 or std['k'] > 0.2 * loop.k or std['delay'] > max(0.003, 0.3 * delay):
        raise IdentificationError('the model does not describe the measured response well enough')
    return {'loop': loop, 'std': std, 'coherence': coherence, 'measured': measured}


def describe(loop, gains):
    """ what the model predicts for the given gains (scalars)
    :return: dict with the gains, stable, sensitivity, rise_time, overshoot,
             the margins() and the rating: index into RATINGS (len(RATINGS):
             worse than all of them)
    """
    result = loop.analyze(gains)
    del result['step']
    result = {key: value.item() for key, value in result.items()}
    result.update(loop.margins(gains))
    result['gains'] = gains
    result['rating'] = len(RATINGS)
    if result['stable']:
        for index, (_, max_sensitivity, min_delay_margin) in reversed(list(enumerate(RATINGS))):
            if result['sensitivity'] <= max_sensitivity and \
                    result['delay_margin'] >= min_delay_margin:
                result['rating'] = index
    return result


def limiting_loop(loops, gains):
    """ index of the vehicle that limits the gains: the one that is left with
    the smallest gain margin when all fly the same gains (e.g. the vehicle
    without payload, which reacts more to the same torque) """
    margins = []
    for loop in loops:
        stable = loop.analyze(gains)['stable'].item()
        margins.append(loop.margins(gains)['gain_margin'] if stable else -np.inf)
    return int(np.argmin(margins))


def suggest_shared_gains(loops, rise_times, design, kff=0., derivative=True):
    """ one set of gains for several vehicles (e.g. with and without payload):
    the gains are the suggest_gains() for the rise times [s] of loops[design],
    and are evaluated on every vehicle

    :return: list with one entry for each rise time: None if no gains reach
             it, or a list with the describe() dict for each of the loops
    """
    result = []
    for suggestion in suggest_gains(loops[design], rise_times, kff, derivative):
        if suggestion is None:
            result.append(None)
            continue
        result.append([suggestion if index == design else describe(loop, suggestion['gains'])
                       for index, loop in enumerate(loops)])
    return result


def suggest_gains(loop, rise_times, kff=0., derivative=True):
    """ gains for each of the rise times [s] (10% to 90%).

    ki follows from the rise time and the damping (INTEGRAL_TIME_FACTOR), kp
    is solved for the rise time, and the derivative time kd/kp is the one with the best
    compromise between overshoot and robustness: too little of it overshoots,
    too much brings the loop close to instability at high frequencies.

    :param derivative: False for a PI controller: kd is 0
    :return: list with a describe() dict for each rise time, None if no gains
             reach it
    """
    max_derivative_time = 1.5 * (loop.tm + loop.tau) + 0.005
    derivative_times = np.linspace(0., 1., 16)**1.5 * max_derivative_time
    if not derivative:
        derivative_times = np.zeros(1)

    def integral_time(rise_time):
        if loop.damping * INTEGRAL_TIME_FACTOR * rise_time > 1.:
            return 1. / loop.damping
        return INTEGRAL_TIME_FACTOR * rise_time

    def solve(rise_time, derivative_time):
        """ kp with this rise time for each derivative time, by bisection
        :return: (kp, analyze() of the gains, cost: inf where there is no solution)
        """
        derivative_time = np.atleast_1d(derivative_time)[:, None]

        def gains_for(kp):
            return Gains(kp, kp / integral_time(rise_time), kp * derivative_time, kff)

        # without dead time, lag and D term the rise time is 2.2 / (k * kp)
        start = 2.2 / (loop.k * rise_time)
        low = np.full(derivative_time.shape, start / 16.)
        high = np.full(derivative_time.shape, start * 16.)
        for _ in range(12):
            middle = np.sqrt(low * high)
            analysis = loop.analyze(gains_for(middle))
            # a rise time of NaN (90% not reached) compares as not too fast
            too_fast = (~analysis['stable'] | (analysis['rise_time'] < rise_time))[:, None]
            high = np.where(too_fast, middle, high)
            low = np.where(too_fast, low, middle)
        analysis = loop.analyze(gains_for(low))
        solved = analysis['stable'] & (np.abs(analysis['rise_time'] - rise_time) < 0.03 * rise_time)
        cost = analysis['overshoot'] + 0.15 * (analysis['sensitivity'] - 1.) + \
            0.2 * derivative_time[:, 0] / rise_time
        return low[:, 0], analysis, np.where(solved, cost, np.inf)

    suggestions = []
    for rise_time in rise_times:
        kp, _, cost = solve(rise_time, derivative_times)
        best = np.argmin(cost)
        if not np.isfinite(cost[best]):
            suggestions.append(None)
            continue
        derivative_time = derivative_times[best]
        kp = kp[best]
        if 0 < best < len(cost) - 1 and np.all(np.isfinite(cost[best - 1:best + 2])):
            # refine with the minimum of the parabola through the 3 points
            # around the best one, so the result changes smoothly with the rise time
            curvature, slope, _ = np.polyfit(derivative_times[best - 1:best + 2],
                                             cost[best - 1:best + 2], 2)
            if curvature > 0:
                refined = np.clip(-slope / (2. * curvature), derivative_times[best - 1],
                                  derivative_times[best + 1])
                refined_kp, _, refined_cost = solve(rise_time, refined)
                if refined_cost[0] <= cost[best]:
                    derivative_time, kp = refined, refined_kp[0]
        suggestions.append(describe(loop, Gains(
            kp, kp / integral_time(rise_time), kp * derivative_time, kff)))
    return suggestions
