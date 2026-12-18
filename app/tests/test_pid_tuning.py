#! /usr/bin/env python3
""" Test of plot_app/pid_tuning.py against a time-domain simulation of the
rate loop with a known vehicle: the identification has to find the vehicle,
and the suggested gains have to give the rise time they are for.

Run with pytest, or directly: python3 app/tests/test_pid_tuning.py
"""

import os
import sys

import numpy as np
from scipy import signal
from scipy.interpolate import interp1d

sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../plot_app'))
import pid_tuning # pylint: disable=wrong-import-position
from pid_tuning import Gains # pylint: disable=wrong-import-position

SIM_RATE = 2000. # [Hz]
GYRO_CUTOFF = 180. # IMU_GYRO_CUTOFF [Hz]
DGYRO_CUTOFF = 20. # IMU_DGYRO_CUTOFF [Hz]
# delay of the gyro low-pass, which the identification counts as part of the vehicle
FILTER_DELAY = np.sqrt(2.) / (2. * np.pi * GYRO_CUTOFF)

# name: (k, tm, tau, damping, gains that were flown)
VEHICLES = {
    'pitch of a 7 inch': (800., 0.015, 0.008, 0., Gains(0.045, 0.015, 0.0005)),
    'big and slow': (250., 0.040, 0.012, 1., Gains(0.08, 0.08, 0.001)),
    'yaw with damping': (250., 0.005, 0.008, 11., Gains(0.2, 0.2, 0.)),
}


class LowPass2:
    """ 2nd-order Butterworth low-pass, as PX4's LowPassFilter2p """
    def __init__(self, cutoff):
        (self.b0, self.b1, self.b2), (_, self.a1, self.a2) = signal.butter(2, cutoff, fs=SIM_RATE)
        self.z1 = self.z2 = 0.

    def apply(self, value):
        """ filter one sample """
        out = self.b0 * value + self.z1
        self.z1 = self.b1 * value - self.a1 * out + self.z2
        self.z2 = self.b2 * value - self.a2 * out
        return out


def simulate(vehicle, gains, setpoint, noise=0., disturbance=0.):
    """ rate loop with the PX4 rate controller
    :param vehicle: (k, tm, tau, damping)
    :param setpoint: rate setpoint [rad/s] at SIM_RATE
    :param noise: standard deviation of the gyro noise [rad/s]
    :param disturbance: scale of a slow random torque (wind)
    :return: filtered rate [rad/s], as it is logged
    """
    k, tm, tau, damping = vehicle
    dt = 1. / SIM_RATE
    rng = np.random.default_rng(0)
    gyro_noise = noise * rng.standard_normal(len(setpoint))
    torque_disturbance = disturbance * signal.lfilter(
        *signal.butter(1, 2., fs=SIM_RATE), rng.standard_normal(len(setpoint)))
    gyro_filter = LowPass2(GYRO_CUTOFF)
    dgyro_filter = LowPass2(DGYRO_CUTOFF)
    delayed_torque = [0.] * (int(round(tau * SIM_RATE)) + 1)
    rate = actuator = integral = previous_gyro = 0.
    logged = np.zeros(len(setpoint))
    for i, rate_sp in enumerate(setpoint):
        gyro = rate + gyro_noise[i]
        rate_filtered = gyro_filter.apply(gyro)
        acceleration = dgyro_filter.apply((gyro - previous_gyro) / dt)
        previous_gyro = gyro
        error = rate_sp - rate_filtered
        torque = gains.kp * error + integral - gains.kd * acceleration + gains.kff * rate_sp
        integral += gains.ki * error * dt
        delayed_torque.append(min(max(torque, -1.), 1.))
        actuator += (delayed_torque.pop(0) + torque_disturbance[i] - actuator) * dt / tm
        rate += (k * actuator - damping * rate) * dt
        logged[i] = rate_filtered
    return logged


def simulate_log(vehicle, gains, duration=40.):
    """ a flight with random setpoint steps, logged like a real one: the rate
    with 285 Hz, the setpoint with 200 Hz
    :return: (time, setpoint, rate) at the times of the rate
    """
    rng = np.random.default_rng(1)
    setpoint = np.zeros(int(duration * SIM_RATE))
    start = 0
    while start < len(setpoint):
        length = int(rng.uniform(0.3, 1.5) * SIM_RATE)
        setpoint[start:start + length] = rng.uniform(-1.5, 1.5)
        start += length
    # sticks and attitude controller do not make perfect steps
    setpoint = signal.lfilter(*signal.butter(1, 12., fs=SIM_RATE), setpoint)
    rate = simulate(vehicle, gains, setpoint, noise=0.01, disturbance=0.1)

    sim_time = np.arange(len(setpoint)) / SIM_RATE
    time = np.arange(0., duration - 0.1, 1. / 285.)
    setpoint_time = np.arange(0., duration - 0.1, 1. / 200.)
    logged_setpoint = interp1d(setpoint_time, interp1d(sim_time, setpoint)(setpoint_time),
                               fill_value='extrapolate')(time)
    return time, logged_setpoint, interp1d(sim_time, rate)(time)


def step_rise_time_and_overshoot(vehicle, gains):
    """ rise time [s] (10% to 90%) and overshoot of a simulated step """
    response = simulate(vehicle, gains, np.ones(int(3. * SIM_RATE)))
    time = np.arange(len(response)) / SIM_RATE
    rise_time = time[np.argmax(response >= 0.9)] - time[np.argmax(response >= 0.1)]
    return rise_time, max(np.max(response) - 1., 0.)


def check_vehicle(name):
    """ identify one of the VEHICLES and check the gains suggested for it """
    k, tm, tau, damping, flown = VEHICLES[name]
    vehicle = (k, tm, tau, damping)
    time, setpoint, rate = simulate_log(vehicle, flown)
    loop = pid_tuning.identify(time, setpoint, rate, flown, GYRO_CUTOFF, DGYRO_CUTOFF)['loop']
    print('{:}: identified k={:.0f} (true {:.0f}), tm+tau={:.1f} ms ({:.1f}), damping={:.1f} ({:.1f})'
          .format(name, loop.k, k, (loop.tm + loop.tau) * 1e3, (tm + tau + FILTER_DELAY) * 1e3,
                  loop.damping, damping))
    assert abs(loop.k / k - 1.) < 0.1
    assert abs(loop.tm + loop.tau - (tm + tau + FILTER_DELAY)) < 0.003
    assert abs(loop.damping - damping) < 2.

    rise_times = np.array([1.6, 3.]) * (loop.tm + loop.tau)
    for rise_time, suggestion in zip(rise_times, pid_tuning.suggest_gains(loop, rise_times)):
        assert suggestion is not None and suggestion['stable']
        assert suggestion['rating'] <= 1 # robust or moderate
        simulated_rise_time, simulated_overshoot = \
            step_rise_time_and_overshoot(vehicle, suggestion['gains'])
        print('   rise time {:.1f} ms: simulated {:.1f} ms, overshoot {:.1f}% (predicted {:.1f}%)'
              .format(rise_time * 1e3, simulated_rise_time * 1e3, simulated_overshoot * 100.,
                      suggestion['overshoot'] * 100.))
        assert abs(simulated_rise_time / rise_time - 1.) < 0.1
        assert abs(simulated_overshoot - suggestion['overshoot']) < 0.03


def test_pitch():
    """ vehicle without damping """
    check_vehicle('pitch of a 7 inch')


def test_big_and_slow():
    """ slow actuators and a long dead time """
    check_vehicle('big and slow')


def test_yaw_with_damping():
    """ the integral has to make up for the damping """
    check_vehicle('yaw with damping')


def test_no_setpoint_activity():
    """ no suggestions from a rate that does not follow the setpoint """
    rng = np.random.default_rng(2)
    time = np.arange(0., 40., 1. / 285.)
    try:
        pid_tuning.identify(time, rng.standard_normal(len(time)), rng.standard_normal(len(time)),
                            Gains(0.1, 0.1, 0.001))
    except pid_tuning.IdentificationError as error:
        print('rejected, as it should be:', error)
    else:
        assert False, 'identified a vehicle from noise'


def test_model_matches_simulation():
    """ step response of the model = the simulated one """
    k, tm, tau, damping, gains = VEHICLES['big and slow']
    loop = pid_tuning.RateLoop(k, tm, tau + FILTER_DELAY, GYRO_CUTOFF, DGYRO_CUTOFF, damping)
    analysis = loop.analyze(gains)
    simulated = simulate((k, tm, tau, damping), gains, np.ones(int(SIM_RATE)))
    model = np.interp(np.arange(len(simulated)) / SIM_RATE, pid_tuning.STEP_TIME, analysis['step'])
    print('largest difference of the step responses: {:.3f}'.format(np.max(np.abs(model - simulated))))
    assert analysis['stable']
    assert np.max(np.abs(model - simulated)) < 0.03


def test_shared_gains():
    """ one set of gains for a vehicle without and with payload """
    empty = pid_tuning.RateLoop(700., 0.013, 0.018, GYRO_CUTOFF, DGYRO_CUTOFF)
    loaded = pid_tuning.RateLoop(280., 0.017, 0.014, GYRO_CUTOFF, DGYRO_CUTOFF)
    flown = Gains(0.026, 0.03, 0.0002)
    # the empty vehicle reacts more to the same torque: it limits the gains
    assert pid_tuning.limiting_loop([empty, loaded], flown) == 0
    assert pid_tuning.limiting_loop([loaded, empty], flown) == 1
    rise_times = np.array([0.05, 0.08])
    alone = pid_tuning.suggest_gains(empty, rise_times)
    shared = pid_tuning.suggest_shared_gains([loaded, empty], rise_times, 1)
    for single, (on_loaded, on_empty) in zip(alone, shared):
        assert on_empty['gains'] == single['gains'] == on_loaded['gains']
        print('rise time {:.0f} ms empty, {:.0f} ms with payload; gain margin {:.1f} and {:.1f} dB'
              .format(on_empty['rise_time'] * 1e3, on_loaded['rise_time'] * 1e3,
                      on_empty['gain_margin'], on_loaded['gain_margin']))
        assert on_empty['stable'] and on_loaded['stable']
        # the loop of the heavier vehicle is slower in every measure
        assert 0.5 < on_loaded['crossover'] < on_empty['crossover'] < on_empty['bandwidth'] < 20.
        assert on_loaded['bandwidth'] < on_empty['bandwidth']
        # the same gains on the heavier vehicle: slower, with more gain margin
        assert on_loaded['rise_time'] > 1.5 * on_empty['rise_time']
        assert on_loaded['gain_margin'] > on_empty['gain_margin'] + 5.


def test_pi_controller():
    """ gains without D term: the rise time is reached, with less margin than with D """
    k, tm, tau, damping, _ = VEHICLES['pitch of a 7 inch']
    loop = pid_tuning.RateLoop(k, tm, tau + FILTER_DELAY, GYRO_CUTOFF, DGYRO_CUTOFF, damping)
    rise_times = np.array([0.045, 0.07])
    with_d = pid_tuning.suggest_gains(loop, rise_times)
    without_d = pid_tuning.suggest_gains(loop, rise_times, derivative=False)
    for rise_time, pid, pi_only in zip(rise_times, with_d, without_d):
        assert pi_only['gains'].kd == 0. and pi_only['stable']
        assert abs(pi_only['rise_time'] - rise_time) < 0.03 * rise_time
        measured, _ = step_rise_time_and_overshoot((k, tm, tau, damping), pi_only['gains'])
        print('PI, rise time {:.0f} ms: simulated {:.1f} ms, phase margin {:.0f} deg '
              '(with D: {:.0f} deg)'.format(rise_time * 1e3, measured * 1e3,
                                            pi_only['phase_margin'], pid['phase_margin']))
        assert abs(measured - rise_time) < 0.1 * rise_time
        assert pi_only['phase_margin'] <= pid['phase_margin'] + 1.


if __name__ == '__main__':
    test_model_matches_simulation()
    test_pi_controller()
    test_shared_gains()
    test_pitch()
    test_big_and_slow()
    test_yaw_with_damping()
    test_no_setpoint_activity()
    print('all passed')
