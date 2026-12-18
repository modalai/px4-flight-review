""" Gain suggestions on the PID analysis page: a slider for the rise time of
each rate controller axis, the gains that should give it, and the step response
the model predicts, drawn into the step response plot """

import html

import numpy as np

from bokeh.layouts import column
from bokeh.models import ColumnDataSource, CustomJS
from bokeh.models.widgets import Checkbox, Div, Slider

from config import plot_width, colors8
import pid_tuning
from pid_tuning import Gains, IdentificationError, RATINGS

# number of slider positions, about
SLIDER_STEPS = 40

RATING_COLORS = ['#009e73', '#b07800', '#d55e00', '#c00000']
RATING_NAMES = [rating[0] for rating in RATINGS] + ['low margin']

STYLESHEET = """
table { border-collapse: collapse; margin: 6px 0 10px 0; }
th, td { padding: 2px 14px 2px 0; text-align: left; font-size: 14px; }
th { font-weight: 600; border-bottom: 1px solid #bbb; }
td.value, th.value { text-align: right; font-variant-numeric: tabular-nums; }
td.suggested { font-weight: 600; }
.note { color: #555; font-size: 13px; max-width: 760px; }
.warning { color: #b05000; font-size: 13px; max-width: 760px; }
h4 { font-size: 16px; margin: 10px 0 4px 0; }
"""

INTRO_HTML = """
<p>
<b>Gain suggestions.</b> Below each rate step response, a model of the vehicle
is identified from the rate setpoint and the measured rate of this log
(torque gain, actuator time constant, dead time and damping). Choose a rise
time with the slider to get rate controller gains for it and the step response
that the model predicts with them. The box below the slider gives gains
without D term: it is ticked for yaw to begin with, where a D term is rarely worth its noise. The prediction is drawn into the step
response plot, next to the one for the logged gains. The model settles at 1.
The measured step response often settles above or below: it is computed from
windows of 1 s, which is short for the level, so compare the first 0.1 s.
</p>
<p>
These are suggestions from a simple model, not a guarantee: change gains in
steps, towards the suggested values, and check the vehicle and the motor
temperature after each flight (a higher D gain heats the motors). The model
describes one flight condition and knows nothing about noise, vibrations or
actuator limits. It needs deliberate setpoint changes on the axis: fly sharp
roll, pitch and yaw inputs in Stabilized or Acro mode.
</p>
<p>
To find gains for a vehicle that flies in two configurations, for example with
and without payload, enter a log of the other configuration in the field below. The
suggested gains are then evaluated for the vehicles of both logs, and only
gains that leave a stability margin on both are offered.
</p>
"""


def _format_value(value):
    """ a parameter value with 3 significant digits and without exponent """
    if value == 0:
        return '0'
    return np.format_float_positional(float('{:.3g}'.format(value)), trim='-')


def _format_db(value):
    return '&gt; 40 dB' if value > 40 else '{:.0f} dB'.format(value)


def _rating_html(result):
    """ rating of a pid_tuning.describe() dict """
    name = RATING_NAMES[result['rating']] if result['stable'] else 'unstable'
    return '<span style="color: {:}; font-weight: 600">{:}</span>'.format(
        RATING_COLORS[result['rating']], name)


def _result_html(param_prefix, gain_scales, logged, suggested):
    """ tables with the logged and the suggested parameters and what the
    model predicts for them
    :param gain_scales: MC_*RATE_K of each log (this log first)
    :param logged: list with the pid_tuning.describe() dict of the logged
                   gains of each log
    :param suggested: the same for the suggested gains (the same gains on the
                      vehicle of each log)
    """
    rows = []
    notes = []
    other_differs = len(logged) > 1 and not (
        np.allclose(logged[0]['gains'], logged[1]['gains']) and
        np.isclose(gain_scales[0], gain_scales[1]))
    # the suggested values are for MC_*RATE_K = 1: that row is shown if a log has another K
    with_scale = any(scale != 1. for scale in gain_scales)
    for name, attribute in (('P', 'kp'), ('I', 'ki'), ('D', 'kd')) + \
            ((('K', None),) if with_scale else ()):
        if attribute is None:
            values = list(gain_scales)
            suggested_value = 1.
        else:
            values = [getattr(result['gains'], attribute) / scale
                      for result, scale in zip(logged, gain_scales)]
            suggested_value = getattr(suggested[0]['gains'], attribute)
            # compare what the controller uses: the gain multiplied with K
            logged_value = getattr(logged[0]['gains'], attribute)
            # (no D term at all is a choice, not a step to take carefully)
            if logged_value > 0 and not 1 / 3 < suggested_value / logged_value < 3 and \
                    not (name == 'D' and suggested_value == 0):
                notes.append(param_prefix + name)
        cells = [_format_value(value) for value in (values if other_differs else values[:1])]
        rows.append('<tr><td>{:}{:}</td>{:}<td class="value suggested">{:}</td></tr>'.format(
            param_prefix, name, ''.join('<td class="value">' + cell + '</td>' for cell in cells),
            _format_value(suggested_value)))
    headers = ['Logged'] + (['Logged, other log'] if other_differs else [])
    if len(logged) > 1 and not other_differs:
        headers = ['Logged, both logs']
    text = ('<table><tr><th>Parameter</th>' +
            ''.join('<th class="value">' + header + '</th>' for header in headers) +
            '<th class="value">Suggested</th></tr>' + ''.join(rows) + '</table>')
    if notes:
        text += ('<div class="warning">{:} would change by more than a factor of 3{:}: '
                 'get there in several steps.</div>'.format(
                     ' and '.join(notes),
                     ' (with {:}K taken into account)'.format(param_prefix) if with_scale else ''))

    # columns: logged and suggested gains for each log
    results = [result for pair in zip(logged, suggested) for result in pair]
    if len(logged) > 1:
        headers = ['This log, logged gains', 'This log, suggested gains',
                   'Other log, its logged gains', 'Other log, suggested gains']
    else:
        headers = ['Logged gains', 'Suggested gains']

    def row(title, fmt, key, scale=1.):
        values = []
        for result in results:
            value = result[key] * scale
            values.append(fmt(value) if np.isfinite(value) else '&ndash;')
        return '<tr><td>{:}</td>{:}</tr>'.format(
            title, ''.join('<td class="value">' + value + '</td>' for value in values))

    text += ('<table><tr><th>Model prediction</th>' +
             ''.join('<th class="value">' + header + '</th>' for header in headers) + '</tr>' +
             row('Rise time (10% to 90%)', '{:.0f} ms'.format, 'rise_time', 1000.) +
             row('Overshoot', '{:.0f} %'.format, 'overshoot', 100.) +
             row('Crossover frequency (open loop gain 1)', '{:.1f} Hz'.format, 'crossover') +
             row('Bandwidth (closed loop at &minus;3 dB)', '{:.1f} Hz'.format, 'bandwidth') +
             row('Phase margin', '{:.0f}&deg;'.format, 'phase_margin') +
             row('Gain margin', _format_db, 'gain_margin') +
             row('Delay margin', '{:.0f} ms'.format, 'delay_margin', 1000.) +
             '<tr><td>Robustness</td>' +
             ''.join('<td class="value">' + _rating_html(result) + '</td>' for result in results) +
             '</tr></table>')
    return text


def _logged_gains(params, param_prefix):
    """ :return: (Gains of the rate controller as logged, MC_*RATE_K) """
    gain_scale = params.get(param_prefix + 'K', 1.)
    if gain_scale <= 0:
        gain_scale = 1.
    return Gains(gain_scale * params[param_prefix + 'P'], gain_scale * params[param_prefix + 'I'],
                 gain_scale * params[param_prefix + 'D'],
                 params.get(param_prefix + 'FF', 0.)), gain_scale


def _check_rate(timestamps):
    """ the model needs the response up to some 20 Hz
    :param timestamps: [us] """
    if len(timestamps) < 2 or \
            (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]) * 1e6 < 100:
        raise IdentificationError(
            'the rate or the rate setpoint is logged with less than 100 Hz '
            '(use the high rate logging profile, SDLOG_PROFILE)')


def _identify_other(ulog, axis, param_prefix):
    """ model of the vehicle of another log, for the same axis
    :return: (pid_tuning.identify() dict, Gains logged in that log)
    :raises IdentificationError: if that log gives no model
    """
    params = ulog.initial_parameters
    if not all(param_prefix + name in params for name in ('P', 'I', 'D')):
        raise IdentificationError('it has no multicopter rate controller')
    gains, _ = _logged_gains(params, param_prefix)
    try:
        rate = ulog.get_dataset('vehicle_angular_velocity').data
        setpoint = ulog.get_dataset('vehicle_rates_setpoint').data
    except (KeyError, IndexError, ValueError) as error:
        raise IdentificationError('the rate or the rate setpoint is not logged') from error
    _check_rate(rate['timestamp'])
    _check_rate(setpoint['timestamp'])
    start = max(rate['timestamp'][0], setpoint['timestamp'][0])
    end = min(rate['timestamp'][-1], setpoint['timestamp'][-1])
    step = (rate['timestamp'][-1] - rate['timestamp'][0]) / (len(rate['timestamp']) - 1)
    time = np.arange(start, end, step)
    identification = pid_tuning.identify(
        time / 1e6, np.interp(time, setpoint['timestamp'], setpoint[axis]),
        np.interp(time, rate['timestamp'],
                  rate['xyz[{:}]'.format(['roll', 'pitch', 'yaw'].index(axis))]),
        gains, params.get('IMU_GYRO_CUTOFF', 0.), params.get('IMU_DGYRO_CUTOFF', 0.))
    return identification, gains


def _model_html(name, identification):
    """ description of an identified vehicle """
    loop = identification['loop']
    std = identification['std']
    return ('Vehicle model from {:}: torque gain '
            '{:.0f} &plusmn; {:.0f} rad/s&sup2;, actuator time constant {:.0f} ms + dead time '
            '{:.0f} ms = {:.0f} &plusmn; {:.0f} ms, damping {:.1f} &plusmn; {:.1f} /s. '
            'Coherence of setpoint and rate: {:.0f} %.'.format(
                name, loop.k, std['k'], loop.tm * 1000., loop.tau * 1000.,
                (loop.tm + loop.tau) * 1000., std['delay'] * 1000., loop.damping, std['damping'],
                identification['coherence'] * 100.))


def _slider_rise_times(loop, logged):
    """ rise times [ms] for the slider: from faster than the vehicle can do
    (these get dropped later) to a slow, safe one """
    delay = loop.tm + loop.tau
    slowest = np.clip(1.5 * logged['rise_time'] if np.isfinite(logged['rise_time']) else 0.,
                      4. * delay, 10. * delay)
    fastest = 0.6 * delay
    step = max(1, int(np.ceil((slowest - fastest) * 1000. / SLIDER_STEPS)))
    return np.arange(int(np.ceil(fastest * 1000. / step)) * step,
                     int(slowest * 1000.) + step, step), step


def get_rate_tuning(ulog, axis, trace, step_plot, other_ulog=None):
    """ identify the vehicle for one axis of the rate controller and create the
    widgets with the gain suggestions

    :param axis: 'roll', 'pitch' or 'yaw'
    :param trace: pid_analysis.Trace of the rate of this axis
    :param step_plot: bokeh plot with the step response of the trace: the
                      responses of the model are added to it
    :param other_ulog: second log of the same vehicle in another configuration
                       (e.g. with payload): the suggested gains are then
                       evaluated for both
    :return: bokeh layout, or None if the log has no multicopter rate controller
    """
    # pylint: disable=too-many-branches, too-many-statements
    params = ulog.initial_parameters
    param_prefix = 'MC_' + axis.upper() + 'RATE_'
    if not all(param_prefix + name in params for name in ('P', 'I', 'D')):
        return None
    logged_gains, gain_scale = _logged_gains(params, param_prefix)
    kff = logged_gains.kff

    width = int(plot_width * 0.9)
    title = '<h4>{:} rate: gain suggestions</h4>'.format(axis.capitalize())

    def message(text):
        return column(Div(text=title + '<div class="warning">' + html.escape(text) + '</div>',
                          width=width, stylesheets=[STYLESHEET]), width=width)

    try:
        _check_rate(ulog.get_dataset('vehicle_rates_setpoint').data['timestamp'])
        _check_rate(trace.time * 1e6)
        identification = pid_tuning.identify(
            trace.time, trace.input, trace.gyro, logged_gains,
            params.get('IMU_GYRO_CUTOFF', 0.), params.get('IMU_DGYRO_CUTOFF', 0.))
    except IdentificationError as error:
        return message('No suggestions for this axis: {:}.'.format(error))
    loops = [identification['loop']]
    logged = [pid_tuning.describe(loops[0], logged_gains)]

    info = title + '<div class="note">' + _model_html('this log', identification) + '</div>'
    if other_ulog is not None:
        try:
            other, other_gains = _identify_other(other_ulog, axis, param_prefix)
            loops.append(other['loop'])
            logged.append(pid_tuning.describe(other['loop'], other_gains))
            info += '<div class="note">' + _model_html('the other log', other) + '</div>'
            other_params = other_ulog.initial_parameters
            differing = [name for name in ('IMU_GYRO_CUTOFF', 'IMU_DGYRO_CUTOFF')
                         if abs(params.get(name, 0.) - other_params.get(name, 0.)) > 1e-3]
            if differing:
                info += ('<div class="warning">{:} differ{:} between the logs. Each prediction '
                         'uses the value of its own log.</div>'.format(
                             ' and '.join(differing), 's' if len(differing) == 1 else ''))
        except IdentificationError as error:
            info += ('<div class="warning">The other log is not used for this axis: {:}.</div>'
                     .format(html.escape(str(error))))
    # the gains are made for the vehicle that limits them
    design = pid_tuning.limiting_loop(loops, logged_gains)
    if len(loops) > 1:
        info += ('<div class="note">The same gains are evaluated for both vehicles. They are '
                 'chosen for the vehicle of {:}, which has less gain margin with the same gains '
                 'and so limits them: the slider sets its rise time.</div>'.format(
                     ('this log', 'the other log')[design]))

    gain_scales = [gain_scale]
    if len(loops) > 1:
        gain_scales.append(_logged_gains(other_ulog.initial_parameters, param_prefix)[1])
    if any(scale != 1. for scale in gain_scales):
        info += ('<div class="warning">{0}K is {1}. It multiplies {0}P, {0}I and {0}D, and the '
                 'model takes that into account. The suggested values are for {0}K = 1: set it '
                 'to 1 together with them.</div>'.format(
                     param_prefix, ' and '.join(dict.fromkeys(
                         _format_value(scale) for scale in gain_scales if scale != 1.))))

    rise_times, step = _slider_rise_times(loops[design], logged[design])
    # suggestions with and without the D term: [PID, PI]
    modes = []
    for derivative in (True, False):
        suggestions = pid_tuning.suggest_shared_gains(loops, rise_times / 1000., design, kff,
                                                      derivative)
        usable = [suggestion is not None and
                  all(result['rating'] < len(RATINGS) for result in suggestion)
                  for suggestion in suggestions]
        modes.append({'suggestions': suggestions, 'usable': usable})
    if not any(any(mode['usable']) for mode in modes):
        return message('No suggestions for this axis: no gains with enough stability margin found.')
    # the slider starts at the fastest rise time that the model can do with some margin
    first = min(mode['usable'].index(True) for mode in modes if any(mode['usable']))
    rise_times = rise_times[first:]
    for mode in modes:
        mode['suggestions'] = mode['suggestions'][first:]
        mode['usable'] = mode['usable'][first:]

    # start with the rise time of the logged gains, or the fastest robust one
    # yaw starts without D term: its torque is weak, so the D term mostly turns
    # gyro noise into motor activity (MC_YAWRATE_D is 0 by default in PX4)
    preferred = 1 if axis == 'yaw' else 0
    start_mode = modes[preferred] if any(modes[preferred]['usable']) else modes[1 - preferred]
    logged_rise_time = logged[design]['rise_time'] * 1000.
    if rise_times[0] <= logged_rise_time <= rise_times[-1]:
        initial = int(np.argmin(np.abs(rise_times - logged_rise_time)))
    else:
        robust = [index for index, suggestion in enumerate(start_mode['suggestions'])
                  if start_mode['usable'][index] and
                  all(result['rating'] == 0 for result in suggestion)]
        initial = robust[0] if robust else len(rise_times) - 1
    initial = int(min(np.nonzero(start_mode['usable'])[0], key=lambda index: abs(index - initial)))

    # step responses, every 2 ms: for each mode one list of curves for each vehicle
    num_samples = int(trace.resplen / pid_tuning.STEP_DT)
    time = pid_tuning.STEP_TIME[:num_samples:2]
    columns = ['y', 'y_other'][:len(loops)]
    for mode, name in zip(modes, ('', ' without D term')):
        mode['curves'] = {column_name: [] for column_name in columns}
        mode['texts'] = []
        for index, suggestion in enumerate(mode['suggestions']):
            if not mode['usable'][index]:
                for column_name in columns:
                    mode['curves'][column_name].append([float('nan')] * len(time))
                mode['texts'].append(
                    '<div class="warning">No gains{:} with enough stability margin for this '
                    'rise time{:}.</div>'.format(
                        name, ' on both vehicles' if len(loops) > 1 else ''))
                continue
            for loop, column_name in zip(loops, columns):
                response = loop.analyze(suggestion[0]['gains'])['step'][:num_samples:2]
                mode['curves'][column_name].append(np.round(response, 4).tolist())
            mode['texts'].append(_result_html(param_prefix, gain_scales, logged, suggestion))

    step_plot.line(x=time, y=loops[0].analyze(logged_gains)['step'][:num_samples:2],
                   legend_label='Model, logged gains', line_width=2, line_dash='dashed',
                   line_color=colors8[3])
    initial_mode = 0 if start_mode is modes[0] else 1
    source = ColumnDataSource(data=dict(
        {'x': time}, **{column_name: modes[initial_mode]['curves'][column_name][initial]
                        for column_name in columns}))
    step_plot.line(x='x', y='y', source=source, legend_label='Model, suggested gains',
                   line_width=3, line_color=colors8[1])
    if len(loops) > 1:
        step_plot.line(x='x', y='y_other', source=source,
                       legend_label='Model, suggested gains, vehicle of the other log',
                       line_width=3, line_dash='dotdash', line_color=colors8[2])

    changed = sorted({name for _, name, _ in ulog.changed_parameters
                      if name.startswith(param_prefix)})
    if changed:
        info += ('<div class="warning">{:} changed during this flight. The model assumes the '
                 'initial values for the whole flight, so it may be off.</div>'
                 .format(', '.join(changed)))

    result = Div(text=modes[initial_mode]['texts'][initial], width=width,
                 stylesheets=[STYLESHEET])
    slider_title = '{:} rate rise time [ms]'.format(axis.capitalize())
    if len(loops) > 1:
        slider_title += ' of the vehicle of ' + ('this log', 'the other log')[design]
    slider = Slider(start=int(rise_times[0]), end=int(rise_times[-1]),
                    value=int(rise_times[initial]), step=step, title=slider_title,
                    width=int(plot_width * 0.6))
    checkbox = Checkbox(label='No D term: suggest gains for a PI controller ({:}D = 0)'
                        .format(param_prefix), active=initial_mode == 1)
    callback = CustomJS(
        args={'source': source, 'slider': slider, 'checkbox': checkbox, 'result': result,
              'curves': [mode['curves'] for mode in modes],
              'texts': [mode['texts'] for mode in modes],
              'start': float(rise_times[0]), 'step': float(step)},
        code="""
            const mode = checkbox.active ? 1 : 0;
            const index = Math.min(Math.max(Math.round((slider.value - start) / step), 0),
                                   texts[mode].length - 1);
            const data = {x: source.data.x};
            for (const name in curves[mode]) {
                data[name] = curves[mode][name][index];
            }
            source.data = data;
            result.text = texts[mode][index];
        """)
    slider.js_on_change('value', callback)
    checkbox.js_on_change('active', callback)
    return column(Div(text=info, width=width, stylesheets=[STYLESHEET]), slider, checkbox,
                  result, width=width)
