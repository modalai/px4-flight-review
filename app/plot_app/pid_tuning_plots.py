""" Gain suggestions on the PID analysis page: a slider for the rise time of
each rate controller axis, the gains that should give it, and the step response
the model predicts, drawn into the step response plot """

import html

import numpy as np

from bokeh.layouts import column
from bokeh.models import ColumnDataSource, CustomJS
from bokeh.models.widgets import Div, Slider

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
that the model predicts with them. The prediction is drawn into the step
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


def _result_html(param_prefix, gain_scale, logged, suggested):
    """ tables with the logged and the suggested parameters and what the
    model predicts for them (dicts of pid_tuning.describe()) """
    rows = []
    notes = []
    for name, attribute in (('P', 'kp'), ('I', 'ki'), ('D', 'kd')):
        logged_value = getattr(logged['gains'], attribute) / gain_scale
        suggested_value = getattr(suggested['gains'], attribute) / gain_scale
        rows.append('<tr><td>{0}{1}</td><td class="value">{2}</td>'
                    '<td class="value suggested">{3}</td></tr>'.format(
                        param_prefix, name, _format_value(logged_value),
                        _format_value(suggested_value)))
        if logged_value > 0 and not 1 / 3 < suggested_value / logged_value < 3:
            notes.append(param_prefix + name)
    text = ('<table><tr><th>Parameter</th><th class="value">Logged</th>'
            '<th class="value">Suggested</th></tr>' + ''.join(rows) + '</table>')
    if notes:
        text += ('<div class="warning">{:} would change by more than a factor of 3: '
                 'get there in several steps.</div>'.format(' and '.join(notes)))

    def row(title, fmt, key, scale=1.):
        values = []
        for result in (logged, suggested):
            value = result[key] * scale
            values.append(fmt(value) if np.isfinite(value) else '&ndash;')
        return '<tr><td>{:}</td><td class="value">{:}</td><td class="value">{:}</td></tr>'.format(
            title, *values)

    text += ('<table><tr><th>Model prediction</th><th class="value">Logged gains</th>'
             '<th class="value">Suggested gains</th></tr>' +
             row('Rise time (10% to 90%)', '{:.0f} ms'.format, 'rise_time', 1000.) +
             row('Overshoot', '{:.0f} %'.format, 'overshoot', 100.) +
             row('Phase margin', '{:.0f}&deg;'.format, 'phase_margin') +
             row('Gain margin', _format_db, 'gain_margin') +
             row('Delay margin', '{:.0f} ms'.format, 'delay_margin', 1000.) +
             '<tr><td>Robustness</td><td class="value">{:}</td><td class="value">{:}</td></tr>'
             .format(_rating_html(logged), _rating_html(suggested)) +
             '</table>')
    return text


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


def get_rate_tuning(ulog, axis, trace, step_plot):
    """ identify the vehicle for one axis of the rate controller and create the
    widgets with the gain suggestions

    :param axis: 'roll', 'pitch' or 'yaw'
    :param trace: pid_analysis.Trace of the rate of this axis
    :param step_plot: bokeh plot with the step response of the trace: the
                      responses of the model are added to it
    :return: bokeh layout, or None if the log has no multicopter rate controller
    """
    params = ulog.initial_parameters
    param_prefix = 'MC_' + axis.upper() + 'RATE_'
    if not all(param_prefix + name in params for name in ('P', 'I', 'D')):
        return None
    gain_scale = params.get(param_prefix + 'K', 1.)
    if gain_scale <= 0:
        gain_scale = 1.
    kff = params.get(param_prefix + 'FF', 0.)
    logged_gains = Gains(gain_scale * params[param_prefix + 'P'],
                         gain_scale * params[param_prefix + 'I'],
                         gain_scale * params[param_prefix + 'D'], kff)

    width = int(plot_width * 0.9)
    title = '<h4>{:} rate: gain suggestions</h4>'.format(axis.capitalize())

    def message(text):
        return column(Div(text=title + '<div class="warning">' + html.escape(text) + '</div>',
                          width=width, stylesheets=[STYLESHEET]), width=width)

    try:
        # the model needs the response up to some 20 Hz
        for topic in ('vehicle_rates_setpoint', None):
            timestamps = trace.time * 1e6 if topic is None else \
                ulog.get_dataset(topic).data['timestamp']
            if len(timestamps) < 2 or \
                    (len(timestamps) - 1) / (timestamps[-1] - timestamps[0]) * 1e6 < 100:
                raise IdentificationError(
                    'the rate or the rate setpoint is logged with less than 100 Hz '
                    '(use the high rate logging profile, SDLOG_PROFILE)')
        identification = pid_tuning.identify(
            trace.time, trace.input, trace.gyro, logged_gains,
            params.get('IMU_GYRO_CUTOFF', 0.), params.get('IMU_DGYRO_CUTOFF', 0.))
    except IdentificationError as error:
        return message('No suggestions for this axis: {:}.'.format(error))
    loop = identification['loop']
    std = identification['std']
    logged = pid_tuning.describe(loop, logged_gains)

    rise_times, step = _slider_rise_times(loop, logged)
    suggestions = pid_tuning.suggest_gains(loop, rise_times / 1000., kff)
    # the slider starts at the fastest rise time that the model can do with some margin
    usable = [suggestion is not None and suggestion['rating'] < len(RATINGS)
              for suggestion in suggestions]
    if not any(usable):
        return message('No suggestions for this axis: no gains with enough stability margin found.')
    first = usable.index(True)
    rise_times = rise_times[first:]
    suggestions = suggestions[first:]
    usable = usable[first:]

    # start with the rise time of the logged gains, or the fastest robust one
    if rise_times[0] <= logged['rise_time'] * 1000. <= rise_times[-1]:
        initial = int(np.argmin(np.abs(rise_times - logged['rise_time'] * 1000.)))
    else:
        robust = [index for index, suggestion in enumerate(suggestions)
                  if usable[index] and suggestion['rating'] == 0]
        initial = robust[0] if robust else len(suggestions) - 1
    initial = min(np.nonzero(usable)[0], key=lambda index: abs(index - initial))

    # step responses, every 2 ms
    num_samples = int(trace.resplen / pid_tuning.STEP_DT)
    time = pid_tuning.STEP_TIME[:num_samples:2]
    curves = []
    texts = []
    for index, suggestion in enumerate(suggestions):
        if not usable[index]:
            curves.append([float('nan')] * len(time))
            texts.append('<div class="warning">No gains with enough stability margin '
                         'for this rise time.</div>')
            continue
        response = loop.analyze(suggestion['gains'])['step'][:num_samples:2]
        curves.append(np.round(response, 4).tolist())
        texts.append(_result_html(param_prefix, gain_scale, logged, suggestion))

    step_plot.line(x=time, y=loop.analyze(logged_gains)['step'][:num_samples:2],
                   legend_label='Model, logged gains', line_width=2, line_dash='dashed',
                   line_color=colors8[3])
    source = ColumnDataSource(data={'x': time, 'y': curves[initial]})
    step_plot.line(x='x', y='y', source=source, legend_label='Model, suggested gains',
                   line_width=3, line_color=colors8[1])

    info = (title + '<div class="note">Vehicle model from this log: torque gain '
            '{:.0f} &plusmn; {:.0f} rad/s&sup2;, actuator time constant {:.0f} ms + dead time '
            '{:.0f} ms = {:.0f} &plusmn; {:.0f} ms, damping {:.1f} &plusmn; {:.1f} /s. '
            'Coherence of setpoint and rate: {:.0f} %.</div>'.format(
                loop.k, std['k'], loop.tm * 1000., loop.tau * 1000.,
                (loop.tm + loop.tau) * 1000., std['delay'] * 1000., loop.damping, std['damping'],
                identification['coherence'] * 100.))
    if gain_scale != 1.:
        info += ('<div class="note">The suggested values are for {0}K = {1}, as logged.</div>'
                 .format(param_prefix, _format_value(gain_scale)))
    changed = sorted({name for _, name, _ in ulog.changed_parameters
                      if name.startswith(param_prefix)})
    if changed:
        info += ('<div class="warning">{:} changed during this flight. The model assumes the '
                 'initial values for the whole flight, so it may be off.</div>'
                 .format(', '.join(changed)))

    result = Div(text=texts[initial], width=width, stylesheets=[STYLESHEET])
    slider = Slider(start=int(rise_times[0]), end=int(rise_times[-1]),
                    value=int(rise_times[initial]), step=step,
                    title='{:} rate rise time [ms]'.format(axis.capitalize()),
                    width=int(plot_width * 0.6))
    slider.js_on_change('value', CustomJS(
        args={'source': source, 'curves': curves, 'texts': texts, 'result': result,
              'start': float(rise_times[0]), 'step': float(step)},
        code="""
            const index = Math.min(Math.max(Math.round((cb_obj.value - start) / step), 0),
                                   curves.length - 1);
            source.data = {x: source.data.x, y: curves[index]};
            result.text = texts[index];
        """))
    return column(Div(text=info, width=width, stylesheets=[STYLESHEET]), slider, result,
                  width=width)
