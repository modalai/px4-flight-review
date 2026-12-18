""" Page with the analysis of the gyro notch filters """
import html

import numpy as np

from bokeh.io import curdoc
from bokeh.layouts import column, row
from bokeh.models import (
    Button, ColorBar, CustomJS, CustomJSTickFormatter, HoverTool,
    Label, LinearColorMapper, Range1d, Span, TabPanel, Tabs, TextInput)
from bokeh.models.widgets import Div
from bokeh.plotting import figure

from config import plot_width, plot_config, colors8
import notch_analysis
from notch_analysis import (
    AXES, Analysis, LogData, NotchAnalysisError, added_delay, check_setup,
    VERDICT_WORKING, VERDICT_PARTLY, VERDICT_FAILING, VERDICT_UNKNOWN)
from plotted_tables import get_heading_html

# pylint: disable=invalid-name, too-many-locals, too-many-arguments, too-many-statements
# pylint: disable=too-many-branches, unnecessary-lambda-assignment

STYLESHEET = """
table { border-collapse: collapse; margin: 6px 0 10px 0; }
th, td { padding: 3px 16px 3px 0; text-align: left; font-size: 14px; vertical-align: top; }
th { font-weight: 600; border-bottom: 1px solid #bbb; }
td.value, th.value { text-align: right; font-variant-numeric: tabular-nums; white-space: nowrap; }
tr.group td { border-top: 1px solid #ddd; }
.swatch { display: inline-block; width: 11px; height: 11px; margin-right: 6px;
          border-radius: 2px; }
.working { color: #1a7f37; font-weight: 600; }
.partly { color: #9a6700; font-weight: 600; }
.failing { color: #cf222e; font-weight: 600; }
.unknown { color: #666; }
.note { color: #555; font-size: 13px; max-width: 800px; }
.error, .warning { font-size: 14px; max-width: 800px; margin: 3px 0; }
.error b { color: #cf222e; }
.warning b { color: #9a6700; }
h4 { font-size: 17px; margin: 18px 0 4px 0; }
p { max-width: 800px; }
"""

INTRO_HTML = """
<p>
This page shows how much vibration is left in the angular velocity that the
rate controller gets (after the notch and low-pass filters), and how that
changes with the filter settings. It needs high-rate logging of
<code>vehicle_angular_velocity</code> (<code>SDLOG_PROFILE</code> high rate),
and ESC RPM feedback to relate the noise to the motor speed.
</p>
<p>
<b>To test a dynamic notch filter</b> (<code>IMU_GYRO_DNF_EN</code>), change the
parameter while hovering, for example 20 seconds with it off and 20 seconds
with it on. The flight time with each setting is then compared below, at equal
motor speeds. Two separate flights can be compared as well, with the field
below.
</p>
"""

VERDICT_TEXT = {VERDICT_WORKING: '&#10004; ', VERDICT_PARTLY: '&#9888; ',
                VERDICT_FAILING: '&#10008; ', VERDICT_UNKNOWN: '? '}

RAD2DEG_POWER = (180. / np.pi) ** 2

TIME_FORMATTER = '''
    var sec = Math.floor(tick / 1e6);
    var minutes = Math.floor(sec / 60);
    sec = sec % 60;
    var text = minutes + ":" + (sec < 10 ? "0" : "") + sec;
    if (x_range.end - x_range.start < 4e6) {
        var ms = Math.round(tick / 1000) % 1000;
        text = text + "." + ("00" + ms).slice(-3);
    }
    return text;
'''


def log_data_from_ulog(ulog, name=''):
    """ collect what the analysis needs from a log

    :return: notch_analysis.LogData
    """
    def dataset(topic):
        candidates = [d for d in ulog.data_list if d.name == topic and len(d.data['timestamp']) > 0]
        return min(candidates, key=lambda d: d.multi_id).data if candidates else None

    gyro = dataset('vehicle_angular_velocity')
    if gyro is None:
        raise NotchAnalysisError('The log has no angular velocity (vehicle_angular_velocity).')
    time_field = 'timestamp_sample' if 'timestamp_sample' in gyro else 'timestamp'
    data = {'gyro_time': gyro[time_field],
            'gyro': np.array([gyro['xyz[%i]' % axis] for axis in range(3)]),
            'params': ulog.initial_parameters,
            'param_changes': ulog.changed_parameters,
            'name': name}

    esc = dataset('esc_status')
    if esc is not None and 'esc[0].esc_rpm' in esc:
        count = 0
        while 'esc[%i].esc_rpm' % count in esc:
            count += 1
        speeds = np.abs(np.array([esc['esc[%i].esc_rpm' % i] for i in range(count)],
                                 dtype=float)) / 60.
        if np.any(speeds > 0.):
            data['esc_time'] = esc['timestamp']
            data['esc_hz'] = speeds

    status = dataset('vehicle_imu_status')
    if status is not None:
        for field in ('gyro_raw_rate_hz', 'gyro_rate_hz'):
            if field in status and np.nanmedian(status[field]) > 0.:
                data['filter_rate'] = float(np.nanmedian(status[field]))
                break

    landed = dataset('vehicle_land_detected')
    if landed is not None and 'landed' in landed:
        data['landed'] = (landed['timestamp'], landed['landed'])

    fft = dataset('sensor_gyro_fft')
    if fft is not None and 'peak_frequencies_x[0]' in fft:
        peaks = []
        for axis in 'xyz':
            count = 0
            while 'peak_frequencies_%s[%i]' % (axis, count) in fft:
                count += 1
            peaks.append([fft['peak_frequencies_%s[%i]' % (axis, i)] for i in range(count)])
        data['fft_time'] = fft['timestamp']
        data['fft_peaks'] = np.array(peaks, dtype=float)
    return LogData(**data)


def same_flight(first, second):
    """ True if two LogData hold the same recording """
    return first.gyro_time.shape == second.gyro_time.shape and \
        np.array_equal(first.gyro_time, second.gyro_time) and \
        np.array_equal(first.gyro, second.gyro)


def _db(power):
    with np.errstate(divide='ignore', invalid='ignore'):
        return 10. * np.log10(power)


def _figure(title, x_label, y_label, height=None, **kwargs):
    p = figure(title=title, x_axis_label=x_label, y_axis_label=y_label, width=plot_width,
               height=height or plot_config['plot_height']['normal'],
               tools='xpan,wheel_zoom,box_zoom,reset,save', active_scroll='wheel_zoom',
               **kwargs)
    p.xgrid.grid_line_color = None
    p.ygrid.grid_line_color = 'navy'
    p.ygrid.grid_line_alpha = 0.13
    p.toolbar.logo = None
    return p


def _finish_legend(p):
    if len(p.legend) > 0:
        p.legend.click_policy = 'hide'
        p.legend.location = 'top_right'
        p.legend.background_fill_alpha = 0.8


def _swatch(color):
    return '<span class="swatch" style="background:%s"></span>' % color


def _div(text, width=plot_width):
    return Div(text=text, width=width, stylesheets=[STYLESHEET])


class _Page:
    """ builds the parts of the page from an Analysis """
    def __init__(self, analysis):
        self.analysis = analysis
        self.colors = {entry.label: colors8[i % len(colors8)]
                       for i, entry in enumerate(analysis.configurations)}
        configurations = analysis.configurations
        plain = [entry for entry in configurations
                 if entry.config.esc_rpm is None and entry.config.fft is None]
        self.reference = (plain or configurations)[0]
        self.several_logs = len(analysis.logs) > 1
        cutoffs = {entry.config.cutoff for entry in configurations}
        self.with_cutoff = len(cutoffs) > 1

    def name(self, entry, markup=True):
        """ label of a configuration with its colour """
        text = entry.label
        if not markup:
            return text
        return '<span style="white-space: nowrap">' + _swatch(self.colors[entry.label]) + \
            '<b>' + text + '</b></span>'

    def describe(self, entry):
        """ filter settings of a configuration as text """
        return entry.config.describe(self.with_cutoff)

    def configuration_table(self):
        """ table of the filter configurations and the problems found in the setup """
        analysis = self.analysis
        text = '<h4>Filter configurations</h4><table><tr><th></th>'
        if self.several_logs:
            text += '<th>Log</th>'
        text += ('<th>Filters</th><th class="value">Flight time</th>'
                 '<th class="value">Motor speed</th>'
                 '<th class="value">Added delay at 30 Hz</th></tr>')
        problems = ''
        for entry in analysis.configurations:
            log = analysis.logs[entry.log]
            motor = delay = '&ndash;'
            if log.has_motor_speed:
                low, _, high = entry.motor_range
                motor = '%.0f&ndash;%.0f Hz' % (low, high)
                if log.data.filter_rate:
                    typical = np.nanmedian(log.motor_each[:, entry.windows], axis=1)
                    delay = '%.1f ms' % (1e3 * added_delay(entry.config, log.data.filter_rate,
                                                           typical))
            text += '<tr><td>%s</td>' % self.name(entry)
            if self.several_logs:
                text += '<td>%s</td>' % html.escape(log.data.name)
            text += '<td>%s</td><td class="value">%.0f s</td><td class="value">%s</td>' \
                '<td class="value">%s</td></tr>' % (
                    html.escape(self.describe(entry)), entry.duration, motor, delay)
            for severity, finding in check_setup(log, entry):
                problems += '<div class="%s"><b>%s %s:</b> %s</div>' % (
                    'note' if severity == 'note' else severity, entry.label,
                    severity, html.escape(finding))
        text += '</table>'

        notes = []
        spectra = analysis.logs[0].spectra
        if spectra.alias_rate < 0.98 * spectra.sample_rate:
            notes.append(
                'The angular velocity is published at %.0f Hz, but the logger only took a sample '
                'about every %.1f ms (%.0f Hz). Vibration above %.0f Hz therefore shows up '
                'folded down to a lower frequency, and a line that folds to below %.0f Hz is '
                'hidden by the motion of the vehicle. To see everything up to %.0f Hz, start '
                'the logger with a higher rate (<code>logger start -r 1000</code>).' % (
                    spectra.sample_rate, 1e3 / spectra.alias_rate, spectra.alias_rate,
                    spectra.nyquist, notch_analysis.LINE_MIN_FREQUENCY,
                    spectra.sample_rate / 2.))
        else:
            notes.append('Angular velocity logged at %.0f Hz, frequencies up to %.0f Hz are '
                         'visible.' % (spectra.sample_rate, spectra.nyquist))
            if spectra.fill < 0.98:
                notes.append('The log only has %.0f%% of the samples. The gaps raise the noise '
                             'floor of this analysis, so weak lines are hidden and large '
                             'reductions are understated.' % (100. * spectra.fill))
        if len(analysis.configurations) > 1:
            if analysis.matched:
                notes.append('The configurations are compared at the motor speeds they have in '
                             'common.')
            elif analysis.has_motor_speed:
                notes.append('The configurations have no motor speeds in common, so the '
                             'comparison is over all of each flight time. Different throttle '
                             'means different vibration: fly them the same way.')
        else:
            notes.append('There is only one filter configuration in this log, so there is no '
                         'before and after. Change the filter parameters in flight or compare '
                         'with another log.')
        if not analysis.has_motor_speed:
            notes.append('No ESC RPM feedback in the log: the noise cannot be related to the '
                         'motor speed.')
        text += problems + '<p class="note">' + ' '.join(notes) + '</p>'
        return _div(text)

    def _line_frequency(self, entry, harmonic):
        """ text with the frequency of a motor line, and where it is in the log """
        result = entry.harmonics[harmonic]
        low, _, high = result['true']
        text = '%.0f&ndash;%.0f Hz' % (low, high)
        spectra = self.analysis.logs[entry.log].spectra
        if high > spectra.nyquist and np.all(np.isfinite(result['seen'])):
            text += ', folded to %.0f&ndash;%.0f Hz' % (result['seen'][0], result['seen'][2])
        return text

    def harmonic_table(self):
        """ result for each multiple of the motor speed """
        analysis = self.analysis
        if not analysis.has_motor_speed:
            return None
        with_fft = any(analysis.logs[entry.log].data.fft_available
                       for entry in analysis.configurations)
        text = ('<h4>Motor lines</h4><p>Vibration at multiples of the motor speed (1&times; is '
                'one per revolution, 2&times; the blade pass frequency of a two-blade '
                'propeller), measured while the motor speeds are steady. "Above neighbours" is '
                'the power around the motor lines compared to the frequencies next to them: a '
                'positive value is a line that gets through, a negative one a dip cut by a '
                'notch.</p>')
        if not analysis.harmonics:
            text += '<p class="warning"><b>No motor line can be measured in this log.</b></p>'
        else:
            text += ('<table><tr><th>Motor speed</th><th></th><th>Notch set up</th>'
                     '<th class="value">Steady flight</th>'
                     '<th class="value">Above neighbours [dB]<br>roll / pitch / yaw</th>'
                     '<th class="value">Change of the line [dB]<br>roll / pitch / yaw</th>')
            if with_fft:
                text += '<th class="value">FFT peak on a line<br>roll / pitch / yaw</th>'
            text += '<th>Result</th></tr>'
        triple = lambda values, fmt: ' / '.join(
            fmt % value if np.isfinite(value) else '&ndash;' for value in values)
        for harmonic in analysis.harmonics:
            for number, entry in enumerate(analysis.configurations):
                verdict, explanation, reference = analysis.verdict(entry, harmonic)
                config = entry.config
                measurable = analysis.measurable(entry, harmonic)
                setup = []
                if analysis.notch_expected(entry, harmonic):
                    setup.append('ESC RPM')
                elif config.notches_harmonic(harmonic):
                    setup.append('ESC RPM, but off: above half the gyro rate')
                if config.fft is not None:
                    setup.append('FFT (if it finds a peak)')
                change = '&ndash;'
                if reference is None and entry is not self.reference and measurable and \
                        analysis.measurable(self.reference, harmonic):
                    reference = self.reference
                if reference is not None:
                    change = triple(-analysis.reduction(entry, reference, harmonic), '%+.0f') + \
                        ' vs ' + reference.label
                text += '<tr%s><td>%s</td><td>%s</td><td>%s</td><td class="value">%.0f s</td>' \
                    '<td class="value">%s</td><td class="value">%s</td>' % (
                        ' class="group"' if number == 0 else '',
                        '<b>%i&times;</b><br><span class="note">%s</span>' % (
                            harmonic, self._line_frequency(entry, harmonic))
                        if number == 0 else '', self.name(entry), ', '.join(setup) or 'no',
                        entry.harmonics[harmonic]['time'],
                        triple(analysis.line_level(entry, harmonic), '%+.0f')
                        if measurable else '&ndash;', change)
                if with_fft:
                    tracking = analysis.fft_tracking(entry, harmonic)
                    text += '<td class="value">%s</td>' % (
                        '&ndash;' if tracking is None else triple(100. * tracking, '%.0f%%'))
                text += '<td class="%s">%s%s</td></tr>' % (
                    verdict, VERDICT_TEXT.get(verdict, ''), html.escape(explanation))
        if analysis.harmonics:
            text += '</table>'
        hidden = []
        for harmonic in range(1, notch_analysis.MAX_HARMONICS + 1):
            if harmonic in analysis.harmonics:
                continue
            entry = self.reference
            seen = entry.harmonics[harmonic]['seen']
            reason = 'not enough steady flight (%.0f s)' % entry.harmonics[harmonic]['time']
            if np.all(np.isfinite(seen)) and \
                    seen[1] < notch_analysis.LINE_MIN_FREQUENCY:
                reason = 'hidden by the motion of the vehicle'
            hidden.append('<b>%i&times;</b> (%s): %s' % (
                harmonic, self._line_frequency(entry, harmonic), reason))
        if hidden:
            text += '<p class="note">Not measured: %s. A line needs at least %g s of flight ' \
                'with steady motor speeds, where it is not hidden and does not cross another ' \
                'line.</p>' % ('; '.join(hidden), notch_analysis.MIN_CONFIG_TIME)
        return _div(text)

    def band_table(self):
        """ noise in frequency bands """
        analysis = self.analysis
        reference = self.reference
        several = len(analysis.configurations) > 1
        text = ('<h4>Noise by frequency band</h4><table><tr><th>Band</th><th></th>'
                '<th class="value">Roll [deg/s RMS]</th><th class="value">Pitch [deg/s RMS]</th>'
                '<th class="value">Yaw [deg/s RMS]</th></tr>')
        for band, (low, high) in enumerate(analysis.bands):
            for number, entry in enumerate(analysis.configurations):
                text += '<tr%s><td>%s</td><td>%s</td>' % (
                    ' class="group"' if number == 0 else '',
                    '%.0f&ndash;%.0f Hz' % (low, high) if number == 0 else '', self.name(entry))
                for axis in range(3):
                    value = np.degrees(entry.band_rms[axis, band])
                    cell = '%.2f' % value
                    if several and entry is not reference and reference.band_rms[axis, band] > 0.:
                        cell += ' <span class="note">(%+.0f dB)</span>' % (
                            2. * _db(entry.band_rms[axis, band] / reference.band_rms[axis, band]))
                    text += '<td class="value">%s</td>' % cell
                text += '</tr>'
        text += '</table>'
        if several:
            text += '<p class="note">In brackets: change compared to %s.</p>' % reference.label
        return _div(text)

    def spectrum_tabs(self):
        """ noise over frequency for each configuration, and the difference to the reference """
        analysis = self.analysis
        frequency = analysis.frequency
        reference = self.reference
        several = len(analysis.configurations) > 1
        panels = []
        for axis, axis_name in enumerate(AXES):
            p = _figure('%s rate noise over frequency' % axis_name, 'Frequency [Hz]',
                        'Noise [dB (deg/s)²/Hz]',
                        x_range=Range1d(frequency[0], frequency[-1]))
            for entry in analysis.configurations:
                p.line(frequency, _db(entry.psd[axis] * RAD2DEG_POWER), line_width=2,
                       color=self.colors[entry.label],
                       legend_label='%s: %s' % (entry.label, self.describe(entry)))
            self._mark_motor_speed(p, reference)
            p.add_tools(HoverTool(tooltips=[('frequency', '$x{0.0} Hz'), ('noise', '$y{0.0} dB')],
                                  mode='vline', attachment='left'))
            _finish_legend(p)
            plots = [p]
            if several:
                d = _figure('%s rate noise compared to %s' % (axis_name, reference.label),
                            'Frequency [Hz]', 'Change [dB]', x_range=p.x_range,
                            height=plot_config['plot_height']['small'])
                d.add_layout(Span(location=0, dimension='width', line_color='black',
                                  line_width=1))
                for entry in analysis.configurations:
                    if entry is reference:
                        continue
                    d.line(frequency, _db(entry.psd[axis] / reference.psd[axis]), line_width=2,
                           color=self.colors[entry.label], legend_label=entry.label)
                d.add_tools(HoverTool(tooltips=[('frequency', '$x{0.0} Hz'),
                                                ('change', '$y{0.0} dB')],
                                      mode='vline', attachment='left'))
                _finish_legend(d)
                plots.append(d)
            panels.append(TabPanel(child=column(plots), title=axis_name))
        return Tabs(tabs=panels)

    def _mark_motor_speed(self, p, entry):
        """ vertical bands for the range of the motor lines """
        if entry.motor_range is None:
            return
        low, _, high = entry.motor_range
        spectra = self.analysis.logs[entry.log].spectra
        for harmonic in range(1, notch_analysis.MAX_HARMONICS + 1):
            seen = spectra.alias(harmonic * np.linspace(low, high, 50))
            folded = harmonic * high > spectra.nyquist
            if seen.min() > p.x_range.end:
                continue
            p.varea(x=[seen.min(), min(seen.max(), p.x_range.end)], y1=[-500, -500],
                    y2=[500, 500], fill_color='gray', fill_alpha=0.1, level='underlay')
            p.add_layout(Label(x=seen.min(), y=6 + 12 * (harmonic - 1), y_units='screen',
                               text_font_size='8pt', text_color='#555',
                               text='%i\u00d7 motor speed%s' % (
                                   harmonic, ' (folded)' if folded else '')))
        values = np.concatenate([r.data_source.data['y'] for r in p.renderers
                                 if 'y' in r.data_source.data])
        values = values[np.isfinite(values)]
        if len(values) > 0:
            p.y_range = Range1d(values.min() - 3., values.max() + 3.)

    def order_tabs(self):
        """ noise over multiples of the motor speed """
        analysis = self.analysis
        if analysis.orders is None:
            return None
        panels = []
        for axis, axis_name in enumerate(AXES):
            p = _figure('%s rate noise over multiples of the motor speed' % axis_name,
                        'Frequency / motor speed', 'Noise [dB (deg/s)²/Hz]',
                        x_range=Range1d(analysis.orders[0], analysis.orders[-1]))
            for harmonic in range(1, int(analysis.orders[-1]) + 1):
                p.add_layout(Span(location=harmonic, dimension='height', line_color='gray',
                                  line_dash='dashed', line_width=1))
            for entry in analysis.configurations:
                p.line(analysis.orders, _db(entry.orders[axis] * RAD2DEG_POWER), line_width=2,
                       color=self.colors[entry.label],
                       legend_label='%s: %s' % (entry.label, self.describe(entry)))
            p.add_tools(HoverTool(tooltips=[('multiple', '$x{0.00}'), ('noise', '$y{0.0} dB')],
                                  mode='vline', attachment='left'))
            _finish_legend(p)
            panels.append(TabPanel(child=p, title=axis_name))
        return Tabs(tabs=panels)

    def spectrogram_tabs(self, log):
        """ noise over time and frequency of one log, with the motor lines """
        spectra = log.spectra
        usable = log.used
        frequency = spectra.frequency[usable]
        step = max(1, int(np.ceil(len(spectra.time) / 2500.)))
        count = len(spectra.time) // step
        time = spectra.time[:count * step].reshape(count, step).mean(axis=1)
        hop = (spectra.time[1] - spectra.time[0]) * step
        title = 'rate noise over time' + (' (%s)' % log.data.name if self.several_logs else '')
        harmonic_colors = ['#ffffff', '#ff5050', '#ffb000', '#ff80ff']
        panels = []
        for axis, axis_name in enumerate(AXES):
            psd = spectra.psd[axis][:count * step][:, usable]
            with np.errstate(invalid='ignore'), np.testing.suppress_warnings() as suppress:
                suppress.filter(RuntimeWarning)
                image = _db(np.nanmean(psd.reshape(count, step, -1), axis=1).T * RAD2DEG_POWER)
            finite = image[np.isfinite(image)]
            if len(finite) == 0:
                continue
            mapper = LinearColorMapper(palette='Viridis256', nan_color='#dddddd',
                                       low=float(np.percentile(finite, 5)),
                                       high=float(np.percentile(finite, 99.8)))
            p = _figure('%s %s' % (axis_name, title), 'Time', 'Frequency [Hz]',
                        x_range=Range1d(time[0] - hop / 2., time[-1] + hop / 2.),
                        y_range=Range1d(frequency[0], frequency[-1]))
            p.xaxis[0].formatter = CustomJSTickFormatter(code=TIME_FORMATTER,
                                                         args={'x_range': p.x_range})
            p.image(image=[image.astype(np.float32)], x=time[0] - hop / 2., y=frequency[0],
                    dw=time[-1] - time[0] + hop, dh=frequency[-1] - frequency[0],
                    color_mapper=mapper)
            p.add_layout(ColorBar(color_mapper=mapper, width=8, title='dB (deg/s)²/Hz',
                                  title_text_font_size='8pt'), 'right')
            if log.has_motor_speed:
                motor = log.motor_mean[:count * step].reshape(count, step).mean(axis=1)
                for harmonic in range(1, notch_analysis.MAX_HARMONICS + 1):
                    line = spectra.alias(harmonic * motor)
                    folded = np.nanmax(harmonic * motor) > spectra.nyquist
                    if np.nanmin(line) > frequency[-1]:
                        continue
                    # do not connect across a fold
                    jump = np.abs(np.diff(line, prepend=line[0])) > 0.25 * frequency[-1]
                    line = np.where((line <= frequency[-1]) & ~jump, line, np.nan)
                    p.line(time, line, color=harmonic_colors[harmonic - 1], line_width=1,
                           line_alpha=0.9, line_dash='dotted',
                           legend_label='%i\u00d7 motor speed%s' % (
                               harmonic, ' (folded)' if folded else ''))
            data = log.data
            if data.fft_available:
                peaks = data.fft_peaks[axis]
                peak_time = np.tile(data.fft_time, peaks.shape[0])
                peak_frequency = spectra.alias(peaks.ravel())
                shown = (peaks.ravel() > 0.) & (peak_frequency <= frequency[-1])
                p.scatter(peak_time[shown], peak_frequency[shown], size=2, color='#00ffff',
                          legend_label='onboard FFT peaks')
            for entry in log.configurations:
                for start, end in entry.intervals:
                    p.add_layout(Span(location=start, dimension='height', line_color='white',
                                      line_width=1))
                    p.add_layout(Label(x=max(start, time[0]), y=frequency[-1], y_offset=-16,
                                       x_offset=4, text=entry.label, text_color='white',
                                       text_font_style='bold', text_font_size='11pt'))
                    p.add_layout(Span(location=end, dimension='height', line_color='white',
                                      line_width=1, line_dash='dashed'))
            _finish_legend(p)
            if len(p.legend) > 0:
                p.legend.background_fill_color = '#333333'
                p.legend.label_text_color = 'white'
                p.legend.location = 'bottom_right'
            panels.append(TabPanel(child=p, title=axis_name))
        return Tabs(tabs=panels) if panels else None


def compare_widget(log_id, compare_id, page='notch_analysis',
                   title='Compare with another log:'):
    """ input to choose a second log for the page (the plots= argument) """
    field = TextInput(value=compare_id or '', width=int(plot_width * 0.6),
                      placeholder='Link or ID of another log on this server',
                      title=title)
    button = Button(label='Compare', width=90, button_type='primary')
    clear = Button(label='Remove', width=90)
    code = """
        const match = field.value.match(
            /[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}/i);
        let url = '?plots=' + page + '&log=' + log_id;
        if (other && match && match[0] != log_id) {
            url += '&compare=' + match[0];
        } else if (other) {
            field.value = '';
            return;
        }
        window.location.href = url;
    """
    for widget, other in ((button, True), (clear, False)):
        widget.js_on_event('button_click', CustomJS(
            args={'field': field, 'log_id': log_id, 'other': other, 'page': page}, code=code))
    widgets = [field, column(Div(text='', height=10), button)]
    if compare_id:
        widgets.append(column(Div(text='', height=10), clear))
    return row(widgets)


def get_notch_analysis_plots(ulog, px4_ulog, db_data, link_to_main_plots, log_id='',
                             compare_ulog=None, compare_id=None, compare_error=None):
    """
    get all bokeh plots shown on the notch filter analysis page
    :param compare_ulog: second log to compare with, or None
    :return: list of bokeh plots
    """
    curdoc().template_variables['title_html'] = get_heading_html(
        ulog, px4_ulog, db_data, None, [('Open Main Plots', link_to_main_plots)],
        'Notch Filter Analysis') + INTRO_HTML

    plots = []
    if log_id:
        plots.append(compare_widget(log_id, compare_id))
    if compare_error:
        plots.append(_div('<div class="error"><b>Cannot compare:</b> %s</div>' %
                          html.escape(compare_error)))
    try:
        logs = [log_data_from_ulog(ulog, 'this log')]
        if compare_ulog is not None:
            try:
                logs.append(log_data_from_ulog(compare_ulog, 'other log'))
                if same_flight(logs[0], logs[1]):
                    raise NotchAnalysisError(
                        'it is the same flight as this log (the same file uploaded twice?). '
                        'Only this log is shown.')
                analysis = Analysis(logs)
            except NotchAnalysisError as error:
                plots.append(_div('<div class="error"><b>Cannot use the other log:</b> %s</div>'
                                  % html.escape(str(error))))
                analysis = Analysis(logs[:1])
        else:
            analysis = Analysis(logs)
    except NotchAnalysisError as error:
        plots.append(_div('<h4>No analysis</h4><p>%s</p>' % html.escape(str(error))))
        return plots

    page = _Page(analysis)
    plots.append(page.configuration_table())
    for part in [page.harmonic_table(),
                 _div('<h4>Noise over frequency</h4><p>Average spectrum of the angular velocity '
                      'for each configuration. Click a legend entry to hide a line.</p>'),
                 page.spectrum_tabs()]:
        if part is not None:
            plots.append(part)
    order_tabs = page.order_tabs()
    if order_tabs is None and analysis.has_motor_speed:
        plots.append(_div('<p class="note">No plot over multiples of the motor speed: the log '
                          'does not reach 1.5 times the motor speed.</p>'))
    if order_tabs is not None:
        plots.append(_div('<h4>Noise over multiples of the motor speed</h4><p>The same spectra, '
                          'with the frequency divided by the motor speed before averaging. '
                          'Motor lines stay at 1, 2, 3 even when the throttle changes, so they '
                          'stand out from resonances of the frame, which do not move.</p>'))
        plots.append(order_tabs)
    plots.append(page.band_table())
    plots.append(_div('<h4>Noise over time</h4><p>Vertical lines mark where a filter '
                      'configuration starts (solid) and ends (dashed).</p>'))
    for log in analysis.logs:
        tabs = page.spectrogram_tabs(log)
        if tabs is not None:
            plots.append(tabs)
    return plots
