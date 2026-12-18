# Flight Review

<!-- [![Build Status](https://travis-ci.org/PX4/flight_review.svg?branch=master)](https://travis-ci.org/PX4/flight_review) -->

## Quickstart Guide
```
# installation (requires Docker)
git clone --recursive https://github.com/modalai/px4-flight-review
cd px4-flight-review/app
docker build -t px4flightreview -f Dockerfile .

# start server
docker run -it --rm --network=host px4flightreview

#then open browser at `http://localhost:5006/`, and upload the log file for processing
```

### Desktop launcher (Linux)
`./install_local_app.sh` builds the image and adds a "Flight Review" app (GNOME app
grid or any freedesktop menu). Launching it starts the server on `localhost:5006` if
needed and opens it in the default browser; right-click it to stop the server.
Uploaded logs are kept in `~/.local/share/px4-flight-review/data`. Once built, it
works with no internet access. Rerun the script after pulling to rebuild; the next
launch restarts the server on the new image. `--uninstall` removes the launcher.

## Server deployment

On the server the app runs from `start_server.sh` as four containers in proxy mode:
`flight-review` on port 5006 and `flight-review-plot-2`/`-3` on 5008 and 5009 serve the
pages and plots (Caddy keeps each browser on one of them with a cookie, since a plot
page and its websocket must reach the same process), and `flight-review-upload` on
port 5007 (two processes) takes the upload POSTs. All sit behind Caddy, which serves
HTTPS with an automatic Let's Encrypt certificate. Install Caddy from the distribution
packages and copy `ops/Caddyfile` to `/etc/caddy/Caddyfile`.
To deploy a new version: `git pull`, `./build_docker.sh`, `./restart_server.sh`.

Logs live in the storage path (a bucket mount on the server). The DB lives on local
disk (`FLIGHT_REVIEW_DB`, `/var/lib/flight-review/logs.sqlite`): the first start copies
`logs.sqlite` from the storage path, and the main container copies it back there every
ten minutes when it changed (`store_db_backup.py`). New uploads are written to
`FLIGHT_REVIEW_STAGING` first; the upload is answered once the file is parsed and its
DB row is in, and a background thread then generates the extra DB entry and preview
image, sends the emails and copies the file to the storage path. On start the upload
container copies any staged file that has not reached the storage path yet.

## Project Description
This is a web application for flight log analysis. It allows users to upload
ULog flight logs, and analyze them through the browser.

It uses the [bokeh](http://bokeh.pydata.org) library for plotting and the
[Tornado Web Server](http://www.tornadoweb.org).

Flight Review is deployed at https://review.px4.io.

![Plot View](screenshots/plot_view.png)

## 3D View
![3D View](screenshots/3d_view.gif)


## Installation and Setup

### Requirements

- Python3 (3.6+ recommended)
- SQLite3
- [http://fftw.org/](http://fftw.org/)

#### Ubuntu

```bash
sudo apt-get install sqlite3 libfftw3-bin libfftw3-dev
```

**Note:** Under some Ubuntu and Debian environments you might have to
install ATLAS

```bash
sudo apt-get install libatlas3-base
```

#### macOS

macOS already provides SQLite3.
Use [Homebrew](https://brew.sh) to install fftw:

```bash
brew install fftw
```

### Installation

```bash
# After git clone, enter the directory
git clone --recursive https://github.com/PX4/flight_review.git
cd flight_review/app
pip install -r requirements.txt
# Note: preferably use a virtualenv

# Note: if you get an error about "ModuleNotFoundError: No module named 'libevents_parse'" update submodules
git submodule update --init --recursive
```

### Setup

Initialize the Database as following:

```bash
./app/setup_db.py
```

**Note:** `setup_db.py` can also be used to upgrade the database tables, for instance when new entries are added (it automatically detects that).

#### Settings

- By default the app will load `config_default.ini` configuration file
- You can override any setting from `config_default.ini` with a user config file
  `config_user.ini` (untracked)
- Any setting on `config_user.ini` has priority over
  `config_default.ini`

## Usage

For local usage, the server can be started directly with a log file name,
without having to upload it first:

```bash
cd app
./serve.py -f <file.ulg>
```

To start the whole web application:
```bash
cd app
./serve.py --show
```

### PID analysis and gain suggestions
The PID analysis page (link "Open PID Analysis" on a log) shows the step responses
of the rate and attitude controllers. For multicopters it also identifies a model
of each rate axis from the log (torque gain, actuator time constant, dead time,
damping) and suggests `MC_*RATE_P/I/D` for a rise time chosen with a slider, with
the step response and stability margins the model predicts. This needs a log with
the rate and its setpoint at 100 Hz or more (high rate logging profile) and
deliberate roll, pitch and yaw inputs. A second log of the same vehicle in another
configuration (e.g. with payload) can be entered on the page: the suggested gains
are then evaluated for the vehicles of both logs, and only gains with a stability
margin on both are offered. A checkbox gives gains without D term (PI controller);
it starts ticked for yaw.
If `MC_*RATE_K` is not 1 in a log, the page says so and suggests values for K = 1.
The math is in `plot_app/pid_tuning.py`,
and `tests/test_pid_tuning.py` checks it against a simulated vehicle:
```bash
python3 app/tests/test_pid_tuning.py
```

### Notch filter analysis

The plot page of a log links to *Open Notch Filter Analysis*. That page shows
the noise that is left in the angular velocity after the gyro filters, and
checks the dynamic notch filters (`IMU_GYRO_DNF_EN`, ESC RPM and FFT mode):

- To test a notch, change its parameter while hovering steadily (for example
  20 s off, 20 s on). The flight time with each setting is compared at equal
  motor speeds: spectra, their difference, noise per frequency band, and the
  power at each multiple of the motor speed with a result per multiple.
- Two flights can be compared with the *Compare with another log* field.
- It checks the setup as well (FFT mode without the `gyro_fft` module,
  harmonics above half the gyro sample rate, missing ESC RPM, ...).

It needs `vehicle_angular_velocity` at high rate (`SDLOG_PROFILE` high rate)
and `esc_status` for the motor speeds. It does not need raw sensor data. Note
that the PX4 logger takes one sample every 3.5 ms by default, so vibration
above 143 Hz shows up folded to a lower frequency. The page accounts for
that, but lines can then hide each other; `logger start -r 1000` logs every
sample. The maths is in `app/plot_app/notch_analysis.py`, with tests on a
simulated flight in `app/tests/test_notch_analysis.py`.

The `plot_app` directory contains a bokeh server application for plotting. It
can be run stand-alone with `bokeh serve --show plot_app` (or with `cd plot_app;
bokeh serve --show main.py`, to start without the html template).

The whole web application is run with the `serve.py` script. Run `./serve.py -h`
for further details.

To upload one or more logs from command line, use 
[`PX4-Autopilot/Tools/upload_log.py`](https://github.com/PX4/PX4-Autopilot/blob/main/Tools/upload_log.py)
```bash
cd PX4-Autopilot/Tools
./upload_log.py --quiet --server=http://localhost:5006 <file.ulg>
```

## Interactive Usage
The plotting can also be used interative using a Jupyter Notebook. It
requires python knowledge, but provides full control over what and how to plot
with immediate feedback.

- Start the notebook
- Locate and open the test notebook file `testing_notebook.ipynb`.

```bash
# Launch jupyter notebook
cd app
jupyter notebook testing_notebook.ipynb
```

# Implementation
The web site is structured around a bokeh application in `app/plot_app`
(`app/plot_app/configured_plots.py` contains all the configured plots). This
application also handles the statistics page, as it contains bokeh plots as
well. The other pages (upload, browse, ...) are implemented as tornado handlers
in `app/tornado_handlers/`.

`plot_app/helper.py` additionally contains a list of log topics that the plot
application can subscribe to. A topic must live in this list in order to be
plotted.

Tornado uses a single-threaded event loop. This means all operations should be
non-blocking (see also http://www.tornadoweb.org/en/stable/guide/async.html).
(This is currently not the case for sending emails).

Reading ULog files is expensive and thus should be avoided if not really
necessary. There are two mechanisms helping with that:
- Loaded ULog files are kept in RAM using an LRU cache with configurable size
  (when using the helper method). This works from different requests and
  sessions and from all source contexts.
- There's a LogsGenerated DB table, which contains extracted data from ULog
  for faster access.

## Caching
In addition to in-memory caching there is also some on-disk caching: KML files
are stored on disk. Also the parameters and airframes are cached and downloaded
every 24 hours. It is safe to delete these files (but not the cache directory).

## Notes about python imports
Bokeh uses dynamic code loading and the `plot_app/main.py` gets loaded on each
session (page load) to isolate requests. This also means we cannot use relative
imports. We have to use `sys.path.append` to include modules in `plot_app` from
the root directory (Eg `tornado_handlers.py`). Then to make sure the same module
is only loaded once, we use `import xy` instead of `import plot_app.xy`.
It's useful to look at `print('\n'.join(sys.modules.keys()))` to check this.

# Docker usage

This section explains how to work with docker.

## Arguments

Edit the `.env` file according to your setup:

- PORT - The number of port, what listen service in docker, default 5006
- USE_PROXY - The set his, if you use reverse proxy (Nginx, ...)
- DOMAIN - The address domain name for origin, default = *
- CERT_PATH - The SSL certificate volume path
- EMAIL - Email for challenging Let's Encrypt DNS
- NUM_PROCS - Number of server processes, default 1
- ROLE - Set to `upload` for a container that only takes upload POSTs (it waits for the DB and copies staged uploads on start)
- FLIGHT_REVIEW_DB - DB file on local disk, copied from and backed up to `logs.sqlite` in the storage path
- FLIGHT_REVIEW_STAGING - Local directory new uploads are written to before they are copied to the storage path
- DB_BACKUP_INTERVAL - Seconds between DB backups to the storage path, default 600

## Paths

- /opt/service/config_user.ini - Path for config
- /opt/service/data - Folder where stored database
- .env - Environment variables for nginx and app docker container

## Build Docker Image

```bash
cd app
docker build -t px4flightreview -f Dockerfile .
```

## Work with docker-compose
Run the following command to start docker container.
Please modify the `.env` and add `app/config_user.ini` with respective stages.

Uncomment the `BOKEH_ALLOW_WS_ORIGIN` with your local IP Address when
developing, this is for the bokeh application's websocket to work.

### Development
```bash
docker-compose -f docker-compose.dev.yml up
```

### Test Locally
Test locally with nginx:

```bash
docker-compose up
```

Remember to Change `NGINX_CONF` to use `default_ssl.conf` and add the `EMAIL`
for production.

### Production
```bash
htpasswd -c ./nginx/.htpasswd username
# here to create a .htpasswd for nginx basic authentication
chmod u+x init-letsencrypt.sh
./init-letsencrypt.sh
```

## Contributing
Contributions are welcome! Just open a pull request with detailed description
why the changes are needed, or open an issue for bugs, feature requests, etc...

Feel free to run `./run_pylint.sh` before PR to ensure CICD checks pass on your code. 
