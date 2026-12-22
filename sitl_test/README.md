# ARC SITL tests

An automated test of the ARC (RLM6843) firmware logic in a simulated flight. Gazebo simulates
the drone and the landing pad with three ARC anchors. SaPlugin produces the radar link
measurements and runs them through the real MSS firmware code (`SaPlugin/lib/libarc_mss_core.so`).
The firmware sends LANDING_TARGET over MAVLink to ArduCopter SITL, which flies a precision landing.

```
Gazebo (world arc_landing_pad)
  ├─ ArduPilotPlugin ── UDP 9002 (JSON) ── ArduCopter SITL ── TCP 5760 ── run_scenario.py
  └─ SaPlugin + libarc_mss_core.so ────── TCP 5762 (SERIAL1) ─┘
                                   └───── WebSocket 8765 ── ARC Web (optional)
```

Tested on Ubuntu 26.04 with Gazebo Jetty (gz-sim 10.7.0) and ArduCopter 4.8.0-dev.

```
sitl_test/
├── run_tests.sh     runs the scenarios (each in a fresh simulation)
├── run_sitl.sh      starts Gazebo + SITL; also usable alone for manual flying
├── scenarios/       test scenarios (YAML)
├── runner/          scenario runner used by run_tests.sh
│   ├── run_scenario.py   runs one scenario file
│   ├── steps.py          step types
│   ├── checks.py         check types
│   └── flight.py         MAVLink connection, Gazebo ground truth
└── runs/            logs (ignored by git)
```

## Setup

### 1. Gazebo Jetty and build dependencies

Gazebo comes from the OSRF apt repository:

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update
sudo apt install gz-jetty rapidjson-dev libopencv-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libssl-dev
```

### 2. Repositories

Clone both repositories into the same directory. The scripts look for ArduPilot in
`../ardupilot`; set `ARDUPILOT_DIR` to use another location.

```bash
mkdir SITL && cd SITL
git clone -b SA-199-MSS-code-for-SITL git@github.com:skyAnchor-co/ardupilot_gazebo.git
git clone --recurse-submodules git@github.com:skyAnchor-co/ardupilot.git
```

### 3. ArduCopter SITL

```bash
cd ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
./waf configure --board sitl
./waf copter
```

The binary is `build/sitl/bin/arducopter`.

### 4. Gazebo plugins (ArduPilotPlugin, SaPlugin)

```bash
cd ../ardupilot_gazebo
GZ_VERSION=jetty cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j4
```

The plugins are built into `build/`, where `run-simulation.sh` looks for them.

### 5. Python

The tests need pymavlink and PyYAML. MAVProxy is needed only for manual flying (`run_sitl.sh --mavproxy`).

```bash
python3 -m venv ~/venv-sitl
source ~/venv-sitl/bin/activate
pip install pymavlink PyYAML MAVProxy
```

Activate this venv before running the scripts.

## Running the tests

Each test is a scenario file in `scenarios/`. `run_tests.sh` runs the scenarios given as
arguments, each in a fresh simulation:

```bash
sitl_test/run_tests.sh sitl_test/scenarios/precland_offset_1p5m.yaml          # one scenario
sitl_test/run_tests.sh sitl_test/scenarios/*.yaml                             # all of them
sitl_test/run_tests.sh --gui sitl_test/scenarios/precland_offset_1p5m.yaml    # with the Gazebo window
sitl_test/run_tests.sh --no-camera sitl_test/scenarios/*.yaml                 # no GPU or display (CI)
```

Without `--gui` there is no window, but Gazebo still renders the image of the gimbal camera,
which needs OpenGL (a GPU). `--no-camera` runs a copy of the world without the rendering
(Sensors) system, so it also works on a server without a GPU or display. The flight is the
same: IMU and GPS for ArduPilot come from other systems.

A scenario takes about 90 s. All scenario files are checked before the first simulation
starts. At the end there is a summary:

```
=== Summary (logs: .../sitl_test/runs/20261222_143000)
PASS     92 s  precland_offset_1p5m
FAIL     92 s  strict_error
FAILED
```

| Exit code | Meaning |
|---|---|
| 0 | all scenarios passed |
| 1 | a check failed |
| 2 | a scenario could not be run (invalid file, the simulation did not start, timeout in a step) |
| 130 | stopped with Ctrl+C |

The logs go to `sitl_test/runs/<date_time>/<scenario>/` (ignored by git), or to `--out DIR`:

| File | Content |
|---|---|
| `scenario.log` | flight progress and the check results |
| `scenario.tlog` | MAVLink telemetry of the scenario, e.g. for MAVExplorer |
| `scenario.parm` | the `sim.params` of the scenario as given to SITL |
| `gazebo.log`, `sitl.log`, `run_sitl.log` | output of Gazebo, ArduCopter SITL and the start script |

Ctrl+C stops the test and the simulation. Don't move or delete the run directory while the
test is running.

## Scenarios

```yaml
name: precland_offset_1p5m        # optional, default: the file name
description: Precision landing on the ARC target from a hover 1.5 m north of it at 10 m

steps:                            # run in order
  - arm:     {mode: GUIDED}
  - takeoff: {alt: 10}
  - goto:    {relative_to: target, north: 1.5, east: 0}
  - hover:   {time: 5}
  - land:    {}

checks:                           # evaluated after the steps
  precland_target_found: {}
  landing_error: {max_m: 0.3}
```

Optional keys: `drone_model` (default `iris_with_gimbal`) and `target: {model, link}` (default
`landing_pad` / `secondary_1_link`: anchor 1, the ARC trilateration origin).

### SITL parameters (`sim.params`)

```yaml
sim:
  params: {SIM_GPS1_GLTCH_X: 0.00001, SIM_BARO_RND: 0.5}
```

The parameters are applied from the SITL start, on top of `config/arc-plnd.parm`:
`run_tests.sh` writes them to `scenario.parm` in the scenario's log directory and starts
SITL with `run_sitl.sh --params scenario.parm`. Before the steps, the scenario reads every
parameter back from SITL. An unknown name (SITL ignores it silently) or a different value
stops the scenario with exit code 2.

Gazebo computes the drone physics, and SITL simulates only the sensors from the Gazebo state.
So `SIM_*` parameters for sensors and failures work (GPS, baro, compass, e.g. `SIM_GPS1_*`,
`SIM_BARO_*`, `SIM_MAG*`), and any ArduPilot parameter can be set. Physics parameters do not
work: wind (`SIM_WIND_*`) is ignored with Gazebo ("wind is not supported yet for JSON sim" in
ArduPilot `SIM_JSON.cpp`). Wind needs the Gazebo world (e.g. the WindEffects system).

Before the steps, the scenario waits for the ARC heartbeat. Distances are in metres, times
in seconds. North/east are in NED.

### Steps (`runner/steps.py`)

| Step | Parameters (default) | What it does |
|---|---|---|
| `arm` | `mode` (GUIDED), `timeout` (180) | sets the mode and arms, retried until the EKF is ready (~40 s) |
| `takeoff` | `alt`, `timeout` (60) | takes off and waits for 95% of `alt` |
| `goto` | `north` (0), `east` (0), `relative_to` (`target` or `home`), `alt` (last), `tolerance` (0.5), `timeout` (60) | flies to the position and waits until within `tolerance` |
| `hover` | `time` | waits in the current mode |
| `land` | `timeout` (120) | switches to LAND and waits for the disarm |

A timeout in `arm`, `takeoff` or `goto` stops the scenario with exit code 2. A timeout in
`land` only fails the `landed` check.

### Checks (`runner/checks.py`)

"While armed" is from `arm` to the disarm; "descent" is from LAND to the disarm.

| Check | Parameters | Passes when |
|---|---|---|
| `precland_target_found` | | ArduPilot reported `PrecLand: Target Found` while armed |
| `arc_active` | | the ARC reported `ARC:ACTIVE` while armed |
| `no_arc_error` | | the ARC reported no `ARC:ERROR` while armed |
| `target_not_lost` | | no `PrecLand: Target Lost` during the descent |
| `landing_target_rate` | `min_hz` | the average LANDING_TARGET rate during the descent is at least `min_hz` |
| `landed` | | the drone disarmed within the `land` timeout |
| `landing_error` | `max_m` | the horizontal distance of the landed drone from the target in Gazebo is at most `max_m` |

### Adding a scenario, step or check

- **Scenario:** a new YAML file in `scenarios/`, built from the existing steps and checks.
  Check it without a flight: `sitl_test/runner/run_scenario.py --check-only FILE`.
- **Step:** a function in `runner/steps.py` with `@step("name")`. It receives the context and the
  parameters from the file as keyword arguments, and raises `FlightError` when the scenario
  cannot continue.
- **Check:** a function in `runner/checks.py` with `@check("name")`. It returns `(passed, detail)`.

The parameter names in the file are the function arguments. Unknown names and missing
parameters are reported before the flight.

## Running the simulation without the test

`run_sitl.sh` starts Gazebo and SITL and keeps them running until Ctrl+C:

```bash
sitl_test/run_sitl.sh               # headless; connect a ground station to tcp:127.0.0.1:5760
sitl_test/run_sitl.sh --gui         # with the Gazebo window
sitl_test/run_sitl.sh --mavproxy    # MAVProxy in the terminal for manual flying
```

A Gazebo window can also be attached to a headless run with `gz sim -g`. ARC Web connects to
`ws://127.0.0.1:8765`.

## Parameters

SITL starts with `-w` (parameters wiped) and `config/arc-plnd.parm` as defaults: quad X frame,
precision landing from MAVLink (`PLND_TYPE 1`) and EKF3. With `--model JSON` SITL loads no frame
defaults, so this file holds every change from the ArduCopter defaults that the test needs.

## Updating the ARC firmware library

`SaPlugin/lib/` holds a prebuilt `libarc_mss_core.so` with its headers. After changes to the
MSS firmware, rebuild it in RLM6843 (branch `SA-199-compile-MSS-for-SITL`, see the RLM6843
README, "Simulation build"):

```bash
cd RLM6843
cmake -S . -B build/sim -DRLM_BUILD_SIM=ON
cmake --build build/sim --parallel 4
```

Then copy the library and headers into this repository and rebuild the plugins:

| Source in RLM6843 | Destination in ardupilot_gazebo |
|---|---|
| `build/sim/libarc_mss_core.so` | `SaPlugin/lib/libarc_mss_core.so` |
| `arc/sim/mss_sim.h` | `SaPlugin/lib/include/mss_sim.h` |
| `arc/mss/diagnostics/diagnostics.h` | `SaPlugin/lib/include/diagnostics/diagnostics.h` |

```bash
cmake --build build -j4
```

## Troubleshooting

- **`Gazebo or ArduCopter SITL is already running`:** only one simulation can run at a time,
  because the ports are fixed. Stop the processes it lists.
- **`pymavlink or PyYAML not available for python3`:** activate the venv from step 5.
- **Gazebo fails to start or render (no GPU, no display, e.g. over SSH):** use `--no-camera`.
  `run-simulation.sh` sets the NVIDIA PRIME variables only when the NVIDIA driver is loaded.
- **`ArduPilot controller has reset` in `gazebo.log` every ~65 s:** this is harmless. The
  plugin's frame counter wraps around.
