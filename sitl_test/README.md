# ARC precision landing SITL test

An automated test of the ARC (RLM6843) firmware logic in a simulated flight. Gazebo simulates
the drone and the landing pad with three ARC anchors. SaPlugin produces the radar link
measurements and runs them through the real MSS firmware code (`SaPlugin/lib/libarc_mss_core.so`).
The firmware sends LANDING_TARGET over MAVLink to ArduCopter SITL, which flies a precision landing.

```
Gazebo (world arc_landing_pad)
  ├─ ArduPilotPlugin ── UDP 9002 (JSON) ── ArduCopter SITL ── TCP 5760 ── landing_test.py
  └─ SaPlugin + libarc_mss_core.so ────── TCP 5762 (SERIAL1) ─┘
                                   └───── WebSocket 8765 ── ARC Web (optional)
```

Tested on Ubuntu 26.04 with Gazebo Jetty (gz-sim 10.7.0) and ArduCopter 4.8.0-dev.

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

The test needs pymavlink. MAVProxy is needed only for manual flying (`run_sitl.sh --mavproxy`).

```bash
python3 -m venv ~/venv-sitl
source ~/venv-sitl/bin/activate
pip install pymavlink MAVProxy
```

Activate this venv before running the scripts.

## Running the test

```bash
sitl_test/run_landing_test.sh                            # headless
sitl_test/run_landing_test.sh --gui                      # with the Gazebo window
sitl_test/run_landing_test.sh -- --offset-north 3        # options after -- go to landing_test.py
```

A run takes about 90 s and ends with `LANDING TEST PASSED` or `LANDING TEST FAILED`.

| Exit code | Meaning |
|---|---|
| 0 | all checks passed |
| 1 | a check failed |
| 2 | the simulation or the flight could not be run |
| 130 | stopped with Ctrl+C |

Each run writes its logs to `sitl_test/runs/<date_time>/` (ignored by git):

| File | Content |
|---|---|
| `landing_test.log` | flight progress and the check results |
| `landing_test.tlog` | MAVLink telemetry of the test, e.g. for MAVExplorer |
| `gazebo.log`, `sitl.log`, `run_sitl.log` | output of Gazebo, ArduCopter SITL and the start script |

Ctrl+C stops the test and the simulation. Don't move or delete the run directory while the
test is running.

### The flight and the checks

`landing_test.py` connects to SITL on `tcp:127.0.0.1:5760`. It arms in GUIDED mode, takes off
to 10 m, flies 1.5 m north of the target, hovers for 5 s and switches to LAND. It checks that:

- ArduPilot precision landing acquired the ARC target (`PrecLand: Target Found`),
- the ARC reported `ARC:ACTIVE` and no `ARC:ERROR` while armed,
- the target was not lost during the descent (`PrecLand: Target Lost`),
- LANDING_TARGET arrived at 5 Hz or more during the descent,
- the drone landed and disarmed,
- the horizontal landing error from the Gazebo ground truth is 0.3 m or less.

The target point is `landing_pad::secondary_1_link` (anchor 1), because the ARC trilateration
origin is anchor 1. See `sitl_test/landing_test.py --help` for all options: offset,
altitude, limits and target.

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
- **`pymavlink not available for python3`:** activate the venv from step 5.
- **Gazebo fails to start or render without an NVIDIA GPU:** `run-simulation.sh` sets the
  NVIDIA PRIME variables `__NV_PRIME_RENDER_OFFLOAD` and `__GLX_VENDOR_LIBRARY_NAME=nvidia`.
  On other GPUs, remove these two lines.
- **`ArduPilot controller has reset` in `gazebo.log` every ~65 s:** this is harmless. The
  plugin's frame counter wraps around.
