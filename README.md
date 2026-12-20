# dvrk_pybullet

PyBullet implementation of the backend contracts defined by
`dvrk_simulator_base`. The package will load robot assets from `dvrk_model` and
must not depend on SurRoL.

PyBullet is required only when the backend runs, not when it builds. Dependencies are listed in `requirements.txt`. You can configure the Python environment in either of two ways:

1. **Use the bootstrap script** to create a workspace virtual environment (`.venv-pybullet`) with `--system-site-packages` and install dependencies using pip:
   ```shell
   ./src/dvrk/dvrk_pybullet/scripts/bootstrap_venv.sh
   ```
   The script prompts for confirmation before creating the environment and installing packages from `requirements.txt`. (Pass `-y` or `--yes` to proceed non-interactively).

2. **Use your own Python environment** and install dependencies using pip:
   ```shell
   pip install -r src/dvrk/dvrk_pybullet/requirements.txt
   ```

The ROS frontend uses ROS Python and starts a separate simulation interpreter. If
PyBullet is installed in a different virtual environment, select it for the
current shell without changing project files:

```shell
export DVRK_PYBULLET_PYTHON="$HOME/wss/dvrk/.venv-pybullet/bin/python"
```

The selected interpreter is then recorded in
`~/.cache/dvrk_pybullet/python-runtime.json`, so later shells reuse
it without the environment variable. The launch log reports both the chosen
interpreter and whether it came from the environment, saved selection, or
current ROS Python. Removing the cache simply causes the next launch to
select it again.

The bootstrap checks `pybullet.isNumpyEnabled()` and rebuilds the same PyBullet
version with NumPy headers if necessary. Source builds under pip isolation can
otherwise silently omit NumPy support: `getCameraImage` returns Python tuples
instead of arrays, which is very expensive for high-resolution stereo video.
The bootstrap installs build dependencies before compiling and avoids reusing a
cached wheel without NumPy support. To check an existing environment:

```shell
.venv-pybullet/bin/python -c 'import pybullet; print(pybullet.isNumpyEnabled())'
```

The result should be `1`. Rerun the bootstrap to repair a result of `0`.

The simulator currently supports shared-world kinematic PSM and ECM models,
CRTK ROS interfaces, and an ECM optical camera exported through GStreamer's
Unix-FD transport.

## Model generation cache

`dvrk_model` is located only through the ROS 2 ament index. The Virtual PSM
Xacro is expanded and its `package://dvrk_model/...` resources are converted to
validated absolute paths for PyBullet. Generated URDF and metadata files live
in the user cache:

```text
~/.cache/dvrk_pybullet/<content-hash>/
├── model.urdf
└── metadata.json
```

The content-addressed entry is reused while the expanded model, instrument,
parent link, and materializer version remain unchanged.

## ROS simulator node

Start a configured scene and expose its CRTK ROS graph:

```shell
ros2 launch dvrk_pybullet simulator.launch.py \
  scene:=ECM_PSM1_PSM2.yaml
```

Optional launch arguments are `config:=/path/to/pybullet.yaml`, `headless:=true|false`, and `rqt:=true`.
The latter starts one tabbed CRTK Arms panel for the robots in the selected
scene plus the diagnostics panel. Runtime
settings, including headless mode, rates, queue capacity, renderer, and generated asset
location, belong in that backend configuration. Robots, instruments, camera,
and transport settings belong in the scene YAML.

## ECM camera

Camera settings live in each scene's `camera` mapping and use the same core
field names as `dvrk_isaac_sim`: `mode`, `owner`, `frame`, `width`, `height`,
`horizontal_fov_deg`, `near_clip_m`, `far_clip_m`, `encoding`,
`baseline_m`, `publish_rate_hz`, and `transports`. PyBullet supports mono and
side-by-side stereo `rgba8` output and adds this transport-specific section:

```yaml
transports: [unixfd]
unixfd: {socket_path: "@dvrk:pybullet:mono_source"}
```

Start a scene containing an ECM, then connect a GStreamer viewer from another
terminal:

```shell
ros2 launch dvrk_pybullet simulator.launch.py scene:=ECM_PSM1_PSM2.yaml

gst-launch-1.0 unixfdsrc socket-path=dvrk:pybullet:mono_source \
  socket-type=abstract \
  ! queue leaky=downstream max-size-buffers=1 \
  ! videoconvert ! autovideosink sync=false
```

The socket is named `@dvrk:<package>:<stream>`, identifying `pybullet` as the
producer and `mono_source` as the stream. A scene with `mode: stereo` uses
`@dvrk:pybullet:stereo_source`; `width` and `height` remain per-eye dimensions.
Both endpoints use the `dvrk_data` abstract socket notation. The producer uses
a one-frame leaky queue to bound latency. Headless operation defaults to
PyBullet's EGL renderer. Set `renderer: tiny` in `pybullet.yaml` for a
CPU-rendered diagnostic run.

### Optional accelerated ECM renderer

Install the optional dependencies in the simulator **worker** environment.
From the package source directory, use the same interpreter the simulator runs.

```bash
"$DVRK_PYBULLET_PYTHON" -m pip install -r requirements-moderngl.txt
```

Set `renderer: moderngl` in the runtime YAML. This requires OpenGL 3.3 with
EGL and 4× multisampling. It works without an X display. The camera process
uploads geometry once, draws both eye views from the same snapshot, and
reads one RGBA framebuffer. Physics and the PyBullet GUI are unchanged.
GStreamer 1.24 with ShmAllocator supports direct readback into shared
buffers. If all eight buffers are held by clients, the camera skips a frame
and retries on the next tick. Other installations use the standard memfd path.

This backend renders opaque URDF colors, boxes, cylinders, spheres, capsules
and mesh files supported by trimesh (including DAE with pycollada). It skips
fully transparent visuals. It does not reproduce texture maps, translucency
or PyBullet-specific shading. Enable `scene.camera.light.enabled` for a
shared camera-relative shadow map. Keep the default EGL backend for scenes
that need PyBullet's exact material or lighting behavior.

The [`share/open-xr`](share/open-xr) configuration connects the three-PSM
patient-cart scene to a Quest surgeon console through `sawOpenXR`. It includes
the `dvrk_system` JSON, the low-latency Unix-FD GStreamer input, and startup
instructions. Once the separately built optional `saw_openxr` package is
sourced, start the complete setup with:

```bash
ros2 launch dvrk_pybullet open_xr.launch.py
```

`ECM_PSM1_PSM2_PSM3.yaml` adds PSM3. Scene files select each robot asset and
set non-overlapping world base poses. All arms have independent command
mailboxes and CRTK interfaces, while the simulation itself advances once per
world tick.

The Virtual ECM is always controlled kinematically; no mass, motor, or PID
tuning is used. When it is present, each PSM's top-level Cartesian state and
commands use the live `ECM_view` frame. The corresponding
`/<PSM>/local/measured_cp` and `/<PSM>/local/setpoint_cp` topics remain in the
fixed PSM base frame. An explicitly `world`-framed Cartesian command remains
available for diagnostics.

`dvrk_arm_test.py` includes the selected arm in its ROS node name, so tests for
different arms can run concurrently without a manual node-name remap:

```shell
ros2 run dvrk_python dvrk_arm_test.py -a PSM1

ros2 run dvrk_python dvrk_arm_test.py -a PSM2
```

The PyBullet backend solves all six pose coordinates numerically using its own
forward kinematics. This keeps the URDF mimic joints constrained by the logical
PSM joints during IK.

Control is deliberately kinematic at this milestone: setpoints are applied with
PyBullet joint resets. No link masses, motor gains, or PID tuning are required
until the backend advances to dynamic control. ROS callbacks only validate and
enqueue commands. The simulation process owns all control-world PyBullet calls,
FK/IK, trajectories, operating states, and reference-frame conversion. Every
Cartesian command in a step uses the ECM pose from the preceding completed
scene, and publication frames come from one coherent completed scene.

The frontend and simulation worker use the shared
[Unix socket process boundary](../dvrk_simulator_base/README.md#unix-socket-process-boundary).
The private socket carries validated commands, complete-scene snapshots, reliable
state events, warnings, and the five common diagnostics metrics. ROS publication
never runs on the physics thread. The existing camera renderer process keeps its
own PyBullet connection and video transport; image data does not cross the ROS
control socket. Closing the viewer or stopping ROS cleans up the world and camera
worker before the frontend reaps the simulation process.

Single-arm node aliases and the standalone PSM preview have been removed. Configure
robots in a scene and access their CRTK topics by arm name.

