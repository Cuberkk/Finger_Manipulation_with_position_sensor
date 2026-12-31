# Finger Manipulation Experiment Protocol

## Quick Command Reference

Run Python commands from the repository root in the existing ROS 2 environment.
Source the ROS/workspace setup scripts in each terminal; the tracking publisher
also requires the Polhemus workspace's `install/setup.bash`.

### Sensor Mapping


| Color | Polhemus TF frame | Tracked finger / object | Corresponding ATI interface | ATI calibration |
| ----- | ----------------- | ----------------------- | --------------------------- | --------------- |
| Green | `sensor1`         | Thumb                   | NI-DAQ, sensor 1            | FT44298         |
| Red   | `sensor2`         | Middle                  | NI-DAQ, sensor 2            | FT45281         |
| Blue  | `sensor3`         | Index                   | LabJack, sensor 3           | FT44297         |
| NA    | `sensor4`         | Manipulated object      | None                        | None            |

Use this mapping for tracking, finger-force topics, recording, and position
sensor calibration. Sensor 4 provides the object pose.

### Launch before the live GUI

Start these processes in order, each in a separate terminal. Keep them running
throughout the GUI session.


| Order | Computer | Command                                            | Purpose                                                         |
| ----- | -------- | -------------------------------------------------- | --------------------------------------------------------------- |
| 1     | Linux    | `ros2 run viper_cpp viper_node`                    | Publish`polhemus_base -> sensor1` through `sensor4` tracking TF |
| 2     | Windows  | `& "C:\Scripts\sync_time.ps1"`                     | update the clock                                                |
| 3     | Windows  | `python -m utils.publishers.NIDAQ_ATI_publisher`   | Acquire thumb and middle ATI force/torque                       |
| 4     | Linux    | `python -m utils.publishers.Labjack_ATI_publisher` | Acquire index ATI force/torque                                  |
| 5     | Linux    | `python -m utils.publishers.ATI_processing_node`   | Zero all three ATI sensors and publish finger-frame force       |
| 6     | Linux    | `python -m utils.gui.study_gui`                    | Open the researcher/participant GUI and record trials           |

In the Polhemus console, press lowercase **`t`** to select metres and quaternion
orientation, then **`c`** to start continuous streaming. Confirm tracking is
running before proceeding. Windows and Linux must share a ROS domain, have
synchronized clocks, and receive the Polhemus `/tf` stream.

Start step 4 after both force acquisition publishers are running, with all three
ATI sensors unloaded and stationary. Wait for successful automatic force-bias
calibration before step 5. Before **every live practice or measured trial**, complete a new
advisor **Force bias** for the selected participant and trial.

The GUI saves its own CSVs under `User_Study_Data/`. Standalone recorders,
rotational-error nodes, the object-origin publisher, and RViz are optional.

### Save the pre-study questionnaire

After consent and before practice, run this command from the project root.

```bash
python3 -m utils.gui.questionnaire
```

The launcher opens the [questionnaire](docs/user_study_docs/questionnaire.html)
in your browser and writes directly to `User_Study_Data/user_information.csv`.
It uses only the Python standard library and listens on this computer only.
Keep the terminal open. If the browser does not open, use the local URL printed
in the terminal.

1. Select the participant number used in the study GUI. For example, select
   **01** for `User01`.
2. Ask the participant to select their biological sex or **Prefer not to answer**
   and rate their familiarity with robotics and haptics separately. Each rating
   is a whole number from 0 (not at all familiar) to 10 (extremely familiar).
3. Enter the length and width of the hand they will use, in millimeters.
   Click **Review answers**, verify the number and measurements, then click
   **Save questionnaire**.
4. A row with only a user number saves immediately. If any answer is present,
   including a zero rating, check the number before choosing **Overwrite**.
   **Cancel** keeps the original row and leaves your entries available to edit.
5. Wait for **Saved** before choosing **Start over**. Press **Ctrl+C** in the
   terminal when you are done with the questionnaire.

The questionnaire stores one row per participant in
`User_Study_Data/user_information.csv`. The columns are **User Number**,
**Biological Sex**, **Robotics Familiarity (0-10)**, **Haptics Familiarity (0-10)**,
**Hand Length (mm)** and **Hand Width (mm)**. Saving creates the file if
missing. If `user_information.csv` still uses the original three-column format,
the first successful save moves the measurements to the new hand columns.

Opening the HTML file directly in desktop Chrome also works. In that mode,
select the project's **User_Study_Data** folder and allow write access on
the first save in each tab.

### Demo GUI

```bash
python -m utils.gui.study_gui --demo
```

The default demo simulates tracking and forces without hardware and saves under
`User_Study_Data/demo/`. Uncheck **Save data (CSV + metadata)** for a preview
without files. For live tracking in demo mode, see [Sensor 4 testing](#sensor-4-testing).

### Force Bias Commands

On Linux, keep all three ATI sensors unloaded and stationary, then request bias
between recordings and monitor its status:

```bash
ros2 service call /ERIE_Manipulation/force/rebias std_srvs/srv/Trigger "{}"
ros2 topic echo /ERIE_Manipulation/force/processing_status
```

Wait for `state: "ready"` and `busy: false`; service acceptance alone does not
confirm completion. For the GUI's measured-trial requirement, use the advisor's
**Force bias** button. See [force-bias calibration](#force-bias-calibration).

### Sensor 1-3 Rotational Alignment

Start the Polhemus tracking publisher first. Run one check at a time, adjust
that sensor's mounting direction, then press **Ctrl+C** before checking the next.
These checks need tracking only; ATI acquisition and the GUI are not required.

To align each finger sensor with the object sensor (`sensor4`):

```bash
# Sensor 1: thumb
python -m utils.calibration.relative_rotational_error_node -s 1

# Sensor 2: middle
python -m utils.calibration.relative_rotational_error_node -s 2

# Sensor 3: index
python -m utils.calibration.relative_rotational_error_node -s 3
```

To check each finger sensor against the Polhemus base reference instead:

```bash
# Sensor 1: thumb
python -m utils.calibration.rotational_error_node -s 1

# Sensor 2: middle
python -m utils.calibration.rotational_error_node -s 2

# Sensor 3: index
python -m utils.calibration.rotational_error_node -s 3
```

The relative check targets the same orientation as sensor 4. The base check
targets **+90 degrees about base Z**, as defined by `rotational_gt` in
[rotational_error_node.py](utils/calibration/rotational_error_node.py).
For both checks, `Current rotational error` approaches **0** as alignment
improves; it is a trace-based value, not an angle in degrees. Neither script
automatically applies or saves a correction matrix. See [error calculations](#error-calculations).

### Standalone CSV Recording

Use these outside the GUI, after starting the publishers needed for each stream.
The examples record user 1, a 50 mm object, roll, trial 1 for 30 seconds:

```bash
# Bias-corrected finger-frame force; requires the central processor and tracking
python -m utils.recording.force_trial_csv_recorder -u 1 -s 50 -t roll -tn 1

# Uncorrected sensor-frame force/torque; requires both acquisition publishers
python -m utils.recording.force_raw_csv_recorder -u 1 -s 50 -t roll -tn 1
```

For object-origin output, start this additional publisher in a separate Linux
terminal after the central processor. Set `diameter_mm` to `50` or `80`:

```bash
python -m utils.publishers.Object_Origin_ATI_publisher --ros-args -p diameter_mm:=50
```

Then record its output:

```bash
python -m utils.recording.object_origin_csv_recorder -u 1 -s 50 -t roll -tn 1
```

Alternatively, start all three recorders with the launcher below; it opens three
GNOME Terminal windows and requires `gnome-terminal`. The existing
`recoder_launch` spelling is retained:

```bash
python -m utils.launch.recoder_launch -u 1 -s 50 -t roll -tn 1
```

Standalone recordings use `data/user_1/50mm/roll/trial_1/` for these examples.
See [recorder options](#standalone-recorder-options) and [CSV formats](#sensors-and-data).

### Optional RViz Visualization

```bash
python -m utils.visualization.object_axis_rviz_visualizer
```

## Detailed Guide

- [Repository layout](#repository-layout)
- [Acquisition and processing](#running-the-experiment)
- [Force-bias calibration](#force-bias-calibration)
- [Topics and timing](#topics-and-timing)
- [Standalone recorder options](#standalone-recorder-options)
- [GUI workflow](#gui-workflow)
- [Sensor 4 testing](#sensor-4-testing)
- [GUI configuration](#gui-configuration)
- [GUI data saving](#gui-data-saving)
- [Standalone CSV formats](#sensors-and-data)
- [Data analysis](#data-analysis)
- [Finger-frame calculations](#finger-force-to-finger-position-frame-calculations)
- [Object-origin calculations](#finger-force-to-object-origin-frame-calculations)
- [Rotational error calculations](#error-calculations)

## Repository Layout

All acquisition and experiment functionality lives in `utils/`, grouped by purpose. GUI recordings live in `User_Study_Data/`, and shared bias files live in `utils/sensor_bias/`. Existing datasets, standalone recordings and analysis outputs remain in `data/`; analysis notebooks live in `data_process/`.

```text
utils/
├── acquisition/              # NI-DAQ and LabJack device readers
├── publishers/               # ROS 2 force publishing and frame transformations
├── recording/                # CSV recorders
├── calibration/              # Position sensor rotational error nodes
├── visualization/            # RViz object-axis visualization
├── gui/                      # Researcher and participant interface
├── object_meshes/            # Final colored 50mm.glb and 80mm.glb used by the GUI
├── launch/                   # Multi-recorder launcher
├── config/calibration_files/ # ATI .cal files
├── sensor_bias/              # Shared sensor bias CSV and JSON files
└── paths.py                  # Shared repository, data, and calibration paths
data/
├── user_*/                   # Participant recordings
├── synced_data/              # Synchronized analysis data
├── segmented_data/           # Segmented analysis data
└── analysis_results/         # PCA figures and other analysis outputs
User_Study_Data/              # GUI recordings and pre-study questionnaire data
├── user_information.csv        # One questionnaire row per participant
├── User01/                   # Participant/object-size/task/trial folders
└── demo/                     # Simulated GUI recordings (Git-ignored)
data_process/                # Single-trial and multi-trial analysis notebooks
└── ArchivedNotebooks/        # Standalone recorder analyses and exploratory work
docs/images/                 # Protocol reference images
docs/mesh_sources/           # Original GLB exports, original STLs, and legacy display assets
```

Existing experiment folders remain in `data/` with their original layout and
contents. The GUI defaults to `User_Study_Data/`. Its `--data-root` option
changes the recording root for the GUI only. Standalone recorders and analysis
notebooks continue using `data/`. Shared bias files use `utils/sensor_bias/`.

## Running the Experiment

Run the following commands from the repository root using the existing Python environment with ROS 2 and the corresponding hardware driver configured on each acquisition computer. The Linux processing computer also needs the Polhemus workspace/TF stream. Source the ROS/workspace setup scripts as usual before starting nodes.

For NI-DAQ on Windows and LabJack on this Linux computer, use centralized
processing. Both acquisition nodes send ATI-calibrated **uncorrected** force and
torque together. Linux owns the bias for all three sensors and transforms only
the corrected force into the finger axes. The Windows computer requires no bias commands or bias
file transfers during the experiment.

The NI-DAQ and LabJack force pipelines perform device acquisition, ATI factory
calibration, sample validation and publication. Their hardware sampling and ROS
publication targets come from
[gui_config.py](docs/user_study_docs/gui_config.py):

```python
NIDAQ_SAMPLE_RATE_HZ = 350.0
LABJACK_SAMPLE_RATE_HZ = 350.0
```

Each publisher uses its own setting for both the reader's requested hardware
rate and its `1/rate` publication timer. The NI setting applies to both thumb
and middle sensors; the LabJack setting applies to the index sensor. Both
settings must be finite positive numbers. Restart the corresponding acquisition
publisher after editing. The Windows NI publisher reads the Windows repository's
local file, and the Linux LabJack publisher reads the Linux repository's local
file; copy the edited settings to the appropriate computer. Startup logs show
the loaded path and target rate. These are requested rates; device clock
constraints and ROS scheduling determine the achieved rate.

The LabJack publisher reads one six-channel scan at a time. Each timer
callback reads the first scan and checks how many scans remain in the LJM
buffer. It reads exactly that many additional scans and publishes only the
last one, timestamped on the host at read completion. Scans arriving during
those additional reads wait for the next callback. A skipped or invalid final
scan produces no message. Discarded scans do not appear in the CSVs.

Only the LJM backlog triggers additional reads because
the device count describes the last transfer. Restart the LabJack publisher
between trials to apply this change.

They always send uncorrected sensor-frame force/torque. They have no local bias
computation, bias vector, bias-file access, warmup window or TF transformation.
The former direct-processing mode and hardware-node bias parameters have been
removed; no `raw_only` option is needed. Bias is owned exclusively by the separate
`ATI_processing_node`, controlled from the advisor's **Force bias** button.

For the startup order and commands, see [Launch before the live GUI](#launch-before-the-live-gui).
The NI-DAQ node uses an always-enabled empty `/tf` callback to wake its
executor; it performs no TF lookup or coordinate transformation.

### Force-bias calibration

Keep all three ATI sensors unloaded and stationary. The processor waits for fresh
messages from every sensor, then uses one shared 0.5-second warmup and 5-second
source-time measurement window. Calibration commits only when every sensor has
enough samples, no excessive gaps, and the complete result has saved. Corrected
output begins after success. If an acquisition node was not running before the
15-second startup deadline, start it and request calibration again on Linux:

```bash
ros2 service call /ERIE_Manipulation/force/rebias std_srvs/srv/Trigger "{}"
```

This command also re-zeroes all three sensors later without restarting Windows or
either acquisition node. The service acknowledges **acceptance**, not completion.
Wait for the processing terminal's success message, or inspect the JSON status:

```bash
ros2 topic echo /ERIE_Manipulation/force/processing_status
```

Successful calibration reports `state: "ready"`, `busy: false` and increments
`generation`. A new request pauses processed output; use it between recordings.
Failure retains the previous complete bias set and resumes output using it. An
initial failure leaves processed output unavailable until calibration succeeds.

The advisor GUI provides the same operation through the **Force bias** button
below the User ID / Trial row. Keep all three sensors unloaded and stationary,
click it, and wait for **Force bias complete** before starting a trial. The row
shows waiting, warmup, sample collection and errors. It remains responsive while
the ROS request runs. A service acknowledgement only means the request was
accepted; completion is confirmed by the matching processor status. Each request
and processor instance has an identifier so an old status or a restarted processor
cannot be mistaken for completion of the GUI's current request.
If a request confirmation is lost, the GUI keeps trial starts blocked until it
receives an authoritative result. If confirmation does not recover, restart the
central processor and GUI; both acquisition nodes can remain running.

The button is disabled during preparation, recording, saving, another
bias operation, and when the processor is unavailable. It can be used during rest.
Trial starts from the advisor or participant's Space key wait until the bias
operation finishes, including when the force-stream requirement checkbox is unchecked.
Before **every live practice or measured trial**, including finger gaiting, the advisor must
complete a **new Force bias** for that participant and trial. Until it succeeds,
the advisor's Start trial button is disabled and participant Space cannot start
the countdown. Startup offsets, external bias requests, and a failed request
that retains older offsets do not satisfy this requirement. A successful bias
can be prepared during rest for the upcoming trial. It is consumed when the
practice or measured recording begins, so stopping and retrying requires another bias;
cancelling only the preparation countdown does not consume it. Selecting a
different trial or participant requires bias for that selection. Demo mode has
no hardware bias requirement. The gate rechecks the active bias after the countdown before recording.
The same per-trial rule applies to all three **finger frame bias** buttons.
Before each live practice or measured trial, the advisor must complete a new **Thumb frame
bias**, **Index frame bias**, and **Middle frame bias**, as well as **Force bias**.
The four calibrations can be completed in any order, including during rest for
the upcoming trial. Startup identity offsets, previous-trial calibrations, and
external frame calibrations cannot unlock a trial. Advisor Start and participant
Space both wait for confirmed results, even when the force-stream requirement
is unchecked. All approvals are consumed when recording starts. Cancelling only
the countdown retains them; stopping and retrying a recorded trial requires
all four calibrations again. Demo mode remains exempt from hardware calibration.

Demo mode displays the button disabled and never sends a hardware request. The
GUI controls an independently running central processor; start it as described
above. It does not start acquisition nodes or the processor automatically.

For a first calibration controlled entirely from the GUI, start the processor
without automatic zeroing, then open the live GUI:

```bash
python -m utils.publishers.ATI_processing_node --ros-args -p bias_on_start:=false
python -m utils.gui.study_gui
```

Run these in separate terminals after starting both acquisition
nodes. Click **Force bias** in the advisor; subsequent zeroing uses the same
button without restarting either acquisition node. Restart both the processor and
GUI after updating to load the matching request/status protocol.

Live trials and angle measurements also require a fresh active bias snapshot
from the processor, including all three six-axis offsets. This applies even when
the optional finger-force requirement is unchecked. Restart the processor and
GUI together after updating. At recording start the GUI archives the active bias;
it does not request a new calibration automatically for each trial.

### Topics and Timing

The acquisition topics are
`/ERIE_Manipulation/acquisition/wrench_s1_uncorrected`,
`wrench_s2_uncorrected`, and `wrench_s3_uncorrected` under the same prefix. Each
`Float64MultiArray` contains `[Fx, Fy, Fz, Tx, Ty, Tz, source_timestamp_sec]`, in
N, N-mm and Unix seconds. These are ATI-calibrated values, not voltages. They have
no local bias subtraction or TF transformation. The processor
preserves that source timestamp in all outputs; it never replaces it with Linux
receipt time. Current source timestamps represent acquisition-host read completion,
not hardware clock timestamps or guaranteed simultaneous hardware sampling.

The normal pipeline has **six data topics**, plus the processing-status topic:


| Topic pattern                                          | Payload                                          | Meaning                                                              |
| ------------------------------------------------------ | ------------------------------------------------ | -------------------------------------------------------------------- |
| `/ERIE_Manipulation/acquisition/wrench_sN_uncorrected` | `[Fx, Fy, Fz, Tx, Ty, Tz, source_timestamp_sec]` | Raw ATI-calibrated force and torque together, before bias correction |
| `/ERIE_Manipulation/force/force_sN_fingerN`            | `[Fx, Fy, Fz, source_timestamp_sec]`             | Bias-corrected force rotated into finger axes                        |
| `/ERIE_Manipulation/force/processing_status`           | JSON string                                      | Bias readiness, offsets, transaction identity and errors             |

`N` is 1 (thumb/NI-DAQ), 2 (middle/NI-DAQ), or 3 (index/LabJack).
The redundant `force_sN_raw` and `wrench_sN_fingerN` outputs have been removed.
The central processor retains all six bias components for Raw display correction
and offline analysis, but calculates and publishes only the three finger-force
components. No transformed torque or zero torque placeholders are published.

On Windows, acquisition publishers use the high-resolution UTC system clock
`GetSystemTimePreciseAsFileTime`, including on older Python versions whose
`time.time()` clock can repeat across adjacent samples. Linux uses its regular
system clock. Neither path fabricates increasing timestamps, so actual clock
steps remain visible. Update the Windows repository and restart NI-DAQ to load
this timestamp fix; no Python/ROS environment upgrade is required.

The processor distinguishes duplicate timestamps from timestamps that move
backwards, reports their values, and rejects either case. Warning messages are
throttled at one shared logging call site to at most once every five seconds;
that interval does not indicate the actual rejection rate or imply only the
named sensor is affected. For recurring warnings, check the source clock and
confirm each acquisition topic has exactly one publisher with
`ros2 topic info /ERIE_Manipulation/acquisition/wrench_s1_uncorrected -v`.

Windows and Linux must still have synchronized system clocks and a shared ROS 2
domain/network. Stale/future timestamps and duplicate/out-of-order samples are
rejected. The processor retries source-time TF lookups using bounded queues;
missing TF suppresses transformed force while hardware Raw acquisition continues.
TF waits within the default **500 ms** sample-age limit are normal and produce
no warning. The processor retries the original ATI timestamp as tracking data
arrives. Samples older than that limit are discarded with a throttled warning;
set `TF_WAIT_TOLERANCE_MS` in [gui_config.py](docs/user_study_docs/gui_config.py)
to change this limit. Restart the central ATI processing node after editing it.
An explicit ROS `max_sample_age_sec` parameter takes precedence over the file;
the configured milliseconds are otherwise converted to seconds automatically.
The retained `force_sN_fingerN` topics keep their four-value force-only schema.
Restart the processor and GUI together to remove the obsolete publishers and
load the matching subscriptions and CSV schemas.
Open the GUI with `python -m utils.gui.study_gui` to request or monitor calibration.

Central calibration files are saved only on Linux at
`utils/sensor_bias/bias_csv/Central_ATI_Bias.csv` and
`utils/sensor_bias/bias_json/Central_ATI_Bias.json`. The CSV is headerless with
columns `sensor_id, source_timestamp_sec, Fx, Fy, Fz, Tx, Ty, Tz`; JSON includes
all three offsets, sample counts, common time window and units. Existing saved
calibrations are not automatically loaded. To wait for a manual first request,
start the processing node with `--ros-args -p bias_on_start:=false`.

Existing NI-DAQ, LabJack and central bias CSV/JSON files are kept together under
`utils/sensor_bias/`. Restart the central processing node after this path change
so future calibrations use the new directory. Per-trial `force_pose_biases.json`
snapshots remain beside their GUI recordings under `User_Study_Data/`.

Central parameters include `bias_time_sec` (5.0), `bias_warmup_sec` (0.5),
`bias_timeout_sec` (15.0), `bias_min_samples` (30 per sensor),
`bias_max_gap_sec` (0.5), `max_sample_age_sec` (from `TF_WAIT_TOLERANCE_MS`,
default 0.5 seconds) and `max_tf_age_sec` (1.5).
The timeout must exceed warmup + measurement window + maximum sample age. For a
10-second measurement window, use:

```bash
python -m utils.publishers.ATI_processing_node --ros-args -p bias_time_sec:=10.0 -p bias_timeout_sec:=25.0
```

### Optional Object-Origin Processing

The [object-origin publisher](#standalone-csv-recording) subscribes directly
to the combined Raw acquisition topics and processing status, subtracts
the current six-axis bias locally, then uses force and torque for its
contact-geometry calculation. It waits when bias status is missing, busy
or stale. Set `diameter_mm` to the object being used (`50` or `80`).

The central processor subtracts each sensor's bias before transforming its
three force components. Zero scans are valid; nonfinite readings and
LabJack's skipped-scan markers are excluded. Central collection deadlines
use monotonic time. Calibration files are staged, with recovery of the
previous files attempted on a handled replacement failure.

### Standalone Recorder Options

See [Standalone CSV Recording](#standalone-csv-recording) for commands.
Here `-s` selects object diameter; in the rotational-alignment commands,
`-s` selects the sensor number.


| Argument                 | Meaning                                                             |
| ------------------------ | ------------------------------------------------------------------- |
| `-u`, `--user-number`    | Participant number                                                  |
| `-s`, `--diameter-mm`    | Object diameter:`50` or `80`                                        |
| `-t`, `--task-performed` | `roll`, `pitch`, `yaw`, `finger_gating`, or `single_fg`             |
| `-tn`, `--trial-number`  | Trial number                                                        |
| `--duration-sec`         | Recording duration; default`30`, or `0` until Ctrl+C                |
| `--data-root`            | Override the default repository`data/` directory                    |
| `--flush-every`          | Flush CSV files after this many samples; default`25`                |
| `--sensor-subfolders`    | Put each finger's CSV in a separate sensor folder                   |
| `--overwrite`            | Delete the existing trial folder before recording; otherwise append |

Default data and calibration paths are resolved from the repository location, independent of the working directory. The module commands above still require the repository root on Python's module search path. An explicitly supplied relative `--data-root` is relative to the working directory.

## GUI Workflow

See the [startup commands](#launch-before-the-live-gui) for live mode or [Demo GUI](#demo-gui) for simulation.

The GUI sets `OPENBLAS_NUM_THREADS=1` before loading NumPy in both live and demo modes. This reduces CPU contention between 3D rendering and sensor callbacks. Publishers started in separate terminals keep their own settings.

The GUI opens separate researcher and participant windows. Demo mode runs with Tkinter, NumPy and Pillow on a graphical desktop, generates simulated force/torque and tracking data, and saves it under `User_Study_Data/demo/` by default. Live mode uses the central processor's output and the Polhemus TF stream. The GUI records its own data. The standalone recorders are optional for this workflow.

In **demo mode**, the advisor has a **DEMO · DATA SAVING** row directly below the User ID / Trial controls at the top. Its **Save data (CSV + metadata)** checkbox is checked by default. Uncheck it to test the complete workflow without creating session folders, CSV files, or metadata files. The choice applies to the next practice or measured trial and is locked during preparation, measurement, and saving; it can be changed during rest. The interface labels demo trials with recording disabled as **DEMO PREVIEW**. Live practice and measured trials always record data. Restart the GUI after updating the code, using `python -m utils.gui.study_gui --demo`, to load the current interface.

Demo participants can use **Space** to move through stages quickly: during the pickup countdown it advances to the neutral countdown; during the neutral countdown it starts the trial immediately; during cycle counting it finishes the trial as `demo_skipped`; during rest it skips the remaining rest and opens the next preparation countdown. Each press advances one stage, so holding Space does not skip multiple stages. Saving still finishes before progression. Recorded demo trials retain the actual completed cycle count and store `demo_cycle_count_skipped: true` for skipped counting; skips never fabricate completed rotations. In live/formal mode, Space can skip rest only; preparation includes the full configured pickup and neutral stages, and trials still require all configured cycles.

Press **Ctrl+C in the GUI's terminal** or close either the advisor or participant window to end the session and close both windows. The GUI stops recording, processes the remaining recorded orientations, writes all queued CSV rows and final trial metadata, and waits for its recording/acquisition workers and ROS resources to close before destroying the windows. Repeated Ctrl+C presses during saving do not interrupt this cleanup. SIGTERM follows the same save path. An unfinished trial receives `result: "interrupted"` for Ctrl+C, `"terminated"` for SIGTERM, or `"closed"` for window closure; already completed trials keep `"completed"`. Interrupting the countdown creates no trial recording. The terminal reports the saved directory or any save error.

Publishers and recorders started in separate terminals remain independent processes; stop them in their own terminals when finished. The GUI does not own or stop them.

The **User ID** selector lists the users in [user_set_assignments.json](docs/user_study_docs/user_set_assignments.json). Selecting a user loads that user's assigned sets from [task_sets.json](docs/user_study_docs/latin_square_design/task_sets.json), preserving the assigned-set list, object-block order, and each block's `tasks` list. An invalid assignment blocks recording.

In live mode, opening the GUI or selecting a user loads the first unfinished trial in that user's current sequence. The advisor can still select a trial manually. After a successful save, **Space** advances to the first remaining trial, skipping completed recordings. An interrupted trial starts again at zero cycles after fresh calibration and preparation. The previous attempt moves to `Archive/` when the new recording starts. Once every trial is complete, the participant sees a completion message. To record again after reopening a completed study, select a trial explicitly. Demo mode starts at the first trial and leaves live progress unchanged.

[Trials_lookup.csv](docs/user_study_docs/Trials_lookup.csv) defines each referenced trial through `Trial_Reference_Number`, `Status`, `Diameter`, `Task`, and `Trial_Number`. The current assignments each contain 80 formal trials and 8 practice trials, covering 50 mm and 80 mm objects. References retain their leading zeros: formal references are `00`–`79`, and practice references are `P00`–`P07`. Each task/diameter group has ten formal repetitions. The GUI displays progress within the selected user's sequence and keeps the lookup reference visible. Trial counts come from that user's assigned lists.

### Trial Sequence

Practice and formal trials follow the selected user's set order. The completed trial determines the rest duration. Changing tasks has no effect on the timer. Switching objects takes priority over all trial rests.

Before each live practice or formal trial, complete a new **Force bias** and all three **finger frame biases**. The participant then presses **Space** or the advisor selects **Start trial**. After pickup and neutral preparation, each automatic cycle follows **neutral → either side → neutral → opposite side → neutral**. The participant can choose either starting direction on every cycle. The advisor can adjust **Neutral ±°**. There is no movement-range measurement or target-angle setting.

Finger gaiting (`G`) and yaw share the object-Z angle and automatic cycle sequence. Each has its own neutral band. During a gaiting trial, the researcher can also credit a cycle with **+1**. This clears the unfinished automatic sequence and preserves the angle reference.

During an active rotation practice, the advisor can click **Reset neutral** beside
the four neutral settings to use the current fresh Sensor 4 orientation as the new
neutral. The measured angle returns to zero while **completed cycles are
retained**. The digital twin keeps its pickup display reference. The unfinished
cycle starts again from the new neutral. The same
practice recording and timer continue. This control is available in live and demo
practice, including finger gaiting. It is disabled during preparation,
measured trials, tracking loss and the mandatory recalibration after a release. Recorded practices
retain the original baseline in metadata and append each reset to `neutral_reset_events`,
with a `neutral_reset` marker in `rotation_progress.csv`.

The advisor's **Restart trial** button repeats the currently selected trial during
preparation, recording, rest, or after it finishes. During recording, the GUI first
stops acquisition into that attempt, saves all accepted rows with result
`restarted`, and waits for its files to close. It then moves that exact attempt
folder intact into the task's `Archive/`. Restarting a finished attempt preserves
its existing result and data. Archive collisions receive a unique suffix; an
archive failure stops the restart and leaves the data available for review.
The current trial remains selected, completed cycles reset to zero, and pickup
and neutral preparation begin again.
A restarted live practice or measured recording needs new advisor Force bias and
all three finger frame biases before it can start; restarting only an unfinished
preparation retains its unused calibration approvals.
Demo previews restart without creating archive folders or files.

### Cycle Quality

Only successful cycles count toward the practice or formal trial target.
Edit [gui_config.py](docs/user_study_docs/gui_config.py) and restart the GUI
to change the quality thresholds.

#### Finger contact during Roll, Pitch and Yaw

Keep the thumb, index finger and middle finger on the object throughout each
cycle. The GUI computes each finger's `F_total = sqrt(Fx² + Fy² + Fz²)` from
the bias-corrected force components. While the object is held, one valid
sample at or below `MICRO_GAIT_FORCE_THRESHOLD_N` (default **0.10 N per finger**)
immediately fails the current cycle. This check uses fresh readings from all
three fingers and catches brief contact losses between screen updates.
Finger gaiting allows individual fingers to lift. Sensor 4-only tests have no
force input. Both skip this check.

After a contact loss, **set the object down, release it fully, then pick it up
again**. Restoring pressure with just the lifted finger leaves counting paused.
Automatic counting, **Cycle +1** and practice **Reset neutral** stay disabled
until the [release and pickup sequence](#object-release) finishes. Recording
continues and earlier successful cycles remain credited.

While the GUI waits for release, `rotation_progress.csv` uses the phase
`awaiting_release`. The failed attempt in `trial_metadata.json` has
`failure_reason` set to `micro_finger_gaiting`. Its `low_force` entry records
the finger, force in newtons and force source timestamp. The attempt ends at
the last pose received before contact loss. This can be the starting pose if
the finger lifts before the next pose arrives. The elapsed end time records
when the force event arrived. Each trial's `rotation_cycle_quality` records
`micro_gait_enabled` and `micro_gait_force_threshold_n`.

#### Axial error

The current configuration uses 45° and 40%. The following example uses the
fallback thresholds for older configurations.

```python
AXIAL_ERROR_THRESHOLD_DEG = 30.0
AXIAL_ERROR_MAX_EXCEEDANCE_RATIO = 0.20  # 20 percent
```

In this example, a cycle fails when more than 20% of its valid axial-error samples are
strictly above 30°. Exactly 30° is within the angle threshold, and exactly 20%
passes. The angle threshold accepts 0–90°; the ratio accepts 0–1. The denominator
contains only samples with a defined axial error; low-motion, unavailable, and
duplicate samples are excluded, so pauses cannot dilute the error fraction.
With no valid error samples, the ratio is unavailable and this rule does not
reject the cycle. The GUI evaluates quality on the final return to neutral,
regardless of which side the participant reached first. A cycle starts at the
first neutral sample that arms counting or at the preceding cycle's completion.
The completion sample contributes to the ending cycle only. Tracking interruptions,
object release, and practice neutral resets discard unfinished cycle statistics.
Automatically counted finger-gaiting cycles use this rule too. Manual **+1**
credits do not use this rule.

Axial-error failures leave recording active and all force, orientation, progress, and
axial-error CSV streams continue. The participant window displays "Cycle not
counted" with the off-axis angle threshold, measured sample percentage, allowed
percentage, and a prompt to try again. This reason remains until the next
successful cycle; in live mode, tracking-loss and object-release warnings take priority.
`rotation_progress.csv` marks their completion
with phase `cycle_failed`. At save time, `trial_metadata.json` includes
`failed_cycles` with each failed cycle's source and trial-elapsed start/end
timestamps, valid/exceeding sample counts, and exceedance ratio. `cycle_results`
retains automatic attempts including early contact failures, `attempted_cycles` includes automatic
attempts and manual credits, and `completed_cycles` includes successful automatic
cycles and manual credits. `manual_cycles` records the number of **+1** credits.
The applied thresholds and sample policy are saved under `rotation_cycle_quality`
in session and trial metadata.

### Participant Display and Preparation

The participant window has a white background and displays trial/task information, overall progress, the object mesh, and only the current target axis. The instruction row shows the next rotation phase; no five-step sequence strip is displayed. The selected 50 mm or 80 mm mesh follows sensor 4 orientation relative to the reference captured when pickup preparation starts, converted using the configured sensor-to-object mounting relationship. Roll, pitch, and yaw show only the object's moving X, Y, and Z axis respectively; the other two axis arrows and labels are hidden. Finger gaiting shows only the moving Z axis because its gaiting movement is around object Z. The curved rotation arrow is dashed for finger gaiting and solid for yaw, roll, and pitch. The highlighted target axis stays solid and follows the object as the participant adjusts their wrist. This display applies to practice, preparation, and measured trials as applicable, and updates when the selected task changes.

With the participant window focused, press **Space** to start the selected trial once its start requirements are met. After completing the configured number of cycles and saving the data, the participant automatically enters a rest period. In either mode, press **Space** during rest to skip its remainder; the next preparation countdown starts only when its requirements, including new advisor Force bias and all three finger frame biases for a live practice or measured trial, are satisfied. When rest finishes naturally, press **Space** when ready to proceed. If Force bias is still required, the participant display asks them to wait for the researcher. Every start first shows **Pick up the object**, then **Hold the object at neutral**, each with a circular countdown. Their durations come from `PICKUP_SEC` and `HOLD_NEUTRAL_SEC` in `gui_config.py`, defaulting to **10 seconds** and **5 seconds**. A fresh orientation baseline is captured only after both stages finish; pickup motion contributes no trial data. This applies to practice and measured trials, using either Space or the advisor's Start button. The advisor can cancel preparation during either stage. In live mode, Space is ignored during preparation, recording, and saving; holding Space does not submit repeated requests. Early stops and save errors require the researcher to select or restart a trial. After the last trial, the participant sees a completion message.

The current [gui_config.py](docs/user_study_docs/gui_config.py) uses these
preparation times. Restart the GUI after editing them.

```python
PICKUP_SEC = 10
REGRASP_SEC = 5
HOLD_NEUTRAL_SEC = 3
```

All three durations are positive and finite, in seconds. Fractional values round
up to whole seconds. Older files without a neutral hold setting use 5 seconds.
`PICKUP_SEC` applies at trial start and `REGRASP_SEC` applies after a release
during recording. Both lead into the same neutral hold. Session and trial
metadata record the initial durations under `preparation_seconds` and the time
to adjust the grip under `regrasp_sec`.

During pickup and neutral preparation, the countdown appears in the upper-right
corner beside the live digital twin. The twin follows fresh Sensor 4 orientation relative to a display
reference captured when preparation starts, using the configured object mounting.
Missing or stale tracking holds the last displayed orientation and marks it as
unavailable. Preparation motion contributes no cycle counts or recorded
measurements. At the end of neutral preparation, the current orientation becomes
the trial's measurement neutral. The digital twin continues in the same pickup
frame without re-zeroing when recording starts. Its display reference resets only
when a new pickup preparation begins, including after a trial restart. Selecting
a trial, cancelling preparation, resetting practice neutral, and recovering
tracking keep the existing display reference.

#### Rest between trials

Set rest durations in seconds in [gui_config.py](docs/user_study_docs/gui_config.py). The GUI applies one interval after a completed trial finishes saving. With `formal_block_size = 20`, every 20th formal trial gets a longer break unless the object changes or the study ends. The count follows the formal trial number on the participant display and excludes practice trials.

| When the break occurs | Setting | Rest |
| --- | --- | --- |
| After a practice trial, including the last practice before formal trials | `practice_trial_rest = 90` | 90 seconds |
| After formal trials 20 and 60 | `formal_block_rest = 120` | 2 minutes |
| When switching objects after formal trial 40 | `objects = 300` | 5 minutes |
| Between all other formal trials | `formal_trial_rest = 30` | 30 seconds |

There is no rest before the first trial or after formal trial 80. Each current schedule includes 8 practice breaks, 76 regular formal breaks, 2 extended breaks and one object change, totaling **59 minutes** if all breaks run in full.

During rest, the participant sees the next trial's movement demonstration on
the left, below the trial details, and the circular countdown on the right.
The animation follows the next scheduled task and object size, including
when resuming a session. It loops at the GIF's original speed until the
participant leaves the rest screen. Roll, Pitch and Yaw use their individual
GIFs in [50mm](docs/images/50mm/) and [80mm_demo](docs/images/80mm_demo/).
Finger gaiting uses the cropped demonstrations with finger movements for
[50 mm](docs/images/50mm/50mm_gaiting_with_fingers_cropped.gif) and
[80 mm](docs/images/80mm_demo/80mm_gaiting_with_fingers_cropped.gif).
If a cropped file is missing, the GUI uses the corresponding original with
fingers. An unavailable demonstration leaves the rest timer running.

The circular timer shows the remaining whole seconds. When it reaches zero, the participant sees the Space prompt once the next trial's start requirements are met. Advisor trial-start and navigation controls wait until rest ends or the participant skips it with Space. Ctrl+C still saves and closes normally.

Restart the GUI after edits. Use a positive integer for `formal_block_size`. A duration of zero skips the corresponding rest and fractional seconds round up. The GUI also accepts a separate file through `--gui-config PATH` or its alias `--rest-config PATH`. Files without `formal_block_rest` keep the regular formal rest at block boundaries. For older files, the GUI reads `tasks` as `practice_trial_rest` and `trials` as `formal_trial_rest`. Use one naming scheme per file. Session metadata records the block size and rest durations.

#### Cycle targets

The current [gui_config.py](docs/user_study_docs/gui_config.py) sets `formal_target_cycles = 5` and `training_target_cycles = 20` for formal and practice trials, respectively. Each value must be a positive integer. Restart the GUI after edits. Omitted values default independently to 20. Progress displays use the current trial's target. Session metadata records both configured values, and each trial records its actual `target_cycles`.

Set the neutral band for each task in [gui_config.py](docs/user_study_docs/gui_config.py)
and restart the GUI. Use a finite, nonnegative number of degrees for
`NEUTRAL_DEG_ROLL`, `NEUTRAL_DEG_PITCH`, `NEUTRAL_DEG_YAW` or `NEUTRAL_DEG_GAIT`.
For example, `NEUTRAL_DEG_GAIT = 3.5` sets the Gait band to −3.5° through +3.5°
and leaves Yaw unchanged. Tasks that reference `NEUTRAL_DEG` or omit their own
setting use the shared value. Older files without any neutral angles use 5°.

The advisor can edit the four **Neutral ±°** fields before starting a trial.
Each edit applies to that task across both object sizes and both practice and
formal trials until changed or the GUI restarts. Session metadata records
`configured_neutral_deg_by_task`. Each trial records its task's configured
value as `configured_neutral_deg` and the actual value used as `neutral_deg`.

The cycle angle sums signed rotations about the moving task axis. Each automatic
cycle starts at neutral. The first movement strictly beyond either edge of the
configured neutral band sets the starting direction for that cycle. With a
5° band, both −5° and +5° are still neutral. The participant must then pass
through neutral, move beyond the opposite edge of the band and return to neutral.
No target angle or hold is required.
Both sequences count, and the starting direction can stay the same or change
on the next cycle.

- **Neutral → positive → neutral → negative → neutral**
- **Neutral → negative → neutral → positive → neutral**

Crossing neutral between adjacent valid angle samples also counts even if neither sample lands inside the band. Transitions follow their order along that sampled movement, so a fast neutral crossing can enter the next direction in the same update. The trial stops automatically at the configured number of successful cycles. Stopping early also saves the recorded data. Tracking interruptions discard an unfinished cycle while retaining completed cycles. The first valid recovered pose establishes a new zero and starts a fresh sequence. Crossings are not inferred across tracking interruptions. Finger gaiting uses the same accumulated object-Z angle and automatic sequence as yaw. Its automatic and manual **+1** credits share the configured cycle target. Either method can finish the trial.

### Object Release

During practice and measured trials, a full release cancels any unfinished
cycle. A cycle that already failed for contact loss stays recorded as one
failure. The GUI detects full release when
`norm(F_thumb) + norm(F_index) + norm(F_middle) <= RELEASE_FORCE_THRESHOLD_N`,
using all three fresh, bias-corrected finger-force vectors. The default threshold
is **0.5 N in total**; edit `RELEASE_FORCE_THRESHOLD_N` in `gui_config.py` and
restart the GUI to adjust it. Opposing force vectors cannot cancel in this sum.
Missing or stale force data is not treated as zero load or as a confirmed pickup.

**Each pickup after a release starts two countdowns.** The total force must
rise above the release threshold. Roll, Pitch and Yaw also require all three
fingers above the individual contact threshold. The participant gets
**5 seconds to adjust their grip** (`REGRASP_SEC`), then holds the object
still at neutral for **3 seconds** in the current configuration
(`HOLD_NEUTRAL_SEC`). The first valid Sensor 4 pose
at or after the second countdown ends sets the new zero for the cycle angle.
Start a full cycle from that position. Releasing again restarts both countdowns
on the next pickup. A tracking or force interruption during calibration
requires a new full neutral hold once the signals recover.

Automatic counting, manual **Cycle +1** and practice **Reset neutral** stay
disabled from release until calibration finishes. This includes finger gaiting.
Completed cycles, the trial timer, the digital twin's display reference and
the accumulated angle are preserved. All data streams continue recording.

Force callbacks retain release/pickup transitions independently of GUI redraws.
The GUI processes them together with poses in receipt-time order, so a cycle
completed before release remains counted. `rotation_progress.csv` marks released
motion as `object_released`, grip adjustment as `object_pickup`, the hold as
`neutral_calibration` and the capture as `neutral_reset`. Trial metadata keeps
the initial `baseline_xyzw` and records
each new baseline in `neutral_reset_events` with reason `object_pickup` or
`practice_reset`. It also stores the threshold, both durations and policy in
`rotation_release_detection`, plus `object_release_count` and
`object_release_events`. A force-transition queue overflow is flagged for review
and requires a confirmed pickup and neutral calibration before counting resumes.

### Advisor Display and Force Waveforms

For example, `80R0` means the 80 mm object, Roll, repetition 0; it is displayed as `Task 1/5`. Both windows start in normal windowed mode. F11 toggles fullscreen in the focused window; Escape exits fullscreen. Move the participant window to its own monitor if needed. Both windows scale their fonts independently with their window size. The digital twin uses the same additional **1.30× uniform display scale** for the 50 mm and 80 mm models, including their reference axes. This display enlargement preserves model proportions and the original rotation origin. Restoring the window size restores its font sizes.

The participant window uses a NumPy Z-buffer to show the nearest surface at
each pixel. Tk draws the task guides and measured axis over the model.
The GUI schedules its next update 50 ms after each tick. Larger windows can
increase rendering time. Acquisition and CSV writing run on separate threads.
The GUI processes queued poses in batches for rotation progress and axis error,
so one display update can cover several recorded samples.

The advisor's three charts show Thumb, Index, and Middle, each with three horizontal finger-force bars labeled Fx, Fy and Fz. Bar length represents absolute magnitude on a fixed **0-to-limit** scale, such as `0-10`: **red means positive**, **blue means negative**, and zero is neutral. All three charts share `FORCE_LIMIT_N` (in N) from `gui_config.py`. Values beyond the limit fill the available bar width while numeric labels and recorded samples retain their actual signed values. Raw torque remains available in the shared waveform plot, scaled using `FORCE_LIMIT_N` and `TORQUE_LIMIT_NMM`. Starting a trial requires fresh sensor-4 tracking and, by default, all three finger-force streams. Interrupted or missing data and recorder queue overflows are flagged for review; stale bars are not presented as current measurements.

The advisor also shows **30-second sliding force/torque waveforms below the bar
charts**. Drag the divider to adjust the two panels' heights. Smaller advisor
windows scroll vertically to keep the plots readable and the controls reachable. Click
**Visualization option** in the waveform panel to select signals. The chooser
has **Thumb**, **Index**, and **Middle** sections; each contains **Raw** and
**Finger transformed** groups. Raw offers Fx, Fy, Fz, Tx, Ty and Tz; Finger
transformed offers Fx, Fy and Fz only. Select at most **three signals in total** across all fingers, Raw,
and Finger transformed groups. At the limit, unchecked signals are disabled
until one selected signal is cleared. **Clear all** resets the selection.
Raw uses the ATI-calibrated, uncorrected acquisition topics in sensor
axes; Finger transformed uses the central processor's bias-corrected three-axis
finger-force topics. No signals are selected at startup; choose them in
**Visualization option**. All selected force and torque signals appear in one
full-width plot with a fixed signed force axis from `-FORCE_LIMIT_N` to
`+FORCE_LIMIT_N`. Torque values in N·mm are displayed as
`torque * FORCE_LIMIT_N / TORQUE_LIMIT_NMM`, using the limits in `gui_config.py`.
For example, with limits of 10 N and 100 N·mm, 50 N·mm appears at the same height
as 5 N. The legend identifies torque traces and their display scaling factor.
Values outside the configured physical limits are clipped in the plot without
changing the samples. Trace colors and the legend identify the selected signals.

The chooser's **Apply force bias to Raw** option starts unchecked and does not
count toward the three-signal limit. It subtracts
the central processor's active six-component sensor offsets from Raw waveforms
for all three fingers. First unload the sensors and complete **Force bias** in
the advisor. Missing or stale bias status shows **Waiting for Force bias**
instead of uncorrected traces while this option is enabled. The current offsets
apply to the whole displayed history, before torque display scaling. This option affects only Raw waveform
display: finger-transformed signals are already corrected, and original Raw
CSV data and source timestamps stay unchanged.

The waveform horizontal axis runs from **0 to 30 seconds**, with the oldest
window boundary at 0 and the newest data at 30. The window follows the GUI
computer's monotonic receipt time and
retains all valid raw/transformed callbacks for the latest 30 seconds, including
while idle or while a signal is unchecked. Selecting a signal can therefore
display its recent history immediately. Plot redraws are limited to 5 Hz and
reduce drawn points while preserving peaks; CSV recording still receives the
full samples and original source timestamps. Demo mode provides the same
visualization controls without hardware. No additional launch script is needed.

### Object Meshes

`utils/object_meshes/` contains only the two final colored models used by the GUI: `50mm.glb` and `80mm.glb`. They retain the six material colors and eleven parts from the original Onshape exports in `docs/mesh_sources/`. Geometry preparation simplifies each part/material region independently and checks topology, material assignments, scene origin, and physical bounds before installing the result. To regenerate either final model:

```bash
python -m utils.gui.glb_prepare docs/mesh_sources/50mm.glb utils/object_meshes/50mm.glb --overwrite
python -m utils.gui.glb_prepare docs/mesh_sources/80mm.glb utils/object_meshes/80mm.glb --overwrite
```

The preparation command saves one final GLB and preserves its source. Preparing dense models requires VTK, available in the system Python environment on this workstation. VTK is only needed for preparation. The GUI uses Tkinter, NumPy and Pillow at runtime. The current loader supports uncompressed GLB geometry with flat material colors. The previous display STLs are archived under `docs/mesh_sources/legacy_display/`. Standalone STL loading and the `utils.gui.mesh_repair` preparation command remain available for legacy models.

The visible target-axis arrow starts at the model's original scene `(0, 0, 0)`, and orientation rotates around this same origin. Camera framing uses a separate display offset; it does not replace the model origin with its bounding-box center. GLB metre coordinates are converted to millimetres while preserving the exported XYZ orientation. Only the highlighted target-axis arrow and label are shown, together with the origin marker and curved rotation cue. Trial metadata records the actual model path and its origin.

### Sensor 4 Testing

To test rotation cycle success using **only live Sensor 4**, set this literal
boolean in [gui_config.py](docs/user_study_docs/gui_config.py), then restart:

```python
DEMO_SENSOR4_ONLY = True
```

```bash
python -m utils.gui.study_gui --demo
```

Start the Polhemus TF publisher in the same ROS 2 environment so the GUI can
receive `polhemus_base -> sensor4`. The NI-DAQ, LabJack and ATI processor are
not required. Both window titles identify **SENSOR 4 TEST**. This mode uses live
orientation without generating simulated poses or force samples. ATI force
bias, the force-stream requirement and force-based object-release detection are
disabled; finger-force charts show **N/A**. Sensor 4 availability, tracking-gap
handling, object mounting, neutral capture and cycle-quality rules remain active.
Select either a practice or measured trial to start directly after pickup
and neutral preparation.
The advisor shows successful, failed and attempted cycles, the success rate
(`successful / completed attempts`, or unavailable before the first attempt),
and the actual loaded angle and sample-ratio thresholds. Interrupted partial
cycles are excluded from completed attempts, as in the normal cycle rules.
Space can start trials and skip rest, but cannot skip preparation or cycle
counting in this mode.

The existing **Save data (CSV + metadata)** checkbox also applies here. Saved
tests go under `User_Study_Data/demo/sensor4_only/` by default (or
`<data-root>/sensor4_only/` when overridden). Metadata identifies
`sensor4_only: true`, `orientation_source: "live_sensor4_tf"`,
`force_source: "disabled"` and disabled release detection. Orientation,
axis-error and progress CSVs contain real tracking-derived data, including
Sensor 4 position in `s4_raw_object_pose.csv`. The three finger-pose CSVs and force CSVs
retain their headers with no data rows, and the bias snapshot states that
force acquisition was disabled. Missing ATI data does not trigger review
warnings in this mode. Unchecking saving runs without creating files.
Set `DEMO_SENSOR4_ONLY = False` to restore the fully simulated demo.
Omitting the setting also defaults to `False`. The setting applies only with
`--demo`; formal/live mode retains all existing force requirements.

### GUI Configuration

GUI configuration options:


| Argument             | Meaning                                                                                                |
| -------------------- | ------------------------------------------------------------------------------------------------------ |
| `--demo`             | Run the configured demo: simulated by default, or live Sensor 4 testing when`DEMO_SENSOR4_ONLY = True` |
| `--data-root`        | Override the save root; live mode defaults to repository`User_Study_Data/`                             |
| `--protocol`         | Override the trial lookup CSV                                                                          |
| `--user-assignments` | Override the JSON mapping from user IDs to assigned set names                                          |
| `--task-sets`        | Override the JSON containing each set's ordered trial references                                       |
| `--gui-config`       | GUI configuration file, defaulting to`docs/user_study_docs/gui_config.py`                              |
| `--rest-config`      | Compatibility alias for`--gui-config`                                                                  |
| `--mesh-dir`         | Directory containing prepared 50 mm and 80 mm GLB models; legacy STL is supported                      |
| `--timezone`         | Time zone used for session and trial folder timestamps                                                 |

Rest durations, acquisition rates, sensor-4 mounting rotation,
TF wait tolerance, and advisor chart limits are configured in
[gui_config.py](docs/user_study_docs/gui_config.py). For example, acquisition, timing and chart
settings can be written as:

```python
NIDAQ_SAMPLE_RATE_HZ = 350.0
LABJACK_SAMPLE_RATE_HZ = 350.0
TF_WAIT_TOLERANCE_MS = 500.0
POSE_RATE_HZ = 200.0
RELEASE_FORCE_THRESHOLD_N = 0.5
MICRO_GAIT_FORCE_THRESHOLD_N = 0.10
FORCE_LIMIT_N = 10.0
TORQUE_LIMIT_NMM = 100.0
```

Each chart limit is a finite positive number. A force limit of `10.0` displays
both +5 N and −5 N as half-length bars, colored red and blue respectively.
Restart the GUI to apply chart or study-setting changes.
`POSE_RATE_HZ` sets the fully simulated demo's update target (default 200 Hz).
Live trials and live Sensor 4 tests subscribe directly to `/tf`. The GUI processes
each valid `polhemus_base` → `sensor1` through `sensor4` transform as it arrives,
independently of display refresh. The GUI computes axial error from queued
Sensor 4 poses. The ATI processor has its own TF buffer for source-time force
transforms. Session and trial metadata set `pose_acquisition_mode` to
`tf_subscription` and `configured_pose_rate_hz` to `null` for live tracking.
Fully simulated sessions use `simulated` and the configured demo rate.
Restart the NI-DAQ or LabJack publisher to apply its changed sampling/publication
rate. Each acquisition computer reads its own repository copy of `gui_config.py`.
Restart `ATI_processing_node` to apply a changed TF tolerance. Its default is
read from the repository's `gui_config.py`; `--gui-config PATH` selects an
alternative file for the GUI only. Configuration files require rest durations and object mounting; missing timing/chart
keys use 500 ms, a 10 N force limit and a 100 N·mm torque limit; missing
acquisition-rate keys use 350 Hz for each device. Session metadata records the
loaded scalar limits, horizontal magnitude display and sign-color mapping,
alongside the configuration path.

Numeric settings and matrix entries can reference earlier values and use
`+`, `-`, `*` and `/`. Define each helper once and use it in a later assignment.
With `import numpy as np`, the reader also accepts `np.radians`, `np.deg2rad`,
`np.sin`, `np.cos` and `np.sqrt` with one numeric argument each. It rejects
other imports and function calls. To adjust the initial view, edit
`DISPlAY_ANGLE` in degrees and restart the GUI. The calculated
`DISPLAY_INITIAL_ROTATION` affects the mesh and guides only.

Edit the 3×3 `SENSOR4_FROM_OBJECT` list to set `sensor4 T_object` for both
object sizes and both live/demo modes. The default matrix
uses `0.8660254037844386` for `sqrt(3)/2`. Session and trial metadata record the
loaded matrix. For three-component vectors, `v_sensor4 = T @ v_object`, with
the default:

```text
T = [[-0.5,      sqrt(3)/2,  0],
     [sqrt(3)/2, 0.5,        0],
     [ 0,        0,         -1]]
```

The optional 4×4 `OBJECT_FROM_SENSOR4` maps points from Sensor 4 to the object
center frame. Use millimetres for both the point and the translation column.
The last column gives the Sensor 4 origin in object coordinates. The loader
requires a proper rotation equal to `T.T` and a last row of `[0, 0, 0, 1]`.
It exposes the read-only matrix as `settings.object_from_sensor4`, or `None`
when omitted. The GUI still uses `SENSOR4_FROM_OBJECT` for rotations and
records the original Sensor 4 pose.

### Orientation and Rotation Feedback

The displayed mesh uses `M = T.T @ R_pickup.T @ Rt @ T`, where `R_pickup` is the sensor-4 rotation at pickup preparation start and `Rt` is its current rotation. Measurement uses its separate neutral reference `C = T.T @ R0.T @ Rt @ T`, with `R0` captured at the end of neutral preparation. Cycle counting uses consecutive poses: `D = C_previous.T @ C_current = T.T @ R_previous.T @ R_current @ T`. Each step's signed twist is measured about the previous object frame's task axis and added to the cycle angle in `rotation_progress.csv`. Thus yaw follows object Z even after object Z has tilted away from its initial direction. Start normally with `python -m utils.gui.study_gui`; no alignment argument is required. Trial metadata stores `object_to_sensor4_matrix`, `rotation_frame: "moving_object"`, `mesh_rotation_frame: "pickup_object"`, the pickup reference in `mesh_baseline_xyzw` and `mesh_baseline_source_timestamp_sec`, and the cycle-angle definition/reset policy. The existing `mesh_to_sensor4_matrix` field holds the same mounting rotation. `baseline_xyzw` still records measurement neutral, and `s4_raw_object_pose.csv` retains the original sensor-4 quaternions and position in `polhemus_base`.

Both windows show **Axis error** during a rotation trial. The participant's angle row shows the cycle angle and neutral band. The participant's digital twin shows the measured rotation axis as a black dashed line through the model origin whenever the latest displayed pose has a valid estimate. The measured axis is drawn above the target frame. The solid arrow marks the target axis. **Accumulated angle** appears in the advisor window and remains recorded in the trial data. Finger gaiting uses a dashed curved arrow around the solid Z axis. It shares yaw's angle summary and axis-error feedback, with a footer identifying automatic and manual counting.

Axis error and accumulated angle use the moving object axes: `D = T.T @ R_previous.T @ R_current @ T` expresses each incremental rotation in the previous sample's object frame. Axis error is `degrees(acos(abs(dot(increment_axis, task_axis))))`, from 0° to 90°; forward and reverse movement along the same axis have equal error. Accumulated angle sums the signed task-axis twist of each valid increment. It follows the motion path and can accumulate measurement noise; returning this sum to zero does not necessarily restore the starting orientation. Sensor 4 measures the total object motion, including motion caused by wrist adjustments.

Axis error is unavailable when the inter-sample rotation is below 0.05°, matching the existing RViz minimum-motion setting. This is a motion threshold, not a calibrated noise bound. Small valid angle increments still contribute to the cycle and accumulated angles. Duplicate timestamps are ignored. A gap above 0.5 seconds, backwards/invalid samples, tracking loss, or a pose-queue overflow breaks the adjacent-sample reference. The cycle angle is re-zeroed at the first valid recovered pose, while the trial's accumulated angle retains the sum of observed intervals and is marked **partial**. Trial metadata records the method, thresholds, accumulated angle, and continuity. Axis error is feedback; cycle progression uses crossings of the local task-angle zones. Finger gaiting measures axis error and accumulated angle about object Z using the same method as yaw.

Trial metadata retains `cycle_detection: "direction_sequence"`, the direction-zone
definition and the applied quality thresholds. New recordings store
`cycle_sequence` as `["neutral", "first_direction", "neutral", "opposite_direction", "neutral"]`.
For each automatic attempt, `cycle_results[].first_direction` records
`"positive"` or `"negative"`. It is `null` if contact loss ends an attempt
before the first exit from neutral.
Older recordings store a fixed positive-first sequence in `cycle_sequence`
and may lack the per-attempt field.

## GUI Data Saving

GUI recordings use a participant/object-size/task/trial structure. Practice and formal recordings share each size/task directory:

```text
User_Study_Data/
├── user_information.csv
└── User01/
    ├── study_progress.json
    ├── SessionMetadata/
    │   └── Session_20261104_170000_123456/
    │       └── session_metadata.json
    ├── 50mm/
    │   ├── Roll/
    │   │   ├── Archive/
    │   │   │   └── Trial0_20261104_170501_123456/
    │   │   ├── Practice_20261104_170300_123456/
    │   │   └── Trial0_20261104_171501_123456/
    │   │       ├── finger_forces/
    │   │       │   ├── thumb.csv
    │   │       │   ├── index.csv
    │   │       │   └── middle.csv
    │   │       ├── raw_forces/
    │   │       │   ├── thumb_raw_force.csv
    │   │       │   ├── index_raw_force.csv
    │   │       │   └── middle_raw_force.csv
    │   │       ├── polhemus_sensors_poses/
    │   │       │   ├── s1_raw_thumb_pose.csv
    │   │       │   ├── s3_raw_index_pose.csv
    │   │       │   ├── s2_raw_middle_pose.csv
    │   │       │   └── s4_raw_object_pose.csv
    │   │       ├── rotation_progress.csv
    │   │       ├── rotation_axis_error.csv
    │   │       ├── force_pose_biases.json
    │   │       └── trial_metadata.json
    │   ├── Pitch/
    │   ├── Yaw/
    │   └── Gait/
    └── 80mm/
        └── Roll/
```

The GUI pads numeric participant IDs to at least two digits when saving. For example, `user00` saves to `User00`, and `user01`, `1`, and `001` all save to `User01`. The user selector keeps the exact IDs from the assignments JSON. Progress recovery and analysis also read existing three-digit folders such as `User000`. When a trial is repeated, the previous attempt stays in its original participant folder under `Archive/`.

The live GUI writes `study_progress.json` in the participant directory. It records the assigned sets, total and completed trial counts, practice and formal counts, completed references in schedule order, the last completed reference, the next reference and code, and `study_completed`. Both next-trial fields are `null` after completion. The file is updated atomically when attempts are archived or saved, including saves during normal shutdown.

The GUI rebuilds the summary from active `trial_metadata.json` files each time it loads a user. This also recovers older sessions and replaces missing or stale summaries. Only a matching live recording with `result = "completed"`, no write error and at least its recorded target cycle count receives credit. Archived attempts and demo recordings are excluded. Starting a new recording of a completed trial removes its credit until the replacement succeeds.

The lookup row determines the rest of the path. `Diameter` selects a folder such as `50mm/`, and `Task` selects `Roll/`, `Pitch/`, `Yaw/`, or `Gait/`. Both statuses save directly in this size/task directory. For `Status: Formal`, trial folders use `Trial_Number` directly, without adding one: the current values produce `Trial0_<timestamp>` through `Trial9_<timestamp>`. For `Status: Practice`, rows have `Trial_Number: NA` and use `Practice_<timestamp>`. New metadata uses `storage_layout_version: 5`, preserves the lookup fields under `trial_lookup`, and records the unmodified formal number under `task_trial_number`. Version 5 groups sensor CSVs into the three subdirectories shown above and names the bias snapshot `force_pose_biases.json`. Existing recordings retain their original paths and layout versions.

Timestamps use `%Y%m%d_%H%M%S_%f` (local date, time and microseconds). When a new recording of the same local trial starts, all previous active folders for that trial move intact into the same size/task directory's `Archive/`. Their CSVs, bias snapshots and metadata are preserved. Different users, trials, sizes and tasks are unaffected. Archive-name collisions receive a suffix such as `_02`; archive failures stop the new recording and attempt to restore already moved folders. Practice and formal attempts are matched separately by their folder prefixes, so rerecording either leaves the other in place. Existing legacy datasets remain in `data/`; new GUI recordings use `User_Study_Data/`.

Each GUI run/user selection writes a separate settings record under `SessionMetadata/Session_<timestamp>/session_metadata.json`, so reopening a participant does not replace prior settings. Session metadata records the user ID, assigned set names, assignment and set file paths, and the ordered trial definitions. Every recorded trial includes `session_metadata_file`, relative to its participant directory (`session_metadata_base: "participant_directory"`), so the reference remains valid after archiving. Demo preview continues to create no participant folders or files.

Practice recordings are saved locally as usual but ignored by Git, including
`Practice_<timestamp>` attempts inside `Archive/` and legacy practice folder
names. Existing tracked practice files are removed from the index only; their
local recordings remain intact. Measured trials remain eligible for tracking.
Demo recordings under `User_Study_Data/demo/` are also ignored.

The finger CSVs in `finger_forces/`, named `thumb.csv`, `index.csv` and `middle.csv`, contain
`source_timestamp_sec, Fx, Fy, Fz`, storing bias-corrected finger-frame force in N.
The matching files in `raw_forces/` are `thumb_raw_force.csv`, `index_raw_force.csv`
and `middle_raw_force.csv`. They contain `source_timestamp_sec, Fx, Fy, Fz, Tx, Ty, Tz`.
They subscribe directly to `/ERIE_Manipulation/acquisition/wrench_sN_uncorrected`
and save ATI factory-calibrated force/torque in each sensor's own axes, with
**no bias subtraction and no coordinate transformation**. Raw torque is in N·mm.
All timestamps remain acquisition-host Unix read-completion times. Existing
seven-column finger recordings are preserved; new finger-force files omit
torque columns rather than filling them with zeros.

At the start of each saved trial, after the countdown, `force_pose_biases.json` records one immutable copy of the active processor's three six-axis bias vectors, calibration metadata, processor identity, bias generation, component order, units and finger-frame calibration under `finger_frames`. The same snapshot is included under `force_bias` in `trial_metadata.json`. Bias vectors use sensor keys `"1"` (thumb/NI-DAQ), `"2"` (middle/NI-DAQ), and `"3"` (index/LabJack), each ordered `[Fx, Fy, Fz, Tx, Ty, Tz]`. Subsequent force-bias operations do not replace an earlier trial's snapshot. A bias change during recording flags that trial for review. Offline ATI-axis correction is `corrected_FT = saved_raw_FT - trial_bias` when the trial used that calibration throughout.

New trial metadata describes the four-column finger data in `finger_force_schema`
and marks Raw data using `raw_force_schema.schema_version: 2`,
`raw_bias_applied: false`, `raw_axes` and `raw_topics`. Earlier recordings,
including their original torque columns or bias-corrected Raw files, are
preserved. Demo recordings identify the bias snapshot as simulated, and demo
preview continues to write no files.

Four pose CSVs in `polhemus_sensors_poses/` store `source_timestamp_sec, qx, qy, qz, qw, x, y, z`:


| CSV                      | Polhemus TF child frame |
| ------------------------ | ----------------------- |
| `s1_raw_thumb_pose.csv`  | `sensor1`               |
| `s3_raw_index_pose.csv`  | `sensor3`               |
| `s2_raw_middle_pose.csv` | `sensor2`               |
| `s4_raw_object_pose.csv` | `sensor4`               |

Positions are in metres relative to `polhemus_base`; quaternions use ROS
`xyzw` order and describe each sensor's orientation in that same frame.
These are the tracked sensor poses, without finger-frame bias, object mounting
rotation, neutral subtraction, or a shift to the object's centre. Each stream
keeps its own TF source timestamps, so rows across files need not align.
The recorder skips duplicate or decreasing timestamps per sensor, invalid poses,
and TF timestamps more than 0.5 seconds away from the ROS clock.
For each live stream, `trial_metadata.json` reports `stream_timing` → stream name
→ `rate_hz` as the number of intervals divided by the elapsed source time.
The pose stream names are `pose_thumb`, `pose_middle`, `pose_index` and
`pose_sensor4`. A missing or insufficient stream has a null rate.
Unavailable sensors leave their CSVs with headers only; no poses are fabricated.
The fully simulated demo generates positions and orientations for all four sensors.
Sensor 4 testing records only Sensor 4 and leaves the three finger-pose files empty.
Trial metadata describes the columns, units and frames in `pose_schema`
(`schema_version: 2`) and records sample counts under `pose_recorded_counts`
with keys `thumb`, `index`, `middle` and `sensor4`. The existing
`orientation_samples` count still refers only to Sensor 4.
Earlier `object_orientation.csv` files retain their original five-column format;
new recordings append `x, y, z` after the quaternion columns.

`rotation_progress.csv` stores timestamps, elapsed time, signed angle, completed cycles, and counter phase. Session/trial JSON files store the experiment settings and recording details.

`rotation_axis_error.csv` stores `source_timestamp_sec, elapsed_sec, step_rotation_deg, step_angle_deg, accumulated_angle_deg, axis_x, axis_y, axis_z, axis_error_deg, continuous, status`. The axis components are expressed in the previous sample's object frame. Unavailable values are blank; `continuous` indicates whether the accumulated angle has an uninterrupted history for the trial. Finger-gaiting trials populate this file using the same object-Z measurements as yaw.

Finger-frame data uses `/ERIE_Manipulation/force/force_s1_finger1` (thumb),
`force_s3_finger3` (index), and `force_s2_finger2` (middle), under the same
`/ERIE_Manipulation/force/` prefix. Torque is retained only in Raw sensor-axis
data. A coordinate rotation can also rotate torque without translation; this
pipeline deliberately outputs only finger force. No `r × F` moment transfer is
performed.

## Sensors and Data

See [Sensor Mapping](#sensor-mapping) for Polhemus sensor 1-4 assignments and ATI interfaces.

Standalone recorder trial recordings are stored in:

```text
data/user_{number}/{diameter}mm/{task}/trial_{number}/
```


| Recorder                                                                | CSV filenames                                                                                      | CSV columns                                    |
| ----------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------- | ---------------------------------------------- |
| [Finger-frame force](utils/recording/force_trial_csv_recorder.py)       | `thumb.csv`, `middle.csv`, `index.csv`                                                             | `source_timestamp_sec, Fx, Fy, Fz`             |
| [Raw sensor force/torque](utils/recording/force_raw_csv_recorder.py)    | `thumb_raw_force.csv`, `middle_raw_force.csv`, `index_raw_force.csv`                               | `source_timestamp_sec, Fx, Fy, Fz, Tx, Ty, Tz` |
| [Object-origin pipeline](utils/recording/object_origin_csv_recorder.py) | `object_origin_thumb_force.csv`, `object_origin_middle_force.csv`, `object_origin_index_force.csv` | `source_timestamp_sec, Fx, Fy, Fz`             |

Raw sensor values are ATI-calibrated and uncorrected. The optional object-origin
pipeline applies the active central bias before its object rotation and
contact-position calculation; its existing output topic and file names are
preserved. GUI and standalone recording now use the same four-column finger-force
and seven-column Raw force/torque formats, with their separate storage layouts.

The standalone Raw recorder writes `raw_force_schema.json` beside its CSVs.
Appending requires the same recorded schema, CSV headers and source topics.
Existing nonempty Raw CSVs without this marker, including older bias-corrected
recordings, require a new trial folder so corrected and uncorrected samples are
not mixed. Existing data is never converted or overwritten automatically.

Legacy datasets may use `data/{rotation axis}/test_{number}/` with `raw_data.csv` and `transformed_data.csv`. Those older combined files contain three consecutive sensor blocks `[Fx, Fy, Fz, Tx, Ty, Tz]`; the transformed torque columns are zero placeholders. The current recorders use the per-finger formats shown above.

## Data Analysis

Start Jupyter from the repository root or `data_process/` and choose a notebook.

- [Single-trial Polhemus force analysis](data_process/single_trial_sanity_check.ipynb)
- [Animate one Polhemus sensor across all trials of a task](data_process/sensor_pose_animation.ipynb)
- [Synchronize finger forces for one participant](data_process/synchronize_finger_forces.ipynb)
- [Single-user PCA of synchronized finger forces](data_process/user_level_synced_force_pca.ipynb)
- [Cross-user variance explained by synchronized force PCs](data_process/cross_user_variance_explained.ipynb)

For the single-trial viewer, synchronization and single-user PCA, set `USER` to the participant folder name, such as `"User00"` or `"Pilot00"`. Use the same ID for synchronization and PCA. The two folders stay separate even when recordings in `Pilot00` still list `User00` in their metadata.

For GUI recordings, open the single-trial Polhemus notebook and run the setup cell. Under **Select a recording**, set `USER`, `DIAMETER_MM`, `TASK`, and `TRIAL` (a task-local number or `"Practice"`). Rerun that cell to switch trials. The viewer reads the active recording under `User_Study_Data/`. Finger forces, rotation angle and valid rotation-axis errors share the Sensor 4 trial time origin. Colored bands mark timed attempts, hatching marks failed attempts and triangles mark grip-release detections. The viewer does not write data files.

For sensor pose playback, set `USER`, `TASK` and `SENSOR` in the animation notebook, run all cells and press **Play**. Both diameters are included by default. Click a trial to inspect its position in millimetres and its `xyzw` orientation in `polhemus_base`. The notebook reads the original recordings without modifying them. No synchronization export is needed.

For batch synchronization, set `USER` and `INCLUDE_PRACTICE` in the synchronization notebook and run all cells. **Each export clears the selected participant's entire directory under `data_process/SyncedData/` first.** This removes stale attempts and any previous practice exports when practice is disabled. Other participants and all original recordings under `User_Study_Data/` stay unchanged.

Each active, completed trial uses the original timestamps of the slowest stream among the three finger forces and Sensor 4 pose. The notebook linearly interpolates forces within the common time interval and saves nine components in a fixed folder such as `data_process/SyncedData/Pilot00/80mm/Roll/Trial0/synced_forces.csv`. Practice uses the folder `Practice`. The participant's `sync_summary.csv` links each output `file` to its original timestamped `source_trial` folder and records rates, reference, row counts and excluded hold intervals.

By default, synchronization removes the hold at the start of each recorded cycle, including after regrasp. The detector estimates motion onset at the midpoint of the first 80 ms window with at least 1.5° of local accumulated angle change in either direction. It removes only initial holds lasting at least 120 ms. Retained timestamps stay on the original trial clock. The PCA notebook applies the same selection in memory to older exports. To include the holds, set `REMOVE_HOLDING = False` in both notebooks and rerun synchronization before PCA.

For task-level PCA, choose `USER` and run all cells after synchronization. The default `DIAMETER_MM = (50, 80)` shows 50 mm and 80 mm side by side. Set it to `50` or `80` for a single diameter. Each diameter has its own PCA fits and held-out comparisons. The score plots use the same task and trial number with each recording's original time axis.

The single-user PCA notebook defaults to `INCLUDE_PRACTICE = False` even when practice was exported. Set it to `True` to include each available practice recording with the same weight as one formal trial. Use `TRIAL = "Practice"` to view its scores. Within each diameter, practice contributes one additional held-out fold if all displayed tasks have a practice recording.

PCA uses successful automatic cycles by default. Set `SUCCESSFUL_CYCLES_ONLY = False` to include failed attempts and time between cycles. The notebook shows variance, signed component weights, trial scores and a separate held-out task comparison. Amber bands on the score and angle plots show the excluded holds.

Section 6 shows a 10 × 10 cross-trial heatmap for each task and diameter. Each row uses the first `CROSS_TRIAL_K` PCs fitted to one formal trial. Each column shows how much of that test trial's centered force variance the row explains. The bold diagonal gives each trial's own cumulative explained variance. Trial numbers stay fixed at 0–9, with gray cells for unavailable comparisons. Practice is always excluded from this section. By default, `CROSS_TRIAL_K` uses the `K` selected in Section 5.

Section 7 runs only when both 50 mm and 80 mm are selected and available. Each task has a 2 × 2 heatmap with training diameters in rows and test diameters in columns. Each fold holds out the same formal trial number at both diameters, fits each basis on the remaining shared numbers and tests both bases on each held-out trial. The two 10 × 10 panels show single-trial transfer from 50 to 80 mm and from 80 to 50 mm. Set `SHOW_CROSS_DIAMETER_TRIALS = False` to display only the summary. `CROSS_DIAMETER_K` defaults to `K` from Section 5.

For **cross-user PCA**, open the cross-user notebook and run all cells. It reads existing synchronized forces and uses the same cycle and hold selection as single-user PCA. It leaves all recordings and exports unchanged. By default, `USERS = None` discovers numbered user and pilot folders in `data_process/SyncedData/`. Set `INCLUDE_PILOTS = False` for automatic discovery of study users only, or set `USERS` to an ordered list of participant IDs.

Within each task and diameter, the notebook holds out one shared formal trial number at a time. The PCs from each row user explain a percentage of the column user's centered test variance. The diagonal uses the same held-out trials for the within-user baseline. The summary averages trial percentages within each condition and gives each condition equal weight. Set `K` for the heatmaps (default 3) and `PAIR` for the two-way breakdown by PC. Practice is always excluded.

### Archived notebooks

- [Multi-trial Polhemus force analysis](data_process/ArchivedNotebooks/serial_polhemus_force_data_analysis.ipynb)
- [Single-trial object-origin pipeline analysis](data_process/ArchivedNotebooks/single_case_object_origin_force_data_analysis.ipynb)
- [Multi-trial object-origin pipeline analysis](data_process/ArchivedNotebooks/serial_object_origin_force_data_analysis.ipynb)
- [Exploratory notebook](data_process/ArchivedNotebooks/test.ipynb)

The archived force analyses and the optional standalone section of the single-trial Polhemus notebook (`RUN_LEGACY_ANALYSIS = True`) read `data/user_{number}/{diameter}mm/{task}/trial_{number}/`. Their synchronized and segmented files remain under `data/`, and exported PCA figures are saved to `data/analysis_results/`.

In the single-trial PCA routines, combined force and torque data is normalized with `StandardScaler` before PCA. Force-only analysis leaves scaling disabled to preserve the physical magnitude relationships.

## Finger Force to Finger Position Frame Calculations

Finger-frame transformations for all three fingers are implemented in
[ATI_processing_node.py](utils/publishers/ATI_processing_node.py).
[NIDAQ_ATI_publisher.py](utils/publishers/NIDAQ_ATI_publisher.py) acquires sensors
1 and 2; [Labjack_ATI_publisher.py](utils/publishers/Labjack_ATI_publisher.py)
acquires sensor 3. Neither acquisition node applies these transformations.

The force chain is `ATI_i -> sensor4 -> sensor_i -> finger`, with zero
translation between each finger sensor and its calibrated finger frame.

To calibrate finger axes, place each finger flat on the platform in the reference
orientation and click its advisor button: **Thumb frame bias**, **Index frame
bias**, or **Middle frame bias**. The platform reference `M` is configured by
`FINGER_FRAME_BIAS_BASE_FROM_FINGER` in
[gui_config.py](docs/user_study_docs/gui_config.py), mapping finger axes into
`polhemus_base`. Its default is `[[0, -1, 0], [1, 0, 0], [0, 0, 1]]`.
Use a finite, orthogonal 3 by 3 matrix with determinant +1, and restart
`ATI_processing_node` after editing it. At the button press, the processor captures a fresh
`R_base_sensor` and stores the fixed offset `C_i = M.T @ R_base_sensor`.
The frame bias buttons are disabled during preparation, recording, saving,
force zeroing, another frame request, and demo mode. Missing or stale tracking
rejects the request and preserves the previous offset.

For each source-time force sample, the processor applies
`F_finger = C_i @ R_base_sensor(t).T @ R_base_sensor4(t) @ R_sensor4_ATI_i @ (F_ATI_i - bias_i)`.
`R_sensor4_ATI_i` retains the installed ATI geometry from
`ati_to_object_rotation()`. The same calibration procedure handles all three
finger sensors, without a separate hardcoded index-finger flip. Raw ATI force
and torque remain in their acquisition frame; processed outputs contain only
`Fx, Fy, Fz, source_timestamp_sec` in the calibrated finger axes.

Finger frame offsets default to identity and all three TF
children are published at startup, aligned with their sensor parents. Force
output can proceed without finger frame bias once force zeroing is ready;
starting any live practice or measured GUI trial requires fresh advisor frame biases
for all three fingers. Advisor status shows `new bias required` for each finger
until its upcoming-trial calibration is confirmed. Practice also requires all
three fresh frame biases. Frame offsets remain active until
recalibrated or the processor exits; a restart
restores identity defaults. Repeat frame bias when calibrated axes are needed
for a new participant or changed sensor mounting. Per-trial
`finger_frame_calibration` metadata and `force_pose_biases.json`
record the active offsets, reference matrix, calibration timestamps, and
generations; generation 0 identifies the identity default. Recalibration detected
during recording flags the trial for review.

The processor publishes the finger children on `/tf_static`:


| Parent    | Child    | Finger |
| --------- | -------- | ------ |
| `sensor1` | `thumb`  | Thumb  |
| `sensor3` | `index`  | Index  |
| `sensor2` | `middle` | Middle |

The TF rotation is `C_i.T`, because TF stores the child's pose in the parent.
All three translations are `[0, 0, 0]`. The children follow their moving sensor
parents. Every successful calibration republishes all calibrated children so
late TF viewers receive the complete set. To inspect the final frame:

```bash
ros2 run tf2_ros tf2_echo polhemus_base thumb
ros2 run tf2_ros tf2_echo polhemus_base index
ros2 run tf2_ros tf2_echo polhemus_base middle
```

The corresponding Trigger services are
`/ERIE_Manipulation/force/frame_bias_s1` (thumb),
`/ERIE_Manipulation/force/frame_bias_s3` (index), and
`/ERIE_Manipulation/force/frame_bias_s2` (middle).

## Finger Force to Object Origin Frame Calculations

Refer to [Object_Origin_ATI_publisher.py](utils/publishers/Object_Origin_ATI_publisher.py).

<b><i><p style="font-size: 16px;">Finger Force 1 & Torque 1 to Object Origin Frame Rotation:</b></i>
<p style="font-size: 13px;">
<b>F<sub>obj_origin₁</sub></b> = R<sub>obj_origin←force</sub>(42°) F<sub>force₁</sub>    </br>
<b>τ<sub>obj_origin₁</sub></b> = R<sub>obj_origin←torque</sub>(42°) τ<sub>torque₁</sub>

<b><i><p style="font-size: 16px;">Finger Force 2 & Torque 2 to Object Origin Frame Rotation:</b></i>
<p style="font-size: 13px;">
<b>F<sub>obj_origin₂</sub></b> = R<sub>obj_origin←force</sub>(42°) F<sub>force₂</sub>    </br>
<b>τ<sub>obj_origin₂</sub></b> = R<sub>obj_origin←torque</sub>(42°) τ<sub>torque₂</sub>

<b><i><p style="font-size: 16px;">Finger Force 3 & Torque 3 to Object Origin Frame Rotation:</b></i>
<p style="font-size: 13px;">
<b>F<sub>obj_origin₃</sub></b> = R<sub>obj_origin←force</sub>(42°) F<sub>force₃</sub>    </br>
<b>τ<sub>obj_origin₃</sub></b> = R<sub>obj_origin←torque</sub>(42°) τ<sub>torque₃</sub>

<b><i><p style="font-size: 16px;">Contact Point Solution (θ, h):</b></i>
<p style="font-size: 13px;">
Given <b>F<sub>object<sub>i</sub></sub></b> = (f<sub>x</sub>′, f<sub>y</sub>′, f<sub>z</sub>′) and <b>τ<sub>object<sub>i</sub></sub></b> = (τ<sub>x</sub>′, τ<sub>y</sub>′, τ<sub>z</sub>′): </br>
φ = atan2(f<sub>x</sub>′, f<sub>z</sub>′) </br>
θ<sub>i</sub> = arcsin( −(l·f<sub>x</sub>′ + τ<sub>y</sub>′) / (R·√(f<sub>x</sub>′²+f<sub>z</sub>′²)) ) + φ </br>
h<sub>i</sub> = H + (τ<sub>z</sub>′ − f<sub>y</sub>′·R·sin θ<sub>i</sub>) / f<sub>x</sub>′
<p style="font-size: 12px;">
where l is the fixed lever offset from sensor origin to object origin, <i>R</i> is the object (cylinder) radius, and <i>H</i> is the sensor origin height offset.

<b><i><p style="font-size: 16px;">Finger Force to Contact Frame Rotation:</b></i>
<p style="font-size: 13px;">
<b>F<sub>contact<sub>i</sub></sub></b> = R<sub>contact←object</sub>(θ<sub>i</sub>) F<sub>object<sub>i</sub></sub>
<p style="font-size: 12px;">
R<sub>contact←object</sub>(θ) =
[ 0   1   0 ;
−cos θ   0   sin θ ;
sin θ   0   cos θ ]

## Error Calculations

For finger to object refer to [relative_rotational_error_node.py](utils/calibration/relative_rotational_error_node.py).</br>
For finger to base refer to [rotational_error_node.py](utils/calibration/rotational_error_node.py).

<b><i> <p style= "font-size: 16px;" > Calibrating Finger Postion Sensor to Object Postion Sensor Rotations: </b></br>
</i> <p style= "font-size: 12px;" > 
<i><b>R<sub>finger←object</sub></b>
=R<sup>T</sup><sub>base←finger</sub>
R<sub>base←object</sub>
<p style= "font-size: 12px;" > 
<b>Error</b>
=tr(
R<sub>finger←object</sub>
)
− 3 </i>
<b><i><p style= "font-size: 16px;" > Calibrating Finger Position Sensor to Polhemus Base Rotations: </b> </br>
</i> <p style= "font-size: 12px;" > 
<i><b>R<sub>error</sub></b>
=R<sup>T</sup><sub>GT</sub>
R<sub>base←sensor</sub> 
<p style= "font-size: 12px;" > 
<b>Error</b>
=tr(
R<sub>error</sub>
)
− 3

## Reference

![Roll, pitch, and yaw reference](docs/images/roll_pitch_yaw.png)
