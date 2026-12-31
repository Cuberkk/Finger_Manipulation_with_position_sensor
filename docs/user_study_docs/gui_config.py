import numpy as np
# Shared GUI, acquisition, and central ATI settings. Define shared values before use.
# This file is read without execution. Restart the affected process after edits.
# With --demo: True uses live Sensor 4 TF only; False simulates all sensors.
# Sensor 4 testing disables ATI bias/release checks. Ignored without --demo.
DEMO_SENSOR4_ONLY = False

# Successful cycles required for measured and practice trials, respectively.
# Use positive integers. Restart the GUI after edits.
training_target_cycles = 20
formal_target_cycles = 5

# Neutral bands for cycle counting, in degrees. Both edges count as neutral.
# Replace NEUTRAL_DEG on the right with a finite nonnegative number to set
# a task independently (e.g. NEUTRAL_DEG_GAIT = 3.5 means ±3.5°).
# Practice and formal trials share these settings. Restart the GUI after edits.
NEUTRAL_DEG = 15.0
NEUTRAL_DEG_ROLL = NEUTRAL_DEG
NEUTRAL_DEG_PITCH = 5.0
NEUTRAL_DEG_YAW = NEUTRAL_DEG
NEUTRAL_DEG_GAIT = NEUTRAL_DEG

# Rest in seconds after the completed trial, even when the task changes.
# The last practice before formal trials gets the full practice rest.
# Switching objects overrides all trial rests. Restart the GUI after edits.
# Use finite nonnegative numbers. Zero skips rest and fractional seconds round up.
practice_trial_rest = 90
formal_trial_rest = 30
objects = 300

# Replace the regular rest after every block of formal trials. Practice does
# not count. The current schedule switches objects after trial 40 and ends at 80.
formal_block_size = 20  # Number of formal trials per block (positive integer).
formal_block_rest = 120  # Seconds after trials 20 and 60 with this schedule.

# Preparation durations in seconds. Use finite positive numbers.
# Fractional seconds round up. Restart the GUI after edits.
PICKUP_SEC = 5        # Initial pickup before recording.
REGRASP_SEC = 5        # Time to adjust the grip after a release during recording.
HOLD_NEUTRAL_SEC = 3   # Neutral calibration after either pickup period.

# Hardware sampling and ROS publication targets, in Hz; finite positive numbers.
# Each publisher reads its local copy at startup. Restart it after rate changes.
NIDAQ_SAMPLE_RATE_HZ = 600.0
LABJACK_SAMPLE_RATE_HZ = 360.0

# Fully simulated demo only. Live runs and Sensor 4 tests use every valid /tf update.
# Set a finite positive demo rate in Hz and restart the GUI after edits.
POSE_RATE_HZ = 200.0

# Maximum ATI sample age while waiting for matching Polhemus TF, in milliseconds.
# Shorter TF waits are retried silently; expired samples are dropped with a warning.
TF_WAIT_TOLERANCE_MS = 500.0

# Cancel an unfinished rotation cycle when the sum of all three bias-corrected
# finger-force magnitudes is at or below this value in N. Recalibrate after pickup.
RELEASE_FORCE_THRESHOLD_N = 0.5

# Roll, Pitch and Yaw only. Fail the current cycle if any one finger's
# bias-corrected F_total (N) reaches this threshold or lower while gripping.
# Require a full release and a new pickup before counting again.
MICRO_GAIT_FORCE_THRESHOLD_N = 0.10

# A completed rotation cycle fails when the fraction of valid axial-error
# samples strictly above AXIAL_ERROR_THRESHOLD_DEG is strictly greater than
# AXIAL_ERROR_MAX_EXCEEDANCE_RATIO. Low-motion and unavailable errors are excluded.
# Angle range: 0-90 degrees. Ratio range: 0-1 (0.20 means 20%). Restart the GUI.
AXIAL_ERROR_THRESHOLD_DEG = 45.0
AXIAL_ERROR_MAX_EXCEEDANCE_RATIO = 0.4

# Positive magnitude limits shared by all advisor bars and waveforms.
# Bars show 0-FORCE_LIMIT_N; waveforms share the signed +/-FORCE_LIMIT_N axis.
# Torque is displayed as torque * FORCE_LIMIT_N / TORQUE_LIMIT_NMM on that axis.
# Bar red indicates positive and blue indicates negative values.
# Force is N; torque is N*mm. Each limit must be a finite positive number.
FORCE_LIMIT_N = 10.0
TORQUE_LIMIT_NMM = 100.0

# Platform reference used by the three finger frame bias buttons.
# v_base = FINGER_FRAME_BIAS_BASE_FROM_FINGER @ v_finger at calibration.
# Use a proper 3 by 3 rotation matrix. Restart ATI_processing_node after edits.
# Without finger frame bias, sensor-to-finger offsets default to identity.
FINGER_FRAME_BIAS_BASE_FROM_FINGER = [
    [0.0, -1.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0],
]

# v_sensor4 = SENSOR4_FROM_OBJECT @ v_object.
# 0.8660254037844386 is sqrt(3) / 2; keep matrix entries as numeric literals.
SENSOR4_FROM_OBJECT = [
    [-0.5, 0.8660254037844386, 0.0],
    [0.8660254037844386, 0.5, 0.0],
    [0.0, 0.0, -1.0],
]

# Optional point transform from Sensor 4 to the object center frame, in mm.
# [x_object, y_object, z_object, 1] = OBJECT_FROM_SENSOR4 @ [x_s4, y_s4, z_s4, 1].
# The upper-left 3 by 3 block must equal the transpose of SENSOR4_FROM_OBJECT.
OBJECT_FROM_SENSOR4 = [
    [-0.5, 0.8660254037844386, 0.0, -1.651],
    [0.8660254037844386, 0.5, 0.0, 2.860],
    [0.0, 0.0, -1.0, 4.572],
    [0.0, 0.0, 0.0, 1.0],
]

# Display-only rotation for both object sizes; restart the GUI after edits.
# Rendering uses camera @ DISPLAY_INITIAL_ROTATION @ live_rotation about the model origin.
# The mesh and task guides rotate together; axis error and accumulated angle are unchanged.
# Use a proper 3 by 3 rotation matrix with literal numeric entries; identity adds no rotation.
DISPlAY_ANGLE = -20.0
cos_angle = np.cos(np.radians(DISPlAY_ANGLE))
sin_angle = np.sin(np.radians(DISPlAY_ANGLE))
DISPLAY_INITIAL_ROTATION = [
    [cos_angle, -sin_angle, 0.0],
    [sin_angle, cos_angle, 0.0],
    [0.0, 0.0, 1.0],
]
