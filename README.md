# Smartphone Orientation Estimation with EKF

This project implements a quaternion-based Extended Kalman Filter (EKF) for
real-time smartphone orientation estimation. It fuses gyroscope,
accelerometer, and magnetometer measurements streamed from a smartphone and
compares the resulting orientation estimate with the phone/Google orientation
estimate.

The work was developed for the SSY345 Sensor Fusion and Nonlinear Filtering
project. The original project instruction and starter code were provided by
the course; the EKF implementation, sensor updates, outlier rejection, and
result plotting are the student implementation.

## Project Structure

```text
.
+-- src/                    # MATLAB source code and required Java sensor jar
+-- data/                   # Recorded measurement and estimate data
+-- docs/                   # Project report, assignment instruction, figures
+-- archive/legacy-code/    # Local historical task stages, ignored by git
+-- _excluded_from_github/   # Local duplicates/submission artifacts, ignored
```

## Main Files

- `src/filterTemplate.m` - main real-time EKF orientation filter.
- `src/tu_qw.m` - EKF time update using gyroscope angular velocity.
- `src/mu_g.m` - accelerometer measurement update using the gravity vector.
- `src/mu_m.m` - magnetometer measurement update using the magnetic field.
- `src/mu_normalizeQ.m` - quaternion normalization helper.
- `src/Qq.m`, `src/Sq.m`, `src/Somega.m`, `src/dQqdq.m` - quaternion model and Jacobian helper functions.
- `src/q2euler.m` - converts quaternion estimates to Euler angles.
- `src/plotOrientation.m` - plots EKF and Google orientation angle comparison.
- `src/OrientationView.m` - live MATLAB visualization of phone orientation.
- `src/startup.m` - loads `sensordata.jar` for smartphone data streaming.

## Method

The filter state is a unit quaternion:

```text
x = [q0; q1; q2; q3]
```

The gyroscope is used as the EKF time-update input. The accelerometer update
uses the measured gravity direction to correct roll and pitch. The
magnetometer update uses the Earth's magnetic field to correct heading/yaw.

Two simple outlier checks are included:

- Accelerometer updates are rejected when the acceleration norm is outside `9.81 * [0.95, 1.05]`.
- Magnetometer updates are rejected when the magnetic field norm is outside `36 * [0.8, 1.4]`.

The final estimate is compared against the phone/Google orientation estimate
using Euler angle plots.

## How To Run

1. Open MATLAB.
2. Change the working directory to `src/`.
3. Load the Java sensor streaming dependency:

   ```matlab
   startup
   ```

4. Start the filter:

   ```matlab
   [xhat, meas] = filterTemplate();
   ```

5. Start streaming sensor data from the smartphone app after the MATLAB function is running.

The live view shows the EKF estimate and, when available, the Google
orientation estimate. After streaming ends, `plotOrientation` plots the Euler
angle comparison.

## Requirements

- MATLAB
- Java support in MATLAB
- Android smartphone with gyroscope, accelerometer, and magnetometer
- Sensor Fusion smartphone app compatible with `sensordata.jar`

## Data And Documentation

- `data/` contains saved measurement and estimate `.mat` files used during project development and evaluation.
- `docs/orientation.pdf` contains the original project instruction.
- `docs/Project_Report_SSY345_annotated.pdf` contains the project report copy available in this workspace.
- `docs/figures/` contains report figures for selected implementation tasks.

## Notes

The active implementation is `src/filterTemplate.m`.
