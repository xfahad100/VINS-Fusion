# OAK calibration and correspondence update

This update starts a new feature history when an ID returns after missing an
image observation. It prevents observations being attached to the wrong pose.
It does not reset the estimator, change thresholds, force quality/PoseValid,
or change GPS/MAVLink alignment.

## Device report using the existing tracker connection

At startup, the tracker writes `calibration_report_json` plus `.runtime.json`,
normally `/tmp/oak-calibration.json.runtime.json`. This new report contains:

* MXID and connected IMU model;
* separate user and factory EEPROM reads, preserving missing-data errors;
* IMU/camera transforms for CAM_A/B/C with stored and spec translations;
* the exact computed rectification R1/R2/P1/P2 and actual IMU-remap quaternion.

Nothing is flashed to the camera. Reporting failures log an error and tracking
continues. The report uses the existing device handle; do not open another
Pipeline/Device while the tracker owns the OAK. In an existing Python device
context, `device.getConnectedIMU()` queries the model without another Pipeline.
`readCalibration()` is not the separate `readFactoryCalibration()` API.

## New candidate YAML, never an automatic replacement

From vins_estimator:

```sh
python3 tools/prepare_oak_extrinsics.py \
  --report /tmp/oak-calibration.json.runtime.json \
  --template /absolute/path/to/active/oak_d.yaml \
  --output /absolute/path/to/oak_d.candidate.yaml --source user
```

Use `--source factory` explicitly when its IMU transform is valid and camera
data match the active user calibration. Invalid rotations, absent anchors,
inconsistent camera chains and existing output files are rejected. No active
YAML, EEPROM, service or verification flag is changed. A `.audit.json` file
records input hashes, transformations and provenance.

VINS expects **rectified camera -> actual input IMU**. The conversion includes
the inverse SDK IMU-to-camera transform, centimetres-to-metres translation,
the configured raw_imu_to_vins rotation, and inverse camera rectification.
It does not assume that the input IMU frame is physically FLU just because
the old nominal YAML or proxy mounting example says so.

`--source sdk-report` accepts separately supplied SDK matrices, validates
their direction against the available calibrated camera chain, and retains
the exact provenance. A chip name is not needed to convert a valid API/stored
transform; it is needed to select a chip-specific board design.

`--source board-spec` is an explicit design-estimate option requiring the
identified BNO086/BMI270 and exact audited R8M2E8 Pro FF variant. It uses the
bundled Luxonis OAK-D-PRO.json at commit
`d703b1cd906c4eff36d106135556579cc40be3ff`. It is not individually measured
calibration and never substitutes for missing data without this source choice.

## Mounting and timing review

The supplied device 19443010C144FB4800 matrices imply about a 90-degree
rotation difference under the existing (-z,-y,-x) input remap. The separately
packaged device candidate is therefore a review/bench artifact, not an active
configuration. Correct camera/IMU calibration can reveal an inconsistent
body_from_imu mounting assumption in the proxy. The tool marks that review
as required and does not change either the proxy or input-axis mapping.

Verify SDK report axes, gravity, rotation signs, lever arm and camera/IMU
timing before activating a candidate. td=0 remains unchanged; a shared clock
does not by itself establish zero sensor phase offset. Existing GPS alignment
and source selection remain unchanged.

## Residual diagnostics and tests

`VINS_SOLVER_DIAGNOSTICS=1` in the VINS environment enables optional per-group
visual/IMU/marginalization cost and weighted-RMS diagnostics. It also records
the resolved YAML, solver termination, iteration/time limits and overhead.
It is off by default and never changes the mixed-RMS health limit of 5.0.

Basic suites: `bash tests/run.sh`. Actual FeatureManager and Ceres tests:

```sh
cmake -S tests -B build-geometry-tests
cmake --build build-geometry-tests -j1
ctest --test-dir build-geometry-tests --output-on-failure
```

These are software tests, not hardware calibration or flight validation.
