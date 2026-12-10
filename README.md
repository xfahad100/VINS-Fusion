# VINS-Fusion

This branch is modified to work with Ardupilot and Luxonis OAK-D cameras.

## Status of this branch (`apm_wiki_vnav`, 11 Dec 2026)

Used with the matching branches of [oak_d_vins_cpp](https://github.com/xfahad100/oak_d_vins_cpp/tree/apm_wiki_vnav) (camera and corner tracking) and [mavlink-udp-proxy](https://github.com/xfahad100/mavlink-udp-proxy/tree/apm_wiki_vnav) (link to ArduPilot). Hardware used: OAK-D-PRO, Raspberry Pi 4, Pixhawk 6C with ArduCopter 4.7.2.

Run: `./vins_fusion oak_d.yaml config/navigation.conf` (from `vins_estimator`). Header-only tests: `sh tests/run.sh`.

### What was improved

| Area | Change | Setting |
|---|---|---|
| Input | Sensor packets from the tracker (protocol v2) are checked for length, CRC, sequence and time; bounded queues | |
| Health | Health states with time hysteresis, a reset "generation", and a logged reason for every reset. A stale estimate is not sent as healthy | `config/navigation.conf` |
| Marginalization | `delete[]` fix; parameter blocks held fixed in the solve no longer leave cost in the prior; bounded thread count | |
| Logs | One timestamped log file per run; `VINS NAV` (state, quality, bias, speed) and `VINS_PIPELINE` (queue and processing time) | `log_*` |
| Far scenes | Runs on corners without stereo depth; the depth-corner count may stay low for a set time before it is a fault | `stereo_grace_s` |
| Wrong estimate | Picture check: the estimator's movement is compared with the movement worked out from the stereo corners alone; a lasting disagreement resets the estimator | `vision_check_enforce`, `vision_check_*` |
| Pose jumps | A jump in the output can be held back for a set time instead of resetting at once (off) | `pose_jump_tolerance_s` |
| Drift at rest | Accelerometer-bias anchor. At rest the bias estimate walked to 1.87 m/s^2 and the tilt by 10 degrees in 2 minutes; with the anchor the bias stayed at 0.05-0.16 m/s^2 | `acc_bias_anchor_sigma_mps2` |
| Standstill | A keyframe can be forced after a set time without one (off, not tested on hardware) | `keyframe_max_interval_s` |
| Calibration | `VINS NAV` shows the camera-to-IMU placement in use (`ex_dev_deg`, `ex0`, `ex1`), so `estimate_extrinsic: 1` can be used to check it | |

The largest single improvement was not in this repository: the tracker fed VINS a focal length of 266 px where about 400 px is right (see the tracker's README). Until that was corrected, turning broke the estimate.

### Current limitations

- **A restart must happen at rest.** After a reset VINS initialises as if the vehicle stood still. A restart while moving or turning comes out wrong (a turn rate of 0.36 rad/s was taken for gyro bias). `max_gyro_bias_radps = 0.1` and the picture check now reject such a start, so VINS keeps restarting until the vehicle is still. In flight this means: after a reset there is no VINS position for the rest of the flight (the proxy also does not re-align while armed).
- **Late IMU data resets VINS.** An IMU gap above `max_imu_gap_s` (25 ms) is a fault. The Raspberry Pi stalls for 0.6-2 s at some point in the first 3 minutes after power-on, the tracker then drops the late IMU samples, and VINS resets. Wait 3 minutes after power-on.
- **Every unhealthy moment costs seconds.** After a fault the output stays unhealthy for `recovery_s` (2 s), and the proxy adds its own wait.
- **Fast turns.** Above about 130 deg/s (hand tests) the tracker loses most corners and VINS is unhealthy for a few seconds. About 45 deg/s is the rate that has always worked.
- **Depth range of the camera.** With a 7.5 cm stereo base, depth error grows with the square of distance: about 0.2 m at 5 m, 1.2 m at 12 m and 3 m at 20 m (for a disparity error of 0.25 px). VINS needs `min_stereo` (10) corners with depth. Over open ground from some height there are too few, and in simulation the position was then 2.4 m wrong at 12 m height without any fault being raised.
- **Camera-to-IMU calibration is nominal.** `oak_d.yaml` assumes a square mounting and zero offset; the device stores no IMU extrinsics. VINS's own estimate differs by about 0.4 degrees and 3 cm. The time offset is fixed at 0 (`estimate_td: 0`).
- **Heading is relative** to where VINS started, and was several degrees off the gyro reference at the end of the hand tests.
- **Vibration.** In the one flight the accelerometer-bias estimate rose from 0.19 to 1.66 m/s^2 within 6 s of take-off with the anchor on. Not explained yet.
- **Not tested on hardware:** `pose_jump_tolerance_s`, `keyframe_max_interval_s`, `tracking_break_restart`.
- The settings in `config/navigation.conf` and `oak_d.yaml` are those of one airframe.

Tested so far: bench tests by hand and one outdoor flight of 32 s (8 Dec 2026; 7 s of hover with position hold, ended by a serial-link dropout, not by the estimator). That is not flight qualification.

## 1. Prerequisites
### 1.1. **Ceres Solver**
Tested with 2.1
```
    sudo apt install libceres-dev
```

### 1.2. **OpenCV**
Tested with 4.6
```
    sudo apt install libopencv-dev
```

## 2. Build
```
    cd vins_estimator
    cmake .
    make -j2
```

## 3. Run
```
    ./vins_fusion oak_d.yaml config/navigation.conf
```

## 4. License
The source code is released under [GPLv3](http://www.gnu.org/licenses/) license.

OAK calibration candidates, residual diagnostics and feature-continuity fixes
are documented in [OAK_CALIBRATION.md](vins_estimator/OAK_CALIBRATION.md).
Calibration candidates are separate from the active YAML and do not change
GPS alignment, verification flags or the 5.0 residual limit.

### Processing and marginalization reliability update

Pending images may be coalesced to a fresh frame within the existing sensor-time gap and with complete intervening IMU coverage. `VINS_PIPELINE` reports queue and full processing timing. Marginalization uses the configured solver thread budget and conditions on parameter blocks held fixed in the actual solve. The prior remains in optimization and in the residual health score; acceptance thresholds and calibration are unchanged. Rebuild the complete VINS library after updating.
