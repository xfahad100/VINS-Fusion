# VINS-Fusion

This branch is modified to work with Ardupilot and Luxonis OAK-D cameras.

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
    ./vins_fusion oak_d.yaml
```

## 4. License
The source code is released under [GPLv3](http://www.gnu.org/licenses/) license.

OAK calibration candidates, residual diagnostics and feature-continuity fixes
are documented in [OAK_CALIBRATION.md](vins_estimator/OAK_CALIBRATION.md).
Calibration candidates are separate from the active YAML and do not change
GPS alignment, verification flags or the 5.0 residual limit.

### Processing and marginalization reliability update

Pending images may be coalesced to a fresh frame within the existing sensor-time gap and with complete intervening IMU coverage. `VINS_PIPELINE` reports queue and full processing timing. Marginalization uses the configured solver thread budget and conditions on parameter blocks held fixed in the actual solve. The prior remains in optimization and in the residual health score; acceptance thresholds and calibration are unchanged. Rebuild the complete VINS library after updating.
