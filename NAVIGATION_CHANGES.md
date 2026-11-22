# VINS navigation changes

Use with the matching protocol-v2 proxy and OAK tracker. Build `vins_estimator`
as a normal CMake project using Eigen, OpenCV4 and Ceres 2.0/2.1. Run:

```
vins_fusion /absolute/path/oak_d.yaml /absolute/path/navigation.conf
```

`vins_estimator/config/navigation.conf` configures health and timing limits. The
estimator now sends explicit sensor-time pose/status packets, health states,
quality and reset generations. Sensor inputs are length/CRC/sequence/time checked;
queues are bounded and synchronized. Tracking/solver/bias/continuity failures use
time hysteresis, and old estimates are not republished as healthy during recovery.

Keep your verified camera/IMU calibration. The repository YAML's stereo-midpoint
translations do not prove the physical IMU location. The proxy must establish
GPS heading/local-frame alignment because VINS still has an arbitrary initial yaw.
See the supplied OPERATIONS.md for calibration and bench validation.
