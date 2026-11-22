#!/usr/bin/env python3
"""Read-only DepthAI identity/EEPROM/API report; stdout only.

Run on the Pi with the OAK free of the feature_tracker process. Never flashes,
sets calibration, starts a pipeline, changes services or edits any input file.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import sys


def query(function, *args):
    try:
        return {"ok": True, "value": function(*args)}
    except Exception as exc:
        return {"ok": False, "error": type(exc).__name__ + ": " + str(exc)}


def method_query(obj, name, *args):
    return query(lambda: getattr(obj, name)(*args))


def yaml_on_disk(path):
    p = Path(path).resolve()
    raw = p.read_bytes()
    text = raw.decode()
    result = {"path": str(p), "sha256": hashlib.sha256(raw).hexdigest(),
              "scope": "file on disk; does not prove values already loaded in a running process",
              "body_transforms": {}, "parameters": {}}
    for match in re.finditer(r"(body_T_cam[01]):.*?data:\s*\[([^\]]+)\]", text, re.S):
        values = [float(x.strip()) for x in match.group(2).split(",") if x.strip()]
        if len(values) != 16:
            raise ValueError("Expected 16 values for " + match.group(1))
        result["body_transforms"][match.group(1)] = [values[i:i+4] for i in range(0,16,4)]
    for key in ["estimate_extrinsic", "estimate_td", "td", "imu", "num_of_cam"]:
        match = re.search(r"^" + key + r":\s*([^\n#]+)", text, re.M)
        if match:
            result["parameters"][key] = match.group(1).strip()
    return result


def collect(device, socket_enum, sdk_version):
    report = {"scope": "live read-only device query; no calibration writes or fallback values",
              "depthai_version": sdk_version,
              "mxid": method_query(device, "getMxId"),
              "device_name": method_query(device, "getDeviceName"),
              "product_name": method_query(device, "getProductName"),
              "connected_imu": method_query(device, "getConnectedIMU"),
              "eeprom_areas": {}}
    for area, method in [("user", "readCalibration2"), ("factory", "readFactoryCalibration")]:
        record = {}
        report["eeprom_areas"][area] = record
        try:
            calibration = getattr(device, method)()
        except Exception as exc:
            record.update(ok=False, error=type(exc).__name__ + ": " + str(exc))
            continue
        record["ok"] = True
        record["eeprom"] = method_query(calibration, "eepromToJson")
        record["transformation_units"] = "centimetres for translation; rotations unitless"
        record["transforms"] = {}
        for name in ["CAM_A", "CAM_B", "CAM_C"]:
            socket = getattr(socket_enum, name)
            calls = {}
            record["transforms"][name] = calls
            for use_spec in [False, True]:
                label = "spec_translation" if use_spec else "stored_translation"
                calls[label] = {
                    "useSpecTranslation": use_spec,
                    "imu_to_camera": method_query(calibration, "getImuToCameraExtrinsics", socket, use_spec),
                    "camera_to_imu": method_query(calibration, "getCameraToImuExtrinsics", socket, use_spec),
                }
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mxid", help="Select a specific available OAK; otherwise exactly one is required")
    parser.add_argument("--vins-yaml", help="Also read and hash this existing YAML; no changes are made")
    args = parser.parse_args()
    import depthai as dai
    devices = list(dai.Device.getAllAvailableDevices())
    if args.mxid:
        devices = [d for d in devices if d.getMxId() == args.mxid]
    if len(devices) != 1:
        raise RuntimeError("Expected exactly one available matching OAK; found " + str(len(devices)) +
                           ". Release the camera from feature_tracker or select --mxid; no service was stopped.")
    with dai.Device(devices[0]) as device:
        report = collect(device, dai.CameraBoardSocket, getattr(dai, "__version__", "unavailable"))
    if args.vins_yaml:
        report["vins_yaml_on_disk"] = query(yaml_on_disk, args.vins_yaml)
    json.dump(report, sys.stdout, indent=2, allow_nan=False)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
