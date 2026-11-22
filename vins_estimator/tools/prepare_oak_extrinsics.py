#!/usr/bin/env python3
"""Prepare a NEW, reviewable VINS YAML from an identified OAK runtime report.

No EEPROM writes, active-file replacement, verification declarations or service
changes. Board specifications require an explicit source choice and remain
design estimates, not individually measured calibration. Standard library only.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def transpose(a):
    return [list(row) for row in zip(*a)]


def rotation(r):
    if len(r) != 3 or any(len(row) != 3 for row in r):
        raise ValueError("Expected a 3x3 rotation")
    if not all(math.isfinite(float(x)) for row in r for x in row):
        raise ValueError("Nonfinite rotation")
    rt = multiply(transpose(r), r)
    determinant = sum(r[0][i]*(r[1][(i+1)%3]*r[2][(i+2)%3]-r[1][(i+2)%3]*r[2][(i+1)%3]) for i in range(3))
    if abs(determinant-1) > 1e-4 or max(abs(rt[i][j]-(i == j)) for i in range(3) for j in range(3)) > 1e-4:
        raise ValueError("Invalid rotation; zeros/reflections are not calibration")
    return r


def transform(r, t):
    rotation(r)
    if len(t) != 3 or not all(math.isfinite(float(x)) for x in t):
        raise ValueError("Invalid translation")
    return [list(r[i])+[float(t[i])] for i in range(3)]+[[0.,0.,0.,1.]]


def validate(t):
    if len(t) != 4 or any(len(row) != 4 for row in t) or not all(math.isfinite(float(x)) for row in t for x in row) or any(abs(t[3][i]-(i == 3)) > 1e-8 for i in range(4)):
        raise ValueError("Invalid homogeneous transform")
    return transform([row[:3] for row in t[:3]],[row[3] for row in t[:3]])


def inverse(t):
    validate(t)
    r = transpose([row[:3] for row in t[:3]])
    return transform(r,[-sum(r[i][j]*t[j][3] for j in range(3)) for i in range(3)])


def value(result, name):
    if not isinstance(result, dict) or not result.get("ok") or "value" not in result:
        raise ValueError(name+" unavailable; no fallback calibration is invented")
    return result["value"]


def eeprom(report, area):
    record = report["eeprom_areas"][area]
    if not record.get("ok"):
        raise ValueError(area+" EEPROM unavailable")
    return value(record["eeprom"], area+" EEPROM data")


def camera_transform(data, source, destination):
    graph = {}
    for socket, camera in data["cameraData"]:
        ex = camera["extrinsics"]; target = ex["toCameraSocket"]
        if target == -1:
            continue
        t = transform(ex["rotationMatrix"],[ex["translation"][a] for a in "xyz"])
        graph.setdefault(socket,[]).append((target,t))
        graph.setdefault(target,[]).append((socket,inverse(t)))
    queue = [(source,identity())];seen = set()
    for node, path in queue:
        if node == destination:
            return path
        if node in seen:
            continue
        seen.add(node)
        queue.extend((next_node,multiply(edge,path)) for next_node,edge in graph.get(node,[]) if next_node not in seen)
    raise ValueError("Missing calibrated camera chain")


def input_imu_rotation(q):
    if len(q) != 4 or not all(math.isfinite(float(x)) for x in q) or abs(sum(x*x for x in q)-1) > 1e-6:
        raise ValueError("Invalid runtime IMU quaternion")
    w,x,y,z = q
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]


def derive(report, source):
    if report.get("schema") != "oak-runtime-calibration-v1":
        raise ValueError("Use the updated tracker's .runtime.json report, including its actual rectification and IMU mapping")
    mxid = value(report.get("mxid"),"MXID")
    if not mxid:
        raise ValueError("Device identity is required")
    sensor = report.get("connected_imu",{})
    imu = sensor.get("value") if sensor.get("ok") else None
    # A valid device-stored transform does not require guessing a chip model.
    # The model is mandatory only when selecting a chip-specific board design.
    if source == "board-spec" and imu not in ("BNO086","BMI270"):
        raise ValueError("Board-spec requires an identified BNO086/BMI270, not a guessed sensor")
    user = eeprom(report,"user");geometry = report["geometry"]
    if (geometry.get("width"),geometry.get("height"),geometry.get("primary_camera")) != (640,400,"CAM_B"):
        raise ValueError("Unexpected tracker camera/geometry")
    stereo = user["stereoRectificationData"]
    if (stereo["leftCameraSocket"],stereo["rightCameraSocket"]) != (1,2):
        raise ValueError("Expected CAM_B left / CAM_C right")
    reported = None
    if source == "sdk-report":
        reported = {socket:validate(report["reported_sdk_transforms"]["CAM_"+"ABC"[socket]]) for socket in (0,1,2)}
        for socket in (1,2):
            expected = multiply(camera_transform(user,0,socket),reported[0])
            if max(abs(expected[i][j]-reported[socket][i][j]) for i in range(4) for j in range(4)) > 1e-4:
                raise ValueError("Reported SDK matrices disagree with the available camera chain/direction")
        provenance = report.get("reported_sdk_provenance","User-supplied SDK matrices; EEPROM area and physical report-frame agreement unverified")
        anchor = 0
        anchor_from_imu = reported[0]
    elif source == "board-spec":
        required = dict(productName="OAK-D-PRO-FF",boardName="DM9098",boardRev="R8M2E8",
                        boardConf="IR-C21M08-00",hardwareConf="F1-FV00-BC000",boardOptions=1048580,version=7)
        if any(user.get(k) != v for k,v in required.items()):
            raise ValueError("Board design is pinned to the audited R8M2E8 Pro FF variant")
        spec = json.loads((Path(__file__).parent/"board_specs/OAK-D-PRO.json").read_text())["board_config"]
        sensor = next(s for s in spec["imuExtrinsics"]["sensors"].values() if s["name"] == imu)["extrinsics"]
        anchor = 0
        anchor_from_imu = transform(sensor["rotationMatrix"],[sensor["specTranslation"][a] for a in "xyz"])
        provenance = "DESIGN ESTIMATE: published board IMU anchor plus active user camera calibration; NOT individually measured"
    else:
        selected = eeprom(report,source)
        if any(selected.get(k) != user.get(k) for k in ("productName","boardName","boardRev")):
            raise ValueError("EEPROM identity mismatch")
        if source == "factory" and (dict(selected["cameraData"]) != dict(user["cameraData"]) or
                                    selected.get("stereoRectificationData") != user.get("stereoRectificationData")):
            raise ValueError("Factory/user camera calibration differs; refuse an automatic mixed calibration")
        ex = selected["imuExtrinsics"];anchor = ex["toCameraSocket"]
        if anchor not in (0,1,2):
            raise ValueError("Selected EEPROM has no IMU anchor; inspect factory data or explicitly select board-spec for a design-only candidate")
        anchor_from_imu = transform(ex["rotationMatrix"],[ex["translation"][a] for a in "xyz"])
        provenance = source+" EEPROM stored rotation/translation fields; measurement provenance still requires verification"
    mapping = transform(input_imu_rotation(geometry["raw_imu_to_vins"]),[0,0,0])
    matrices = []
    for socket, rect_key in [(1,"Rrect_left"),(2,"Rrect_right")]:
        camera_from_imu = reported[socket] if reported is not None else multiply(camera_transform(user,anchor,socket),anchor_from_imu)
        if source not in ("board-spec","sdk-report"):
            api = validate(value(report["eeprom_areas"][source]["transforms"]["CAM_"+"ABC"[socket]]["stored_translation"]["imu_to_camera"],"SDK IMU-to-camera"))
            if max(abs(api[i][j]-camera_from_imu[i][j]) for i in range(4) for j in range(4)) > 1e-4:
                raise ValueError("SDK transform and EEPROM camera chain disagree")
        camera_from_imu = [row[:] for row in camera_from_imu]
        for row in camera_from_imu[:3]:
            row[3] *= .01  # cm -> m, translation only
        rectification = transform(geometry[rect_key],[0,0,0])
        matrices.append(validate(multiply(multiply(mapping,inverse(camera_from_imu)),inverse(rectification))))
    return matrices, dict(mxid=mxid,imu=imu,source=source,provenance=provenance,
        verification_required=True,body_from_imu_review_required=True,
        convention="rectified camera -> actual tracker input IMU; metres; no active configuration replaced")


def replace_matrices(template, matrices):
    result = template
    for index, matrix in enumerate(matrices):
        pattern = r"(body_T_cam"+str(index)+r":\s*!!opencv-matrix\s*\n\s*rows:\s*4\s*\n\s*cols:\s*4\s*\n\s*dt:\s*d\s*\n\s*data:\s*)\[[^\]]*\]"
        contents = "[ "+", ".join(format(x,".17g") for row in matrix for x in row)+" ]"
        result, count = re.subn(pattern,lambda m:m.group(1)+contents,result)
        if count != 1:
            raise ValueError("Expected exactly one standard 4x4 body_T_cam"+str(index))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report",required=True,type=Path)
    parser.add_argument("--template",required=True,type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--source",required=True,choices=["user","factory","board-spec","sdk-report"])
    args = parser.parse_args()
    if args.output.resolve() == args.template.resolve():
        parser.error("Output must be a NEW candidate, never the active template")
    audit_path = Path(str(args.output)+".audit.json")
    if os.path.lexists(args.output) or os.path.lexists(audit_path):
        parser.error("Refusing to overwrite an existing candidate or audit report")
    raw = args.report.read_bytes();template = args.template.read_text()
    matrices, audit = derive(json.loads(raw),args.source)
    result = replace_matrices(template,matrices)
    audit.update(report_sha256=hashlib.sha256(raw).hexdigest(),template=str(args.template.resolve()),
                 template_sha256=hashlib.sha256(args.template.read_bytes()).hexdigest(),
                 candidate_sha256=hashlib.sha256(result.encode()).hexdigest(),body_T_cam=matrices)
    # Exclusive create: never overwrite active files, candidates, or symlinks.
    for path,data in [(args.output,result),(audit_path,json.dumps(audit,indent=2)+"\n")]:
        fd = os.open(str(path),os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
        with os.fdopen(fd,"w") as f:
            f.write(data)
    print("Prepared candidate:",args.output)
    print("Provenance:",audit["provenance"])
    print("Not installed. Verify physical axes, lever arm, body_from_imu and timing before using it.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError,KeyError,OSError,StopIteration) as error:
        raise SystemExit("ERROR: "+str(error))
