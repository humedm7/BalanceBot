"""Compute mass properties from the latest color assembly viewer's CAD tessellation."""
import base64
import csv
import gzip
from hashlib import sha256
import json
from pathlib import Path
import re
from xml.etree import ElementTree
from zipfile import ZipFile

import numpy as np
from scipy.spatial import ConvexHull


ROOT = Path(__file__).resolve().parents[2]
HARDWARE = ROOT / "01 - Hardware"
ASSEMBLY = HARDWARE / "CAD" / "MINI-P5-Complete-Assembly.FCStd"
VIEWER = ASSEMBLY.with_name("BalanceBot-Assembly-Viewer.html")
LEDGER = HARDWARE / "mass_properties.csv"
SIM = ROOT / "04 - Simulation"
ROTOR_INERTIA = 8.2e-6
RADIUS_MM = 45.


def integrate(mesh, offset):
    """Signed tetrahedral volume and first and second raw moments about the axle."""
    vertices = np.array(mesh["v"]).reshape(-1, 3) + mesh["center"]
    if "90 mm wheel" in mesh["label"]:
        radius = np.max(np.linalg.norm(vertices[:, :2], axis=1))
        vertices[:, :2] *= RADIUS_MM / radius
    if mesh["moving"]:
        vertices[:, 1] += offset
    # Undo the Three.js coordinate transform.
    vertices = vertices[:, [0, 2, 1]] * [.001, -.001, .001]
    faces = vertices[np.array(mesh["f"]).reshape(-1, 3)]
    a, b, c = faces.transpose(1, 0, 2)
    vol = np.einsum("ij,ij->i", a, np.cross(b, c))/6
    vol *= np.sign(vol.sum())
    s = faces.sum(axis=1)
    first = vol @ s / 4
    second = (np.einsum("n,ni,nj->ij", vol, s, s)
              + np.einsum("n,nki,nkj->ij", vol, faces, faces))/20
    return vol.sum(), first, second, vertices


def properties(items, mass):
    volume = sum(item[0] for item in items)
    first = sum(item[1] for item in items) * (mass/volume)
    second = sum(item[2] for item in items) * (mass/volume)
    return mass, first, second


def category(mesh):
    section, name = mesh["section"], mesh["id"]
    if section in ("Chassis", "Holders", "Pack", "Switch"):
        return section
    for prefix, result in (
        ("LeftMotor", "motor_1"), ("RightMotor", "motor_2"),
        ("LeftWheel", "wheel_1"), ("RightWheel", "wheel_2"),
        ("LeftCarrier", "driver_1"), ("RightCarrier", "driver_2"),
        ("nano", "nano"), ("imu", "imu"),
    ):
        if name.startswith(prefix):
            return result
    raise ValueError(name)


def extract():
    source = re.search(r'id="meshes">([^<]+)', VIEWER.read_text())[1]
    packed = base64.b64decode(source)
    meshes = json.loads(gzip.decompress(packed))
    with LEDGER.open() as stream:
        ledger = {row["id"]: float(row["mass_kg"]) for row in csv.DictReader(stream)}
    with ZipFile(ASSEMBLY) as cad:
        document = ElementTree.fromstring(cad.read("Document.xml"))
    chassis_property = document.find(
        './/ObjectData/Object[@name="MiniP5Assembly"]/Properties/Property[@name="EstimatedChassisMass"]/Float'
    )
    chassis_kg = float(chassis_property.attrib["value"])
    profiles = {}
    for height, offset in (("low", 0), ("mid", 12), ("high", 24)):
        groups = {}
        sensor_chips = []
        for mesh in meshes:
            if mesh["section"] == "Fasteners":
                continue  # Fasteners are included in the accessory mass allowance.
            if mesh["variant"] and (mesh["variant"] == "high") != (height == "high"):
                continue
            entry = integrate(mesh, offset)
            group = category(mesh)
            groups.setdefault(group, []).append(entry)
            if group == "imu" and mesh["label"] == "MPU-6050 IC":
                sensor_chips.append(entry[1] / entry[0])
        imu_position, = sensor_chips
        frame, holder = (sum(entry[0] for entry in groups[key]) for key in ("Chassis", "Holders"))
        if height == "low":
            density = chassis_kg / (frame+holder)
        masses = {"Chassis": density * frame, "Holders": density * holder,
                  "Pack": ledger["battery"], "Switch": ledger["switch_harness"],
                  **{key: ledger[key] for key in ("motor_1", "motor_2", "wheel_1", "wheel_2", "nano", "imu")},
                  **{f"driver_{i}": ledger[f"purple_{i}"]+ledger[f"red_{i}"] for i in (1, 2)}}
        inertias = {group: properties(items, masses[group]) for group, items in groups.items()}
        body = [entry for key, entry in inertias.items() if not key.startswith("wheel_")]
        m = sum(entry[0] for entry in body)
        c = sum(entry[1] for entry in body)/m
        s = sum(entry[2] for entry in body) - m*np.outer(c, c)
        j = np.trace(s)*np.eye(3)-s
        j[1, 1] -= 2*ROTOR_INERTIA
        wheel = [inertias[name][2][0, 0]+inertias[name][2][2, 2]+ROTOR_INERTIA
                 for name in ("wheel_1", "wheel_2")]
        pts = np.concatenate([entry[3][:, (0, 2)] for name in ("Chassis", "Holders") for entry in groups[name]])
        points = pts[ConvexHull(pts).vertices].round(8).tolist()
        assert min(np.linalg.eigvalsh(j)) > 0 and min(wheel) > 0
        total_mass = sum(entry[0] for entry in inertias.values())
        total_com = sum(entry[1] for entry in inertias.values()) / total_mass
        profiles[height] = {
            "body_mass_kg": m, "body_com_m": c.tolist(), "body_tensor_com_kg_m2": j.tolist(),
            "assembly_mass_kg": total_mass, "assembly_com_m": total_com.tolist(),
            "rotating_mass_kg": ledger["wheel_1"]+ledger["wheel_2"],
            "wheel_axial_kg_m2": wheel, "contact_hull_m": points + points[:1],
            "imu_m": imu_position.tolist(),
            "imu_module_com_m": (inertias["imu"][1]/ledger["imu"]).tolist(),
            "frame_kg": masses["Chassis"], "holders_kg": masses["Holders"],
            "battery_offset_mm": offset,
        }
    payload = {"assembly_sha256": sha256(ASSEMBLY.read_bytes()).hexdigest(),
               "viewer_sha256": sha256(VIEWER.read_bytes()).hexdigest(),
               "ledger_sha256": sha256(LEDGER.read_bytes()).hexdigest(),
               "chassis_density_kg_m3": 1270, "effective_fill": .66, "positions": profiles}
    (SIM / "engine/data/cad/p5.json").write_text(json.dumps(payload, indent=2)+"\n")
    (SIM / "site/robot.json.gz").write_bytes(packed)


if __name__ == "__main__":
    extract()
