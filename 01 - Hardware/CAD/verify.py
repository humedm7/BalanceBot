"""Re-import the CAD and verify the BalanceBot hardware library."""
from csv import DictReader
from decimal import Decimal
from hashlib import sha256
from itertools import combinations, product
from math import hypot, isclose
from zipfile import ZipFile
import json

from build import COMPONENTS, RELEASE, ROOT, Import, Part, document, values
import Mesh
import battery_holders as holders

HANDOFF_HASH = "3eb9b0686904e5cc5af164f54a302a26282bee66450092c74233aa17dc872ec6"
RELEASED_CHASSIS_PARTS = ("SideFrame", "TopBrace", "RearBumper", "DriverTray", "LogicTray")


def near(actual, expected, tolerance=0.005):
    if not isclose(actual, expected, abs_tol=tolerance):
        raise ValueError(f"Expected {expected}, got {actual}")


def bbox(shape):
    bounds = shape.optimalBoundingBox()
    return bounds.XLength, bounds.YLength, bounds.ZLength


def dimensions(shape, expected):
    for actual, target in zip(bbox(shape), expected, strict=True):
        near(actual, target)


def solid_step(path):
    shape = Part.read(str(path))
    if not shape.Solids or not shape.isValid() or any(solid.Volume <= 0 for solid in shape.Solids):
        raise ValueError(f"{path}: STEP did not re-import as valid solids")
    return shape


def inspect_step(path):
    with document() as doc:
        Import.insert(str(path), doc.Name)
        return {obj.Label:obj.Shape for obj in doc.Objects
                if hasattr(obj,"Shape") and obj.Shape.Solids}


def group(parts, prefix):
    return max((shape for name, shape in parts.items() if name.startswith(prefix)),
               key=lambda shape:len(shape.Solids))


def check_holes(shape, diameter, positions):
    centers = [(face.Surface.Center.x,face.Surface.Center.y) for face in shape.Faces
               if isinstance(face.Surface,Part.Cylinder)
               and abs(face.Surface.Axis.z) > .999
               and isclose(face.Surface.Radius*2,diameter,abs_tol=.001)]
    for x,y in positions:
        if not any(hypot(x-cx,y-cy) < .005 for cx,cy in centers):
            raise ValueError(f"Missing Ø{diameter} hole at {(x,y)}")


def board_checks():
    for part in ("nano","imu"):
        path = COMPONENTS/part/"CAD/installed.step"
        shape = solid_step(path)
        d = values(part)
        near(bbox(shape)[2],d["overall_height"])
        parts = inspect_step(path)
        board, pins, strips = (group(parts,label) for label in ("PCB","Header pins","Header strips"))
        near(board.optimalBoundingBox().ZMin,0)
        near(pins.optimalBoundingBox().ZMin,-d["underside_projection"])
        near(pins.optimalBoundingBox().ZMax,d["pcb_thickness"])
        near(strips.optimalBoundingBox().ZMax,0)
        assert len(pins.Solids) == d["pin_rows"]*d["pins_per_row"]
        assert len(strips.Solids) == d["pin_rows"]
        if part=="nano":
            l,w = d["pcb_length"],d["pcb_width"]
            dx,dy = d["mount_pattern_xy"]
            positions = list(product(((l-dx)/2,(l+dx)/2),((w-dy)/2,(w+dy)/2)))
            dimensions(board,(l,w,d["pcb_thickness"]))
            dimensions(shape,(d["overall_length_USB"],w,d["overall_height"]))
            near(group(parts,"USB-C").optimalBoundingBox().ZMax,d["PCB_plus_USB_height"])
        else:
            l,w = d["pcb_xy"]
            positions = d["mount_hole_centers_xy"]
            dimensions(board,(l,w,d["pcb_thickness"]))
            x, y = d["header_first_pin_xy"]
            check_holes(board,d["header_hole_diameter"],[(x+i*d["pin_pitch"],y) for i in range(d["pins_per_row"])])
            near(group(parts,"Board components").optimalBoundingBox().ZMax,d["pcb_plus_components_height"])
        check_holes(board,d["mount_hole_diameter"],positions)


def wheel_checks():
    wheel = solid_step(COMPONENTS/"wheel/CAD/pololu-wheel-90x10mm-black.step")
    wheel_d = values("wheel")
    dimensions(wheel,(11.75,wheel_d["diameter"],wheel_d["diameter"]))
    holes = {(round(s.Center.y,4),round(s.Center.z,4)) for f in wheel.Faces
             if isinstance(s:=f.Surface,Part.Cylinder) and abs(s.Axis.x)>.999
             and isclose(s.Radius,1.5494,abs_tol=.001)}
    assert len(holes)==6
    assert sorted(round(hypot(y,z),3) for y,z in holes)==[6.35]*2+[9.525]*4

    d = values("wheel_hub")
    hub_file = COMPONENTS/"wheel_hub/CAD/installed.step"
    hub = group(inspect_step(hub_file),"Split plastic hub")
    dimensions(hub,(d["flange_xy"][0],d["overall_planar_length"],d["overall_axial_thickness"]))
    check_holes(hub,d["shaft_bore"],[(0,0)])
    pattern = d["mount_hole_centers_xy"]
    check_holes(hub,d["mount_hole_diameter"],pattern)
    check_holes(hub,d["raised_collar_diameter"],[(0,0)])

    parts = inspect_step(ROOT/"Interfaces/motor-hub-wheel.step")
    motor, clamp, rim = (group(parts,label) for label in
                         ("Provisional motor","Split plastic hub","Pololu 90 mm wheel"))
    mating_pattern = [(x,-y) for x,y in pattern]
    check_holes(clamp,d["mount_hole_diameter"],mating_pattern)
    check_holes(rim,3.0988,mating_pattern)
    print("All four hub holes align with the mounted wheel within 0.005 mm.")
    gap = values("motor_wheel_mate")["raised_motor_boss_to_raised_hub_collar_gap"]
    boss_planes = [f.CenterOfMass.z for f in motor.Faces if isinstance(f.Surface,Part.Plane)
                   and abs(f.Surface.Axis.z) > .999 and 280 < f.Area < 310]
    boss_z = min(boss_planes,key=abs)
    near(boss_z,0)
    near(clamp.optimalBoundingBox().ZMin-boss_z,gap)
    near(rim.optimalBoundingBox().ZMin,clamp.optimalBoundingBox().ZMax)
    engagement = motor.optimalBoundingBox().ZMax-clamp.optimalBoundingBox().ZMin
    near(engagement,values("motor")["shaft_projection_from_raised_boss"]-gap)
    assert 0 < engagement < d["shaft_insertion_depth"]
    for a,b in combinations((motor,clamp,rim),2):
        near(a.common(b).Volume,0,.03)
    print(f"Motor/hub nominal raised-face gap: {gap:.2f} mm. Provisional shaft engagement: {engagement:.2f} mm.")


def assembly_checks():
    parts = inspect_step(ROOT/"Interfaces/carrier-and-driver.step")
    pcb, driver, sockets = (group(parts,label) for label in
                            ("Purple PCB","Digital MP65","MP6500 sockets"))
    d = values("purple_carrier")
    l,w = d["pcb_xy"]
    dx,dy = d["mount_pattern_xy"]
    dimensions(pcb,(l,w,d["pcb_thickness"]))
    check_holes(pcb,d["mount_hole_diameter_CAD"],
                list(product(((l-dx)/2,(l+dx)/2),((w-dy)/2,(w+dy)/2))))
    near(driver.optimalBoundingBox().ZMax,d["assembled_height_from_pcb_bottom"])
    near(group(parts,"Underside solder").optimalBoundingBox().ZMin,-d["underside_solder_projection"])
    near(driver.common(pcb).Volume,0,.03)
    near(driver.common(sockets).Volume,0,.03)
    assert len(driver.Solids)==3 and len(sockets.Solids)==2

    battery = solid_step(COMPONENTS/"battery/CAD/installed.step")
    d = values("battery")
    dimensions(battery,d["body_lwh"])
    bounds = battery.optimalBoundingBox()
    near(bounds.XMax,0)
    near(-bounds.YMin,d["exit_from_one_long_side"])
    near(-bounds.ZMin,d["exit_height_from_bottom"])
    parts = inspect_step(ROOT/"Interfaces/battery-with-leads.step")
    pack = group(parts,"Wrapped pack")
    power = Part.makeCompound([group(parts,"Power lead - "+name) for name in
                               ("Wire pair","Sleeve","Powerpole-style plug")])
    charge = Part.makeCompound([group(parts,"Charge lead - "+name) for name in
                                ("Charge cable","Charge housing")])
    for a,b in combinations((pack,power,charge),2):
        near(a.common(b).Volume,0,.03)

    for part in ("battery_power_lead","battery_charge_lead","switch_harness"):
        shape = solid_step(COMPONENTS/part/"CAD/installed.step")
        near(bbox(shape)[0],values(part)["total_length"])
        if part=="switch_harness":
            near(bbox(shape)[2],values(part)["switch_max_height_button"])
    for i in (1,2):
        shape = solid_step(COMPONENTS/f"motor_wire_assembly/CAD/lead-{i}.step")
        d = values("motor_wire_assembly")
        near(bbox(shape)[0],d[f"total_length_motor{i}"])
        plug = group(inspect_step(COMPONENTS/f"motor_wire_assembly/CAD/lead-{i}.step"),"Female connector")
        dimensions(plug,d["connector_lwh"])


def file_checks():
    ledger = list(DictReader((ROOT/"mass_properties.csv").read_text().splitlines()))
    ids = [row["id"] for row in ledger]
    assert len(ids)==len(set(ids)) and ids[-1]=="subtotal"
    for row in ledger:
        assert Decimal(row["mass_g"])/1000 == Decimal(row["mass_kg"])
    assert sum(Decimal(row["mass_kg"]) for row in ledger[:-1]) == Decimal(ledger[-1]["mass_kg"])
    imu = next(row for row in ledger if row["id"] == "imu")
    imu_specs = json.loads((COMPONENTS / "imu/specs.json").read_text())
    assert Decimal(imu["mass_g"]) == Decimal(str(imu_specs["installed_mass_g"]["value"]))
    archive = ROOT/"Sources/BalanceBot_CAD_Handoff_2026-11-24.zip"
    assert sha256(archive.read_bytes()).hexdigest()==HANDOFF_HASH
    with ZipFile(archive) as source:
        assert source.testzip() is None
    with ZipFile(RELEASE) as release:
        for name in RELEASED_CHASSIS_PARTS:
            file = ROOT / "Chassis" / name / f"{name}.step"
            assert file.read_bytes() == release.read(f"STEP/{name}.step")
    manifest = json.loads((ROOT/"Sources/vendor-files.json").read_text())
    for row in manifest:
        if row.get("status")!="link_only":
            assert sha256((ROOT/row["path"]).read_bytes()).hexdigest()==row["sha256"]
    return Decimal(ledger[-1]["mass_kg"])


def holder_checks():
    for upper, name in ((False, "BatteryRail"), (True, "UpperBatteryRail")):
        primary, old_seat = holders.seating_faces(upper)
        for variant, neighbor in (("Low-Mid", 1), ("High", -1)):
            path = ROOT / "Chassis" / name / f"{name}-{variant}"
            shape = solid_step(path.with_suffix(".step"))
            assert len(shape.Solids) == 1
            for side in (-1, 1):
                for row in (primary, primary + neighbor * holders.ROW_PITCH):
                    insert = holders.axial_bore(holders.INSERT_BORE, holders.INSERT_LENGTH, row, side)
                    screw = holders.axial_bore(3, holders.SCREW_LENGTH - holders.FRAME_THICKNESS, row, side)
                    tip = holders.axial_bore(holders.TIP_BORE - .05, holders.TIP_BORE_DEPTH, row, side)
                    near(shape.common(insert).Volume, 0)
                    near(shape.common(screw).Volume, 0)
                    near(shape.common(tip).Volume, 0)
            if upper:
                # Omit the mounting ears when measuring the capture lip.
                inside_ears = holders.FRAME_INNER_Y - holders.EAR_DEPTH - .5
                span = Part.makeBox(20, 2 * inside_ears, 30, holders.V(0, -inside_ears, old_seat - 20))
                lip_tip = shape.common(span).optimalBoundingBox().ZMin
                near(old_seat - holders.SEAT_RISE - lip_tip, holders.UPPER_CAPTURE)
            mesh = Mesh.Mesh(str(path.with_suffix(".stl")))
            assert mesh.isSolid(), path
            near(mesh.BoundBox.ZMin, 0)
            width, length, height = bbox(shape)
            for actual, expected in zip(
                    (mesh.BoundBox.XLength, mesh.BoundBox.YLength, mesh.BoundBox.ZLength),
                    (height, length, width), strict=True):
                near(actual, expected, .15)
            near(abs(mesh.Volume), shape.Volume, shape.Volume * .01)


def main():
    subtotal = file_checks()
    for path in sorted(ROOT.rglob("*.step")):
        if "References" not in path.parts:
            solid_step(path)
    board_checks()
    assembly_checks()
    wheel_checks()
    holder_checks()
    print(f"Validated the STEP library, holder print files, and references. Hardware subtotal: {subtotal} kg.")


if __name__=="__main__":
    main()
