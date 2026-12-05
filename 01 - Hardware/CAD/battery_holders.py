"""Revised battery capture and fasteners for the released 12 mm chassis index."""
from pathlib import Path

import FreeCAD as App
import MeshPart
import Part

V = App.Vector
X_CENTER = 11.8
FRAME_INNER_Y = 50.5
FRAME_THICKNESS = 5.0
ROW_PITCH = 12.0
SCREW_LENGTH = 10.0
INSERT_LENGTH = 4.0
INSERT_BORE = 4.0  # Released pilot diameter, accepted for the user's inserts.
INSERT_SEAT_DEPTH = 4.15
TIP_BORE = 3.4
TIP_BORE_DEPTH = 6.4
EAR_DEPTH = 7.75
EAR_RADIUS = 5.0
PACK_LENGTH = 107.55
OLD_GAP = 112.0
END_PAD = 1.0  # Installed thickness at each end of the pack.
SEAT_RISE = (OLD_GAP - PACK_LENGTH) / 2 - END_PAD
PACK_HALF_X = 28.01 / 2
PACK_HALF_Y = 76.02 / 2
SIDE_CLEARANCE_X = .35
SIDE_CLEARANCE_Y = .50
RELEASED_UPPER_CAPTURE = 4.2
UPPER_CAPTURE = 9.3
TURN = App.Rotation(V(0, 0, 1), 180)


def axial_bore(diameter, length, z, side, depth=0, x=X_CENTER):
    return Part.makeCylinder(diameter / 2, length,
                             V(x, side * (FRAME_INNER_Y - depth), z), V(0, -side, 0))


def seating_faces(upper):
    return (150.9, 145.7) if upper else (28.5, 33.7)


def holder(original, upper, neighbor):
    """Front rail at the Low datum. Rotate about Z to make the rear rail."""
    center, old_seat = seating_faces(upper)
    toward_pack = -1 if upper else 1
    new_seat = old_seat + toward_pack * SEAT_RISE
    beam_end = center + (4.0 if upper else -4.0)
    beam = Part.makeBox(10, 101, abs(beam_end - old_seat),
                        V(6.8, -FRAME_INNER_Y, min(beam_end, old_seat)))
    lip_start = old_seat - 20 if upper else old_seat
    lips = original.common(Part.makeBox(20, 102, 20, V(0, -51, lip_start)))
    if upper:
        tip_z = old_seat - RELEASED_UPPER_CAPTURE
        end_faces = [face for face in lips.Faces
                     if face.BoundBox.ZLength < .001 and abs(face.CenterOfMass.z - tip_z) < .001]
        if len(end_faces) != 2:
            raise ValueError("Expected two upper capture faces at the released lip tips")
        extension = V(0, 0, RELEASED_UPPER_CAPTURE - UPPER_CAPTURE)
        lips = lips.fuse([face.extrude(extension) for face in end_faces]).removeSplitter()
    lips.translate(V(0, 0, toward_pack * SEAT_RISE))
    pad = Part.makeBox(10, 85, SEAT_RISE, V(6.8, -42.5, min(old_seat, new_seat)))
    shape = beam.fuse([pad, lips]).removeSplitter()

    second = center + ROW_PITCH * neighbor
    for side in (-1, 1):
        y = FRAME_INNER_Y - EAR_DEPTH if side > 0 else -FRAME_INNER_Y
        web = Part.makeBox(2 * EAR_RADIUS, EAR_DEPTH, ROW_PITCH,
                           V(X_CENTER - EAR_RADIUS, y, min(center, second)))
        cap = axial_bore(2 * EAR_RADIUS, EAR_DEPTH, second, side)
        shape = shape.fuse([web, cap])

    half_x = PACK_HALF_X + SIDE_CLEARANCE_X
    half_y = PACK_HALF_Y + SIDE_CLEARANCE_Y
    pocket_z = new_seat - 20 if upper else new_seat
    pocket = Part.makeBox(2 * half_x, 2 * half_y, 20, V(-half_x, -half_y, pocket_z))
    holes = [pocket]
    for side in (-1, 1):
        for z in (center, second):
            holes.extend((
                axial_bore(INSERT_BORE, INSERT_SEAT_DEPTH + .05, z, side, depth=-.05),
                axial_bore(TIP_BORE, TIP_BORE_DEPTH + .05, z, side, depth=-.05),
                Part.makeCone(INSERT_BORE / 2 + .30, INSERT_BORE / 2, .40,
                              V(X_CENTER, side * (FRAME_INNER_Y + .05), z), V(0, -side, 0)),
            ))
    shape = shape.cut(holes).removeSplitter()
    if not shape.isValid() or len(shape.Solids) != 1:
        raise ValueError("Battery holder is not one valid solid")
    return shape


def installed_holders(released, neighbor):
    lower = holder(released["Front_Rail"], False, neighbor)
    upper = holder(released["Upper_Rail_Front"], True, neighbor)
    rear_lower, rear_upper = lower.copy(), upper.copy()
    rear_lower.Placement = App.Placement(V(), TURN)
    rear_upper.Placement = App.Placement(V(), TURN)
    return dict(zip(("Front_Rail", "Rear_Rail", "Upper_Rail_Front", "Upper_Rail_Rear"),
                    (lower, rear_lower, upper, rear_upper), strict=True))


def fastener_axes(neighbor, offset=0):
    for upper in (False, True):
        base, _ = seating_faces(upper)
        for x in (-X_CENTER, X_CENTER):
            for side in (-1, 1):
                for z in (base + offset, base + offset + ROW_PITCH * neighbor):
                    yield upper, x, side, z


def fastener_models(neighbor):
    screws, inserts = [], []
    for _, x, side, z in fastener_axes(neighbor):
        shaft = axial_bore(3, SCREW_LENGTH, z, side, -FRAME_THICKNESS, x)
        head = axial_bore(5.5, 2.3, z, side, -FRAME_THICKNESS - 2.3, x)
        screws.append(shaft.fuse(head).removeSplitter())
        insert = axial_bore(INSERT_BORE, INSERT_LENGTH, z, side, x=x)
        inserts.append(insert.cut(axial_bore(3, INSERT_LENGTH, z, side, x=x)))
    return screws, inserts


def export_prints(variants, root):
    for neighbor, holders in variants.items():
        size = "Low-Mid" if neighbor == 1 else "High"
        for name, part in (("Front_Rail", "BatteryRail"),
                           ("Upper_Rail_Front", "UpperBatteryRail")):
            path = root / "Chassis" / part / f"{part}-{size}"
            shape = holders[name].copy()
            shape.exportStep(str(path.with_suffix(".step")))
            # The common outboard face supports the beam and both end ears on
            # the bed, even when the second mounting hole is below the beam.
            shape.rotate(V(), V(0, 1, 0), 90)
            bounds = shape.optimalBoundingBox()
            shape.translate(V(-(bounds.XMin + bounds.XMax) / 2,
                              -(bounds.YMin + bounds.YMax) / 2, -bounds.ZMin))
            MeshPart.meshFromShape(Shape=shape, LinearDeflection=.050,
                                   AngularDeflection=.12, Relative=False).write(str(path.with_suffix(".stl")))
