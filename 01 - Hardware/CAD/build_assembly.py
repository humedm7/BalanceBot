"""Build the installed MINI P5 FreeCAD assembly from the released chassis and Hardware CAD."""
from argparse import ArgumentParser
from csv import DictReader
from decimal import Decimal
from math import acos, cos, tan
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

import FreeCAD as App
import Import
import Part

import build as hardware
import battery_holders as holders

V = App.Vector
ROOT = hardware.ROOT
ASSEMBLY_PATH = ROOT / "CAD/MINI-P5-Complete-Assembly.FCStd"
BOARD = App.Rotation(V(0, 1, 0), V(0, 0, 1), V(1, 0, 0), "ZXY")
OUTWARD_BOARD = App.Rotation(V(0, 1, 0), V(0, 0, -1), V(-1, 0, 0), "ZXY")
IMU_VERTICAL = App.Rotation(V(0, 0, 1), V(0, 1, 0), V(-1, 0, 0), "ZXY")
RAILS = ("Front_Rail", "Rear_Rail", "Upper_Rail_Front", "Upper_Rail_Rear")
STRUCTURE = ("Side_L", "Side_R", "TopBrace", "RearBumper", "DriverTray", "LogicTray")
BATTERY_TOP = 143.475  # Center the 107.55 mm pack in the released 112 mm cradle.
PACK_EXIT_Y = -30.01
WRAP_CORNER_RADIUS = 0.90  # Assembly fit allowance. The physical wrap radius was not measured.
DISCHARGE_END = V(-31, -33, 161.1)
DISCHARGE_ROTATION = App.Rotation(hardware.Z, 49)
DISCHARGE_AXIS = DISCHARGE_ROTATION.multVec(hardware.X)
DISCHARGE_WIDTH_AXIS = DISCHARGE_ROTATION.multVec(hardware.Y)
RED = (.72, .12, .15)
BLACK = (.17, .18, .20)
METAL = (.69, .71, .73)
PURPLE = (.32, .18, .49)
CHASSIS = (.30, .32, .35)
WIRE_COLORS = {"red": RED, "black": BLACK}


def import_shapes(path, labels):
    source = App.newDocument()
    try:
        Import.insert(str(path), source.Name)
        shapes = {obj.Label: obj.Shape.copy() for obj in source.Objects
                  if obj.TypeId == "Part::Feature" and obj.Label in labels}
        if shapes.keys() != set(labels):
            raise ValueError(f"Missing STEP parts in {path}: {set(labels) - shapes.keys()}")
        return shapes
    finally:
        App.closeDocument(source.Name)


def place(shape, rotation, offset):
    result = shape.copy()
    result.Placement = App.Placement(offset, rotation).multiply(result.Placement)
    return result


def part_shape(path):
    return Part.read(str(ROOT / path))


def group(doc, parent, name, label):
    part = doc.addObject("App::Part", name)
    part.Label = label
    parent.addObject(part)
    return part


def geometry(doc, parent, name, label, shape, color=None):
    obj = doc.addObject("Part::Feature", name)
    obj.Label = label
    obj.Shape = shape
    parent.addObject(obj)
    if color is not None and App.GuiUp:
        show_edges = color == CHASSIS or "Powerpole housing" in label
        obj.ViewObject.DisplayMode = "Flat Lines" if show_edges else "Shaded"
        if isinstance(color, list):
            obj.ViewObject.DiffuseColor = color
        else:
            obj.ViewObject.ShapeColor = color
    return obj


def mass(obj, grams, provenance):
    obj.addProperty("App::PropertyMass", "InstalledMass", "Mass")
    obj.InstalledMass = f"{grams} g"
    obj.addProperty("App::PropertyString", "MassSource", "Mass")
    obj.MassSource = provenance


def attach_mass(obj, ledger, key):
    row = ledger[key]
    mass(obj, row["mass_g"], row["status"] + " · " + row["scope"])


def rounded_route(points, radius):
    """Join straight cable spans with tangent circular bends."""
    edges = []
    previous = points[0]
    for before, corner, after in zip(points, points[1:], points[2:]):
        inbound = corner - before
        outbound = after - corner
        inbound /= inbound.Length
        outbound /= outbound.Length
        angle = acos(max(-1., min(1., inbound.dot(outbound))))
        reach = radius * tan(angle / 2)
        start = corner - inbound * reach
        end = corner + outbound * reach
        if (start - previous).dot(inbound) <= 0 or (after - end).dot(outbound) <= 0:
            raise ValueError(f"Insufficient space for a {radius:g} mm cable bend at {corner}")
        normal = outbound - inbound
        middle = corner + normal / normal.Length * radius * (1 / cos(angle / 2) - 1)
        edges.extend([Part.makeLine(previous, start), Part.Arc(start, middle, end).toShape()])
        previous = end
    edges.append(Part.makeLine(previous, points[-1]))
    return Part.Wire(edges)


def fit_route(points, short, long, radius, length):
    """Adjust one slack waypoint while retaining the endpoints and bend radius."""
    if not rounded_route(points(short), radius).Length <= length <= rounded_route(points(long), radius).Length:
        raise ValueError(f"The cable route cannot accommodate a {length:g} mm span")
    for _ in range(30):
        setting = (short + long) / 2
        route = rounded_route(points(setting), radius)
        if route.Length < length:
            short = setting
        else:
            long = setting
    if abs(route.Length - length) > .001:
        raise ValueError(f"Could not fit the {length:g} mm cable span")
    return route, points(setting)[-1]


def wire(diameter, route, profile_offset=None):
    shape = hardware.cable(diameter, route.Edges, profile_offset)
    if not shape.isValid() or len(shape.Solids) != 1:
        raise ValueError("Cable sweep did not produce one valid solid")
    return shape


def wire_pair(diameter, route, across):
    # Offset the two profiles in the start plane. The sweep carries the pair
    # around each bend, keeping both profiles normal to the route.
    return {
        "red": wire(diameter, route, across * (-diameter/2)),
        "black": wire(diameter, route, across * (diameter/2)),
    }


def connector_halves(plug):
    # Split the plug envelope at Y = 0 for the two visible Powerpole housings.
    bounds = plug.BoundBox
    return {
        color: plug.common(hardware.box(
            bounds.XLength+2, bounds.YLength/2+1, bounds.ZLength+2,
            bounds.XMin-1, y, bounds.ZMin-1,
        ))
        for color, y in (("red", bounds.YMin-1), ("black", 0))
    }


def driver_module_parts(installed):
    if not App.GuiUp:
        return [(shape, RED) for shape in installed.Solids]

    # Import the original Pololu face colors with their source geometry;
    # flattening to a single STEP shape loses the individual appearances.
    import ImportGui
    doc = App.newDocument()
    try:
        path = ROOT / "Components/red_driver/CAD/mp6500-digital.step"
        ImportGui.insert(str(path), doc.Name)
        placement = installed.Placement
        return [
            (place(obj.Shape, placement.Rotation, placement.Base), list(obj.ViewObject.DiffuseColor))
            for obj in doc.Objects if obj.TypeId == "Part::Feature"
        ]
    finally:
        App.closeDocument(doc.Name)


def carrier_parts():
    parts, installed_driver = hardware.carrier()
    dip = parts.pop("DIP switches").Solids
    colors = {
        "Purple PCB": PURPLE,
        "Terminal screws": METAL,
        "Underside solder envelopes": METAL,
        "DIP selectors": (.79, .79, .74),
    }
    parts["DIP switch bodies"] = Part.makeCompound(dip[:2])
    parts["DIP selectors"] = Part.makeCompound(dip[2:])
    components = [(label, shape, colors.get(label, BLACK)) for label, shape in parts.items()]
    for shape, color in driver_module_parts(installed_driver):
        label = "Pololu MP6500 module" if shape.BoundBox.XLength > 5 else "MP6500 pin header"
        components.append((label, shape, color))
    return components


def motor_colors(shape):
    # The imported motor's shaft axis is local Z. Use the photographed
    # metal shaft, dark end caps and gray lamination stack as a guide.
    colors = []
    for face in shape.Faces:
        center = face.CenterOfMass
        if center.z >= -.5:
            colors.append(METAL)
        elif -41 < center.z < -8 and abs(center.x) < 22:
            colors.append((.39, .40, .42))
        else:
            colors.append(BLACK)
    return colors


def battery_parts():
    upright = App.Rotation(V(0, 1, 0), -90)
    body = place(part_shape("Components/battery/CAD/installed.step"), upright,
                 V(0, PACK_EXIT_Y, BATTERY_TOP))
    # Apply the wrap corner allowance only to the assembly instance. Keep the
    # measured body dimensions and the measured component STEP in Hardware.
    wrap = hardware.rounded_box(28.01, 76.02, 115, WRAP_CORNER_RADIUS,
                                -14.005, -38.01, BATTERY_TOP - 111)
    body = body.common(wrap)
    box = body.optimalBoundingBox()
    for actual, expected in zip((box.XLength, box.YLength, box.ZLength), (28.01, 76.02, 107.55)):
        if abs(actual - expected) > .001:
            raise ValueError("Assembly corner rounding changed a measured pack dimension")
    power = hardware.values("battery_power_lead")
    charge = hardware.values("battery_charge_lead")
    power_y = PACK_EXIT_Y + 2.6
    charge_y = PACK_EXIT_Y - 2.6
    discharge_turn = DISCHARGE_END - DISCHARGE_AXIS * 8
    discharge_route, discharge_end = fit_route(
        lambda x: [V(0, power_y, BATTERY_TOP), V(0, power_y, 157.5),
                   V(x, -26, 160.3), discharge_turn - DISCHARGE_WIDTH_AXIS * 13,
                   discharge_turn, DISCHARGE_END],
        -15, -16, 5.5, power["free_wire_length"],
    )
    charge_route, charge_end = fit_route(
        lambda y: [V(4.2, charge_y, BATTERY_TOP), V(4.2, charge_y, 151.25),
                   V(4.2, -20, 151.25), V(-3.25, 10, 151.25), V(-3.25, y, 159.7),
                   V(-32, y, 159.7), V(-40.5, y, 154), V(-40.5, 7.5, 154)],
        17.5, 18, 7.5, charge["free_wire_length"],
    )
    parts = {"Wrapped pack": body}
    for color, shape in wire_pair(power["wire_od_each"], discharge_route, hardware.Y).items():
        parts[f"Battery discharge wire ({color})"] = shape
    offset = discharge_end - DISCHARGE_AXIS * power["free_wire_length"]
    power_lead = hardware.power_lead()
    parts["Battery discharge sleeve"] = place(power_lead["Sleeve"], DISCHARGE_ROTATION, offset)
    for color, shape in connector_halves(power_lead["Powerpole-style plug"]).items():
        parts[f"Battery Powerpole housing ({color})"] = place(shape, DISCHARGE_ROTATION, offset)
    parts["Charge cable"] = wire(charge["wire_od"], charge_route)
    charging_connector = hardware.charge_lead()["Charge housing"]
    charge_rotation = App.Rotation(V(0, 0, 1), -90)
    parts["Charge jack"] = place(
        charging_connector, charge_rotation, charge_end + hardware.Y * charge["free_wire_length"],
    )
    discharge_tip = offset + DISCHARGE_AXIS * power["total_length"]
    return parts, discharge_tip


def checked_interference(hardware_shapes, chassis):
    for name, shape in hardware_shapes.items():
        for fixed, obstacle in chassis.items():
            if not shape.BoundBox.intersect(obstacle.BoundBox):
                continue
            overlap = shape.common(obstacle).Volume
            if overlap > .02:
                raise ValueError(f"{name} intersects {fixed} by {overlap:.3f} mm³")


def build_assembly(output=ASSEMBLY_PATH, export_holders=False):
    ledger = {row["id"]: row for row in DictReader((ROOT / "mass_properties.csv").read_text().splitlines())}
    with TemporaryDirectory() as scratch, ZipFile(hardware.RELEASE) as release:
        path = Path(scratch) / "MINI_P5_ASSEMBLY_LOW.step"
        path.write_bytes(release.read("STEP/MINI_P5_ASSEMBLY_LOW.step"))
        released = import_shapes(path, RAILS + STRUCTURE)
    print("Loaded the released chassis", flush=True)

    doc = App.newDocument("MiniP5")
    doc.Label = "BalanceBot MINI P5 complete assembly"
    assembly = doc.addObject("App::Part", "MiniP5Assembly")
    assembly.Label = "MINI P5 complete assembly"
    configuration = doc.addObject("App::VarSet", "Configuration")
    configuration.Label = "Battery position"
    configuration.addProperty("App::PropertyEnumeration", "BatteryPosition", "Configuration")
    configuration.BatteryPosition = ["Low", "Mid", "High"]
    configuration.addProperty("App::PropertyLength", "BatteryOffset", "Configuration")
    configuration.setExpression("BatteryOffset", "BatteryPosition == 0 ? 0 mm : (BatteryPosition == 1 ? 12 mm : 24 mm)")
    configuration.setEditorMode("BatteryOffset", 1)

    frame = group(doc, assembly, "Chassis", "Released P5 chassis")
    for label in STRUCTURE:
        geometry(doc, frame, label, label.replace("_", " "), released[label], CHASSIS)
    use_case = group(doc, assembly, "AdjustableCradle", "Battery and height-adjustable rails")
    use_case.setExpression("Placement.Base.z", "Configuration.BatteryOffset")
    variants = {neighbor: holders.installed_holders(released, neighbor) for neighbor in (1, -1)}
    for neighbor, shapes in variants.items():
        high = neighbor == -1
        version = group(doc, use_case, "HoldersHigh" if high else "HoldersLowMid",
                        "Battery holders · High" if high else "Battery holders · Low and Mid")
        condition = "==" if high else "!="
        version.setExpression("Visibility", f"Configuration.BatteryPosition {condition} 2")
        for label, shape in shapes.items():
            geometry(doc, version, label, label.replace("_", " "), shape, CHASSIS)
        screws, inserts = holders.fastener_models(neighbor)
        fasteners = group(doc, version, "HolderFasteners", "Battery holder fasteners")
        geometry(doc, fasteners, "HolderScrews", "M3 × 10 screws", Part.makeCompound(screws), METAL)
        geometry(doc, fasteners, "HolderInserts", "M3 × 4 inserts", Part.makeCompound(inserts), (.71, .49, .19))

    battery = group(doc, use_case, "BatteryPack", "Bioenno BLF-1203AB and top-exit leads")
    pack_parts, discharge_tip = battery_parts()
    for label, shape in pack_parts.items():
        color = (.09, .27, .68) if label == "Wrapped pack" else BLACK
        if label.endswith("(red)"):
            color = RED
        geometry(doc, battery, "BatteryPart", label, shape, color)
    attach_mass(battery, ledger, "battery")

    drives = import_shapes(ROOT / "Interfaces/motor-hub-wheel.step",
                          ("Provisional motor", "Split plastic hub", "Clamp screw envelope", "Pololu 90 mm wheel"))
    carrier_components = carrier_parts()
    drive_group = group(doc, assembly, "Drive", "Motors, hubs and 90 mm wheels")
    boards = group(doc, assembly, "Boards", "Drivers, Nano and IMU")
    fixed_mounts = {}
    for index, (side, sign) in enumerate((("Left", 1), ("Right", -1)), 1):
        axle = App.Rotation(V(1, 0, 0), -90*sign)
        location = V(0, sign*52.5, 0)
        motor_local = drives["Provisional motor"]
        motor = place(motor_local, axle, location)
        motor_obj = geometry(doc, drive_group, side+"Motor", side+" StepperOnline 17HS19-2004S1",
                             motor, motor_colors(motor_local))
        attach_mass(motor_obj, ledger, "motor_"+str(index))
        fixed_mounts[side+" motor"] = motor
        rotation = group(doc, drive_group, side+"WheelAssembly", side+" 90 mm wheel, hub and clamp")
        attach_mass(rotation, ledger, "wheel_"+str(index))
        for label in ("Split plastic hub", "Clamp screw envelope", "Pololu 90 mm wheel"):
            shape = place(drives[label], axle, location)
            color = METAL if label == "Clamp screw envelope" else BLACK
            geometry(doc, rotation, side+"WheelPart", label, shape, color)
            fixed_mounts[side+" "+label] = shape

        mount = V(32.3, sign*23-20.31, 104-20.31)
        driver_obj = group(doc, boards, side+"Driver", side+" PSC carrier and MP6500")
        mounted = []
        for label, shape, color in carrier_components:
            installed = place(shape, BOARD, mount)
            geometry(doc, driver_obj, side+"CarrierPart", label, installed, color)
            mounted.append(installed)
        carrier, red = ledger[f"purple_{index}"], ledger[f"red_{index}"]
        mass(driver_obj, Decimal(carrier["mass_g"])+Decimal(red["mass_g"]),
             f"Measured · PSC {carrier['mass_g']} g + MP6500 {red['mass_g']} g")
        fixed_mounts[side+" driver"] = Part.makeCompound(mounted)

    tray = released["LogicTray"]
    tray_outside = tray.BoundBox.XMin
    imu_specs = hardware.values("imu")
    imu_row = V(imu_specs["pcb_xy"][0] / 2, imu_specs["header_first_pin_xy"][1], 0)
    # Middle-right vertical opening, viewed from the outside of the logic tray.
    imu_mount = V(tray_outside, -20.25, 76.125) - IMU_VERTICAL.multVec(imu_row)
    imu_label = "HW-123 GY-521 MPU-6050 IMU"
    for key, label, rotation, mount, components in (
        ("nano", "Waveshare ESP32-S3 Nano", OUTWARD_BOARD, V(tray_outside, -21.59, 110.89), hardware.nano()),
        ("imu", imu_label, IMU_VERTICAL, imu_mount, hardware.imu()),
    ):
        obj = group(doc, boards, key.upper(), label)
        colors = {
            "PCB": (.10, .16, .23) if key == "nano" else (.09, .31, .65),
            "USB-C shell": METAL,
            "Header pins": METAL,
            "Header pads": (.78, .60, .32),
        }
        mounted = []
        for part, shape in components.items():
            installed = place(shape, rotation, mount)
            geometry(doc, obj, key+"Part", part, installed, colors.get(part, BLACK))
            mounted.append(installed)
        attach_mass(obj, ledger, key)
        fixed_mounts[label] = Part.makeCompound(mounted)
    checked_interference({imu_label: fixed_mounts[imu_label]},
                         {"Nano": fixed_mounts["Waveshare ESP32-S3 Nano"]})

    switch = group(doc, assembly, "SwitchHarness", "Inline switch and harness")
    attach_mass(switch, ledger, "switch_harness")
    switch.setExpression("Placement.Base.z", "Configuration.BatteryOffset")
    harness = hardware.switch_harness()
    spec = hardware.values("switch_harness")
    connector_length = spec["connector_total_length"]
    input_length = spec["wire_length_connector_to_switch_CAD"]
    output_length = spec["wire_length_switch_to_free_end_CAD"]
    switch_length, _, switch_height = spec["switch_lwh"]
    rear_rail_face = released["Upper_Rail_Rear"].BoundBox.XMin
    switch_center = V(rear_rail_face - switch_height/2, 0, 142)
    switch_axis = -hardware.Y
    switch_input = switch_center - switch_axis * (switch_length/2)
    switch_output = switch_center + switch_axis * (switch_length/2)
    rotation = App.Rotation(switch_axis, hardware.Z, -hardware.X, "ZXY")
    for label in ("Switch housing", "Switch button"):
        shape = place(harness[label], rotation, switch_input - switch_axis * (connector_length + input_length))
        color = (.10, .11, .12) if label == "Switch button" else BLACK
        geometry(doc, switch, "SwitchPart", label, shape, color)
        pack_parts[label] = shape
    connector_mount = group(doc, switch, "SwitchInput", "Switch-side Powerpole connector")
    boot = place(harness["Connector housing"], DISCHARGE_ROTATION, discharge_tip)
    geometry(doc, connector_mount, "SwitchPlugBoot", "Switch connector boot", boot, BLACK)
    pack_parts["Switch connector boot"] = boot
    for color, half in connector_halves(harness["Power plug"]).items():
        label = f"Switch Powerpole housing ({color})"
        shape = place(half, DISCHARGE_ROTATION, discharge_tip)
        opposite_half = pack_parts[f"Battery Powerpole housing ({color})"]
        if shape.distToShape(opposite_half)[0] > .001:
            raise ValueError(f"The {color} Powerpole housings do not meet at the mating face")
        geometry(doc, connector_mount, "SwitchPlugPart", label, shape, WIRE_COLORS[color])
        pack_parts[label] = shape

    harness_end = discharge_tip + DISCHARGE_AXIS * connector_length
    input_turn = harness_end + DISCHARGE_AXIS * 12
    input_route, _ = fit_route(
        lambda x: [harness_end, input_turn, V(24, input_turn.y, input_turn.z),
                   V(18.5, 39.5, 160), V(x, 39.5, 159.3),
                   V(x, 37, switch_center.z), V(switch_center.x, 37, switch_center.z),
                   switch_input],
        -36, -37, 5, input_length,
    )
    output_route, _ = fit_route(
        lambda z: [switch_output, V(switch_center.x, -40, switch_center.z),
                   V(-17.5, -40, 159.5), V(36, -40, 159.5), V(49, -40, 137),
                   V(49, -28, 118), V(49, -15, z)],
        111, 109, 5, output_length,
    )
    for label, route, length, across in (
        ("Connector to switch", input_route, input_length, DISCHARGE_WIDTH_AXIS),
        ("Switch to free leads", output_route, output_length, hardware.Z),
    ):
        pair = group(doc, switch, "SwitchLeads", label)
        pair.addProperty("App::PropertyLength", "StockSpan", "Harness")
        pair.StockSpan = length
        for color, shape in wire_pair(spec["wire_od_each"], route, across).items():
            wire_label = f"{label} ({color})"
            geometry(doc, pair, "SwitchWire", wire_label, shape, WIRE_COLORS[color])
            pack_parts[wire_label] = shape

    routing = group(doc, assembly, "LeadRoutes", "Motor lead routes")
    motor_wire = hardware.values("motor_wire_assembly")
    for index, (side,sign) in enumerate((("Left",1),("Right",-1)),1):
        length = motor_wire[f"total_length_motor{index}"]
        connector_length = motor_wire["connector_lwh"][0]
        center_y = sign*23-20.31+11.08
        terminal = V(39.12,center_y,119.79)
        path = Part.makePolygon([
            V(-39.15,sign*12,0), V(-43,sign*35,18), V(-37.8,sign*42.6,52),
            V(-37.8,sign*42.6,139.5), V(58,sign*42.6,139.5), V(67,center_y,127),
            V(67,center_y,119.79), terminal,
        ])
        guide = geometry(doc, routing, "LeadGuide", side+" motor lead", path)
        guide.addProperty("App::PropertyLength", "StockSpan", "Harness")
        guide.StockSpan = length-connector_length
    if App.GuiUp:
        routing.ViewObject.Visibility = False

    grams = sum(Decimal(row["mass_g"]) for key, row in ledger.items() if key != "subtotal")
    assert grams == Decimal(ledger["subtotal"]["mass_g"])
    mass(assembly, grams, "Hardware mass ledger, including reported motor masses")
    chassis_g = (sum(released[k].Volume for k in STRUCTURE)
                 + sum(shape.Volume for shape in variants[1].values())) * .00127
    assembly.addProperty("App::PropertyMass", "FullSolidPETG", "Mass")
    assembly.FullSolidPETG = f"{chassis_g} g"
    assembly.addProperty("App::PropertyMass", "EstimatedChassisMass", "Mass")
    assembly.setExpression("EstimatedChassisMass", "FullSolidPETG * 0.66")
    assembly.addProperty("App::PropertyMass", "EstimatedMassBeforeExtraHardware", "Mass")
    assembly.setExpression("EstimatedMassBeforeExtraHardware", "InstalledMass + EstimatedChassisMass")

    print("Checking fixed mounts against the released chassis", flush=True)
    checked_interference(fixed_mounts, {k: released[k] for k in STRUCTURE})
    for index, (name, shape) in enumerate(pack_parts.items()):
        checked_interference({name: shape}, dict(list(pack_parts.items())[index + 1:]))
    for level, offset in (("Low",0),("Mid",12),("High",24)):
        configuration.BatteryPosition = level
        doc.recompute()
        assert abs(use_case.Placement.Base.z-offset) < 1e-6
        adjustment = V(0,0,offset)
        moving = {k: place(s, App.Rotation(), adjustment) for k,s in pack_parts.items()}
        neighbor = -1 if level == "High" else 1
        mounted_holders = {k: place(s, App.Rotation(), adjustment) for k, s in variants[neighbor].items()}
        fixed_chassis = {k: released[k] for k in STRUCTURE}
        checked_interference(mounted_holders, {**fixed_chassis, **fixed_mounts})
        chassis = {**fixed_chassis, **mounted_holders}
        checked_interference(moving, {**chassis, **fixed_mounts})
        for upper, x, side, z in holders.fastener_axes(neighbor, offset):
            key = ("Upper_Rail_" if upper else "") + ("Front" if x > 0 else "Rear")
            key += "_Rail" if not upper else ""
            shaft = holders.axial_bore(3, holders.SCREW_LENGTH, z, side, -holders.FRAME_THICKNESS, x)
            frame_side = fixed_chassis["Side_L" if side > 0 else "Side_R"]
            checked_interference({key + " screw": shaft},
                                 {"frame": frame_side, "battery holder": mounted_holders[key]})
        assert abs(switch.Placement.Base.z-offset) < 1e-6
        print(f"{level}: battery, switch and cable routes clear chassis and hardware", flush=True)
    configuration.BatteryPosition = "Mid"
    doc.recompute()
    if App.GuiUp:
        import FreeCADGui
        from pivy import coin

        view = FreeCADGui.getDocument(doc.Name).activeView()
        camera = App.Rotation(V(), hardware.Z, V(1, -1.1, .86), "ZYX")
        view.getCameraNode().orientation.setValue(coin.SbRotation(*camera.Q))
        view.fitAll()
    print(f"Ledger {assembly.InstalledMass}; chassis estimate {assembly.EstimatedChassisMass}; "
          f"combined {assembly.EstimatedMassBeforeExtraHardware}", flush=True)
    output = Path(output).resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    doc.saveAs(str(output))
    App.closeDocument(doc.Name)
    if export_holders:
        holders.export_prints(variants, ROOT)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ASSEMBLY_PATH)
    parser.add_argument("--export-holders", action="store_true")
    args = parser.parse_args()
    build_assembly(args.output, export_holders=args.export_holders)
