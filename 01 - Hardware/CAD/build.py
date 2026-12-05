"""Build the component STEP library and local interface studies with FreeCAD Python."""
from argparse import ArgumentParser
from contextlib import contextmanager
from itertools import product
from math import hypot
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile
import json

import FreeCAD as App
import Import
import Part

ROOT = Path(__file__).resolve().parents[1]
COMPONENTS = ROOT / "Components"
RELEASE = ROOT / "Sources/Released P5 Chassis/BalanceBot_MINI_P5_Print_Package.zip"
REGISTER = {name: json.loads((ROOT / path).read_text())
            for name, path in json.loads((ROOT / "components.json").read_text())["components"].items()}
V = App.Vector
X, Y, Z = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)


def values(part):
    return {name: spec["value"] for name, spec in REGISTER[part]["dimensions"].items()}


def box(l, w, h, x=0, y=0, z=0):
    return Part.makeBox(l, w, h, V(x, y, z))


def cylinder(d, length, x=0, y=0, z=0, axis=Z):
    return Part.makeCylinder(d / 2, length, V(x, y, z), axis)


def moved(shape, x=0, y=0, z=0):
    copy = shape.copy()
    copy.translate(V(x, y, z))
    return copy


def turned(shape, axis, angle):
    copy = shape.copy()
    copy.rotate(V(), axis, angle)
    return copy


def rounded_box(l, w, h, radius, x=0, y=0, z=0):
    shape = box(l, w, h, x, y, z)
    vertical = [edge for edge in shape.Edges if edge.BoundBox.ZLength > h - 0.001]
    return shape.makeFillet(radius, vertical)


def drilled(shape, holes, bottom, depth):
    return shape.cut([cylinder(d, depth, x, y, bottom) for x, y, d in holes])


def rectangle_section(x, w, h):
    points = [V(x, y*w/2, z*h/2) for y, z in ((-1,-1),(1,-1),(1,1),(-1,1),(-1,-1))]
    return Part.makePolygon(points)


def taper(x0, x1, w0, w1, h0, h1):
    return Part.makeLoft([rectangle_section(x0,w0,h0), rectangle_section(x1,w1,h1)], True, True)


def cable(diameter, points, profile_offset=None):
    """Sweep along a straight or smoothly joined centerline supplied as edges."""
    path = Part.Wire(points)
    edge = path.Edges[0]
    start = edge.valueAt(edge.FirstParameter)
    if profile_offset is not None:
        start += profile_offset
    direction = edge.tangentAt(edge.FirstParameter)
    profile = Part.Wire([Part.makeCircle(diameter/2, start, direction)])
    return path.makePipeShell([profile], True, False)


def straight_wires(count, diameter, pitch, start, end):
    wires = []
    for index in range(count):
        y = (index - (count-1)/2) * pitch
        edge = Part.makeLine(V(start,y,0), V(end,y,0))
        wires.append(cable(diameter, [edge]))
    return wires


def headers(rows, w, h, pin_size, exposed, thickness):
    strips, pins = [], []
    for row in rows:
        x0, y = row[0]
        x1 = row[-1][0]
        strip = box(x1-x0+2.5, w, h, x0-1.25, y-w/2, -h)
        cores = [box(pin_size,pin_size,h, x-pin_size/2,y-pin_size/2,-h) for x,y in row]
        strips.append(strip.cut(cores))
        for x, y in row:
            pins.append(box(pin_size,pin_size,h+exposed+thickness,
                            x-pin_size/2,y-pin_size/2,-h-exposed))
    return strips, pins


def nano():
    d = values("nano")
    length, width, thickness = (d[key] for key in ("pcb_length", "pcb_width", "pcb_thickness"))
    dx, dy = d["mount_pattern_xy"]
    x0, y0 = (length-dx)/2, (width-dy)/2
    rows = [[(x0+(i+1)*d["pin_pitch"], y) for i in range(d["pins_per_row"])] for y in (y0,y0+dy)]
    corners = [(x,y,d["mount_hole_diameter"]) for x,y in product((x0,x0+dx),(y0,y0+dy))]
    pads = [(x,y,d["pad_drill_model"]) for row in rows for x,y in row]
    pcb = drilled(box(length,width,thickness), corners+pads, -0.1, thickness+0.2)
    strips,pins = headers(rows,d["header_width"],d["header_height"],d["pin_square"],
                         d["pin_exposed_below_header"],thickness)
    usb_l, usb_w = d["USB_length"], d["USB_width_model"]
    usb_h = d["PCB_plus_USB_height"]-thickness
    usb = rounded_box(usb_l,usb_w,usb_h,0.35,-d["USB_overhang"],(width-usb_w)/2,thickness)
    usb = usb.cut(box(5.2,7.1,1.6,-d["USB_overhang"]-.1,(width-7.1)/2,thickness+.73))
    details = [box(5.8,5.8,.85,25.7,6.3,thickness), box(3.1,5,.9,12.8,9.7,thickness),
               box(3.8,3,.95,7.3,7.6,thickness), box(1.9,4.2,1.3,41,6.79,thickness)]
    return {"PCB":pcb,"USB-C shell":usb,"Top packages (clearance)":Part.makeCompound(details),
            "Header strips":Part.makeCompound(strips),"Header pins":Part.makeCompound(pins)}


def imu():
    d = values("imu")
    source = Part.read(str(COMPONENTS / "imu/References/GY-521_MPU6050 Accelerometer.step"))
    solids = source.Solids
    pcb = max(solids, key=lambda solid: solid.Volume)
    bounds = pcb.BoundBox
    shift = (-bounds.XMin, -bounds.YMin, -bounds.ZMin)
    # Identify the MPU-6050 by its unique 4 mm square outline in the supplied model.
    chip, = [solid for solid in solids if abs(solid.BoundBox.XLength - 4) < .01
             and abs(solid.BoundBox.YLength - 4) < .01]
    pads = [solid for solid in solids if solid.BoundBox.YMax < -5.9]
    details = [solid for solid in solids if solid not in (pcb, chip) and solid not in pads]
    first, row_y = d["header_first_pin_xy"]
    rows = [[(first + i*d["pin_pitch"], row_y) for i in range(d["pins_per_row"])]]
    strips, pins = headers(rows, d["header_width"], d["header_height"], d["pin_square"],
                           d["pin_exposed_below_header"], d["pcb_thickness"])
    return {"PCB": moved(pcb, *shift), "Header pads": moved(Part.makeCompound(pads), *shift),
            "MPU-6050 IC": moved(chip, *shift), "Board components": moved(Part.makeCompound(details), *shift),
            "Header strips": Part.makeCompound(strips), "Header pins": Part.makeCompound(pins)}


def carrier():
    d = values("purple_carrier")
    l,w = d["pcb_xy"]
    a,b = d["mount_pattern_xy"]
    t = d["pcb_thickness"]
    mounts = [(x,y,d["mount_hole_diameter_CAD"])
              for x,y in product(((l-a)/2,(l+a)/2),((w-b)/2,(w+b)/2))]
    pcb = drilled(rounded_box(l,w,t,.9),mounts,-.1,t+.2)
    original = Part.read(str(COMPONENTS/"red_driver/CAD/mp6500-digital.step"))
    raw = original.optimalBoundingBox()
    base = d["assembled_height_from_pcb_bottom"]-raw.ZMax
    driver = moved(original,4.7,11.4,base)
    socket_height = base-t-2.5  # Vendor header insulator projects below red PCB.
    sockets = []
    for x in (4.7+1.27,4.7+13.97):
        socket = box(2.5,20.32,socket_height,x-1.25,11.4,t)
        sockets.append(socket.cut([box(1.0,1.0,socket_height+.02,x-.5,11.4+1.27+i*2.54-.5,t-.01)
                                   for i in range(8)]))
    switches = [rounded_box(9.8,7.2,4.4,.35,25.5,y,t) for y in (15.1,24.4)]
    levers = [box(2.45,1.1,.55,28.2,y+1.05+i*2,t+4.4)
              for y in (15.1,24.4) for i in range(3)]
    terminal = rounded_box(10.2,8.2,8.7,.4,25.4,3.1,t)
    terminal = terminal.cut([cylinder(2.8,4.5,x,3.0,t+3.4,Y) for x in (28,33)])
    screws = [cylinder(2.8,.45,x,7.4,t+8.7) for x in (28,33)]
    solder = [cylinder(1.35,d["underside_solder_projection"],x,y,-d["underside_solder_projection"])
              for x,y in [(5.97,12.67),(18.67,12.67),(5.97,30.45),(18.67,30.45),
                          (28,6),(33,6),(28,16),(28,26),(10,36),(10,6)]]

    def port(x,y,count):
        body = box(count*2.54,3.2,5.2,x,y,t)
        ports = [box(1.15,1.15,3.2,x+i*2.54+.695,y+1.025,t+2.05) for i in range(count)]
        return body.cut(ports)

    parts = {"Purple PCB":pcb,"MP6500 sockets":Part.makeCompound(sockets),
             "DIP switches":Part.makeCompound(switches+levers),"Power terminal":terminal,
             "Terminal screws":Part.makeCompound(screws),
             "Motor and control headers":Part.makeCompound([port(6,34.5,4),port(5.8,4,6)]),
             "Underside solder envelopes":Part.makeCompound(solder)}
    return parts,driver


def battery():
    d = values("battery")
    l,w,h = d["body_lwh"]
    return {"Wrapped pack":rounded_box(l,w,h,2,-l,-d["exit_from_one_long_side"],-d["exit_height_from_bottom"])}


def power_lead():
    d = values("battery_power_lead")
    free = d["free_wire_length"]
    sleeve_w,sleeve_h = d["sleeve_max_width"],d["sleeve_max_thickness"]
    narrow = free+d["remaining_section_length"]
    wide = narrow+d["taper_length"]
    body_end = d["total_length"]-d["plug_protrusion"]
    sleeve = box(narrow-free,d["narrow_width"],6.5,free,-d["narrow_width"]/2,-3.25)
    sleeve = sleeve.fuse(taper(narrow,wide,d["narrow_width"],sleeve_w,6.5,sleeve_h))
    sleeve = sleeve.fuse(box(body_end-wide,sleeve_w,sleeve_h,wide,-sleeve_w/2,-sleeve_h/2)).removeSplitter()
    plug_h = sum(d["plug_thickness_range"])/2
    half = d["plug_width"]/2
    plugs = [rounded_box(d["plug_protrusion"],half,plug_h,.25,body_end,y,-plug_h/2)
             for y in (-half,0)]
    return {"Wire pair":Part.makeCompound(straight_wires(2,d["wire_od_each"],d["wire_od_each"],0,free)),
            "Sleeve":sleeve,"Powerpole-style plug":Part.makeCompound(plugs)}


def charge_lead():
    d = values("battery_charge_lead")
    free = d["free_wire_length"]
    narrow = sum(d["narrow_diameter_range"])/2
    housing = cylinder(narrow,d["narrow_section_length"],free,axis=X)
    housing = housing.fuse(cylinder(d["wide_diameter"],d["wide_section_length"],
                                   free+d["narrow_section_length"],axis=X)).removeSplitter()
    return {"Charge cable":straight_wires(1,d["wire_od"],0,0,free)[0],"Charge housing":housing}


def switch_harness():
    d = values("switch_harness")
    pl,pw,ph = d["connector_plug_lwh"]
    hl,hw,hh = d["connector_housing_lwh"]
    x1 = pl+d["connector_rect_section"]
    x2 = pl+hl
    l,w,h = d["switch_lwh"]
    switch_x = x2+d["wire_length_connector_to_switch_CAD"]
    switch_end = switch_x+l
    plug = rounded_box(pl,pw,ph,.35,0,-pw/2,-ph/2)
    housing = box(x1-pl,hw,hh,pl,-hw/2,-hh/2)
    housing = housing.fuse(taper(x1,x2,hw,d["connector_narrow_width"],hh,5.7)).removeSplitter()
    switch = rounded_box(l,w,h,3.8,switch_x,-w/2,-h/2)
    button = rounded_box(16,13,d["switch_button_projection"],2,switch_x+l/2-8,-6.5,h/2)
    dia = d["wire_od_each"]
    wires = straight_wires(2,dia,dia,x2,switch_x)+straight_wires(2,dia,dia,switch_end,d["total_length"])
    return {"Power plug":plug,"Connector housing":housing,"Wires":Part.makeCompound(wires),
            "Switch housing":switch,"Switch button":button}


def motor_lead(total):
    d = values("motor_wire_assembly")
    l,w,h = d["connector_lwh"]
    free = total-l
    count = d["contact_count"]
    pitch = d["contact_pitch_model"]
    size = d["contact_opening_model"]
    body = rounded_box(l,w,h,.27,free,-w/2,-h/2)
    contacts = [box(2.6,size,size,total-2.5,(i-(count-1)/2)*pitch-size/2,-size/2)
                for i in range(count)]
    wires = straight_wires(count,d["wire_od_each"],pitch,0,free)
    return {"Four phase wires":Part.makeCompound(wires),"Female connector":body.cut(contacts)}


def hub():
    d = values("wheel_hub")
    l,w = d["flange_xy"]
    t = d["flange_thickness"]
    extension,ew = d["clamp_extension_in_plane"],d["clamp_extension_width"]
    blank = rounded_box(l,w,t,1.6,-l/2,-w/2)
    ears = rounded_box(ew,extension+1,t,.65,-ew/2,-w/2-extension)
    blank = blank.fuse(ears).fuse(cylinder(d["raised_collar_diameter"],d["collar_height"],z=t))
    total = d["overall_axial_thickness"]
    holes = [(x,y,d["mount_hole_diameter"]) for x,y in d["mount_hole_centers_xy"]]
    bored = drilled(blank,[(0,0,d["shaft_bore"])]+holes,-.1,total+.2)
    slit = d["slit_width_model"]
    bored = bored.cut(box(slit,w/2+extension+.1,total+.2,-slit/2,-w/2-extension-.1,-.1))
    screw_d = d["clamp_screw_diameter_model"]
    screw_y = -w/2-extension*.57
    bore = cylinder(screw_d,ew+.2,-ew/2-.1,screw_y,t/2,X)
    return {"Split plastic hub":bored.cut(bore).removeSplitter(),
            "Clamp screw envelope":cylinder(screw_d,ew,-ew/2,screw_y,t/2,X).fuse(
                cylinder(4.4,1.8,-ew/2-1.8,screw_y,t/2,X))}


@contextmanager
def document():
    doc = App.newDocument()
    try:
        yield doc
    finally:
        App.closeDocument(doc.Name)


def motor():
    with TemporaryDirectory() as tmp, ZipFile(RELEASE) as release, document() as doc:
        path = Path(tmp) / "r14.step"
        path.write_bytes(release.read("ReferenceOriginal/R14_Assembly_LOW.step"))
        Import.insert(str(path),doc.Name)
        model = next(obj.Shape for obj in doc.Objects
                     if obj.Label=="StepperOnline_17HS19_2004S1_Left" and hasattr(obj,"Shape"))
        shape = turned(moved(model,y=-52.5),X,90)
    return {"R14 NEMA 17 motor (provisional)":shape}


def write_step(path, parts):
    path.parent.mkdir(parents=True, exist_ok=True)
    for label, shape in parts.items():
        if not shape.Solids or not shape.isValid():
            raise ValueError(f"{path.name}: invalid source shape {label}")
    if len(parts) == 1:
        next(iter(parts.values())).exportStep(str(path))
        return
    with document() as doc:
        features = []
        for label, shape in parts.items():
            obj = doc.addObject("Part::Feature","Component")
            obj.Label = label
            obj.Shape = shape
            features.append(obj)
        doc.recompute()
        Import.export(features,str(path))


def installed(part, parts, file="installed.step"):
    write_step(COMPONENTS / part / "CAD" / file,parts)


def build_wheel_hub():
    clamp = hub()
    installed("wheel_hub",clamp)
    motor_shape = Part.read(str(COMPONENTS/"motor/CAD/installed.step"))
    wheel_shape = Part.read(str(COMPONENTS/"wheel/CAD/pololu-wheel-90x10mm-black.step"))
    gap = values("motor_wheel_mate")["raised_motor_boss_to_raised_hub_collar_gap"]
    wheel_plane = gap+values("wheel_hub")["overall_axial_thickness"]
    hub_mated = {label:moved(turned(shape,X,180),z=wheel_plane) for label,shape in clamp.items()}
    wheel = moved(turned(wheel_shape,Y,90),z=wheel_plane+5)
    write_step(ROOT/"Interfaces/motor-hub-wheel.step",
               {"Provisional motor":motor_shape,**hub_mated,"Pololu 90 mm wheel":wheel})


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--skip-motor-import",action="store_true",
                        help="Reuse an existing provisional motor STEP.")
    args = parser.parse_args()
    nano_parts, imu_parts = nano(), imu()
    carrier_parts, red = carrier()
    body = battery()
    power,charge = power_lead(),charge_lead()
    installed("nano",nano_parts)
    installed("imu",imu_parts)
    installed("purple_carrier",carrier_parts)
    # The downloaded vendor model already contains both 8-pin rows.
    installed("battery",body)
    installed("battery_power_lead",power)
    installed("battery_charge_lead",charge)
    installed("switch_harness",switch_harness())
    for i in (1,2):
        length = values("motor_wire_assembly")[f"total_length_motor{i}"]
        installed("motor_wire_assembly",motor_lead(length),f"lead-{i}.step")
    if not args.skip_motor_import:
        installed("motor",motor())
    build_wheel_hub()
    write_step(ROOT/"Interfaces/carrier-and-driver.step",{**carrier_parts,"Digital MP6500":red})
    routed = {f"Power lead - {name}":moved(turned(shape,Z,12),y=2.6) for name,shape in power.items()}
    routed.update({f"Charge lead - {name}":moved(turned(shape,Z,-12),y=-2.6)
                   for name,shape in charge.items()})
    # Trim the angled cable caps at the pack's short end while preserving centerline length.
    inside_pack = box(2,20,12,-2,-10,-6)
    routed = {label:shape.cut(inside_pack) for label,shape in routed.items()}
    write_step(ROOT/"Interfaces/battery-with-leads.step",{**body,**routed})
    print("Component and interface STEP exports complete.", flush=True)


if __name__ == "__main__":
    main()
