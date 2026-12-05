"""Package the current FreeCAD assembly into a self-contained viewer.

Bundle viewer.js with three@0.180.0 and esbuild first. Pass the resulting
browser bundle and the assembly path to this script with FreeCAD's Python.
"""
import argparse
import base64
import gzip
import json
from pathlib import Path

import FreeCAD as App
import MeshPart

HERE = Path(__file__).resolve().parent

BASE_COLORS = {
    "Chassis": "#535e69",
    "Drive": "#343c44",
    "Boards": "#252a36",
    "Pack": "#242a30",
    "Switch": "#252a30",
    "Holders": "#468a82",
    "Fasteners": "#b6c1cc",
}


def appearance(label, parent, section):
    label = label.lower()
    if "wrapped pack" in label:
        return "#285ca8"
    if "pololu mp6500 module" in label or label.endswith("(red)"):
        return "#bf333b"
    if "purple pcb" in label:
        return "#734ea1"
    if label.startswith("pcb") and parent == "IMU":
        return "#245da8"
    if label == "header pads" and parent == "IMU":
        return "#c4a054"
    if "m3 × 4" in label:
        return "#bd9148"
    if any(word in label for word in ("stepperonline", "screw", "header pins", "usb-c")):
        return "#aab2ba"
    return BASE_COLORS[section]


def export_parts(doc):
    def visit(group, section, moving=False, variant=None):
        for child in group.Group:
            if child.TypeId == "App::Part":
                key = child.Name
                if key in ("HoldersHigh", "HoldersLowMid"):
                    yield from visit(child, "Holders", True, "high" if key.endswith("High") else "lowmid")
                elif key.startswith("HolderFasteners"):
                    yield from visit(child, "Fasteners", moving, variant)
                elif key == "BatteryPack":
                    yield from visit(child, "Pack", True)
                elif key == "AdjustableCradle":
                    yield from visit(child, section, True)
                elif key == "SwitchHarness":
                    yield from visit(child, "Switch", True)
                else:
                    yield from visit(child, key if key in BASE_COLORS else section, moving, variant)
            elif child.TypeId == "Part::Feature" and child.Shape.Faces:
                shapes = child.Shape.Solids if section == "Fasteners" else [child.Shape]
                for index, shape in enumerate(shapes):
                    mesh = MeshPart.meshFromShape(Shape=shape.copy(), LinearDeflection=.48,
                                                  AngularDeflection=.36, Relative=False)
                    vertices, triangles = mesh.Topology
                    if not triangles:
                        continue
                    center = shape.BoundBox.Center
                    yield {
                        "id": f"{child.Name}-{index}",
                        "label": child.Label,
                        "section": section,
                        "moving": moving,
                        "variant": variant,
                        "color": appearance(child.Label, group.Name, section),
                        "center": [round(center.x, 3), round(center.z, 3), round(-center.y, 3)],
                        "v": [round(axis, 2) for vertex in vertices
                              for axis in (vertex.x - center.x, vertex.z - center.z, center.y - vertex.y)],
                        "f": [index for face in triangles for index in face],
                    }

    yield from visit(doc.MiniP5Assembly, "Chassis")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assembly", type=Path)
    parser.add_argument("bundle", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    doc = App.openDocument(str(args.assembly.resolve()))
    try:
        doc.Configuration.BatteryPosition = "Low"
        doc.recompute()
        parts = list(export_parts(doc))
    finally:
        App.closeDocument(doc.Name)
    packed = gzip.compress(json.dumps(parts, separators=(",", ":")).encode(), mtime=0)
    html = (HERE / "shell.html").read_text()
    html = html.replace("{{MESHES}}", base64.b64encode(packed).decode())
    html = html.replace("{{BUNDLE}}", args.bundle.read_text().replace("</script", "<\\/script"))
    args.output.write_text(html)
    print(f"Packed {len(parts)} meshes into {args.output}")


if __name__ == "__main__":
    main()
