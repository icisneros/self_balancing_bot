"""Tessellate the saved V2 assembly with FreeCAD's Python into a local glTF asset."""
import argparse
from array import array
import hashlib
import json
from pathlib import Path
import struct


HERE = Path(__file__).resolve().parent
ASSEMBLY = HERE.parent / "mechanical/v2/baseline/assembly.FCStd"
WHEELS = {
    side: {side + suffix for suffix in ("Wheel", "Hub", "WheelHardware")}
    for side in ("Left", "Right")
}
ENVELOPES = {"MotorExits", "PlugAllowance", "BendAllowance", "U1PlugSpace", "PCMReserve"}


class Glb:
    def __init__(self):
        self.data = bytearray()
        self.doc = {
            "asset": {"version": "2.0", "generator": "FreeCAD A1-E bench visualizer"},
            "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [],
            "materials": [], "bufferViews": [], "accessors": [],
        }
        self.colors = {}

    def material(self, color):
        if color not in self.colors:
            srgb = [int(color[i:i + 2], 16) / 255 for i in (0, 2, 4)]
            linear = [v / 12.92 if v <= .04045 else ((v + .055) / 1.055) ** 2.4 for v in srgb]
            self.colors[color] = len(self.doc["materials"])
            self.doc["materials"].append({"name": color, "pbrMetallicRoughness": {
                "baseColorFactor": linear + [1], "metallicFactor": 0, "roughnessFactor": .68,
            }})
        return self.colors[color]

    def accessor(self, values, component_type, kind, count, **bounds):
        offset = len(self.data)
        self.data.extend(values.tobytes())
        views = self.doc["bufferViews"]
        accessors = self.doc["accessors"]
        views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(self.data) - offset})
        accessors.append({"bufferView": len(views) - 1, "componentType": component_type,
                          "type": kind, "count": count, **bounds})
        return len(accessors) - 1

    def primitive(self, shape, pivot, color):
        positions, indices = [], array("I")
        # Keep face seams so the browser can smooth curves without rounding CAD edges.
        for face in shape.Faces:
            points, triangles = face.tessellate(.22)
            if triangles:
                offset = len(positions)
                positions.extend(tuple((point - pivot) * .001) for point in points)
                indices.extend(offset + i for triangle in triangles for i in triangle)
        if not indices:
            return None
        columns = list(zip(*positions))
        pos = self.accessor(array("f", (v for point in positions for v in point)),
                            5126, "VEC3", len(positions),
                            min=[min(c) for c in columns], max=[max(c) for c in columns])
        index = self.accessor(indices, 5125, "SCALAR", len(indices))
        return {"attributes": {"POSITION": pos}, "indices": index, "material": self.material(color)}

    def node(self, name, translation=None, primitives=None, parent=None):
        node = {"name": name}
        if translation is not None:
            node["translation"] = [v * .001 for v in translation]
        if primitives:
            node["mesh"] = len(self.doc["meshes"])
            self.doc["meshes"].append({"primitives": primitives})
        index = len(self.doc["nodes"])
        self.doc["nodes"].append(node)
        children = self.doc["scenes"][0]["nodes"] if parent is None else (
            self.doc["nodes"][parent].setdefault("children", []))
        children.append(index)
        return index

    def write(self, path):
        self.doc["buffers"] = [{"byteLength": len(self.data)}]
        header = json.dumps(self.doc, separators=(",", ":")).encode()
        header += b" " * (-len(header) % 4)
        temporary = path.with_suffix(".tmp")
        with temporary.open("wb") as out:
            out.write(struct.pack("<4sII", b"glTF", 2, 28 + len(header) + len(self.data)))
            out.write(struct.pack("<I4s", len(header), b"JSON"))
            out.write(header)
            out.write(struct.pack("<I4s", len(self.data), b"BIN\0"))
            out.write(self.data)
        temporary.replace(path)


def export(source, output):
    import FreeCAD
    import Part  # Register the saved document types.

    doc = FreeCAD.openDocument(str(source))
    glb = Glb()
    glb.doc["asset"]["extras"] = {"assembly": source.name,
                                  "sourceSha256": hashlib.sha256(source.read_bytes()).hexdigest()}
    left, right = (doc.getObject(side + "Wheel").Shape.optimalBoundingBox(False).Center
                   for side in WHEELS)
    if left.y <= right.y or abs(left.x - right.x) > .01 or abs(left.z - right.z) > .01:
        raise ValueError("Expected two coaxial wheels with left at +Y in the saved assembly")
    axle = (left + right) * .5
    root = glb.node("Chassis")
    pivots = {"Left": left, "Right": right}
    parents = {side: glb.node(side + "WheelPivot", point - axle, parent=root)
               for side, point in pivots.items()}
    for obj in doc.Objects:
        if obj.TypeId not in ("Part::Feature", "App::Link") or obj.Name in ENVELOPES:
            continue
        side = next((side for side, names in WHEELS.items() if obj.Name in names), None)
        colors = list(obj.Palette)
        shapes = [obj.Shape] if len(colors) == 1 else obj.Shape.childShapes()
        if len(shapes) != len(colors):
            raise ValueError(f"{obj.Name}: shape palette mismatch")
        pivot = pivots.get(side, axle)
        primitives = [glb.primitive(shape, pivot, color) for shape, color in zip(shapes, colors)]
        primitives = [primitive for primitive in primitives if primitive]
        if not primitives:
            raise ValueError(f"{obj.Name}: no exportable mesh")
        glb.node(obj.Name, primitives=primitives, parent=parents.get(side, root))
    output.parent.mkdir(parents=True, exist_ok=True)
    glb.write(output)
    print(f"{output} · {len(glb.doc['meshes'])} CAD components · {output.stat().st_size:,} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--assembly", type=Path, default=ASSEMBLY)
    parser.add_argument("--output", type=Path, default=HERE / ".build/assembly.glb")
    args = parser.parse_args()
    export(args.assembly.resolve(), args.output.resolve())
