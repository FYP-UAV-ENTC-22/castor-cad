# Writing parts out: meshes for a printer, meshes for a simulator, and DXF for a laser cutter.
#
# DXF is written by hand (AC1009, millimetres) rather than through FreeCAD's exporter, because every cutter we have sent
# files to reads that dialect, and because the measurement text has to land on its own layer. Two layers: CUT is the path,
# DIMS is reference text and tick marks, red on purpose so nobody cuts it.
import math
import FreeCAD as App
import Part
import MeshPart
from FreeCAD import Vector as V


# ----------------------------------------------------------------------------------- meshes
def print_stl(path, shape, lin=0.03, ang=0.15):
    """One part as a mesh for a printer: a copy moved to lie on z = 0, centred on x and y. Fine by default (0.03 mm
    chord), since this is the file that gets made. Returns the bounding box of the part as it was given."""
    s = shape.copy(); b = s.BoundBox; s.translate(V(-b.Center.x, -b.Center.y, -b.ZMin))
    MeshPart.meshFromShape(Shape=s, LinearDeflection=lin, AngularDeflection=ang).write(path)
    return b


def visual_stl(path, shapes, lin, ang, scale=1e-3):
    """Several shapes as one binary STL for a simulator to draw: scaled (mm to m by default), coarse on purpose.
    Returns the triangle count."""
    m = App.Matrix(); m.scale(scale, scale, scale)
    mesh = MeshPart.meshFromShape(Shape=Part.makeCompound(list(shapes)), LinearDeflection=lin, AngularDeflection=ang)
    mesh.transform(m)
    mesh.write(path)
    return mesh.CountFacets


# ----------------------------------------------------------------------------------- flat parts, DXF
def flat_wires(s):
    """outline of a flat part lying in x-y: the wires of its largest bottom face"""
    f = max((f for f in s.Faces if abs(abs(f.normalAt(0, 0).z) - 1) < 1e-6), key=lambda f: f.Area)
    return f.Wires


def dxf_edges(wires, dx=0.0, dy=0.0):
    out = []
    for w in wires:
        for e in w.Edges:
            c = e.Curve
            if isinstance(c, Part.Circle):
                cx, cy = c.Center.x + dx, c.Center.y + dy
                if len(e.Vertexes) < 2: out.append(("CIRCLE", cx, cy, c.Radius)); continue
                p, m, q = e.valueAt(e.FirstParameter), e.valueAt((e.FirstParameter + e.LastParameter) / 2), e.valueAt(e.LastParameter)
                an = [math.degrees(math.atan2(v.y + dy - cy, v.x + dx - cx)) % 360 for v in (p, m, q)]
                ccw = (an[1] - an[0]) % 360 < (an[2] - an[0]) % 360
                out.append(("ARC", cx, cy, c.Radius, *((an[0], an[2]) if ccw else (an[2], an[0]))))
            elif isinstance(c, (Part.Line, Part.LineSegment)):
                a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
                out.append(("LINE", a.x + dx, a.y + dy, b.x + dx, b.y + dy))
            else:
                pts = e.discretize(24)
                out += [("LINE", a.x + dx, a.y + dy, b.x + dx, b.y + dy) for a, b in zip(pts, pts[1:])]
    return out


def txt(s, x, y, h, centre=True):
    """a TEXT entity; x, y is the left end of the baseline, so centring is done here"""
    return ("TEXT", x - (0.62 * h * len(s) / 2 if centre else 0), y, h, s)


def dim_ents(name, x0, y0, x1, y1, h=7.0):
    """one part's width and height, measured on the part itself: the two lines really are that long, so a shop
    can check that the file came in at 1:1. They go on their own layer, which is not a cut path."""
    t, yw, xh = h * 0.5, y0 + h * 1.8, x0 + h * 1.8                   # the lines sit just inside the bottom and left edges
    return [("LINE", x0, yw, x1, yw), ("LINE", x0, yw - t, x0, yw + t), ("LINE", x1, yw - t, x1, yw + t),
            ("LINE", xh, y0, xh, y1), ("LINE", xh - t, y0, xh + t, y0), ("LINE", xh - t, y1, xh + t, y1),
            txt(f"{x1 - x0:.1f} mm", (x0 + x1) / 2, yw + t * 0.7, h),
            txt(f"{y1 - y0:.1f} mm", xh + t * 0.9, (y0 + y1) / 2, h, centre=False),
            txt(name, x0 + h, y1 - h * 1.8, h, centre=False)]


def dim_h(xl, yl):
    """text and tick size that still fits inside the part it measures"""
    return max(2.5, min(7.0, min(xl, yl) / 7.0))


LAYERS = [("CUT", 7), ("DIMS", 1)]                                    # the measurements are red on purpose: reference, not a cut path
def write_dxf(path, ents, dims=()):
    o = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4",
         "9", "$DWGCODEPAGE", "3", "ANSI_1252",                       # without it some readers refuse the TEXT entities
         "0", "ENDSEC", "0", "SECTION", "2", "TABLES", "0", "TABLE", "2", "LAYER", "70", str(len(LAYERS))]
    for n, col in LAYERS: o += ["0", "LAYER", "2", n, "70", "0", "62", str(col), "6", "CONTINUOUS"]
    o += ["0", "ENDTAB", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for lay, group in (("CUT", ents), ("DIMS", dims)):
        for e in group:
            k = e[0]
            o += ["0", k, "8", lay]
            if k == "TEXT": o += ["10", f"{e[1]:.4f}", "20", f"{e[2]:.4f}", "30", "0", "40", f"{e[3]:.4f}", "1", e[4]]
            else:
                v = [f"{x:.4f}" for x in e[1:]]
                if k == "LINE": o += ["10", v[0], "20", v[1], "30", "0", "11", v[2], "21", v[3], "31", "0"]
                else: o += ["10", v[0], "20", v[1], "30", "0", "40", v[2]] + (["50", v[3], "51", v[4]] if k == "ARC" else [])
    open(path, "w").write("\n".join(o + ["0", "ENDSEC", "0", "EOF"]) + "\n")
