# Solid primitives used by every assembly. Units mm, z up.
import Part
from FreeCAD import Vector as V


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0))


def prism(pts, z0, z1):
    w = [V(x, y, z0) for x, y in pts]
    return Part.Face(Part.makePolygon(w + [w[0]])).extrude(V(0, 0, z1 - z0))


def round_prism(pts, r, z0, z1):
    """prism with every vertical edge rounded by up to r"""
    s = prism(pts, z0, z1)
    edges = [e for e in s.Edges if abs(e.Vertexes[0].Z - e.Vertexes[-1].Z) > 1e-6]
    try:
        return s.makeFillet(r, edges)
    except Exception:
        return s


def rot(s, deg, p=(0.0, 0.0)):
    """a copy of s turned about a vertical axis through p"""
    s = s.copy(); s.rotate(V(p[0], p[1], 0), V(0, 0, 1), deg); return s
