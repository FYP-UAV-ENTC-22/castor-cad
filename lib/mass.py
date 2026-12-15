# Mass, centre of mass and inertia of printed and bought parts.
#
# Every function takes `mat`, which is either a density in g/mm3 (anything below 0.1) or a mass in grams straight from a
# datasheet (anything above). A bought part given in grams is treated as uniform over its solid.
from FreeCAD import Vector as V


def mass_cg(shape, mat):
    """(mass g, centre of mass mm) of one part, for the mass report."""
    if mat < 0.1:
        return shape.Volume * mat, (shape.CenterOfGravity if hasattr(shape, "CenterOfGravity") else shape.CenterOfMass)
    return mat, shape.BoundBox.Center


def body_inertia(shape, mat):
    """(mass g, centre of mass mm, inertia about it g mm2 as 3x3) of one part."""
    sols = [x for x in shape.Solids if x.Volume > 1e-9]
    vol = sum(x.Volume for x in sols)
    if not sols:
        return mat if mat >= 0.1 else 0.0, shape.BoundBox.Center, [[0.0] * 3 for _ in range(3)]
    rho = mat if mat < 0.1 else mat / vol
    c = sum((x.CenterOfMass * x.Volume for x in sols), V()) * (1 / vol)
    out = [[0.0] * 3 for _ in range(3)]
    for x in sols:
        M, mi, d = x.MatrixOfInertia, rho * x.Volume, x.CenterOfMass - c
        own = ((M.A11, M.A12, M.A13), (M.A21, M.A22, M.A23), (M.A31, M.A32, M.A33))
        dv, dd = (d.x, d.y, d.z), d.x ** 2 + d.y ** 2 + d.z ** 2
        for a in range(3):
            for b in range(3):
                out[a][b] += rho * own[a][b] + mi * ((dd if a == b else 0.0) - dv[a] * dv[b])
    return rho * vol, c, out


def combine(items):
    """(mass, centre, inertia about the centre) of point-free bodies [(m, c, I)], parallel-axis theorem."""
    M = sum(m for m, _, _ in items)
    c = sum((cc * m for m, cc, _ in items), V()) * (1 / M)
    out = [[0.0] * 3 for _ in range(3)]
    for m, cc, inn in items:
        d = cc - c
        dv, dd = (d.x, d.y, d.z), d.x ** 2 + d.y ** 2 + d.z ** 2
        for a in range(3):
            for b in range(3):
                out[a][b] += inn[a][b] + m * ((dd if a == b else 0.0) - dv[a] * dv[b])
    return M, c, out


def si(m, c, inn):
    """one body in SI units, the shape a physics file wants: grams and mm in, kg and m out."""
    return {"mass_kg": round(m * 1e-3, 5), "center_of_mass_m": [round(v * 1e-3, 5) for v in (c.x, c.y, c.z)],
            "inertia_kg_m2": [[round(v * 1e-9, 8) for v in row] for row in inn]}
