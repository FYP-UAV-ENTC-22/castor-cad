# Laying flat parts out on sheets: shelf packing, a part turned 90 degrees when that fits better.
#
# Not a real nester: it packs bounding boxes onto shelves, biggest first. That is enough for parts that are mostly
# rectangular, and it never overlaps. Kerf is not compensated anywhere.
import Part
from FreeCAD import Vector as V

from lib.export import dxf_edges

GAP = 4.0                     # mm left between parts, and between a part and the sheet edge


def turned(wires):
    out = []
    for w in wires:
        w = w.copy(); w.rotate(V(0, 0, 0), V(0, 0, 1), 90); out.append(w)
    return out


def nest(items, sheet, gap=GAP):
    """items: [(name, wires, bounding box)], one entry per copy wanted. sheet: (width, height) mm.

    Returns one (DXF entities, marks) pair per sheet, where marks are the (name, x0, y0, x1, y1) boxes the parts
    landed in, so the caller can pick one to dimension."""
    items = sorted(items, key=lambda it: -it[2].XLength * it[2].YLength)
    sheets = []                                        # dict(shelves=[[y, height, next x]], top, ents, marks)
    def opts(w, b):
        t = turned(w); return [(w, b), (t, Part.makeCompound(t).BoundBox)]
    for n, w, bb in items:
        o = opts(w, bb); placed = False
        for sh in sheets:
            for ww, b in o:                            # an existing shelf
                for shelf in sh["shelves"]:
                    if shelf[2] + b.XLength + gap <= sheet[0] and b.YLength <= shelf[1] + 0.01:
                        sh["ents"] += dxf_edges(ww, shelf[2] - b.XMin, shelf[0] - b.YMin)
                        sh["marks"].append((n, shelf[2], shelf[0], shelf[2] + b.XLength, shelf[0] + b.YLength))
                        shelf[2] += b.XLength + gap; placed = True; break
                if placed: break
            if placed: break
            fit = [(b.YLength, k) for k, (ww, b) in enumerate(o) if sh["top"] + b.YLength + gap <= sheet[1] and b.XLength + 2 * gap <= sheet[0]]
            if fit:                                    # a new shelf on this sheet, in the lower orientation
                ww, b = o[min(fit)[1]]; y = sh["top"]
                sh["shelves"].append([y, b.YLength, 2 * gap + b.XLength]); sh["top"] = y + b.YLength + gap
                sh["ents"] += dxf_edges(ww, gap - b.XMin, y - b.YMin)
                sh["marks"].append((n, gap, y, gap + b.XLength, y + b.YLength)); placed = True; break
        if not placed:                                 # a new sheet
            fit = [(b.YLength, k) for k, (ww, b) in enumerate(o) if b.YLength + 2 * gap <= sheet[1] and b.XLength + 2 * gap <= sheet[0]]
            if not fit: raise RuntimeError(f"{n} does not fit on {sheet[0]} x {sheet[1]}")
            ww, b = o[min(fit)[1]]
            sheets.append(dict(shelves=[[gap, b.YLength, 2 * gap + b.XLength]], top=2 * gap + b.YLength,
                                ents=dxf_edges(ww, gap - b.XMin, gap - b.YMin),
                                marks=[(n, gap, gap, gap + b.XLength, gap + b.YLength)]))
    return [(sh["ents"], sh["marks"]) for sh in sheets]
