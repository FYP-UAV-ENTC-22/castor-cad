# castor-cad

CAD for CASTOR's hardware. Files sit at the repository root.

## Payload rig

The rig that the drones' cables attach to: a laser-cut plywood wheel that slots and bolts
together, with eight identical mounting points on its rim. The same printed latch holds each
cable and, upside down in the centre, the detachable payload. A latch holds with no power; a
short pulse to a solenoid releases it, also under load.

| File | What |
|---|---|
| `payload_rig.py` | Generator for the whole rig (FreeCAD 1.0). Change the parameters at the top and rerun. |
| `latch.py` | The latch: fork (two mirror-image halves round a 623ZZ bearing), pawl, printed plunger with a compression spring, torsion spring, body with walls round the solenoid, lid; for the `jf0530` solenoid, or `mini` |
| `latch_check.py` | Turns the latch through its whole motion: collisions, springs, closing by hand, release with and without load |
| `render.py` | Pictures without a FreeCAD window |
| `CASTOR_payload_rig.FCStd`, `.step` | The rig |
| `CASTOR_latch.FCStd` | The latch latched, tripped and open, side by side |
| `latch_exploded.png` | The latch's parts in assembly order |
| `print/*.stl` | Parts to print, already lying on their print side. `latch_pawl_pad.stl` is only for a pawl printed before the pad was part of it: glue one on the end of its tail, where the solenoid's rod lands |
| `physics.yaml` | Each body's mass, centre of mass and inertia (the rig, the payload, both together) in SI units, and the cable anchor of every latch rib. Estimated from the same densities as the mass report; castor-main copies it into the setup that uses these latch points. The payload also gets its outline box, for a simulator's collision shape |
| `meshes/` | What the rig looks like, for the simulators: one binary STL per body (rig, payload) and colour, in metres in the rig frame, coarse on purpose, and `meshes.yaml` listing them. castor-main copies it next to `physics.yaml` |
| `laser/*.dxf` | Parts to cut: one file per part (quantity in the name), and whole sheets for several sheet sizes (`ply3mm_<width>x<height>_<n>of<total>.dxf`, `bench_acrylic_...`). Kerf is not compensated. |

```bash
freecad payload_rig.py                  # build everything and show it
RIG_SHOTS=1 freecadcmd payload_rig.py   # no window: files and pictures
freecadcmd latch_check.py               # check the latch
SOL=mini freecadcmd payload_rig.py      # everything for the other solenoid (also works for latch_check.py)
RIG_LATCHES=0,2,4,6 freecadcmd payload_rig.py   # latches on other ribs (here: four drones, 90 degrees apart)
```

Measure the sheet you bought and set `t` in `payload_rig.py` before cutting. Units are
millimetres; z = 0 is the underside of the bottom deck and x points along rib 0.
