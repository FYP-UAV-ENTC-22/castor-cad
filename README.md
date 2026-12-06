# castor-cad

CAD for CASTOR's hardware. Files sit at the repository root.

## Payload rig

The rig that the drones' cables attach to: a laser-cut plywood wheel that slots and bolts
together, with eight identical mounting points on its rim. The same printed latch holds each
cable and, upside down in the centre, the detachable payload. A latch holds with no power; a
short pulse to a small solenoid releases it, also under load.

| File | What |
|---|---|
| `payload_rig.py` | Generator for the whole rig (FreeCAD 1.0). Change the parameters at the top and rerun. |
| `latch.py` | The latch: fork (two mirror-image halves round a 623ZZ bearing), pawl, plunger, torsion spring, body, lid; two versions (`mini` and `jf0530` solenoid) |
| `latch_check.py` | Turns the latch through its whole motion: collisions, springs, closing by hand, release with and without load |
| `render.py` | Pictures without a FreeCAD window |
| `CASTOR_payload_rig.FCStd`, `.step` | The rig |
| `CASTOR_latch.FCStd` | The latch latched, tripped and open, side by side |
| `latch_exploded.png` | The latch's parts in assembly order |
| `print/*.stl` | Parts to print, already lying on their print side |
| `laser/*.dxf` | Parts to cut (one file per part, quantity in the name) and ready-made 600 x 400 sheets. Kerf is not compensated. |

```bash
freecad payload_rig.py                  # build everything and show it
RIG_SHOTS=1 freecadcmd payload_rig.py   # no window: files and pictures
freecadcmd latch_check.py               # check the latch (SOL=jf0530 for the other version)
```

Measure the sheet you bought and set `t` in `payload_rig.py` before cutting. Units are
millimetres; z = 0 is the underside of the bottom deck and x points along rib 0.
