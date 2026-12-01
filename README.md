# castor-cad

CAD for CASTOR's hardware. Files sit at the repository root.

## Payload rig

The rig that the drones' cables attach to. It is a two-plate cylinder with eight
cable mounting points on its rim, a servo pin-pull release at each point, avionics
(Raspberry Pi 4, IMU, servo driver, power) on the top plate, and a four-lug twist lock
under the bottom plate that holds a detachable payload.

| File | What |
|---|---|
| `payload_rig.py` | Generator script (FreeCAD 1.0). Change the parameters at the top and rerun. |
| `CASTOR_payload_rig.FCStd` | FreeCAD model with colours |
| `CASTOR_payload_rig.step` | The same geometry as STEP |
| `payload_rig_*.png` | Views (iso, front, top, right, bottom) |

```bash
freecad payload_rig.py                  # build, colour, save the .FCStd and .step, show the model
RIG_SHOTS=1 freecad payload_rig.py      # also write the PNG views
freecadcmd payload_rig.py               # headless: geometry and .step only, no colours
```

Units are millimetres. The origin is the payload interface plane (the underside of the
rig's receiver plate), with x pointing at mounting point 0.
