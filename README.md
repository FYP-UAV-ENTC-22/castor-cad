# castor-cad

CAD for CASTOR's hardware. One folder per assembly, with the shared machinery in `lib/`.

| Folder | What |
|---|---|
| `payload_rig/` | The rig the drones' cables attach to, and the release latch on it |
| `lib/` | Helpers every assembly uses: solid primitives, STL and DXF writers, sheet nesting, mass and inertia, pictures |
| `drone_mount/` | The structure on each drone that carries the cable to the rig |
| `grabcad/` | Third-party reference models (not in git): the solenoid, and S500 models measured for the drone-side mount |

Everything is a FreeCAD 1.0 script: the parameters are at the top of each generator, and rerunning
it writes the models, the parts to make and a mass report. Units are millimetres.

## Payload rig

A laser-cut plywood wheel that slots and bolts together, with eight identical mounting points on
its rim. The same printed latch holds each cable and, upside down in the centre, the detachable
payload. A latch holds with no power; a short pulse to a solenoid releases it, also under load.

| File | What |
|---|---|
| `payload_rig/payload_rig.py` | Generator for the whole rig. Change the parameters at the top and rerun. |
| `payload_rig/latch.py` | The latch: fork (two mirror-image halves round a 623ZZ bearing), pawl, printed plunger with a compression spring, torsion spring, body with walls round the solenoid, lid; for the `jf0530` solenoid, or `mini` |
| `payload_rig/latch_check.py` | Turns the latch through its whole motion: collisions, springs, closing by hand, release with and without load |
| `payload_rig/CASTOR_payload_rig.FCStd`, `.step` | The rig |
| `payload_rig/CASTOR_latch.FCStd` | The latch latched, tripped and open, side by side |
| `payload_rig/latch_exploded.png` | The latch's parts in assembly order |
| `payload_rig/print/*.stl` | Parts to print, already lying on their print side. `latch_pawl_pad.stl` is only for a pawl printed before the pad was part of it: glue one on the end of its tail, where the solenoid's rod lands |
| `payload_rig/physics.yaml` | Each body's mass, centre of mass and inertia (the rig, the payload, both together) in SI units, and the cable anchor of every latch rib. Estimated from the same densities as the mass report; castor-main copies it into the setup that uses these latch points. The payload also gets its outline box, for a simulator's collision shape |
| `payload_rig/meshes/` | What the rig looks like, for the simulators: one binary STL per body (rig, payload) and colour, in metres in the rig frame, coarse on purpose, and `meshes.yaml` listing them. castor-main copies it next to `physics.yaml` |
| `payload_rig/laser/plywood/` | Everything the rig is cut from, 3 mm plywood: one file per part (quantity in the name), and the same parts nested on whole sheets for several sheet or bed sizes (`ply3mm_<width>x<height>_<n>of<total>.dxf`). Kerf is not compensated. |
| `payload_rig/laser/acrylic/` | The four latch lids, 3 mm clear acrylic so the mechanism can be watched working, alone and nested (`acr3mm_...`). Plywood lids work just as well. |
| `payload_rig/laser/bench/` | The bench stand, kept for the record only: the fly rig replaced the bench rigs, so this is not cut. |

```bash
cd payload_rig
freecad payload_rig.py                  # build everything and show it
RIG_SHOTS=1 freecadcmd payload_rig.py   # no window: files and pictures
freecadcmd latch_check.py               # check the latch
SOL=mini freecadcmd payload_rig.py      # everything for the other solenoid (also works for latch_check.py)
RIG_LATCHES=0,2,4,6 freecadcmd payload_rig.py   # latches on other ribs (here: four drones, 90 degrees apart)
```

Measure the sheet you bought and set `t` in `payload_rig.py` before cutting. z = 0 is the
underside of the bottom deck and x points along rib 0.

## Drone mount

The part on one S500 that the cable hangs from. **v0.2**: two split collars clamp the slanted landing
gear legs, two straps slide through a coupler block on the drone's centre line and one M3 locks all
three, and the cable's 20 mm D-ring hangs on a pin through a lug under the block. Sliding the straps
is the only adjustment: both straps one hole changes the span 12 mm and walks the bar 19 mm down the
legs, one strap alone gives the 9.5 mm half step with the block 3 mm off the centre line. Eight
settings, 77 to 144 mm below the rails, which is the whole length of leg left free between the stock
battery tray and the ground. No release mechanism at this end. z = 0 is the rail axis and x runs
along the rails, so every number in the generator is a depth below the rails.

Where the bar meets its collar, the bar's flat sides fan out to the collar's own diameter and are
carved by the same cylinder the clamp is, so the two run into each other instead of one landing on
the other. The bar is deepest where the moment is, at the coupler, and tapers towards the clamp
where the moment has run out; the collar's length then follows from how far up the leg the carved
root reaches. None of those three numbers is chosen by eye and the generator prints them, along with
how hard the cable may pull before the bar yields, on every run.

Why it telescopes: the legs splay, 87.0 mm apart where they leave the frame and 186.9 at the skid,
so the gap grows 0.632 mm for every mm of depth and a fixed-length bar fits one height only.

| File | What |
|---|---|
| `drone_mount/drone_mount.py` | Generator for the whole mount. Prints the clash check against the airframe, the clearances, a mass report and every setting it can be put in |
| `drone_mount/airframe.py` | The S500 around the mount (rails, plates, stock battery holder, battery, landing gear), remodelled from measurements so the mount has something to fit against and be checked against. Never made |
| `drone_mount/print/*.stl` | Parts to print: the strap twice (the second turned 180 degrees about the vertical through the leg plane), the cap twice, the block once. Already in their print orientations, chosen by measuring bed contact and downward-facing area: strap with the bar on edge as it flies but turned over, which halves the gap under the bar (wants a brim and a 2.2 mm support shelf under the bar), cap with its collar axis upright (no support at all), block upside down so the sleeve bridges |
| `drone_mount/anchor_points.json` | Every setting in the drone body frame, in metres, with the mount's mass and inertia |
| `drone_mount/CASTOR_drone_mount.FCStd`, `.step` | The mount with the airframe around it |
| `drone_mount/v0_1/` | v0.1, which clamped the battery rails instead and weighed 124 g. Superseded 2026-12-15, kept as the fallback; its own generator and outputs |

```bash
cd ..                                         # the generators are run from the repo root
freecadcmd drone_mount/drone_mount.py         # geometry, clash check, mass report, print/*.stl
MOUNT_SHOTS=1 freecadcmd drone_mount/drone_mount.py    # the same plus the pictures
MOUNT_SET=4 freecadcmd drone_mount/drone_mount.py      # draw it at another setting (default: the lowest)
```

## lib

| File | What |
|---|---|
| `lib/shapes.py` | `box`, `cyl`, `prism`, `round_prism`, `rot` |
| `lib/export.py` | `print_stl` (a part for the printer), `visual_stl` (a body for a simulator, in metres), and the DXF writer: outlines, arcs, the measurement text and its own layer |
| `lib/nest.py` | Shelf packing: flat parts laid out on a sheet or laser bed, turned 90 degrees where that fits better |
| `lib/mass.py` | Mass, centre of mass and inertia of a part from a density or a datasheet mass, and how to add bodies up |
| `lib/render.py` | Pictures without a FreeCAD window |
| `lib/doc.py` | Documents the FreeCAD window can actually open: `freecadcmd` saves no view data, so a file made without a window opens grey with every part hidden. `write_view_data` puts the colours and the visibility into the saved `.FCStd` by hand |

A generator puts its own folder and the repository root on `sys.path`, then imports from `lib`.
