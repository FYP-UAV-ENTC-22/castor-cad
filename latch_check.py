# Checks the latch on the computer: geometry in motion, springs, closing by hand, release with and without load.
#   freecadcmd latch_check.py            (SOL=jf0530 for the other solenoid)
# Prints every number it judges by. Friction values: steel on ABS 0.06-0.12 measured in the literature; 0.3 used as worst case.
import functools, math, os, sys
print = functools.partial(print, flush=True)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd())
import latch as K
from latch import L, A, B, Q, rot
from FreeCAD import Vector as V

SOL = os.environ.get("SOL", "mini")
TOL = 0.02                      # mm3 of overlap counted as touching, not colliding
bad = []
def vol(a, b): return a.common(b).Volume if a.BoundBox.intersect(b.BoundBox) else 0.0
def check(name, ok, info=""):
    print(("  ok    " if ok else "  FAIL  ") + name + (" : " + info if info else ""))
    if not ok: bad.append(name)

fork0, brg0, pawl0 = K.fork(), K.bearing(), K.pawl()
nose0 = fork0.fuse(brg0)
hw = K.hardware(SOL)
body, lid = K.body(SOL), K.lid(SOL)
fixed = body.fuse([lid, hw["Solenoid"][0], hw["Spacers"][0], hw["Washers"][0]])
f = K.SPRINGS["fork"]
print(f"latch {SOL}: fork pivot (0,0), bar ({A},0), bearing ({-B},0), pawl pivot ({Q[0]:.2f},{Q[1]:.2f}); "
      f"cavity {L['cavity']:.1f}, fork {L['fork_t']:.1f} thick, cheeks {L['cheek']}, pins {K.PIVOT_LEN} / {K.BEARING_PIN_LEN} mm")

print("1 latched: every pair of parts")
m = K.moving(0, 0)
parts = dict(m); parts.update(body=body, lid=lid, solenoid=hw["Solenoid"][0], spacers=hw["Spacers"][0], washers=hw["Washers"][0])
touch = {("fork", "bearing"), ("bearing", "pawl"), ("fork", "fork_pin"), ("pawl", "pawl_pin"), ("bearing", "bearing_pin"),
         ("fork_pin", "fork_spring"), ("pawl", "pawl_spring"), ("body", "fork_spring"), ("pawl", "body"),
         ("pawl_spring", "spacers")}                          # the torsion spring's legs must not go into the body at all
press = {("fork", "bearing_pin")}                        # pressed in on purpose
names = list(parts); worst = []
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = names[i], names[j]
        if (a, b) in press or (b, a) in press: continue
        v = vol(parts[a], parts[b])
        if v > (0.3 if (a, b) in touch or (b, a) in touch else TOL): worst.append((a, b, round(v, 2)))
check("no part overlaps another", not worst, str(worst) if worst else "")
check("bearing ring clear of the fork's pocket walls (only the raised rings touch it)",
      vol(brg0, fork0) < TOL, f"{vol(brg0, fork0):.3f} mm3")
d = brg0.distToShape(fork0.cut(K.cyl(L['boss_d'] / 2 + 0.01, 0, 30, -B, 0)))[0]
check("bearing's outer ring has clearance to the cheeks", d > 0.05, f"{d:.2f} mm")

print("2 motion")
angles = [-4, -2, -1, 0, 1, 2, 4, 6, 8, 10, 13, 16, 20, 25, 30, 35, 40, 45, 50, 55, L["theta_open"]]
need = {}
for th in angles:
    fk = rot(nose0, th)
    h = vol(fk, fixed)
    if h > TOL: bad.append(f"fork {th}"); print(f"  FAIL  fork at {th} deg hits the housing by {h:.2f} mm3")
    pl = K.plungers(th, 0)
    for k in ("fork_pin", "fork_spring"):
        h = vol(pl[k], fixed if k == "fork_pin" else lid)
        if h > TOL: bad.append(f"{k} {th}"); print(f"  FAIL  {k} at {th} deg hits {h:.2f}")
    hp = vol(pl["fork_pin"], rot(fork0, th))
    if hp > 0.3: bad.append(f"fork pin {th}"); print(f"  FAIL  fork plunger digs into the fork at {th} deg: {hp:.2f}")
    phi = None
    for k in range(0, 81):
        if vol(fk, rot(pawl0, 0.5 * k, Q)) < TOL: phi = 0.5 * k; break
    need[th] = phi
print("  pawl angle needed to let the fork pass: " + "  ".join(f"{t}:{v}" for t, v in need.items()))
check("pawl can always get out of the way", all(v is not None for v in need.values()))
pmax = max(v for v in need.values() if v is not None)
for ph in (pmax, pmax + 2):
    h = vol(rot(pawl0, ph, Q), fixed.fuse(K.plungers(0, 0)["fork_pin"]))
    check(f"pawl swung to {ph} deg clear of the housing", h < TOL, f"{h:.3f} mm3")
check("fork plunger keeps touching the fork up to the stop", all(vol(K.plungers(t, 0)["fork_pin"], rot(fork0, t - 0.3)) > 0 for t in (0, 20, 40, L["theta_open"])))
check("pawl clicks in once the fork is pushed past closed", need[-1] == 0.0 and need[-2] == 0.0)
open_hit = next((t for t in [L["theta_open"] + 0.5 * k for k in range(1, 30)] if vol(rot(nose0, t), fixed) > TOL), None)
check("the open fork lands on its stop", open_hit is not None and open_hit < L["theta_open"] + 3, f"stop at {open_hit} deg")

print("3 springs")
def wahl(c): return (4 * c - 1) / (4 * c - 4) + 0.615 / c
def rate(s): D = s["od"] - s["wire"]; return 79e3 * s["wire"] ** 4 / (8 * D ** 3 * s["coils"])
def solid(s): return (s["coils"] + 2) * s["wire"]
def stress(s, F): D = s["od"] - s["wire"]; return 8 * F * D / (math.pi * s["wire"] ** 3) * wahl(D / s["wire"])
kf = rate(f)
lf = [K.spring_len(t) for t in range(0, int(L["theta_open"]) + 1)]
lo, hi = min(lf), max(lf); Fmax = kf * (f["free"] - lo)
print(f"  fork spring OD {f['od']} wire {f['wire']} free {f['free']}: rate {kf:.3f} N/mm, length {hi:.1f} to {lo:.1f} mm (solid {solid(f):.1f}), "
      f"force {kf * (f['free'] - hi):.2f} to {Fmax:.2f} N, stress {stress(f, Fmax):.0f} MPa")
check("fork spring never solid, always pushing", lo > solid(f) + 0.5 and hi < f["free"] - 0.5)
check("fork spring stress below 900 MPa (35 % of music wire strength)", stress(f, Fmax) < 900)
ts = K.TS; t0, kt = K.torsion_torque(0); t1, _ = K.torsion_torque(pmax)
sig = 32 * t1 / (math.pi * ts["wire"] ** 3) * 1.1
ids = ts["coil_id"] * ts["coils"] / (ts["coils"] + math.radians(K.TS["free_angle"] - (ts["leg_fix"] - ts["leg_move"]) + pmax) / (2 * math.pi))
print(f"  pawl torsion spring wire {ts['wire']}, {ts['coils']} coils, ID {ts['coil_id']}: {kt:.2f} N mm/rad, torque {t0:.2f} at rest to {t1:.2f} at {pmax} deg, "
      f"stress {sig:.0f} MPa, coil ID shrinks to {ids:.2f} mm")
check("torsion spring stress below 1600 MPa (60 % of music wire strength, bending)", sig < 1600)
check("torsion coil stays loose on the 3 mm pin", ids > 3.05)
def tau_fork(th, mu):
    """opening torque from the fork plunger, N mm: push F/cos(theta) normal to the flat, friction mu along it at lever H_FLAT"""
    t = math.radians(th)
    F = kf * (f["free"] - K.spring_len(th))
    return F / math.cos(t) * (K.fork_lever(th) - mu * K.H_FLAT)
def pawl_spring_torque(ph):
    """clockwise (holding) torque of the torsion spring on the pawl, N mm"""
    return K.torsion_torque(ph)[0]
print("  fork opening torque, N mm, friction 0.12 / 0.30: " + "  ".join(f"{t}:{tau_fork(t, .12):.1f}/{tau_fork(t, .3):.1f}" for t in (0, 20, 40, 60, L["theta_open"])))
check("fork spring opens the fork all the way even at friction 0.3", min(tau_fork(t, .3) for t in range(0, int(L["theta_open"]) + 1)) > 0.3)

print("4 the bar")
ys = [-1.6 + 0.1 * i for i in range(197)]
def hits(y, th): return vol(K.bar(y), rot(fork0, th)) > TOL
low = [y for y in ys if y < 5 and not hits(y, 0)]
check("latched: the bar is trapped", bool(low) and max(low) < 1.0, f"bar can sit at y = {min(low):.1f} to {max(low):.1f}")
# pushing the bar in by hand: the fork starts on its open stop and may only be pushed shut by the bar
th, jam, path = L["theta_open"], None, []
for y in reversed(ys):
    if hits(y, th):
        cand = [th - 0.25 * k for k in range(1, 400) if th - 0.25 * k >= -4.5]
        nxt = next((c for c in cand if not hits(y, c)), None)
        if nxt is None or (th - nxt) > 15:
            if not hits(y, min(L["theta_open"], th + 2)): jam = y
            break
        th = nxt
    path.append((round(y, 1), th))
check("pushing the bar in turns the fork shut, nothing jams", jam is None and th <= -0.5, f"fork at {th:.1f} deg with the bar at y = {path[-1][0]}")
y_first = next(y for y, t in path if t < L["theta_open"])
check("open fork: nothing in the mouth above the prong the bar pushes", all(not hits(y, L["theta_open"]) for y in ys if y > y_first + 0.2), f"bar meets the prong at y = {y_first}")
print("  the bar leaves under load along the same path, backwards (the load turns the fork open)")
print("  fork angle while the bar goes in: " + "  ".join(f"y{y}:{t:.0f}" for y, t in path[::12]))
print(f"  hand force at the end: about {(tau_fork(0, .3) + 2) / A:.1f} N on the bar (fork spring plus pawl)")

print("5 release")
ca = math.cos(math.radians(L["alpha"]))
def rod(F, mu):
    N = (F * A / B + tau_fork(0, 0) / B) / ca
    tip = N * (math.sin(math.radians(L["draw"])) + mu * math.cos(math.radians(L["draw"])))
    pivot = N * 0.3 * 1.5
    trip = math.degrees(L["engage"] / L["c"])
    # the pivot friction is counted at the pawl pin
    return N, (tip * L["c"] + pivot + pawl_spring_torque(trip)) / L["d"]
print("   load N   on pawl N   rod N (bearing)   rod N if a plain pin, friction 0.10 / 0.30")
for F in (0, 5, 12, 25, 45):
    print(f"  {F:6d}  {rod(F, 0)[0]:9.1f}   {rod(F, 0.01)[1]:9.2f}          {rod(F, 0.10)[1]:5.2f} / {rod(F, 0.30)[1]:5.2f}")
gst = L["engage"] / L["c"] * L["d"]
check("solenoid stroke is enough", gst + 0.4 < K.SOLENOIDS[SOL]["stroke"], f"needs {gst + 0.4:.2f} mm of {K.SOLENOIDS[SOL]['stroke']}")
# no load (slack cable): while the bearing rolls past the pawl, the pawl plunger pushes back; the fork plunger must win
phi_rod = math.degrees((K.SOLENOIDS[SOL]["stroke"] - 0.4) / L["d"])
print(f"  no-load release: fork torque left after the pawl pushes back, N mm. The rod holds the pawl at {phi_rod:.1f} deg during the pulse.")
worst = 99.0; rows = []
for th in [0.5, 1, 2, 3, 4, 6, 8, 10, 13, 16, 20, 25, 30]:
    fk = rot(brg0, th)
    lo_, hi_ = 0.0, 40.0
    if vol(fk, pawl0) < TOL: continue
    for _ in range(18):
        mid = (lo_ + hi_) / 2
        if vol(fk, rot(pawl0, mid, Q)) < 0.0005: hi_ = mid
        else: lo_ = mid
    ph = hi_
    if ph <= phi_rod: rows.append(f"{th}:rod"); continue                 # the pulse still holds the pawl clear
    pw = rot(pawl0, ph + 0.02, Q)
    dist, pts, _ = fk.distToShape(pw)
    pb, pp = pts[0]
    c = V(-B * math.cos(math.radians(th)), -B * math.sin(math.radians(th)), pb.z)
    n = c - pp; n.normalize()                                          # pawl pushes the bearing along n, through its centre
    arm_q = (pp.x - Q[0]) * n.y - (pp.y - Q[1]) * n.x                  # moment of a unit push about the pawl pivot
    tsp = pawl_spring_torque(ph)
    fmag = -tsp / arm_q if abs(arm_q) > 1e-6 else 1e9                  # push the pawl spring can produce (pawl in balance)
    if fmag < 0: fmag = 0.0                                            # spring pulls the pawl away: no push
    mo = c.x * (fmag * n.y) - c.y * (fmag * n.x)                       # moment of the push about the fork pivot
    net = tau_fork(th, 0.3) + mo
    worst = min(worst, net); rows.append(f"{th}:{net:.1f}")
print("  " + "  ".join(rows))
check("no-load release: the fork always keeps opening", worst > 1.0, f"smallest margin {worst:.1f} N mm")
print("RESULT: " + ("all checks pass" if not bad else "FAILED: " + ", ".join(bad)))
