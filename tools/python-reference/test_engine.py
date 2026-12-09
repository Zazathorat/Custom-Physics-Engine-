"""Mirrors Assets/CustomPhysics/Tests/Editor/PhysicsTests.cs."""
import math, random, sys, time
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else ".")
from engine import *

results = []
def check(name, cond, info=""):
    results.append((name, bool(cond), info))

def world(sleep=False, **kw):
    return World(Settings(allow_sleep=sleep, **kw))

# Free fall
w = world(); b = w.add(Body.sphere((0, 100, 0), .5, 1)); b.lin_drag = 0
for _ in range(120): w.step(1 / 120)
check("FreeFall", abs(b.pos[1] - (100 - .5 * 9.81)) < .05 and abs(b.vel[1] + 9.81) < .01, f"y={b.pos[1]:.4f}")

# Projectile
w = world(); sp, ang = 20, math.radians(45)
b = w.add(Body.sphere((0, 0, 0), .1, 1)); b.lin_drag = 0; b.vel = V(sp * math.cos(ang), sp * math.sin(ang), 0)
prev = b.pos
for _ in range(2000):
    prev = b.pos.copy(); w.step(1 / 240)
    if b.pos[1] < 0: break
R = sp * sp * math.sin(2 * ang) / 9.81
check("Projectile", abs(prev[0] - R) < .3, f"x={prev[0]:.3f} R={R:.3f}")

# Sphere-sphere
out = []
n = collide(Body.sphere((0, 0, 0), 1, 1), Body.sphere((1.5, 0, 0), 1, 1), out)
check("SphereSphere", n == 1 and abs(out[0].pen - .5) < 1e-4 and abs(out[0].n[0] - 1) < 1e-4)
check("SphereSphereSep", collide(Body.sphere((0, 0, 0), 1, 1), Body.sphere((2.01, 0, 0), 1, 1), []) == 0)
out = []
n = collide(Body.sphere((0, .8, 0), 1, 1), Body.plane((0, 0, 0), (0, 1, 0)), out)
check("SpherePlane", n == 1 and abs(out[0].pen - .2) < 1e-4)
out = []
n = collide(Body.sphere((0, 1.4, 0), .5, 1), Body.box((0, 0, 0), Q(), (1, 1, 1), 1), out)
check("SphereBox", n == 1 and abs(out[0].pen - .1) < 1e-4 and abs(out[0].n[1] + 1) < 1e-4, f"{out[0].pen if out else None}")
check("BoxBoxSep", collide(Body.box((0, 0, 0), Q(), (1, 1, 1), 1), Body.box((2.3, 2.3, 0), Q.euler(0, 0, 45), (1, 1, 1), 1), []) == 0)
out = []
n = collide(Body.box((0, 0, 0), Q(), (1, 1, 1), 1), Body.box((0, 1.95, 0), Q(), (1, 1, 1), 1), out)
check("BoxBoxStack4", n == 4 and all(abs(c.pen - .05) < 1e-3 and abs(c.n[1] - 1) < 1e-4 for c in out), f"n={n}")
check("BoxPlane4", collide(Body.box((0, .49, 0), Q(), (.5, .5, .5), 1), Body.plane((0, 0, 0), (0, 1, 0)), []) == 4)

# Extra: rotated box-box overlap gives sensible contacts (edge or face) with normal from A to B
out = []
A = Body.box((0, 0, 0), Q(), (1, 1, 1), 1); B = Body.box((0, 2.3, 0), Q.euler(45, 0, 45), (1, 1, 1), 1)
n = collide(A, B, out)
check("BoxBoxRotated", n >= 1 and all(c.n[1] > 0.5 and c.pen > 0 for c in out), f"n={n} pens={[round(c.pen,3) for c in out]}")

# Elastic collision
w = world(); w.s.gravity = V()
a = w.add(Body.sphere((-2, 0, 0), .5, 1)); b = w.add(Body.sphere((2, 0, 0), .5, 1))
a.restitution = b.restitution = 1; a.lin_drag = b.lin_drag = 0; a.vel = V(5, 0, 0)
for _ in range(240): w.step(1 / 120)
check("Elastic", abs(a.vel[0] + b.vel[0] - 5) < 1e-3 and abs(a.vel[0]) < .1 and abs(b.vel[0] - 5) < .1, f"a={a.vel[0]:.3f} b={b.vel[0]:.3f}")

# Settle
w = world(); w.add(Body.plane((0, 0, 0), (0, 1, 0))); b = w.add(Body.sphere((0, 3, 0), .5, 1)); b.restitution = .5
for _ in range(600): w.step(1 / 120)
check("Settle", abs(b.pos[1] - .5) < .02 and norm(b.vel) < .05, f"y={b.pos[1]:.4f} v={norm(b.vel):.4f}")

# Stack
w = world(sleep=True); w.add(Body.plane((0, 0, 0), (0, 1, 0)))
bx = [w.add(Body.box((0, .5 + i, 0), Q(), (.5, .5, .5), 1)) for i in range(4)]
for _ in range(240): w.step(1 / 120)
check("Stack", all(abs(b.pos[0]) < .05 and abs(b.pos[1] - (.5 + i)) < .06 for i, b in enumerate(bx)),
      " ".join(f"({b.pos[0]:.3f},{b.pos[1]:.3f})" for b in bx))

# Energy
w = world(); w.add(Body.plane((0, 0, 0), (0, 1, 0))); b = w.add(Body.sphere((0, 5, 0), .5, 1)); b.restitution = .8; b.lin_drag = 0
E = lambda: b.kinetic() + b.mass * 9.81 * b.pos[1]
s0 = E(); mx = s0
for _ in range(1200):
    w.step(1 / 120); mx = max(mx, E())
check("Energy", mx <= s0 * 1.02 and E() < s0 * .5, f"start={s0:.2f} max={mx:.2f} end={E():.2f}")

# Broadphase equality
rng = random.Random(7)
bodies = [Body.sphere((rng.random() * 20, rng.random() * 20, rng.random() * 20), .6, 1) for _ in range(300)]
boxes = [x.aabb() for x in bodies]
p1, t1 = naive_pairs(bodies, boxes); p2, t2 = hash_pairs(bodies, boxes, 2.0)
check("HashEqualsNaive", set(p1) == set(p2) and t2 < t1 / 10, f"naive tests {t1}, hash tests {t2}, pairs {len(p1)}")

for name, ok, info in results:
    print(("PASS " if ok else "FAIL ") + name, info)
print(sum(r[1] for r in results), "/", len(results))
