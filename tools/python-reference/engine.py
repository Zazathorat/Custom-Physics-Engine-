"""Line-for-line Python port of the C# engine, used to check the maths headlessly."""
import math
import numpy as np

V = lambda x=0.0, y=0.0, z=0.0: np.array([x, y, z], dtype=float)
dot = np.dot
cross = np.cross


def norm(v):
    return float(np.linalg.norm(v))


# ---------------- Quaternion (x, y, z, w), Unity conventions ----------------
class Q:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x, self.y, self.z, self.w = x, y, z, w

    def __mul__(self, o):
        if isinstance(o, Q):
            a, b = self, o
            return Q(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                     a.w * b.y + a.y * b.w + a.z * b.x - a.x * b.z,
                     a.w * b.z + a.z * b.w + a.x * b.y - a.y * b.x,
                     a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z)
        # rotate vector
        u = V(self.x, self.y, self.z)
        s = self.w
        return 2 * dot(u, o) * u + (s * s - dot(u, u)) * o + 2 * s * cross(u, o)

    def inverse(self):
        return Q(-self.x, -self.y, -self.z, self.w)

    @staticmethod
    def axis_angle(axis, deg):
        a = math.radians(deg) / 2
        axis = axis / norm(axis)
        return Q(*(axis * math.sin(a)), math.cos(a))

    @staticmethod
    def euler(x, y, z):  # Unity: Z, then X, then Y
        return Q.axis_angle(V(0, 1, 0), y) * Q.axis_angle(V(1, 0, 0), x) * Q.axis_angle(V(0, 0, 1), z)

    @staticmethod
    def from_to(a, b):
        a = a / norm(a); b = b / norm(b)
        c = cross(a, b); d = dot(a, b)
        if d < -0.999999:
            axis = cross(V(1, 0, 0), a)
            if norm(axis) < 1e-6:
                axis = cross(V(0, 1, 0), a)
            return Q.axis_angle(axis, 180)
        s = math.sqrt((1 + d) * 2)
        return Q(c[0] / s, c[1] / s, c[2] / s, s / 2)


SPHERE, BOX, PLANE = 0, 1, 2


class Body:
    def __init__(self):
        self.shape = SPHERE; self.radius = 0.0; self.half = V()
        self.restitution = 0.3; self.friction = 0.5; self.lin_drag = 0.01; self.ang_drag = 0.05
        self.use_gravity = True
        self.pos = V(); self.rot = Q(); self.vel = V(); self.angvel = V()
        self.mass = 0.0; self.inv_mass = 0.0; self.inv_inertia = V()
        self.force = V(); self.torque = V()
        self.sleeping = False; self.sleep_timer = 0.0; self.id = -1

    @property
    def static(self):
        return self.inv_mass == 0.0

    @staticmethod
    def sphere(p, r, m):
        b = Body(); b.shape = SPHERE; b.radius = r; b.pos = V(*p); b.set_mass(m); return b

    @staticmethod
    def box(p, rot, h, m):
        b = Body(); b.shape = BOX; b.half = V(*h); b.pos = V(*p); b.rot = rot; b.set_mass(m); return b

    @staticmethod
    def plane(p, n):
        b = Body(); b.shape = PLANE; b.pos = V(*p); b.rot = Q.from_to(V(0, 1, 0), V(*n)); b.use_gravity = False
        b.set_mass(0); return b

    def set_mass(self, m):
        if m <= 0 or self.shape == PLANE:
            self.mass = 0; self.inv_mass = 0; self.inv_inertia = V(); return
        self.mass = m; self.inv_mass = 1 / m
        if self.shape == SPHERE:
            i = 0.4 * m * self.radius ** 2; I = V(i, i, i)
        else:
            h = self.half
            I = V(m / 3 * (h[1] ** 2 + h[2] ** 2), m / 3 * (h[0] ** 2 + h[2] ** 2), m / 3 * (h[0] ** 2 + h[1] ** 2))
        self.inv_inertia = 1 / I

    def apply_inv_inertia(self, w):
        if self.static:
            return V()
        local = self.rot.inverse() * w
        return self.rot * (self.inv_inertia * local)

    def point_vel(self, p):
        return self.vel + cross(self.angvel, p - self.pos)

    @property
    def plane_normal(self):
        return self.rot * V(0, 1, 0)

    def axis(self, i):
        return self.rot * [V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)][i]

    def aabb(self):
        if self.shape == SPHERE:
            return (self.pos - self.radius, self.pos + self.radius)
        if self.shape == BOX:
            ax, ay, az = self.axis(0), self.axis(1), self.axis(2); h = self.half
            e = np.abs(ax) * h[0] + np.abs(ay) * h[1] + np.abs(az) * h[2]
            return (self.pos - e, self.pos + e)
        return (V(-1e30, -1e30, -1e30), V(1e30, 1e30, 1e30))

    def wake(self):
        self.sleeping = False; self.sleep_timer = 0.0

    def sleep(self):
        self.sleeping = True; self.vel = V(); self.angvel = V()

    def kinetic(self):
        if self.static:
            return 0.0
        wl = self.rot.inverse() * self.angvel
        I = 1 / self.inv_inertia
        return 0.5 * self.mass * dot(self.vel, self.vel) + 0.5 * float(np.sum(I * wl * wl))


def aabb_overlap(a, b):
    return bool(np.all(a[0] <= b[1]) and np.all(a[1] >= b[0]))


class Contact:
    __slots__ = ("A", "B", "point", "n", "pen", "ra", "rb", "t1", "t2", "nm", "tm1", "tm2", "bias", "mu", "jn", "jt1", "jt2")

    def __init__(self, a, b, p, n, pen):
        self.A, self.B, self.point, self.n, self.pen = a, b, p, n, pen
        self.jn = self.jt1 = self.jt2 = 0.0


# ---------------- Narrow phase ----------------
def collide(a, b, out):
    if a.shape > b.shape:
        a, b = b, a
    if a.shape == SPHERE:
        if b.shape == SPHERE: return sphere_sphere(a, b, out)
        if b.shape == BOX: return sphere_box(a, b, out)
        if b.shape == PLANE: return sphere_plane(a, b, out)
    if a.shape == BOX:
        if b.shape == BOX: return box_box(a, b, out)
        if b.shape == PLANE: return box_plane(a, b, out)
    return 0


def sphere_sphere(a, b, out):
    d = b.pos - a.pos; rs = a.radius + b.radius; d2 = dot(d, d)
    if d2 >= rs * rs: return 0
    dist = math.sqrt(d2)
    n = d / dist if dist > 1e-6 else V(0, 1, 0)
    pen = rs - dist
    out.append(Contact(a, b, a.pos + n * (a.radius - 0.5 * pen), n, pen)); return 1


def sphere_plane(s, p, out):
    n = p.plane_normal
    dist = dot(s.pos - p.pos, n) - s.radius
    if dist >= 0: return 0
    out.append(Contact(s, p, s.pos - n * (s.radius + 0.5 * dist), -n, -dist)); return 1


def sphere_box(s, bx, out):
    local = bx.rot.inverse() * (s.pos - bx.pos); h = bx.half
    closest = np.clip(local, -h, h)
    delta = closest - local; d2 = dot(delta, delta)
    if d2 > 1e-10:
        if d2 >= s.radius ** 2: return 0
        dist = math.sqrt(d2)
        out.append(Contact(s, bx, bx.pos + bx.rot * closest, bx.rot * (delta / dist), s.radius - dist)); return 1
    axis = 0; mind = h[0] - abs(local[0])
    for i in (1, 2):
        fd = h[i] - abs(local[i])
        if fd < mind: mind = fd; axis = i
    ln = V(); ln[axis] = -1.0 if local[axis] >= 0 else 1.0
    out.append(Contact(s, bx, s.pos.copy(), bx.rot * ln, s.radius + mind)); return 1


def box_plane(bx, p, out):
    n = p.plane_normal; h = bx.half
    ax, ay, az = bx.axis(0) * h[0], bx.axis(1) * h[1], bx.axis(2) * h[2]
    added = 0
    for i in range(8):
        c = bx.pos + (ax if (i & 1) == 0 else -ax) + (ay if (i & 2) == 0 else -ay) + (az if (i & 4) == 0 else -az)
        d = dot(c - p.pos, n)
        if d < 0:
            out.append(Contact(bx, p, c - n * (0.5 * d), -n, -d)); added += 1
    return added


def _overlap(a, b, AxA, AxB, axis, t):
    ra = sum(a.half[i] * abs(dot(AxA[i], axis)) for i in range(3))
    rb = sum(b.half[i] * abs(dot(AxB[i], axis)) for i in range(3))
    o = ra + rb - abs(dot(t, axis))
    return o > 0, o


def box_box(a, b, out):
    AxA = [a.axis(i) for i in range(3)]; AxB = [b.axis(i) for i in range(3)]
    t = b.pos - a.pos
    bfo = 1e30; bfa = -1; bfn = V()
    for i in range(6):
        axis = AxA[i] if i < 3 else AxB[i - 3]
        ok, o = _overlap(a, b, AxA, AxB, axis, t)
        if not ok: return 0
        if o < bfo - 1e-4: bfo, bfa, bfn = o, i, axis
    beo = 1e30; bea = -1; ben = V()
    for i in range(3):
        for j in range(3):
            axis = cross(AxA[i], AxB[j]); ln = norm(axis)
            if ln < 1e-4: continue
            axis = axis / ln
            ok, o = _overlap(a, b, AxA, AxB, axis, t)
            if not ok: return 0
            if o < beo: beo, bea, ben = o, 6 + i * 3 + j, axis
    use_edge = bea >= 0 and beo < bfo * 0.95 - 0.001
    n = ben if use_edge else bfn
    if dot(n, t) < 0: n = -n
    if use_edge:
        i = (bea - 6) // 3; j = (bea - 6) % 3
        return edge_edge(a, b, AxA, AxB, i, j, n, beo, out)
    if bfa < 3:
        return face_contact(a, b, a, AxA, bfa, n, b, AxB, n, out)
    return face_contact(a, b, b, AxB, bfa - 3, -n, a, AxA, n, out)


def clip(poly, n, d):
    res = []
    k = len(poly)
    for i in range(k):
        p = poly[i]; q = poly[(i + 1) % k]
        dp = dot(n, p) - d; dq = dot(n, q) - d
        if dp <= 0: res.append(p)
        if (dp < 0 < dq) or (dp > 0 > dq):
            res.append(p + (q - p) * (dp / (dp - dq)))
    return res[:16]


def face_contact(a, b, ref, rax, ri, rn, inc, iax, nab, out):
    hr, hi = ref.half, inc.half
    rfc = ref.pos + rn * hr[ri]
    ia = 0; md = -1
    for k in range(3):
        d = abs(dot(iax[k], rn))
        if d > md: md, ia = d, k
    ifn = -iax[ia] if dot(iax[ia], rn) > 0 else iax[ia]
    ic = inc.pos + ifn * hi[ia]
    u, v = (ia + 1) % 3, (ia + 2) % 3
    eu, ev = iax[u] * hi[u], iax[v] * hi[v]
    poly = [ic + eu + ev, ic - eu + ev, ic - eu - ev, ic + eu - ev]
    s1, s2 = (ri + 1) % 3, (ri + 2) % 3
    c1, c2 = dot(ref.pos, rax[s1]), dot(ref.pos, rax[s2])
    poly = clip(poly, rax[s1], c1 + hr[s1])
    if not poly: return 0
    poly = clip(poly, -rax[s1], -c1 + hr[s1])
    if not poly: return 0
    poly = clip(poly, rax[s2], c2 + hr[s2])
    if not poly: return 0
    poly = clip(poly, -rax[s2], -c2 + hr[s2])
    added = 0
    for p in poly:
        sep = dot(p - rfc, rn)
        if sep <= 0:
            out.append(Contact(a, b, p - rn * (0.5 * sep), nab, -sep)); added += 1
    return added


def edge_edge(a, b, AxA, AxB, i, j, n, o, out):
    sg = lambda x: 1.0 if x >= 0 else -1.0
    pA = a.pos.copy(); pB = b.pos.copy()
    for k in range(3):
        if k != i: pA = pA + AxA[k] * a.half[k] * sg(dot(AxA[k], n))
        if k != j: pB = pB + AxB[k] * b.half[k] * sg(dot(AxB[k], -n))
    d1, d2 = AxA[i], AxB[j]; r = pA - pB
    bd = dot(d1, d2); c = dot(d1, r); f = dot(d2, r); den = 1 - bd * bd
    s = (bd * f - c) / den if den > 1e-6 else 0.0
    s = min(max(s, -a.half[i]), a.half[i])
    tt = min(max(f + s * bd, -b.half[j]), b.half[j])
    out.append(Contact(a, b, 0.5 * ((pA + d1 * s) + (pB + d2 * tt)), n, o)); return 1


# ---------------- Broad phase ----------------
def naive_pairs(bodies, boxes):
    pairs = []; tests = 0
    for i in range(len(bodies)):
        if bodies[i].shape == PLANE: continue
        for j in range(i + 1, len(bodies)):
            if bodies[j].shape == PLANE: continue
            tests += 1
            if aabb_overlap(boxes[i], boxes[j]): pairs.append((i, j))
    return pairs, tests


def hash_pairs(bodies, boxes, cell):
    cells = {}; inv = 1 / cell
    for i, b in enumerate(bodies):
        if b.shape == PLANE: continue
        mn, mx = boxes[i]
        lo = np.floor(mn * inv).astype(int); hi = np.floor(mx * inv).astype(int)
        for x in range(lo[0], hi[0] + 1):
            for y in range(lo[1], hi[1] + 1):
                for z in range(lo[2], hi[2] + 1):
                    cells.setdefault((x, y, z), []).append(i)
    seen = set(); pairs = []; tests = 0
    for lst in cells.values():
        for m in range(len(lst)):
            for k in range(m + 1, len(lst)):
                a, b = sorted((lst[m], lst[k]))
                if (a, b) in seen: continue
                seen.add((a, b)); tests += 1
                if aabb_overlap(boxes[a], boxes[b]): pairs.append((a, b))
    return pairs, tests


# ---------------- Solver ----------------
class Settings:
    def __init__(self, **kw):
        self.gravity = V(0, -9.81, 0); self.dt = 1 / 120; self.iters = 12; self.beta = 0.2; self.slop = 0.01
        self.rest_thresh = 1.0; self.use_hash = True; self.cell = 2.0; self.allow_sleep = True
        self.sleep_v = 0.08; self.sleep_w = 0.1; self.t_sleep = 0.5
        self.__dict__.update(kw)


def movable(b):
    return not b.static and not b.sleeping


def eff_mass(a, b, ra, rb, d):
    x = cross(ra, d); y = cross(rb, d)
    k = 0.0
    if movable(a): k += a.inv_mass + dot(x, a.apply_inv_inertia(x))
    if movable(b): k += b.inv_mass + dot(y, b.apply_inv_inertia(y))
    return max(k, 1e-9)


def tangents(n):
    h = V(n[1], -n[0], 0) if abs(n[0]) > 0.57735 else V(0, n[2], -n[1])
    t1 = h / norm(h); return t1, cross(n, t1)


def apply_pair(a, b, ra, rb, P):
    if movable(a):
        a.vel = a.vel - P * a.inv_mass; a.angvel = a.angvel - a.apply_inv_inertia(cross(ra, P))
    if movable(b):
        b.vel = b.vel + P * b.inv_mass; b.angvel = b.angvel + b.apply_inv_inertia(cross(rb, P))


def prepare(cs, dt, s):
    invdt = 1 / dt
    for c in cs:
        a, b = c.A, c.B
        c.ra = c.point - a.pos; c.rb = c.point - b.pos
        c.nm = 1 / eff_mass(a, b, c.ra, c.rb, c.n)
        c.t1, c.t2 = tangents(c.n)
        c.tm1 = 1 / eff_mass(a, b, c.ra, c.rb, c.t1); c.tm2 = 1 / eff_mass(a, b, c.ra, c.rb, c.t2)
        c.mu = math.sqrt(a.friction * b.friction)
        vn = dot(b.point_vel(c.point) - a.point_vel(c.point), c.n)
        e = max(a.restitution, b.restitution)
        bounce = -e * vn if vn < -s.rest_thresh else 0.0
        posb = s.beta * invdt * max(0.0, c.pen - s.slop)
        c.bias = max(bounce, posb)


def solve(cs):
    for c in cs:
        a, b = c.A, c.B
        vr = b.point_vel(c.point) - a.point_vel(c.point)
        lam = c.nm * (c.bias - dot(vr, c.n))
        old = c.jn; c.jn = max(old + lam, 0.0); apply_pair(a, b, c.ra, c.rb, c.n * (c.jn - old))
        mf = c.mu * c.jn
        vr = b.point_vel(c.point) - a.point_vel(c.point)
        j = -c.tm1 * dot(vr, c.t1); old = c.jt1; c.jt1 = min(max(old + j, -mf), mf)
        apply_pair(a, b, c.ra, c.rb, c.t1 * (c.jt1 - old))
        vr = b.point_vel(c.point) - a.point_vel(c.point)
        j = -c.tm2 * dot(vr, c.t2); old = c.jt2; c.jt2 = min(max(old + j, -mf), mf)
        apply_pair(a, b, c.ra, c.rb, c.t2 * (c.jt2 - old))


class World:
    def __init__(self, s=None):
        self.s = s or Settings(); self.bodies = []; self.contacts = []; self.tests = 0; self.pairs = 0

    def add(self, b):
        b.id = len(self.bodies); self.bodies.append(b); return b

    def step(self, dt):
        s = self.s
        for b in self.bodies:
            if b.static or b.sleeping:
                b.force = V(); b.torque = V(); continue
            acc = b.force * b.inv_mass + (s.gravity if b.use_gravity else 0)
            b.vel = b.vel + acc * dt
            b.angvel = b.angvel + b.apply_inv_inertia(b.torque) * dt
            b.force = V(); b.torque = V()
            b.vel = b.vel / (1 + b.lin_drag * dt); b.angvel = b.angvel / (1 + b.ang_drag * dt)
        self.contacts = []
        boxes = [b.aabb() for b in self.bodies]
        pairs, self.tests = (hash_pairs(self.bodies, boxes, s.cell) if s.use_hash else naive_pairs(self.bodies, boxes))
        self.pairs = len(pairs)
        for i, j in pairs:
            self.try_collide(self.bodies[i], self.bodies[j])
        for p in self.bodies:
            if p.shape != PLANE: continue
            for b in self.bodies:
                if b.shape == PLANE: continue
                self.try_collide(b, p)
        prepare(self.contacts, dt, s)
        for _ in range(s.iters):
            solve(self.contacts)
        for b in self.bodies:
            if b.static or b.sleeping: continue
            b.pos = b.pos + b.vel * dt
            w = b.angvel; q = b.rot
            sp = Q(w[0], w[1], w[2], 0) * q; h = 0.5 * dt
            q = Q(q.x + sp.x * h, q.y + sp.y * h, q.z + sp.z * h, q.w + sp.w * h)
            m = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
            b.rot = Q(q.x / m, q.y / m, q.z / m, q.w / m)
        for b in self.bodies:
            if b.static or b.sleeping or not s.allow_sleep: continue
            if dot(b.vel, b.vel) < s.sleep_v ** 2 and dot(b.angvel, b.angvel) < s.sleep_w ** 2:
                b.sleep_timer += dt
                if b.sleep_timer >= s.t_sleep: b.sleep()
            else:
                b.sleep_timer = 0.0

    def try_collide(self, a, b):
        aa = not a.static and not a.sleeping; ba = not b.static and not b.sleeping
        if not aa and not ba: return
        if collide(a, b, self.contacts) == 0: return
        if a.sleeping and ba and self.moving(b): a.wake()
        if b.sleeping and aa and self.moving(a): b.wake()

    def moving(self, b):
        return dot(b.vel, b.vel) > (2 * self.s.sleep_v) ** 2 or dot(b.angvel, b.angvel) > (2 * self.s.sleep_w) ** 2
