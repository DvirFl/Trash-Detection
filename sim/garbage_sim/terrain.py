"""Ground, cracked sidewalk, curb and shrubs. The sidewalk surface is z = 0."""
from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

G = mujoco.mjtGeom
GROUND = dict(friction=[0.8, 0.005, 0.0002], condim=4)


_PRISM = np.array([(0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6)] +   # top 0-3, bottom 4-7
                  [f for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)) for f in ((i, i + 4, j + 4), (i, j + 4, j))])


@dataclass
class Crack:
    """Jagged vertical-walled crack. Local u runs along it, v across it."""
    origin: np.ndarray
    angle: float                # world angle of the u axis
    u: np.ndarray
    left: np.ndarray            # v of each wall at every u
    right: np.ndarray
    depth: float

    def to_world(self, u, v):
        c, s = np.cos(self.angle), np.sin(self.angle)
        return self.origin + np.array([c * u - s * v, s * u + c * v])

    def at(self, u: float) -> tuple[float, float, float]:
        """(centre v, clear width, local heading) at u."""
        l, r = np.interp(u, self.u, self.left), np.interp(u, self.u, self.right)
        eps = .01
        mid = lambda q: (np.interp(q, self.u, self.left) + np.interp(q, self.u, self.right)) / 2
        return (l + r) / 2, r - l, self.angle + np.arctan2(mid(u + eps) - mid(u - eps), 2 * eps)


def add_materials(spec: mujoco.MjSpec, rng: np.random.Generator) -> None:
    n = 512
    img = sum(np.kron(rng.normal(size=(n // k, n // k)), np.ones((k, k))) * w
              for k, w in ((1, 7), (2, 6), (8, 3), (64, 3)))
    rgb = np.clip(img[..., None] + np.array([150, 147, 140]) + rng.uniform(-25, 25), 0, 255).astype(np.uint8)
    for name, tint in (("concrete", (1, 1, 1)), ("soil", (.45, .36, .27)), ("sand", (1.25, 1.06, .78))):
        tex = spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, width=n, height=n, nchannel=3)
        tex.data = np.clip(rgb * np.array(tint), 0, 255).astype(np.uint8).tobytes()
        mat = spec.add_material(name=name, texrepeat=[2, 2], texuniform=True, specular=.05, shininess=.05)
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[.6, .75, .9], rgb2=[.9, .93, .95], width=64, height=384)
    az, el = rng.uniform(0, 2 * np.pi), rng.uniform(.6, 1.3)
    d = -np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
    spec.worldbody.add_light(type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL, pos=-3 * d, dir=d,
                             diffuse=[.75] * 3, ambient=[.3] * 3, specular=[.1] * 3, castshadow=True)


def add_flat(spec: mujoco.MjSpec, material="concrete") -> None:
    spec.worldbody.add_geom(name="ground", type=G.mjGEOM_BOX, size=[2, 1.5, .05], pos=[.5, 0, -.05],
                            material=material, **GROUND)


def add_cracked_sidewalk(spec, rng, origin, angle, width, depth, lip=0.0, jag=.004, step=.05) -> Crack:
    """Two slabs of convex prisms split by a random crack, over a soil floor at -depth. The slab on the
    +v side stands `lip` higher."""
    half, reach = 1.6, 1.8
    u = np.linspace(-half, half, int(2 * half / step) + 1)
    mid = np.cumsum(rng.normal(0, jag, u.size))
    mid -= np.interp(0, u, mid)
    w = np.clip(width * (1 + rng.normal(0, .12, u.size)), .003, None)
    crack = Crack(np.asarray(origin, float), angle, u, mid - w / 2, mid + w / 2, depth)
    for i in range(u.size - 1):
        for side, edge, far in (("a", crack.left, -reach), ("b", crack.right, reach)):
            poly = [crack.to_world(*p) for p in ((u[i], edge[i]), (u[i + 1], edge[i + 1]), (u[i + 1], far), (u[i], far))]
            verts = [[*p, z] for z in (lip if side == "b" else 0.0, -depth - .02) for p in poly]
            name = f"slab_{side}{i}"
            if side == "a":                   # keep the winding outward-facing on both sides
                verts = verts[3::-1] + verts[:3:-1]
            tri = np.array(verts)[_PRISM.ravel()]      # unshared corners give flat shading
            normal = np.cross(tri[1::3] - tri[0::3], tri[2::3] - tri[0::3])
            normal = np.repeat(normal / np.linalg.norm(normal, axis=1, keepdims=True), 3, axis=0)
            spec.add_mesh(name=name, uservert=tri.ravel().tolist(), userface=list(range(len(tri))),
                          usernormal=normal.ravel().tolist(), usertexcoord=(tri[:, :2] * 4).ravel().tolist())
            spec.worldbody.add_geom(name=name, type=G.mjGEOM_MESH, meshname=name, material="concrete", **GROUND)
    spec.worldbody.add_geom(name="ground", type=G.mjGEOM_BOX, size=[2.5, 2.5, .05], pos=[*crack.origin, -depth - .05],
                            material="soil", **GROUND)
    return crack


def add_pebbles(spec, rng, crack: Crack, n: int) -> None:
    """Loose grit in the crack around u = 0."""
    for i in range(n):
        u, r = rng.uniform(-.035, .035), rng.uniform(.001, .0025)
        v, width, _ = crack.at(u)
        xy = crack.to_world(u, v + rng.uniform(-.3, .3) * width)
        b = spec.worldbody.add_body(name=f"pebble_{i}", pos=[*xy, -crack.depth + r + .012 + .005 * (i % 4)])
        b.add_freejoint()
        b.add_geom(type=G.mjGEOM_SPHERE, size=[r, 0, 0], density=2500, condim=6, friction=[.7, .005, .0005],
                   rgba=(*(rng.uniform(.3, .6) * np.array([1, .95, .88])), 1))


def add_pavers(spec, rng, origin, joint: float, recess: float, raised: float, size=(.20, .10), half=.30,
               on_joint: bool = False, colour=(.95, .55, .45), sand="soil") -> float:
    """Interlocking paving stones in running bond around origin. joint: width of the sandy gaps, recess: sand level below
    the stones, raised: highest step. on_joint: a long joint
    runs through origin. Returns the heading of the long joints. Most stones are within 1 mm of z = 0, one in five stands up by up to `raised`."""
    a, off = rng.uniform(0, np.pi), rng.uniform(-.1, .1, 2)
    c, s = np.cos(a), np.sin(a)
    px, py = size[0] + joint, size[1] + joint
    off[1] = py / 2 if on_joint else off[1]
    n = int(half / py) + 2
    for j in range(-n, n + 1):
        for i in range(-n, n + 1):
            u, v = (i + .5 * (j % 2)) * px + off[0], j * py + off[1]
            if max(abs(u), abs(v)) > half:
                continue
            top = rng.uniform(.3, 1) * raised if rng.random() < .2 else rng.uniform(-.001, .001)
            tint = (np.array(colour) * rng.uniform(.8, 1.1)).clip(0, 1)
            spec.worldbody.add_geom(name=f"stone_{i}_{j}", rgba=[*tint, 1], type=G.mjGEOM_BOX, size=[size[0] / 2, size[1] / 2, .03],
                                    pos=[origin[0] + c * u - s * v, origin[1] + s * u + c * v, top - .03],
                                    quat=[np.cos(a / 2), 0, 0, np.sin(a / 2)], material="concrete", **GROUND)
    spec.worldbody.add_geom(name="ground", type=G.mjGEOM_BOX, size=[2, 1.5, .05], pos=[.5, 0, -recess - .05],
                            material=sand, **GROUND)
    return a


def add_curb(spec, x: float, height=.12) -> None:
    """Curb or wall face at the given x, running along y."""
    spec.worldbody.add_geom(name="curb", type=G.mjGEOM_BOX, size=[.1, 1.5, height / 2], material="concrete",
                            pos=[x + .1, 0, height / 2], **GROUND)


def add_shrub(spec, rng, pos, n=14, clearance=.09) -> None:
    """Springy branches arching out from a stem. Leaves are visual only."""
    stem = spec.worldbody.add_body(name="shrub", pos=[*pos, 0])
    stem.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, 0, 0, 0, clearance + .12], size=[.010, 0, 0], rgba=(.35, .24, .15, 1))
    for k in range(n):
        az = 2 * np.pi * k / n + rng.normal(0, .15)
        parent, offset, el = stem, [0, 0, clearance + rng.uniform(0, .11)], rng.uniform(.0, .7)
        for seg in range(2):
            l, r = rng.uniform(.09, .13), (.003, .0018)[seg]
            d = np.array([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)])
            b = parent.add_body(name=f"branch_{k}_{seg}", pos=offset)
            side = np.array([-np.sin(az), np.cos(az), 0])
            stiff = rng.uniform(.5, 1.0) * (.5, .1)[seg]
            for ax in (side, np.cross(d, side)):
                j = b.add_joint(type=mujoco.mjtJoint.mjJNT_HINGE, axis=ax, armature=2e-5)
                j.stiffness, j.damping = (np.array([stiff, 0, 0]) if np.ndim(j.stiffness) else stiff), \
                                         (np.array([.006, 0, 0]) if np.ndim(j.damping) else .006)
            b.add_geom(type=G.mjGEOM_CAPSULE, fromto=[0, 0, 0, *(d * l)], size=[r, 0, 0], density=700,
                       contype=1, conaffinity=0, friction=[.4, .005, .0001], rgba=(.38, .27, .16, 1))
            for _ in range(5):
                q = rng.normal(size=4)
                b.add_geom(type=G.mjGEOM_ELLIPSOID, size=[.022, .012, .001], pos=d * l * rng.uniform(.3, 1) + rng.normal(0, .010, 3),
                           quat=q / np.linalg.norm(q), mass=1e-5, contype=0, conaffinity=0,
                           rgba=(rng.uniform(.15, .3), rng.uniform(.4, .6), .15, 1))
            parent, offset, el = b, d * l, el - rng.uniform(.3, .7)
