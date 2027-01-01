"""Procedural meshes and textures for trash and natural objects. A mesh is (vertices, faces, uv)."""
from __future__ import annotations

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from scipy.ndimage import gaussian_filter

Mesh = tuple[np.ndarray, np.ndarray, np.ndarray]


def noise3(p: np.ndarray, rng, freq: float, octaves: int = 3) -> np.ndarray:
    """Smooth pseudo-random field in about [-1, 1] at points p (n, 3)."""
    out = np.zeros(len(p))
    for o in range(octaves):
        k = rng.normal(size=(6, 3)) * freq * 2 ** o
        out += np.sin(p @ k.T + rng.uniform(0, 2 * np.pi, 6)).mean(1) * 1.6 / 1.7 ** o
    return out


def ball(rng, size, rough=.15, freq=2.0, folds=0.0, n=28) -> Mesh:
    """Lumpy ellipsoid: rocks, clods, paper balls. folds > 0 adds sharp creases."""
    th, ph = np.meshgrid(np.linspace(0, 2 * np.pi, 2 * n + 1), np.linspace(0, np.pi, n + 1))
    d = np.stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)], -1).reshape(-1, 3)
    r = 1 + rough * noise3(d, rng, freq)
    if folds:
        r += folds * (np.abs(noise3(d, rng, 4 * freq, 2)) - .4)
    r = np.clip(r, .4, 1.7)
    uv = np.stack([th / (2 * np.pi), ph / np.pi], -1).reshape(-1, 2)
    return d * r[:, None] * np.asarray(size) / 2, _grid_faces(n + 1, 2 * n + 1), uv


def tube(profile, rng=None, crush=0.0, n=32) -> Mesh:
    """Surface of revolution about x from (x, radius) points, optionally crushed."""
    p = np.asarray(profile, float)
    s = np.linspace(0, 1, 40)
    at = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
    x, r = np.interp(s, at / at[-1], p[:, 0]), np.interp(s, at / at[-1], p[:, 1])
    a = np.linspace(0, 2 * np.pi, n + 1)
    X, A = np.meshgrid(x, a, indexing="ij")
    R = r[:, None] * np.ones_like(A)
    v = np.stack([X, R * np.cos(A), R * np.sin(A)], -1).reshape(-1, 3)
    if crush:
        length, radius = np.ptp(x), r.max()
        k = noise3(v / radius, rng, 1.3)
        v[:, 1:] *= (1 + .35 * crush * k)[:, None]
        v[:, 2] *= 1 - .55 * crush
        v[:, 1] += crush * radius * .8 * np.sin(np.pi * (v[:, 0] - x.min()) / length * rng.uniform(.8, 1.8))
        v[:, 0] *= 1 - .25 * crush
    uv = np.stack([np.repeat(s, n + 1), np.tile(a / (2 * np.pi), len(s))], -1)
    return v, _grid_faces(len(s), n + 1), uv


def sheet(length, width, rng, crumple=.1, curl=0.0, outline=None, n=26, freq=2.0, fold=0.0) -> Mesh:
    """Thin two-sided surface: leaves, wrappers, paper. outline(s in 0..1) gives the half-width share."""
    s, t = np.meshgrid(np.linspace(0, 1, n), np.linspace(-1, 1, n), indexing="ij")
    half = (outline(s) if outline else np.ones_like(s)) * width / 2
    x, y = (s - .5) * length, t * half
    q = np.stack([2 * s, t * width / length, 0 * s], -1).reshape(-1, 3)
    z = crumple * width * (.5 * noise3(q, rng, freq) + .5 * np.abs(noise3(q, rng, 2.5 * freq, 2))).reshape(s.shape)
    z = z + curl * width * (t ** 2 + .6 * (2 * s - 1) ** 2) + fold * width * np.abs(t)
    v = np.stack([x, y, z - z.min()], -1).reshape(-1, 3)
    f, uv = _grid_faces(n, n), np.stack([s, (t + 1) / 2], -1).reshape(-1, 2)
    under = v - [0, 0, 2e-4]
    return np.r_[v, under], np.r_[f, f[:, ::-1] + len(v)], np.r_[uv, uv]


def blades(rng, count, height, spread, width=.004, droop=.5) -> Mesh:
    """A tuft of grass: bent double-sided strips."""
    V, F, U = [], [], []
    for _ in range(count):
        a, h = rng.uniform(0, 2 * np.pi), height * rng.uniform(.5, 1.1)
        root = rng.normal(0, spread / 2, 2)
        out, side = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        lean, k = rng.uniform(.1, droop), sum(len(v) for v in V)
        pts = []
        for s in np.linspace(0, 1, 5):
            c = root + out * h * lean * s ** 1.7
            w = width * (1 - s) ** .6 / 2 + 2e-4
            pts += [[*(c + side * w), h * s * (1 - .3 * lean * s)], [*(c - side * w), h * s * (1 - .3 * lean * s)]]
        f = np.array([q for i in range(0, 8, 2) for q in ((i, i + 1, i + 2), (i + 1, i + 3, i + 2))])
        V += [np.array(pts)]
        F += [np.r_[f, f[:, ::-1]] + k]
        U += [np.array([[rng.random(), i // 2 / 4] for i in range(10)])]
    return np.concatenate(V), np.concatenate(F), np.concatenate(U)


def _grid_faces(rows, cols) -> np.ndarray:
    i = (np.arange(rows - 1)[:, None] * cols + np.arange(cols - 1)).ravel()
    return np.r_[np.c_[i, i + cols, i + 1], np.c_[i + 1, i + cols, i + cols + 1]]


def leaf_outline(rng):
    """Half-width along a leaf, from stalk to tip: oval, pointed or lobed."""
    peak, lobes = rng.uniform(.35, .55), rng.choice([0, 0, 3, 4, 5])
    p = np.log(.5) / np.log(peak)

    def f(s):
        w = np.sin(np.pi * np.clip(s, 0, 1) ** p) ** rng_pow
        if lobes:
            w = w * (1 - .35 * (.5 + .5 * np.cos(2 * np.pi * lobes * s)))
        return np.maximum(w, .02)
    rng_pow = rng.uniform(.7, 1.3)
    return f


# --- textures ------------------------------------------------------------------------
def fractal(rng, n=128, octaves=5, low=1) -> np.ndarray:
    """Tileable fractal noise in 0..1."""
    img = sum(gaussian_filter(rng.normal(size=(n, n)), n / 2 ** (o + 2), mode="wrap") * 2 ** (o + 2) * .62 ** o
              for o in range(low, low + octaves))
    lo, hi = np.percentile(img, (1, 99))
    return np.clip((img - lo) / (hi - lo), 0, 1)


def blend(rng, colours, n=128, low=1, speckle=0.0) -> np.ndarray:
    """Image that moves through the given RGB colours with fractal noise."""
    t = fractal(rng, n, low=low) * (len(colours) - 1)
    c, i = np.asarray(colours, float), np.clip(t.astype(int), 0, len(colours) - 2)
    img = c[i] + (c[i + 1] - c[i]) * (t - i)[..., None]
    return np.clip(img + speckle * rng.normal(size=(n, n, 1)), 0, 1)


def leaf_skin(rng, colour) -> np.ndarray:
    base = np.asarray(colour)
    img = blend(rng, [base * .7, base, np.clip(base * 1.2, 0, 1)], speckle=.02)
    im = Image.fromarray((img * 255).astype(np.uint8))
    d, vein = ImageDraw.Draw(im), tuple(int(v) for v in np.clip(base * 1.35 + .05, 0, 1) * 255)
    d.line((0, 64, 127, 64), fill=vein, width=2)
    for x in range(10, 110, 14):
        d.line((x, 64, x + 22, 20), fill=vein)
        d.line((x, 64, x + 22, 108), fill=vein)
    return np.asarray(im) / 255


def print_skin(rng, base=None, dirty=.25) -> np.ndarray:
    """Invented packaging print: bands, blobs and lettering-like marks, with some dirt."""
    pick = lambda: tuple(int(c) for c in rng.integers(20, 245, 3))  # noqa: E731
    im = Image.new("RGB", (128, 128), pick() if base is None else tuple(int(255 * c) for c in base))
    d = ImageDraw.Draw(im)
    for _ in range(rng.integers(1, 4)):
        y = rng.integers(0, 110)
        d.rectangle((0, y, 128, y + rng.integers(4, 30)), fill=pick())
    for _ in range(rng.integers(0, 3)):
        x, y, r = rng.integers(10, 110), rng.integers(10, 110), rng.integers(8, 28)
        d.ellipse((x - r, y - r, x + r, y + r), fill=pick())
    ink = pick()
    for _ in range(rng.integers(1, 3)):
        x, y, h = rng.integers(4, 40), rng.integers(8, 100), rng.integers(6, 18)
        for _ in range(rng.integers(3, 8)):
            w = rng.integers(3, 9)
            d.rectangle((x, y, x + w, y + h), fill=ink)
            x += w + 3
    img = np.asarray(im.filter(ImageFilter.GaussianBlur(.5))) / 255
    dirt = fractal(rng)[..., None] * dirty * rng.random()
    return img * (1 - dirt) + np.array([.35, .28, .2]) * dirt


# --- adding them to a model ------------------------------------------------------------
def material(spec, name: str, img: np.ndarray, repeat=(1, 1), uniform=False, shine=.1, alpha=1.0, emission=0.0) -> str:
    u = (np.clip(img, 0, 1) * 255).astype(np.uint8)
    tex = spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, width=u.shape[1], height=u.shape[0], nchannel=3)
    tex.data = u.tobytes()
    mat = spec.add_material(name=name, texrepeat=list(repeat), texuniform=uniform, specular=shine, shininess=shine,
                            emission=emission, rgba=[1, 1, 1, alpha])
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
    return name


def mesh(spec, name: str, m: Mesh, smooth=True) -> str:
    v, f, uv = m
    me = spec.add_mesh(name=name, uservert=v.ravel().tolist(), userface=f.ravel().tolist(),
                       usertexcoord=uv.ravel().tolist())
    me.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
    me.smoothnormal = smooth
    return name
