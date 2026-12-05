"""Self-contained Panda3D 3D asset resolver & procedural botanical/terrain mesh builder.

Maps legacy lab paths and unarchived ``models/3D_Models/...`` references (including all
PNAS Phase-2 apple-tree feature-ablation variants) onto recovered ``models/*.egg`` assets
and crisp procedural Panda3D ``GeomNode`` meshes, so every preset runs out of the box.
"""

from __future__ import annotations

import math
import random
import re
from pathlib import Path
from typing import Any

from panda3d.core import (
    CardMaker,
    Filename,
    Geom,
    GeomNode,
    GeomTriangles,
    GeomVertexData,
    GeomVertexFormat,
    GeomVertexWriter,
    Material,
    NodePath,
    PNMImage,
    SamplerState,
    TexGenAttrib,
    Texture,
    TextureStage,
    TransformState,
    VBase3,
    Vec4,
    getModelPath,
)

from helping.config import REPO_ROOT, normalize_asset_path


class NullSound:
    """Safe no-op sound handle used when running headless or without an audio device."""

    def setLoop(self, _loop: bool | int = True) -> None:
        pass

    def play(self) -> None:
        pass

    def stop(self) -> None:
        pass

    def setVolume(self, _vol: float) -> None:
        pass


def ensure_panda_model_paths(repo_root: Path = REPO_ROOT) -> None:
    """Ensure REPO_ROOT and REPO_ROOT/models are registered on Panda3D's model-path."""
    mp = getModelPath()
    existing = {str(mp.getDirectory(i)) for i in range(mp.getNumDirectories())}
    for directory in (repo_root, repo_root / "models"):
        fn = Filename.fromOsSpecific(str(directory.resolve()))
        if str(fn) not in existing:
            mp.prependDirectory(fn)


def safe_cache_bam_path(size_suffix: str, loading_string: str, repo_root: Path = REPO_ROOT) -> Path:
    """Return a Windows-safe cache path (no ':' characters) inside gitignored models/cache/."""
    cache_dir = repo_root / "models" / "cache"
    cache_dir.mkdir(parents=True, exist_ok=True)
    safe_size = re.sub(r"[^A-Za-z0-9_.-]", "_", str(size_suffix))
    safe_ls = re.sub(r"[^A-Za-z0-9_.-]", "_", str(loading_string))
    return cache_dir / f"world_size_{safe_size}_obj_{safe_ls}.bam"


def _make_cylinder_geom(
    name: str,
    radius_bottom: float,
    radius_top: float,
    height: float,
    z_base: float = 0.0,
    segments: int = 20,
    color: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0),
) -> NodePath:
    vdata = GeomVertexData(name, GeomVertexFormat.getV3n3c4t2(), Geom.UHStatic)
    vwriter = GeomVertexWriter(vdata, "vertex")
    nwriter = GeomVertexWriter(vdata, "normal")
    cwriter = GeomVertexWriter(vdata, "color")
    twriter = GeomVertexWriter(vdata, "texcoord")

    for ring_idx, (z, rad) in enumerate(((z_base, radius_bottom), (z_base + height, radius_top))):
        v_coord = float(ring_idx) * 2.0
        for i in range(segments + 1):
            theta = 2.0 * math.pi * i / segments
            cx, sy = math.cos(theta), math.sin(theta)
            vwriter.addData3f(rad * cx, rad * sy, z)
            nwriter.addData3f(cx, sy, 0.15)
            cwriter.addData4f(*color)
            twriter.addData2f(i / segments, v_coord)

    tris = GeomTriangles(Geom.UHStatic)
    stride = segments + 1
    for i in range(segments):
        b0, b1 = i, i + 1
        t0, t1 = stride + i, stride + i + 1
        tris.addVertices(b0, b1, t1)
        tris.addVertices(b0, t1, t0)

    # Top cap
    top_center_idx = vdata.getNumRows()
    vwriter.addData3f(0.0, 0.0, z_base + height)
    nwriter.addData3f(0.0, 0.0, 1.0)
    cwriter.addData4f(*color)
    twriter.addData2f(0.5, 0.5)
    for i in range(segments):
        tris.addVertices(stride + i, stride + i + 1, top_center_idx)

    geom = Geom(vdata)
    geom.addPrimitive(tris)
    node = GeomNode(name)
    node.addGeom(geom)
    return NodePath(node)


def _make_uv_sphere_geom(
    name: str,
    radius: float = 0.5,
    rings: int = 14,
    sectors: int = 20,
    color: tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0),
) -> NodePath:
    vdata = GeomVertexData(name, GeomVertexFormat.getV3n3c4t2(), Geom.UHStatic)
    vwriter = GeomVertexWriter(vdata, "vertex")
    nwriter = GeomVertexWriter(vdata, "normal")
    cwriter = GeomVertexWriter(vdata, "color")
    twriter = GeomVertexWriter(vdata, "texcoord")

    for r in range(rings + 1):
        phi = math.pi * r / rings
        sin_p, cos_p = math.sin(phi), math.cos(phi)
        for s in range(sectors + 1):
            theta = 2.0 * math.pi * s / sectors
            nx = sin_p * math.cos(theta)
            ny = sin_p * math.sin(theta)
            nz = cos_p
            vwriter.addData3f(radius * nx, radius * ny, radius * nz)
            nwriter.addData3f(nx, ny, nz)
            cwriter.addData4f(*color)
            twriter.addData2f(s / sectors, r / rings)

    tris = GeomTriangles(Geom.UHStatic)
    stride = sectors + 1
    for r in range(rings):
        for s in range(sectors):
            i0 = r * stride + s
            i1 = i0 + 1
            i2 = (r + 1) * stride + s
            i3 = i2 + 1
            tris.addVertices(i0, i2, i1)
            tris.addVertices(i1, i2, i3)

    geom = Geom(vdata)
    geom.addPrimitive(tris)
    node = GeomNode(name)
    node.addGeom(geom)
    return NodePath(node)


def _make_terrain_plane(
    world_size: float,
    texture: Texture | None = None,
    uv_repeats: float = 128.0,
    color: tuple[float, float, float, float] = (0.42, 0.58, 0.30, 1.0),
) -> NodePath:
    half = float(world_size) * 0.5
    cm = CardMaker("terrain_plane")
    cm.setFrame(-half, half, -half, half)
    cm.setUvRange((-uv_repeats, -uv_repeats), (uv_repeats, uv_repeats))
    np_card = NodePath(cm.generate())
    np_card.setP(-90.0)  # Lay flat in X-Y plane with normal +Z
    if texture is not None:
        texture.setWrapU(SamplerState.WM_repeat)
        texture.setWrapV(SamplerState.WM_repeat)
        np_card.setTexture(texture, 1)
    else:
        np_card.setColor(*color)
    root = NodePath("terrain_root")
    np_card.reparentTo(root)
    root.flattenStrong()
    return root


class AssetResolver:
    """Loads original Panda3D assets when present and synthesizes faithful fallbacks when missing."""

    def __init__(self, showbase: Any, repo_root: Path = REPO_ROOT):
        self.sb = showbase
        self.repo_root = Path(repo_root).resolve()
        ensure_panda_model_paths(self.repo_root)
        self._tex_cache: dict[str, Texture] = {}

    def _load_texture_safe(self, rel_path: str) -> Texture | None:
        if rel_path in self._tex_cache:
            return self._tex_cache[rel_path]
        full = self.repo_root / rel_path
        if full.is_file():
            try:
                tex = self.sb.loader.loadTexture(Filename.fromOsSpecific(str(full)))
                if tex is not None:
                    self._tex_cache[rel_path] = tex
                    return tex
            except Exception:
                pass
        return None

    def _procedural_foliage_texture(self, is_hawthorn: bool = False) -> Texture:
        key = "proc_foliage_haw" if is_hawthorn else "proc_foliage_apple"
        if key in self._tex_cache:
            return self._tex_cache[key]
        rng = random.Random(101 if is_hawthorn else 42)
        size = 64
        img = PNMImage(size, size)
        base_r, base_g, base_b = (0.20, 0.44, 0.15) if is_hawthorn else (0.16, 0.50, 0.14)
        for y in range(size):
            for x in range(size):
                # Multi-scale organic dapple pattern so canopy lobes have rich depth & zero black alpha borders
                wave = 0.06 * math.sin(x * 0.45) * math.cos(y * 0.45)
                speck = rng.uniform(-0.07, 0.09)
                r = max(0.05, min(0.95, base_r + 0.6 * wave + 0.5 * speck))
                g = max(0.10, min(0.95, base_g + wave + speck))
                b = max(0.04, min(0.95, base_b + 0.4 * wave + 0.4 * speck))
                img.setXel(x, y, r, g, b)
        tex = Texture(key)
        tex.load(img)
        tex.setWrapU(SamplerState.WM_repeat)
        tex.setWrapV(SamplerState.WM_repeat)
        self._tex_cache[key] = tex
        return tex

    def _procedural_solid_texture(self, key: str, r: float, g: float, b: float) -> Texture:
        if key in self._tex_cache:
            return self._tex_cache[key]
        img = PNMImage(16, 16)
        img.fill(r, g, b)
        tex = Texture(key)
        tex.load(img)
        self._tex_cache[key] = tex
        return tex

    def _load_existing_model(self, norm_path: str) -> NodePath | None:
        if not norm_path:
            return None
        candidates = [Path(norm_path)] if Path(norm_path).is_absolute() else [
            self.repo_root / norm_path,
            self.repo_root / "models" / norm_path,
        ]
        for cand in candidates:
            if cand.is_file():
                try:
                    model = self.sb.loader.loadModel(Filename.fromOsSpecific(str(cand)))
                    if model is not None and not model.isEmpty():
                        return model
                except Exception:
                    continue
        return None

    def _build_apple_tree_variant(self, variant_name: str) -> NodePath:
        """Construct a 3D host-tree model (~1 unit tall before objScale) matching PNAS Phase-2 cues.

        Note on vertical placement: in MultiMoVR configs, ``posL``/``posR`` have ``z=0`` and
        ``objScale`` is typically ``4.0`` (giving a ~4 m tree on ``z=0`` ground). Therefore the
        tree geometry spans ``z = 0.0 .. 1.05`` in local coordinates!
        """
        low = variant_name.lower()
        is_hawthorn = "haw" in low
        is_inverted = "_inv" in low or "upside" in low
        is_2d = "_2d" in low or "2d" in low

        # Parse component flags from appletree_model_MP_<flags>
        has_trunk = True
        has_branches = True
        has_leaves = True
        has_apples = ("_a" in low or "tbla" in low or low.endswith("_la.egg")) and not is_hawthorn

        m = re.search(r"_mp_([tbla]+)(?:_|\\.|$)", low)
        if m:
            flags = m.group(1)
            has_trunk = "t" in flags
            has_branches = "b" in flags
            has_leaves = "l" in flags
            has_apples = "a" in flags

        tree_root = NodePath(f"tree_{Path(variant_name).stem}")
        geom_holder = tree_root.attachNewNode("tree_geom")

        bark_tex = self._load_texture_safe("models/tex/BarkBrown.tga")
        foliage_tex = self._procedural_foliage_texture(is_hawthorn=is_hawthorn)

        if has_trunk:
            trunk = _make_cylinder_geom(
                "trunk",
                radius_bottom=0.075,
                radius_top=0.048,
                height=0.52,
                z_base=0.0,
                color=(0.38, 0.25, 0.14, 1.0),
            )
            if bark_tex is not None:
                trunk.setTexture(bark_tex, 1)
            trunk.reparentTo(geom_holder)

        if has_branches:
            # Either attach scaled recovered treeHighB.egg or sculptural limbs
            branch_angles = (0.0, 72.0, 144.0, 216.0, 288.0)
            for ang in branch_angles:
                limb = _make_cylinder_geom(
                    "branch",
                    radius_bottom=0.032,
                    radius_top=0.014,
                    height=0.34,
                    z_base=0.0,
                    segments=10,
                    color=(0.36, 0.23, 0.13, 1.0),
                )
                if bark_tex is not None:
                    limb.setTexture(bark_tex, 1)
                limb.setPos(0.0, 0.0, 0.38)
                limb.setHpr(ang, 42.0, 0.0)
                limb.reparentTo(geom_holder)

        if has_leaves:
            foliage_color = (0.22, 0.46, 0.18, 1.0) if is_hawthorn else (0.18, 0.54, 0.16, 1.0)
            lobes = [
                (0.0, 0.0, 0.72, 0.34),
                (0.18, 0.12, 0.62, 0.24),
                (-0.19, 0.10, 0.63, 0.25),
                (0.14, -0.17, 0.60, 0.23),
                (-0.15, -0.16, 0.61, 0.24),
                (0.0, 0.0, 0.90, 0.22),
            ]
            for idx, (lx, ly, lz, lrad) in enumerate(lobes):
                lobe = _make_uv_sphere_geom(
                    f"canopy_{idx}", radius=lrad, rings=14, sectors=20, color=(1.0, 1.0, 1.0, 1.0)
                )
                lobe.setPos(lx, ly, lz)
                lobe.setScale(1.08, 1.08, 0.88)
                lobe.setTexScale(TextureStage.getDefault(), 4.0, 4.0)
                lobe.setTexture(foliage_tex, 1)
                lobe.reparentTo(geom_holder)

        if has_apples or is_hawthorn:
            fruit_color = (0.76, 0.14, 0.12, 1.0) if is_hawthorn else (0.90, 0.11, 0.09, 1.0)
            fruit_radius = 0.032 if is_hawthorn else 0.046
            mat = Material()
            mat.setShininess(45.0)
            mat.setSpecular(Vec4(0.65, 0.65, 0.65, 1.0))
            n_fruits = 16
            for i in range(n_fruits):
                theta = 2.0 * math.pi * i / n_fruits
                ring_r = 0.36 + 0.04 * (i % 2)
                fz = 0.56 + 0.12 * ((i * 3) % 3)
                apple = _make_uv_sphere_geom(
                    f"fruit_{i}", radius=fruit_radius, rings=10, sectors=14, color=fruit_color
                )
                apple.setPos(ring_r * math.cos(theta), ring_r * math.sin(theta), fz)
                apple.setMaterial(mat, 1)
                apple.reparentTo(geom_holder)

        if is_inverted:
            geom_holder.setPos(0.0, 0.0, 1.05)
            geom_holder.setR(180.0)

        if is_2d:
            geom_holder.setSy(0.04)

        return tree_root

    def _build_column_variant(self, variant_name: str) -> NodePath:
        low = variant_name.lower()
        if "green" in low:
            col = (0.10, 0.62, 0.18, 1.0)
        elif "red" in low:
            col = (0.80, 0.12, 0.10, 1.0)
        else:
            col = (0.06, 0.06, 0.07, 1.0)
        return _make_cylinder_geom(
            f"column_{Path(variant_name).stem}",
            radius_bottom=0.22,
            radius_top=0.22,
            height=1.5,
            z_base=0.0,
            segments=24,
            color=col,
        )

    def _build_cubemap_sky(self, folder: str, prefix: str) -> NodePath | None:
        pattern = self.repo_root / folder / f"{prefix}_#.tga"
        face0 = self.repo_root / folder / f"{prefix}_0.tga"
        if not face0.is_file():
            return None
        try:
            sphere = _make_uv_sphere_geom("cubemap_sky", radius=1.0, rings=20, sectors=32)
            sphere.setScale(-1.0, 1.0, 1.0)  # Inward-facing normals
            tex = self.sb.loader.loadCubeMap(Filename.fromOsSpecific(str(pattern)))
            sphere.setTexGen(TextureStage.getDefault(), TexGenAttrib.MWorldPosition)
            sphere.setTexProjector(TextureStage.getDefault(), self.sb.render, sphere)
            sphere.setTexTransform(
                TextureStage.getDefault(), TransformState.makeHpr(VBase3(198, 0, 0))
            )
            sphere.setTexture(tex, 1)
            sphere.setLightOff()
            return sphere
        except Exception:
            return None

    def load_terrain(self, path: str, world_size: float = 1025.0, is_null: bool = False) -> NodePath:
        norm = normalize_asset_path(path, self.repo_root)
        if not is_null:
            loaded = self._load_existing_model(norm)
            if loaded is not None:
                return loaded
            grass_egg = self._load_existing_model("models/grass_a.egg")
            if grass_egg is not None:
                scale_factor = float(world_size) / 1025.0
                if abs(scale_factor - 1.0) > 1e-3:
                    grass_egg.setScale(scale_factor, scale_factor, 1.0)
                return grass_egg
            grass_tex = self._load_texture_safe("models/tex/TexturesCom_Grass0003_1_seamless_S.png")
            return _make_terrain_plane(world_size, texture=grass_tex)

        # Uniform null terrain
        null_tex = self._load_texture_safe("models/texture257_quadrant_t2_sym_null.png")
        if null_tex is None:
            null_tex = self._procedural_solid_texture("null_terrain_tex", 0.55, 0.55, 0.55)
        return _make_terrain_plane(world_size, texture=null_tex, uv_repeats=4.0)

    def load_sky(self, path: str, is_null: bool = False) -> NodePath:
        norm = normalize_asset_path(path, self.repo_root)
        if is_null:
            sky = self._load_existing_model(norm) or self._load_existing_model("models/sky_null.egg")
            if sky is not None:
                return sky
            tex = self._procedural_solid_texture("null_sky_tex", 0.75, 0.78, 0.82)
            sp = _make_uv_sphere_geom("null_sky", radius=1.0)
            sp.setTexture(tex, 1)
            sp.setLightOff()
            return sp

        if "ely_hills" in norm.lower():
            hills = self._build_cubemap_sky("ely_hills", "hills")
            if hills is not None:
                return hills

        sky = (
            self._load_existing_model(norm)
            or self._load_existing_model("models/sky.egg")
            or self._load_existing_model("ame_siege.bam")
        )
        if sky is not None:
            return sky

        sp = _make_uv_sphere_geom("fallback_sky", radius=1.0, color=(0.52, 0.74, 0.95, 1.0))
        sp.setLightOff()
        return sp

    def load_object(self, path: str, scale: float = 1.0) -> NodePath:
        norm = normalize_asset_path(path, self.repo_root)
        loaded = self._load_existing_model(norm)
        if loaded is not None:
            loaded.setScale(float(scale))
            return loaded

        low = norm.lower()
        if "appletree" in low or "tree" in low or "haw" in low:
            obj = self._build_apple_tree_variant(norm)
        elif "column" in low or "bar" in low:
            obj = self._build_column_variant(norm)
        elif "flower" in low:
            obj = _make_uv_sphere_geom("flower", radius=0.45, color=(0.95, 0.78, 0.14, 1.0))
        elif "sphereg" in low or "green" in low:
            obj = self._load_existing_model("models/sphereG.egg") or _make_uv_sphere_geom(
                "sphere_g", radius=0.5, color=(0.15, 0.68, 0.20, 1.0)
            )
        elif "spherer" in low or "red" in low:
            obj = self._load_existing_model("models/sphereR.egg") or _make_uv_sphere_geom(
                "sphere_r", radius=0.5, color=(0.82, 0.14, 0.12, 1.0)
            )
        else:
            obj = self._build_apple_tree_variant(norm)

        obj.setScale(float(scale))
        return obj

    def load_beep_sfx(self, path: str = "models/sounds/beep.wav") -> Any:
        norm = normalize_asset_path(path, self.repo_root)
        for cand in (self.repo_root / norm, self.repo_root / "models/sounds/beep.wav", self.repo_root / "models/beep.wav"):
            if cand.is_file():
                try:
                    sfx = self.sb.loader.loadSfx(Filename.fromOsSpecific(str(cand)))
                    if sfx is not None:
                        return sfx
                except Exception:
                    break
        return NullSound()
