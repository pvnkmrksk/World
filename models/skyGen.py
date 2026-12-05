"""Procedural Panda3D sky-dome .egg/.bam mesh generator (modernized for Panda3D 1.10+)."""

from __future__ import annotations

import math
from pathlib import Path

from panda3d.core import Filename, LPoint2d, LPoint3d
from panda3d.egg import EggData, EggPolygon, EggTexture, EggVertex, EggVertexPool


def generate_sky_egg(
    output_egg: str | Path = "sky_mount.egg",
    texture_path: str = "tex/clouds.png",
    nrows: int = 6,
    ncols: int = 16,
    uvscale: float = 2.8,
) -> Path:
    vp = EggVertexPool("sky")
    data = EggData()
    data.addChild(vp)
    data.setCoordinateSystem(1)  # CS_zup_right

    def make_vertex(x: float, y: float, z: float, u: float, v: float) -> EggVertex:
        vtx = EggVertex()
        vtx.setPos(LPoint3d(x, y, z))
        vtx.setUv(LPoint2d(u, v))
        vp.addVertex(vtx)
        return vtx

    def make_poly(vlist: list[EggVertex]) -> None:
        poly = EggPolygon()
        for vtx in vlist:
            poly.addVertex(vtx)
        data.addChild(poly)

    sqrt2 = math.sqrt(2.0)
    zenith = make_vertex(0.0, 0.0, sqrt2 - 1.0, 0.0, 0.0)
    vertices: dict[tuple[int, int], EggVertex] = {}

    for j in range(1, nrows + 1):
        for i in range(ncols):
            phi = math.radians(360.0 / ncols * i)
            theta = math.radians(45.0 / nrows * j)
            x = sqrt2 * math.sin(theta) * math.cos(phi)
            y = sqrt2 * math.sin(theta) * math.sin(phi)
            z = sqrt2 * math.cos(theta) - 1.0
            vertices[(j, i)] = make_vertex(x, y, z, x * uvscale, y * uvscale)

    for i in range(ncols):
        make_poly([zenith, vertices[(1, (i + 1) % ncols)], vertices[(1, i)]])

    for j in range(1, nrows):
        for i in range(ncols):
            i1 = (i + 1) % ncols
            make_poly([vertices[(j, i)], vertices[(j, i1)], vertices[(j + 1, i1)], vertices[(j + 1, i)]])

    tex = EggTexture("clouds", texture_path)
    tex.setMagfilter(EggTexture.FTLinearMipmapLinear)
    tex.setMinfilter(EggTexture.FTLinearMipmapLinear)

    child = data.getFirstChild()
    while child:
        if isinstance(child, EggPolygon):
            child.addTexture(tex)
        child = data.getNextChild()

    out_path = Path(output_egg)
    data.writeEgg(Filename.fromOsSpecific(str(out_path)))
    return out_path


if __name__ == "__main__":
    models_dir = Path(__file__).resolve().parent
    out = generate_sky_egg(models_dir / "sky_mount.egg", texture_path="tex/clouds.png")
    print(f"Wrote {out}")
