"""Convert a 6-face skybox directory into a Panda3D cubemap skysphere .bam asset."""

from __future__ import annotations

import argparse
from pathlib import Path

from direct.showbase.ShowBase import ShowBase
from panda3d.core import (
    Filename,
    TexGenAttrib,
    TextureStage,
    TransformState,
    VBase3,
    loadPrcFileData,
)

from classes.assets import _make_uv_sphere_geom
from helping.config import REPO_ROOT
from models.skyMapRenamer import DEFAULT_TRANS, renamer


class SkySphereGenerator(ShowBase):
    """Offscreen Panda3D cubemap-to-skysphere converter (replaces DirectStart)."""

    def __init__(self, sky_dir: str | Path, output_bam: str | Path | None = None, headless: bool = True):
        if headless:
            loadPrcFileData("", "window-type offscreen")
            loadPrcFileData("", "framebuffer-hardware #f")
            loadPrcFileData("", "aux-display p3headlessgl")
            loadPrcFileData("", "aux-display p3tinydisplay")
            loadPrcFileData("", "audio-library-name null")
        super().__init__()

        folder = Path(sky_dir).resolve()
        cube_pattern = renamer(folder, trans=DEFAULT_TRANS)
        yaw_off = 198.0

        self.sphere = _make_uv_sphere_geom("InvertSphereBlend", radius=1.0, rings=24, sectors=36)
        self.sphere.setScale(-10.0, 10.0, 10.0)
        self.sphere.setTexGen(TextureStage.getDefault(), TexGenAttrib.MWorldPosition)
        self.sphere.setTexProjector(TextureStage.getDefault(), self.render, self.sphere)
        self.sphere.setTexTransform(
            TextureStage.getDefault(), TransformState.makeHpr(VBase3(yaw_off, 0, 0))
        )
        self.sphere.setPos(0, 0, 0)
        self.sphere.setTexPos(TextureStage.getDefault(), 0, 0, 0)
        self.sphere.setTexScale(TextureStage.getDefault(), 1)

        tex = self.loader.loadCubeMap(Filename.fromOsSpecific(cube_pattern))
        self.sphere.setTexture(tex)
        self.sphere.setLightOff()
        self.sphere.reparentTo(self.render)

        out_path = Path(output_bam) if output_bam is not None else folder.with_suffix(".bam")
        ok = self.sphere.writeBamFile(Filename.fromOsSpecific(str(out_path)))
        print(f"Wrote skysphere BAM to {out_path}: {ok}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build a Panda3D skysphere .bam from a skybox folder.")
    parser.add_argument(
        "sky_dir",
        nargs="?",
        default=str(REPO_ROOT / "ame_siege"),
        help="Path to skybox directory (default: ame_siege)",
    )
    parser.add_argument("-o", "--output", default=None, help="Output .bam path")
    args = parser.parse_args(argv)

    app = SkySphereGenerator(args.sky_dir, output_bam=args.output, headless=True)
    app.destroy()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
