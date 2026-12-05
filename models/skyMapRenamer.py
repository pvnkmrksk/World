"""Convert Quake3-style skybox TGA faces (_ft/_bk/_rt/_lf/_up/_dn) to Panda3D cubemap _0.._5."""

from __future__ import annotations

import argparse
from pathlib import Path

import PIL.Image

DEFAULT_TRANS: dict[str, tuple[int, int]] = {
    "ft": (0, 90),
    "bk": (1, -90),
    "rt": (2, 0),
    "lf": (3, 180),
    "up": (4, 0),
    "dn": (5, 180),
}


def renamer(
    dirPath: str | Path,
    trans: dict[str, tuple[int, int]] = DEFAULT_TRANS,
) -> str:
    folder = Path(dirPath)
    file_list = sorted(folder.glob("*.tga"))
    if not file_list:
        raise FileNotFoundError(f"No .tga files found in {folder}")

    prefix = ""
    for fn in file_list:
        stem = fn.stem
        parts = stem.split("_")
        ori = parts[-1]
        if len(ori) == 1 or ori not in trans:
            continue
        prefix = "_".join(parts[:-1])
        idx, rot_deg = trans[ori]
        out_path = fn.with_name(f"{prefix}_{idx}.tga")
        with PIL.Image.open(fn) as img:
            img.rotate(rot_deg).save(out_path)

    if not prefix:
        prefix = "_".join(file_list[0].stem.split("_")[:-1])
    return str(folder / f"{prefix}_#.tga")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Convert Quake3 skybox TGAs to Panda3D cubemap faces.")
    parser.add_argument("directory", help="Directory containing *_ft.tga .. *_dn.tga skybox faces")
    args = parser.parse_args(argv)
    pattern = renamer(args.directory)
    print(pattern)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
