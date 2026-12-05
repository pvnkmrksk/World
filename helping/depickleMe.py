"""CLI utility to inspect parameters saved in MultiMoVR .pickle or .json metadata files."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

from helping.helper import depickler


def _json_default(obj: Any) -> Any:
    if isinstance(obj, Path):
        return obj.as_posix()
    if hasattr(obj, "tolist"):
        return obj.tolist()
    if hasattr(obj, "item"):
        return obj.item()
    return str(obj)


def inspect_metadata(fp: str | Path) -> dict[str, Any]:
    path = Path(fp)
    if path.is_dir() and (path / "metadata.json").is_file():
        path = path / "metadata.json"

    ext = path.suffix.lower().lstrip(".")
    if ext in ("pickle", "pkl"):
        data = depickler(path)
        if isinstance(data, dict):
            return data.get("parameters", data.get("metadata", data))
        return {"value": data}
    if ext == "json":
        with path.open("r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict) and "parameters" in data:
            return data["parameters"]
        return data
    raise ValueError(f"Unsupported metadata file extension: {path}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Pretty-print MultiMoVR run parameters from a .pickle or .json file."
    )
    parser.add_argument("filepath", help="Path to .pickle, .json, or recording directory")
    args = parser.parse_args(argv)

    try:
        parameters = inspect_metadata(args.filepath)
    except OSError as exc:
        print(f"Error reading file '{args.filepath}': {exc}")
        return 1
    except ValueError as exc:
        print(str(exc))
        return 1

    print(json.dumps(parameters, indent=2, sort_keys=True, default=_json_default))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
