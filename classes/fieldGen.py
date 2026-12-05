"""2D spatial windscape, odor plume strip, and pulsed odor-packet field generators."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Sequence

import numpy as np
from PIL import Image

from helping.config import REPO_ROOT, load_parameters, normalize_asset_path


def _load_field_image(path: str | Path, target_shape: tuple[int, int] | None = None) -> np.ndarray:
    norm = normalize_asset_path(str(path), REPO_ROOT)
    full = Path(norm) if Path(norm).is_absolute() else (REPO_ROOT / norm)
    if not full.is_file():
        if target_shape is not None:
            return np.zeros(target_shape, dtype=float)
        return np.zeros((256, 256), dtype=float)

    with Image.open(full) as img:
        if target_shape is not None and (img.size[1], img.size[0]) != target_shape:
            # PIL resize takes (width, height) = (cols, rows)
            img = img.resize((target_shape[1], target_shape[0]), Image.Resampling.NEAREST)
        arr = np.asarray(img)
    if arr.ndim == 3:
        arr = arr[:, :, 0]
    return arr.astype(float)


class FieldGen:
    """Generates 4-quadrant wind fields, plume strips, and turbulent odor packet matrices."""

    def toPlot(self, obj: np.ndarray, plot: bool = False) -> None:
        if plot:
            import matplotlib.pyplot as plt

            plt.imshow(obj, interpolation="none", cmap="Greys_r")
            plt.show(block=True)

    def windField(
        self,
        width: int = 1025,
        height: int = 1025,
        wq: Sequence[float] = (-1, 0, 180, 270),
        wqo: Sequence[float] = (180, 180, 180, 180),
        plot: bool = False,
        fillMidLine: int = -99,
    ) -> np.ndarray:
        width = int(width)
        height = int(height)
        wind_field = np.zeros((width, height), dtype=float)
        offset_w = int((width - 1) // 2)
        offset_h = int((height - 1) // 2)

        wind_field[0:offset_w, 0:offset_h] = wq[2]
        wind_field[offset_w:width, 0:offset_h] = wq[3]
        wind_field[0:offset_w, offset_h:height] = wq[1]
        wind_field[offset_w:width, offset_h:height] = wq[0]

        self.toPlot(wind_field, plot=plot)
        return wind_field

    def plumeStrip(
        self,
        fieldWidth: int = 128,
        fieldHeight: int = 128,
        stripWidth: int = 20,
        stripHeight: int = 100,
        initX: int = 54,
        initY: int = 9,
        plot: bool = False,
    ) -> np.ndarray:
        fw = int(fieldWidth)
        fh = int(fieldHeight)
        sw = int(stripWidth)
        sh = int(stripHeight)
        ix = max(0, int(initX))
        iy = max(0, int(initY))

        strip_field = np.zeros((fw, fh), dtype=float)
        strip_field[ix : min(fw, ix + sw), iy : min(fh, iy + sh)] = 1.0
        self.toPlot(strip_field, plot=plot)
        return strip_field

    def odourPacket(
        self,
        width: int = 10,
        height: int = 10,
        velocity: float = 3.0,
        packetFrequency: float = 10.0,
        packetDuration: float = 0.02,
        scale: int = 10,
        plot: bool = False,
    ) -> np.ndarray:
        target_w = max(1, int(round(scale * width)))
        target_h = max(1, int(round(scale * height)))
        if packetFrequency <= 0 or velocity <= 0:
            return np.zeros((target_w, target_h), dtype=bool)

        packet_on = max(1, int(round(scale * velocity * packetDuration)))
        packet_total = max(packet_on, int(round(scale * velocity * (1.0 / packetFrequency))))

        offset_x = max(0, (packet_total - packet_on) // 2)
        offset_y = max(0, (packet_total - packet_on) // 2)

        subunit = np.zeros((packet_total, packet_total), dtype=bool)
        subunit[offset_x : offset_x + packet_on, offset_y : offset_y + packet_on] = True

        reps_x = max(1, target_w // packet_total)
        reps_y = max(1, target_h // packet_total)
        packet_field = np.tile(subunit, (reps_x, reps_y))

        # Crop if larger than target, then zero-pad remainder using NumPy 2.x np.pad
        packet_field = packet_field[:target_w, :target_h]
        pad_rows = max(0, target_w - packet_field.shape[0])
        pad_cols = max(0, target_h - packet_field.shape[1])
        if pad_rows > 0 or pad_cols > 0:
            packet_field = np.pad(
                packet_field, ((0, pad_rows), (0, pad_cols)), mode="constant", constant_values=False
            )

        self.toPlot(packet_field, plot=plot)
        return packet_field

    def odourQuadField(
        self,
        w: int = 257,
        h: int = 257,
        oq: Sequence[Any] = ("s", 1, "p", 0),
        plot: bool = False,
        parameters: dict[str, Any] | None = None,
    ) -> np.ndarray:
        w = int(w)
        h = int(h)
        odour_field = np.zeros((w + 2, h + 2), dtype=float)
        offset_w = int((w - 1) // 2)
        offset_h = int((h - 1) // 2)
        params = parameters or {}

        # Copy list so caller's parameters['odourQuad'] is never mutated into huge ndarrays!
        quad_items: list[Any] = list(oq)
        for quad_idx, item in enumerate(quad_items):
            if item == "c":
                img_path = params.get(f"odour{quad_idx + 1}", f"models/odour/{quad_idx + 1}.png")
                img_arr = _load_field_image(img_path, target_shape=(offset_w, offset_h))
                quad_items[quad_idx] = np.rot90(img_arr, 3) / 10.0
            elif item == "s":
                strip_w = min(15, offset_w)
                quad_items[quad_idx] = self.plumeStrip(
                    offset_w, offset_h, strip_w, offset_h, (offset_w - strip_w) // 2, 0
                )
            elif item == "p":
                pkt = self.odourPacket(
                    width=offset_w,
                    height=offset_h,
                    velocity=1.0,
                    packetFrequency=0.5,
                    packetDuration=1.0,
                    scale=1,
                )
                quad_items[quad_idx] = pkt.astype(float)
            else:
                try:
                    quad_items[quad_idx] = float(item)
                except (TypeError, ValueError):
                    quad_items[quad_idx] = 0.0

        odour_field = self.gen(odour_field, quad_items, w, h)
        self.toPlot(np.rot90(odour_field), plot=plot)
        return odour_field

    def gen(self, field: np.ndarray, quad: Sequence[Any], w: int, h: int) -> np.ndarray:
        offset_w = int((w - 1) // 2)
        offset_h = int((h - 1) // 2)

        field[0:offset_w, 0:offset_h] = quad[2]
        field[offset_w : 2 * offset_w, 0:offset_h] = quad[3]
        field[0:offset_w, offset_h : 2 * offset_h] = quad[1]
        field[offset_w : 2 * offset_w, offset_h : 2 * offset_h] = quad[0]
        return field

    def maskField(self, mq: Sequence[Any], w: int = 257, h: int = 257) -> np.ndarray:
        mask_field = np.zeros((int(w), int(h)), dtype=float)
        return self.gen(mask_field, mq, int(w), int(h))


if __name__ == "__main__":
    fg = FieldGen()
    params = load_parameters()
    fg.odourPacket(
        width=params.get("worldSize", 257),
        height=params.get("worldSize", 257),
        scale=1,
        packetFrequency=params.get("packetFrequency", 5.0),
        plot=False,
        velocity=max(0.1, float(params.get("maxSpeed", 1.0))),
        packetDuration=params.get("packetDur", 0.048),
    )
