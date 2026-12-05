"""Capillary airflow velocity <-> mass-flow rate <-> MFC voltage converter CLI."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

# Built-in linear calibration lookup table (0..5.0 L/min <-> 0..5.0 V) used when no external CSV is passed
_DEFAULT_FLOW_VOLT_LUT = np.column_stack(
    (np.linspace(0.0, 5.0, 501), np.linspace(0.0, 5.0, 501))
)


def _nearest_index(array: np.ndarray, value: float) -> int:
    return int(np.abs(array - value).argmin())


def flowVel(
    voltage: float | None = None,
    flowRate: float = 0.3,
    diameter: float = 1.4,
    wantedVelocity: float | None = None,
    csvPath: str | Path | None = None,
) -> dict[str, float]:
    """Compute airflow velocity (m/s), flow rate (L/min), and MFC voltage (V).

    Args:
        voltage: Mass-flow controller voltage in V.
        flowRate: Volumetric flow rate in L/min.
        diameter: Inner capillary diameter in mm.
        wantedVelocity: Target exit air velocity in m/s (overrides flowRate and voltage).
        csvPath: Optional 2-column CSV lookup table ``flow_lpm,voltage_v``.
    """
    flow_rate = float(flowRate)
    diam_mm = float(diameter)
    volt_val = float(voltage) if voltage is not None else None
    wanted_vel = float(wantedVelocity) if wantedVelocity is not None else None

    if csvPath is not None and Path(csvPath).is_file():
        lut = np.genfromtxt(csvPath, delimiter=",")
        if lut.ndim == 2 and lut.shape[1] >= 2:
            lut = lut[~np.isnan(lut[:, 0]) & ~np.isnan(lut[:, 1])]
        else:
            lut = _DEFAULT_FLOW_VOLT_LUT
    else:
        lut = _DEFAULT_FLOW_VOLT_LUT

    flow_col = lut[:, 0]
    volt_col = lut[:, 1]

    if wanted_vel is not None:
        flow_rate = (wanted_vel * 6.0 * np.pi * (diam_mm ** 2)) / (4.0 * 100.0)
        volt_val = None

    if volt_val is not None:
        flow_rate = float(flow_col[_nearest_index(volt_col, volt_val)])
    else:
        volt_val = float(volt_col[_nearest_index(flow_col, flow_rate)])

    vel_m_s = (flow_rate * 4.0 * 100.0) / (6.0 * np.pi * (diam_mm ** 2))

    print(f"diameter\t: {diam_mm:0.3f} mm")
    print(f"voltage\t\t: {volt_val:0.3f} V")
    print(f"flow rate\t: {flow_rate:0.3f} L/min")
    print(f"\nflow velocity\t: {vel_m_s:0.3f} m/s\n")

    return {
        "diameter_mm": diam_mm,
        "voltage_v": volt_val,
        "flow_rate_lpm": flow_rate,
        "velocity_m_s": float(vel_m_s),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert MultiMoVR capillary airflow velocity, flow rate, and MFC voltage."
    )
    parser.add_argument("-v", "--voltage", type=float, default=None, help="MFC voltage (V)")
    parser.add_argument("-f", "--flow-rate", type=float, default=0.3, help="Flow rate (L/min)")
    parser.add_argument("-d", "--diameter", type=float, default=1.4, help="Capillary ID (mm)")
    parser.add_argument(
        "-w", "--wanted-velocity", type=float, default=None, help="Target air velocity (m/s)"
    )
    parser.add_argument("--csv", default=None, help="Optional calibration CSV (flow,volt)")
    args = parser.parse_args(argv)

    flowVel(
        voltage=args.voltage,
        flowRate=args.flow_rate,
        diameter=args.diameter,
        wantedVelocity=args.wanted_velocity,
        csvPath=args.csv,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
