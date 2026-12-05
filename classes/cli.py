"""Command-line entry point for MultiMoVR (multimovr / world-vr / main.py)."""

from __future__ import annotations

import argparse
import signal
import sys
from typing import Any

from classes.myApp import MyApp
from helping.config import load_parameters


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="multimovr",
        description="MultiMoVR 3D Multimodal Virtual Reality Arena (Panda3D + Rekkefly)",
    )
    parser.add_argument(
        "-c",
        "--config",
        default=None,
        help="Path or preset name in GUI/jsonFiles/ (default: VR.json / default.json)",
    )
    parser.add_argument(
        "-t",
        "--tracker",
        choices=["auto", "rekkefly", "simulated", "virtual_fly", "ros_kinefly"],
        default=None,
        help="Wing-tracking input mode (default: from config, or 'auto')",
    )
    parser.add_argument(
        "-d",
        "--display",
        choices=["single", "panoramic", "rig"],
        default=None,
        help="Viewport layout: 'single' (1280x720), 'panoramic' (3-cam preview), or 'rig' (3-monitor)",
    )
    parser.add_argument(
        "-e",
        "--experiment",
        default=None,
        help="Override loadingString ('lr', '11', '01', '10', '00', 'ang', 'circ', 'gain', 'maze', 'pf')",
    )
    parser.add_argument("--rekkefly-host", default=None, help="Rekkefly host (default: 127.0.0.1)")
    parser.add_argument("--rekkefly-udp-port", type=int, default=None, help="Rekkefly UDP port (default: 5601)")
    parser.add_argument("--rekkefly-zmq-port", type=int, default=None, help="Rekkefly ZMQ port (default: 9871)")
    parser.add_argument("--telemetry-port", type=int, default=None, help="GUI UDP telemetry port (default: 5615)")
    parser.add_argument("--no-telemetry", action="store_true", help="Disable UDP telemetry broadcast")
    parser.add_argument("--no-hardware", action="store_true", help="Disable Arduino serial probing (virtual rig)")
    parser.add_argument("--no-hud", action="store_true", help="Hide on-screen status HUD")
    parser.add_argument("--replay", default=None, help="Replay a recorded directory, .csv, .pickle, or .h5 file")
    parser.add_argument("--headless", action="store_true", help="Render offscreen without opening an OS window")
    parser.add_argument("--frames", type=int, default=None, help="Run for N frames and exit cleanly")
    parser.add_argument("--screenshot", default=None, help="Save final rendered frame PNG to this path")
    return parser


def apply_cli_overrides(params: dict[str, Any], args: argparse.Namespace) -> dict[str, Any]:
    out = dict(params)
    if args.tracker is not None:
        out["trackerMode"] = args.tracker
    if args.display is not None:
        out["displayMode"] = args.display
        out["humanDisplay"] = args.display == "single"
    if args.experiment is not None:
        exp_val = str(args.experiment).strip()
        out["loadingString"] = "11" if exp_val.lower() == "lr" else exp_val
    if args.rekkefly_host is not None:
        out["rekkeflyHost"] = args.rekkefly_host
    if args.rekkefly_udp_port is not None:
        out["rekkeflyUdpPort"] = args.rekkefly_udp_port
    if args.rekkefly_zmq_port is not None:
        out["rekkeflyZmqPort"] = args.rekkefly_zmq_port
    if args.telemetry_port is not None:
        out["telemetryPort"] = args.telemetry_port
    if args.no_telemetry:
        out["telemetryEnabled"] = False
    if args.no_hardware:
        out["hardwareMode"] = "disabled"
    if args.no_hud:
        out["showHud"] = False
    if args.replay is not None:
        out["replayWorld"] = True
        out["replayPath"] = args.replay
    return out


def main_vr(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    params = load_parameters(args.config)
    params = apply_cli_overrides(params, args)

    app = MyApp(
        parameters=params,
        headless=args.headless,
        max_frames=args.frames,
        screenshot_path=args.screenshot,
    )

    def _sig_handler(_signum: int, _frame: Any) -> None:
        app.cleanup()
        sys.exit(0)

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)

    try:
        app.run()
    except SystemExit:
        pass
    finally:
        app.cleanup()
        app.destroy()
    return 0


if __name__ == "__main__":
    raise SystemExit(main_vr())
