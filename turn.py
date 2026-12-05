"""Interactive & CLI wind-delivery stepper/servo angle calibration utility."""

from __future__ import annotations

import argparse
import time

import numpy as np

from classes.valveHandler import ValveHandler


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Test and calibrate the MultiMoVR 16-capillary wind stepper/servo."
    )
    parser.add_argument("--port", default="USB", help="Serial port or 'USB'/'ACM' (default: USB)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument(
        "--angle",
        type=int,
        default=None,
        help="Send a single angle (0..254) and exit immediately (non-interactive)",
    )
    parser.add_argument(
        "--no-hardware",
        action="store_true",
        help="Use virtual serial backend without physical Arduino",
    )
    args = parser.parse_args(argv)

    hw_mode = "disabled" if args.no_hardware else "auto"
    v = ValveHandler(
        casePort=1, compression=False, baud=args.baud, serPort=args.port, hardware_mode=hw_mode
    )
    servo_angle = 90
    v.move(servo_angle)

    if args.angle is not None:
        v.move(int(args.angle) % 255)
        return 0

    jitter = 20
    while True:
        try:
            print(
                "Enter servo/stepper angle (0-254), 'r'/Enter for random step, "
                "'s' to reset port, or Ctrl+C / 'q' to exit:"
            )
            angle_input = input().strip()
            if angle_input.lower() in ("q", "exit"):
                break
            if angle_input == "s":
                if hasattr(v.serPort, "close"):
                    v.serPort.close()
                time.sleep(0.5)
                v = ValveHandler(
                    casePort=1,
                    compression=False,
                    baud=args.baud,
                    serPort=args.port,
                    hardware_mode=hw_mode,
                )
            elif angle_input in ("r", ""):
                servo_angle = (servo_angle + int(np.random.randint(-jitter, jitter + 1))) % 180
                v.move(servo_angle)
                print(f"Random angle: {servo_angle}")
            else:
                servo_angle = int(angle_input)
                if not (0 <= servo_angle < 255):
                    raise ValueError("Angle out of range")
                v.move(servo_angle)
                time.sleep(0.006)
        except ValueError:
            print("[Error] Enter an integer between 0 and 254.")
        except (KeyboardInterrupt, EOFError):
            print("\nExiting stepper controller.")
            break
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
