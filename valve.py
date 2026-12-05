"""Interactive & CLI solenoid odor-valve testing utility."""

from __future__ import annotations

import argparse

from classes.valveHandler import ValveHandler


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Test MultiMoVR high-speed solenoid odor valves (valves 1, 2, 3)."
    )
    parser.add_argument("--port", default=None, help="Serial port or 'ACM'/'USB'")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--valve", type=int, choices=[1, 2, 3], default=None, help="Valve number")
    parser.add_argument("--state", type=int, choices=[0, 1], default=None, help="0=off, 1=on")
    parser.add_argument(
        "--no-hardware",
        action="store_true",
        help="Use virtual serial backend without physical Arduino",
    )
    args = parser.parse_args(argv)

    hw_mode = "disabled" if args.no_hardware else "auto"
    valves = {
        1: ValveHandler(casePort=97, compression=True, baud=args.baud, serPort=args.port, hardware_mode=hw_mode),
        2: ValveHandler(casePort=98, compression=True, baud=args.baud, serPort=args.port, hardware_mode=hw_mode),
        3: ValveHandler(casePort=99, compression=True, baud=args.baud, serPort=args.port, hardware_mode=hw_mode),
    }

    def clean_exit() -> None:
        print("Closing all valves and exiting.")
        for vh in valves.values():
            vh.move(0)

    if args.valve is not None and args.state is not None:
        valves[args.valve].move(args.state)
        return 0

    try:
        valve_num = args.valve
        while valve_num not in (1, 2, 3):
            raw = input("Enter valve number (1, 2, or 3) or 'exit': ").strip()
            if raw.lower() in ("exit", "q"):
                clean_exit()
                return 0
            if raw in ("1", "2", "3"):
                valve_num = int(raw)

        while True:
            try:
                raw_state = input(
                    f"[Valve {valve_num}] Enter state (0=off, 1=on, 'v' to switch valve, 'exit' to quit): "
                ).strip()
                if raw_state.lower() in ("exit", "q"):
                    clean_exit()
                    break
                if raw_state.lower() == "v":
                    nxt = input("Select valve (1, 2, or 3): ").strip()
                    if nxt in ("1", "2", "3"):
                        valve_num = int(nxt)
                    continue
                state = 1 if int(raw_state) != 0 else 0
                valves[valve_num].move(state)
            except ValueError:
                print("Enter 0, 1, 'v', or 'exit'.")
            except KeyboardInterrupt:
                clean_exit()
                break
    except (KeyboardInterrupt, EOFError):
        clean_exit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
