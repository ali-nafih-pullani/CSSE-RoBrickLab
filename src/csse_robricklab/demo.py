"""Simulate one UR5e brick assembly trial."""

import argparse
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tool", choices=("pad", "jaws"), default="pad")
    parser.add_argument("--pick-mm", type=float, help="pad X error at pickup")
    parser.add_argument("--place-mm", type=float, default=0, help="X error at placement")
    parser.add_argument("--gap-mm", type=float, help="pad release height above the target")
    parser.add_argument("--grip-n", type=float, help="motor force limit per jaw in N")
    parser.add_argument("--press-mm", type=float, help="jaw pressing travel (default 0.2 mm)")
    parser.add_argument("--yaw-deg", type=float, default=0, help="turn the wrist at placement")
    parser.add_argument("--column", type=int, default=0, help="intended offset in studs")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--gif", metavar="FILE", help="write a replay using offscreen EGL")
    display.add_argument("--viewer", action="store_true", help="open interactive replay, initially paused")
    args = parser.parse_args()
    if args.gif:
        os.environ.setdefault("MUJOCO_GL", "egl")

    from .bricks import Stack
    stack = Stack(column=args.column)
    if args.tool == "jaws":
        if args.pick_mm is not None or args.gap_mm is not None:
            parser.error("--pick-mm and --gap-mm require --tool pad")
        from .jaw_assembly import JawExperiment, JawStrategy
        trial = JawExperiment(stack)
        strategy = JawStrategy(grip_n=1. if args.grip_n is None else args.grip_n,
                               press_mm=.2 if args.press_mm is None else args.press_mm,
                               place_mm=args.place_mm, yaw_deg=args.yaw_deg)
    else:
        if args.grip_n is not None or args.press_mm is not None:
            parser.error("--grip-n and --press-mm require --tool jaws")
        from .assembly import Experiment, Strategy
        trial = Experiment(stack)
        strategy = Strategy(args.pick_mm or 0, args.place_mm, args.yaw_deg, args.gap_mm or 0)
    if args.gif:
        from .views import record
        result = record(trial, strategy, args.gif)
    elif args.viewer:
        from .viewer import watch
        result = watch(trial, strategy)
    else:
        result = trial.run(strategy)
    print(result.outcome, f"({trial.stack.overlap} planned stud pairs)")
    if args.tool == "jaws":
        print(f"Pad loads {result.pad_n[0]:.4f}, {result.pad_n[1]:.4f} N   Lift {result.lift_mm:.2f} mm")
        if result.load_n is not None:
            print(f"Support load {result.load_n:.4f} N")
    for name in ("pickup", "placement", "final"):
        error = getattr(result, name, None)
        if error is not None:
            print(f"{name:10}  XY {error.lateral_mm:.3f} mm   "
                  f"Z {error.height_mm:+.3f} mm   rotation {error.angle_deg:.3f} deg")


if __name__ == "__main__":
    main()
