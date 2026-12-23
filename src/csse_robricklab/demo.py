"""Simulate one UR5e brick assembly trial."""

import argparse
import os


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tool", choices=("pad", "jaws"), default="pad")
    parser.add_argument("--pick-mm", type=float, help="X error at pickup")
    parser.add_argument("--pick-y-mm", type=float, help="jaw Y error at pickup")
    parser.add_argument("--correct-grasp", action="store_true", help="measure jaw offset after lift")
    parser.add_argument("--place-mm", type=float, default=0, help="X error at placement")
    parser.add_argument("--gap-mm", type=float, help="pad release height above the target")
    parser.add_argument("--grip-n", type=float, help="motor force limit per jaw in N")
    parser.add_argument("--press-mm", type=float, help="jaw pressing travel (default 0.2 mm)")
    parser.add_argument("--yaw-deg", type=float, default=0, help="turn the wrist at placement")
    parser.add_argument("--column", type=int, help="offset in studs (0 geometric, 3 for BrickSim)")
    parser.add_argument("--mode", choices=("geometric", "contact", "predict", "bricksim"),
                        default="geometric", help="lesson, contact-based snap, prediction or payload")
    parser.add_argument("--mass-g", type=float, help="additional payload in grams (default 0)")
    parser.add_argument("--arm-mm", type=float, help="distance past the support edge (default 20 mm)")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--gif", metavar="FILE", help="write a replay using offscreen EGL")
    display.add_argument("--viewer", action="store_true", help="open interactive replay, initially paused")
    args = parser.parse_args()
    if args.gif:
        os.environ.setdefault("MUJOCO_GL", "egl")

    from .bricks import Stack
    overhang = None
    if args.mode in ("geometric", "contact"):
        if args.mass_g is not None or args.arm_mm is not None:
            parser.error("--mass-g and --arm-mm require --mode predict or --mode bricksim")
        stack = Stack(column=args.column or 0)
    else:
        if args.column not in (None, 3):
            parser.error("BrickSim requires --column 3")
        stack = Stack(column=3)
        try:
            from .mechanics import Overhang
            overhang = Overhang(args.mass_g or 0., 20. if args.arm_mm is None else args.arm_mm,
                                breakable=args.mode == "bricksim")
        except (ModuleNotFoundError, ValueError) as exc:
            parser.error(str(exc))
    if args.tool == "jaws":
        if args.gap_mm is not None:
            parser.error("--gap-mm requires --tool pad")
        from .jaw_assembly import JawExperiment, JawStrategy
        trial = JawExperiment(stack, overhang=overhang, contact=args.mode == "contact")
        strategy = JawStrategy(grip_n=1. if args.grip_n is None else args.grip_n,
                               press_mm=.2 if args.press_mm is None else args.press_mm,
                               place_mm=args.place_mm, yaw_deg=args.yaw_deg,
                               pick_mm=args.pick_mm or 0, pick_y_mm=args.pick_y_mm or 0,
                               correct=args.correct_grasp)
    else:
        if any(x is not None for x in (args.grip_n, args.press_mm, args.pick_y_mm)) or args.correct_grasp:
            parser.error("Finger settings and grasp correction require --tool jaws")
        from .assembly import Experiment, Strategy
        trial = Experiment(stack, overhang=overhang, contact=args.mode == "contact")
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
    if result.press:
        p = result.press
        print(f"Press {p.force_n:.3f} N   {p.reason}   gap {p.gap_mm:.3f} mm")
        if p.accepted:
            print(f"Observed column {p.joint.column}, row {p.joint.row}, "
                  f"turn {90*p.joint.turn} degrees, {len(p.joint.studs)} studs")
    if args.tool == "jaws":
        print(f"Pad loads {result.pad_n[0]:.4f}, {result.pad_n[1]:.4f} N   Lift {result.lift_mm:.2f} mm")
        if result.grasp:
            print(f"After lift   X {result.grasp.x_mm:+.3f} mm   Y {result.grasp.y_mm:+.3f} mm   "
                  f"Turn {result.grasp.yaw_deg:+.3f} degrees")
        if result.load_n is not None:
            print(f"Support load {result.load_n:.4f} N")
    for name in ("pickup", "placement", "final"):
        error = getattr(result, name, None)
        if error is not None:
            print(f"{name:10}  XY {error.lateral_mm:.3f} mm   "
                  f"Z {error.height_mm:+.3f} mm   rotation {error.angle_deg:.3f} deg")
    if result.stability:
        print(result.stability.summary())
    elif overhang:
        print("BrickSim skipped because the brick did not seat successfully.")


if __name__ == "__main__":
    main()
