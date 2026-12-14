import argparse
import json
import logging
import os
from pathlib import Path

# XWayland keeps swap timing independent of Wayland frame callbacks when obscured.
if os.environ.get("DISPLAY"):
    os.environ.setdefault("PYGLFW_LIBRARY_VARIANT","x11")

from config import BASE, CONFIGS, load, load_shape, shape_catalog
from simulation.experiment_runner import run, write_metrics


def main():
    parser = argparse.ArgumentParser(description="Live MuJoCo SMORES-EP parallel self-assembly")
    choices = sorted(path.stem for path in (CONFIGS/"scenarios").glob("*.yaml"))
    experiment = parser.add_mutually_exclusive_group()
    experiment.add_argument("--scenario",choices=choices,default="original_7_modules")
    experiment.add_argument("--shape", choices=shape_catalog()["shapes"], help="Start the desktop with a specific shape")
    parser.add_argument("--disable",action="append",type=int,default=[],metavar="MODULE",help="Start with a module powered off. Repeat for multiple modules.")
    parser.add_argument("--headless",action="store_true",help="Run deterministic physics without a desktop window")
    parser.add_argument("--sequential",action="store_true",help="Run one docking operation at a time")
    parser.add_argument("--compare",action="store_true",help="Run both schedulers headlessly and plot the results")
    parser.add_argument("--auto-fault",action="store_true",help="Inject the configured fault automatically")
    parser.add_argument("--record",action="store_true",help="Save a screenshot and still-image experiment plots")
    parser.add_argument("--exit-on-complete",action="store_true",help="Close the live window after capturing the final view")
    parser.add_argument("--ros2",action="store_true",help="Enable optional ROS 2 monitoring")
    parser.add_argument("--output",type=Path,default=BASE/"results",help="Directory for metrics and images")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO,format="%(message)s")
    try:
        config = load_shape(args.shape) if args.shape else load(args.scenario)
        ids = {row["id"] for row in config["scenario"]["modules"]}
        if set(args.disable) - ids:
            parser.error("Disabled module IDs must belong to the selected fleet")
        if config["scenario"].get("incomplete"):
            parser.error(config["scenario"]["incomplete"])
        if args.compare:
            from visualization.recorder import comparison, figures
            metrics=[]
            for seq,label in ((False,"parallel"),(True,"sequential")):
                engine=run(config,seq,args.auto_fault,args.disable)
                metrics.append(write_metrics(engine,args.output,label))
                figures(engine,args.output,label)
            comparison(metrics,args.output)
            print(json.dumps(metrics,indent=2))
            return int(not all(item["success"] for item in metrics))
        if args.headless:
            engine=run(config,args.sequential,args.auto_fault,args.disable)
        else:
            from simulation.engine import Engine
            from visualization.viewer import Viewer
            engine=Engine(config,args.sequential,args.auto_fault,args.disable)
            if config["id"] == "original_7_modules":
                model=BASE/"models"/"generated"/"scene.xml"
                model.parent.mkdir(exist_ok=True)
                model.write_text(engine.xml)
            bridge=None
            if args.ros2 or config["communication"]["enabled"]:
                try:
                    from ros2.bridge import Bridge
                    bridge=Bridge(config["communication"],engine.robots)
                except Exception as error:
                    logging.warning("ROS 2 unavailable: %s",error)
            try:
                engine = Viewer(engine,args.output,bridge,args.record or args.exit_on_complete,args.exit_on_complete).run()
            finally:
                if bridge:
                    bridge.close()
        label = engine.config["id"] + ("_sequential" if engine.sequential else "")
        metrics=write_metrics(engine,args.output,label)
        print(json.dumps(metrics,indent=2))
        if args.record:
            from visualization.recorder import figures
            figures(engine,args.output,label)
        return int(engine.stopped)
    except (ValueError,RuntimeError,OSError) as error:
        parser.exit(1,f"{error}\n")


if __name__ == "__main__":
    raise SystemExit(main())
