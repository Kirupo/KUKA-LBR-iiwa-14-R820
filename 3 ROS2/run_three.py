"""Run the three report controllers in sequence under WSL / ROS 2 Humble."""
from pathlib import Path
import argparse
import os
import signal
import subprocess
import sys


def timeout(signum, frame):
    raise TimeoutError("No completed lap within five minutes.")


def run_lap(law, rviz):
    launch_file = Path(__file__).resolve().parent / "kuka_iiwa14_description/launch/torque_loop.launch.py"
    command = ["ros2", "launch", str(launch_file), "weld_tip:=true", "initial_position:=[0.0,0.0,0.0,0.0,0.0,0.0,0.0]",
               f"law:={law}", f"rviz:={rviz}"]
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, start_new_session=True) as launch:
        try:
            signal.alarm(300)
            for line in launch.stdout:
                print(line, end="", flush=True)
                if f"lap 1 [{law}]" in line and "tracking:" in line:
                    return line.split("tracking:", 1)[1].strip()
                if "process has died" in line:
                    raise RuntimeError(f"{law} failed. See the ROS output above.")
            raise RuntimeError(f"{law} stopped before completing the star.")
        finally:
            signal.alarm(0)
            # Let ROS launch shut down its own nodes before starting the next law.
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.communicate(timeout=30)
                except subprocess.TimeoutExpired:
                    # Only this demo's isolated process group. Drain the pipes
                    # before allowing a new publisher onto the same topics.
                    print("ROS cleanup stalled, stopping this demo group.", flush=True)
                    try:
                        os.killpg(launch.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    launch.communicate(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="run without RViz")
    args = parser.parse_args()
    if not args.headless:
        os.execv(sys.executable, [sys.executable, '-B', str(Path(__file__).with_name('KUKA_RViz.py'))])
    os.environ.update(PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1')
    signal.signal(signal.SIGALRM, timeout)
    results = {}
    for i, (name, law) in enumerate([("IJC", "ijc"), ("PDG", "pd_g"), ("CTC", "id_pd")], 1):
        print(f"\n[{i}/3] {name} ({law})", flush=True)
        results[name] = run_lap(law, "false" if args.headless else "true")
    print("\nStar tracking errors (first lap)")
    for name, result in results.items():
        print(f"{name}  {result}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
    except (RuntimeError, OSError) as error:
        sys.exit(str(error))
