"""Render independent STARBench recordings in isolated headless Unity processes."""

import argparse
import concurrent.futures
import contextlib
import fcntl
import hashlib
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import traceback

RECORDER = "1555717955aea1a38278a2dbe53878e66ffcd02793863b9f3a56c0397771562a"
SCRIPT = Path(__file__).resolve().with_name("record.py")


def message(*args):
    print(time.strftime("%Y-%m-%d %H:%M:%S") + " " + " ".join(map(str, args)), flush=True)


@contextlib.contextmanager
def simulator(runtime, image, unity, output, port, threads):
    home = runtime / "home" / str(port)
    shaders = runtime / "cache" / "mesa"
    home.mkdir(parents=True, exist_ok=True)
    shaders.mkdir(parents=True, exist_ok=True)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", port))
    cmd = [
        "apptainer",
        "exec",
        "--cleanenv",
        "--no-home",
        "--bind",
        f"{unity}:/unity_vol:ro",
        "--bind",
        f"{output}:/Output",
        "--bind",
        f"{home}:/sbhome",
        "--bind",
        f"{shaders}:/mesa_cache",
        str(image),
        "env",
        "HOME=/sbhome",
        "MESA_SHADER_CACHE_DIR=/mesa_cache",
        f"LP_NUM_THREADS={threads}",
        "xvfb-run",
        "-a",
        "-s",
        "-screen 0 640x480x24",
        "/unity_vol/linux_exec.v2.3.0.x86_64",
        "-batchmode",
        f"-http-port={port}",
        "-job-worker-count",
        str(threads),
        "-screen-fullscreen",
        "0",
        "-screen-quality",
        "4",
        "-logfile",
        "/Output/unity.log",
    ]
    with (output / "process.log").open("w") as log:
        sim = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 240
            while time.monotonic() < deadline:
                if sim.poll() is not None:
                    raise RuntimeError("Simulator exited before accepting requests")
                path = output / "unity.log"
                if path.exists() and "Waiting for request" in path.read_text(errors="replace"):
                    break
                time.sleep(1)
            else:
                raise TimeoutError("Simulator failed to start")
            yield
        finally:
            if sim.poll() is None:
                os.killpg(sim.pid, signal.SIGTERM)
                try:
                    sim.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()


def worker(args, index, source):
    # Unity's HTTP sockets can remain in TIME_WAIT after shutdown. Allocate
    # a distinct port per attempt, even when a worker takes another route.
    port = args.port + index
    if (args.output / "pause").exists():
        return
    final = args.output / "recordings" / source.name
    with (args.output / "locks" / source.name).open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if (final / "0" / "poses.json").is_file():
            return
        start = time.monotonic()
        out = Path(tempfile.mkdtemp(dir=args.output / "attempts", prefix=source.name + "."))
        message("START", source.name, port, out.name)
        try:
            with simulator(args.runtime, args.image, args.unity, out, port, args.threads):
                with (out / "record.log").open("w") as log:
                    subprocess.run(
                        [
                            sys.executable,
                            "-u",
                            str(SCRIPT),
                            str(source),
                            "--port",
                            str(port),
                            "--output",
                            str(out),
                            "--batch-size",
                            str(args.batch_size),
                        ],
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        check=True,
                        timeout=3600,
                    )
            (out / source.name).rename(final)
            message("DONE", source.name, round(time.monotonic() - start, 1))
        except Exception:
            (out / "error.log").write_text(traceback.format_exc())
            message("ERROR", source.name, out.name)
            return source.name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "output", "runtime", "image", "unity"):
        parser.add_argument("--" + name, type=lambda x: Path(x).resolve(), required=True)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--port", type=int, default=28820)
    parser.add_argument("--batch-size", type=int, default=10)
    parser.add_argument("bags", nargs="*")
    args = parser.parse_args()
    managed = args.unity / "linux_exec.v2.3.0_Data" / "Managed" / "Assembly-CSharp.dll"
    if hashlib.sha256(managed.read_bytes()).hexdigest() != RECORDER:
        parser.error("Use the root-pose recorder build")
    for folder in ("recordings", "attempts", "locks"):
        (args.output / folder).mkdir(exist_ok=True, parents=True)
    bags = sorted(args.source.glob("scene*_*"))
    if args.bags:
        chosen = {p.name: p for p in bags}
        bags = [chosen[name] for name in args.bags]
    todo = [b for b in bags if not (args.output / "recordings" / b.name / "0" / "poses.json").is_file()]
    if args.port < 1024 or args.port + len(todo) > 65536 or args.jobs < 1 or args.batch_size < 0:
        parser.error("Invalid port range, job count or batch size")
    message("ROUTES", len(bags), "PENDING", len(todo))
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        futures = [pool.submit(worker, args, i, bag) for i, bag in enumerate(todo)]
        errors = [f.result() for f in futures if f.result() is not None]
    pending = [
        b.name for b in bags if not (args.output / "recordings" / b.name / "0" / "poses.json").is_file()
    ]
    message("ERRORS", errors, "REMAINING", len(pending))
    sys.exit(bool(pending))


if __name__ == "__main__":
    main()
