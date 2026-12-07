"""Shared test harness: spin up a fake autopilot, put it in a known state,
run one of the scripts against it, and report the exit code."""
import os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

PY = sys.executable


def _env(port=None):
    e = dict(os.environ, PYTHONPATH=ROOT)
    if port is not None:
        e["FC_CONN"] = f"udpin:127.0.0.1:{port}"
    return e


def start_mock(port):
    p = subprocess.Popen([PY, "-u", os.path.join(HERE, "mock_autopilot.py"), str(port)],
                         env=_env(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.0)
    return p


def start_gcs_noise(port):
    p = subprocess.Popen([PY, "-u", os.path.join(HERE, "gcs_noise.py"), str(port)],
                         env=_env(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(0.5)
    return p


def stop(*procs):
    for p in procs:
        if p is None:
            continue
        p.terminate()
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            p.kill()


def make_flying(port):
    """Put the mock into GUIDED and arm it, then release the socket."""
    from fclink import connect
    link = connect(f"udpin:127.0.0.1:{port}", verbose=False)
    ok = link.set_mode("GUIDED") and link.arm()
    link.m.close()
    time.sleep(0.3)
    return ok


def run(script, port, args=(), stub=None, timeout=60, env_extra=None):
    """Run one of the top-level scripts.

    `stub` is python source injected before the script, used to simulate a
    misbehaving vehicle. `env_extra` sets environment variables for the run,
    used for the simulated-lidar fault-injection hooks.
    """
    target = os.path.join(ROOT, script)
    if stub is None:
        cmd = [PY, "-u", target, *args]
    else:
        src = (f"import sys\nsys.argv = ['{script}'] + {list(args)!r}\n"
               f"{stub}\n"
               f"exec(open({target!r}).read())\n")
        cmd = [PY, "-u", "-c", src]
    env = _env(port)
    if env_extra:
        env.update(env_extra)
    try:
        r = subprocess.run(cmd, env=env, timeout=timeout,
                           capture_output=True, text=True)
        return r.returncode, r.stdout + r.stderr
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or b"")
        if isinstance(out, bytes):
            out = out.decode(errors="replace")
        return None, out          # None = still running when time ran out


def report(name, passed, detail=""):
    print(f"[{'PASS' if passed else 'FAIL'}] {name}")
    if detail:
        for line in detail.strip().splitlines():
            print(f"        {line}")
    return 0 if passed else 1
