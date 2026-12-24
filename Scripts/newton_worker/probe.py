"""Capability probe.

`python -m newton_worker --probe` prints one JSON line and exits 0 whenever
the interpreter itself works — availability is expressed in the payload, not
the exit code, so the UE side can distinguish "worker env broken" from
"Newton not usable on this machine". Never raises on missing packages.
"""

from __future__ import annotations

import sys
from pathlib import Path
from typing import Any

from .protocol import HAVE_MSGPACK, PROTOCOL_VERSION


def _package_status(module_name: str) -> dict[str, Any]:
    try:
        module = __import__(module_name)
    except Exception as exc:  # ImportError or any init-time failure
        return {"available": False, "version": None, "error": f"{type(exc).__name__}: {exc}"}
    version = getattr(module, "__version__", None)
    return {"available": True, "version": version, "error": None}


def nvidia_gpu() -> tuple[str, str] | None:
    """Name and driver version of this machine's first NVIDIA GPU, asked of the
    driver and not of Warp, so that the two can be told apart. None without one."""
    import subprocess

    try:
        out = subprocess.run(
            ["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
            capture_output=True, text=True, timeout=20,
        )
    except Exception:
        return None
    line = out.stdout.strip().splitlines()[0] if out.returncode == 0 and out.stdout.strip() else ""
    name, _, driver = line.rpartition(",")
    return (name.strip(), driver.strip()) if name else None


def explain_no_cuda(
    gpu: tuple[str, str] | None,
    warp_version: str,
    toolkit: tuple[int, int] | None,
    driver_cuda: tuple[int, int] | None,
) -> str:
    """Why Warp has no CUDA device, in words that say what to do about it."""
    if gpu is None:
        return "this machine has no NVIDIA GPU (nvidia-smi finds none)"
    name, driver = gpu
    if toolkit is None:
        return f"the installed Warp {warp_version} was built without CUDA, so it cannot use the {name}"
    text = f"Warp {warp_version} is built for CUDA {toolkit[0]}.{toolkit[1]}"
    if driver_cuda is not None and driver_cuda[0] < toolkit[0]:
        return (
            f"{text}, and NVIDIA driver {driver} only goes up to CUDA {driver_cuda[0]}.{driver_cuda[1]}, "
            f"so the {name} is not used. Install the versions in Scripts/requirements.txt, or update the driver"
        )
    return f"{text} and does not see the {name} (NVIDIA driver {driver})"


def _cuda_status() -> dict[str, Any]:
    none = {"available": False, "device_count": 0, "device": None}
    try:
        import warp as wp

        wp.config.quiet = True  # keep the init banner off stdout: --probe must emit exactly one JSON line
        count = wp.get_cuda_device_count()
        if count > 0:
            device = wp.get_device("cuda:0")
            return {"available": True, "device_count": count, "device": device.name}

        def version(getter: str) -> tuple[int, int] | None:
            try:
                return getattr(wp, getter)()
            except Exception:  # not in older Warps, or no driver to ask
                return None

        error = explain_no_cuda(
            nvidia_gpu(), wp.config.version, version("get_cuda_toolkit_version"), version("get_cuda_driver_version")
        )
        return {**none, "error": error}
    except Exception as exc:
        return {**none, "error": f"{type(exc).__name__}: {exc}"}


# Minimal model for the out-of-process canary: importing packages is not
# enough to prove the stack works — warp's native kernel compiler can
# hard-crash the process on the first real model load (observed on Windows:
# access violation in wp_cuda_compile_program), so the canary must run in a
# subprocess and a dead subprocess must read as "unavailable", not a crash.
CANARY_MJCF = """
<mujoco model="canary">
  <option timestep="0.002"/>
  <worldbody>
    <body name="b" pos="0 0 1">
      <joint name="j" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0  0.2 0 0" size="0.02"/>
    </body>
  </worldbody>
  <actuator><position joint="j" kp="10" kv="1"/></actuator>
</mujoco>
"""


def run_canary(solver: str = "mujoco", timeout_seconds: float = 300.0) -> dict[str, Any]:
    """Load + step CANARY_MJCF in a fresh subprocess. Safe against hard crashes."""
    import os
    import subprocess
    import sys

    package_parent = str(Path(__file__).resolve().parent.parent)
    env = dict(os.environ)
    env["PYTHONPATH"] = package_parent + os.pathsep + env.get("PYTHONPATH", "")
    cmd = [sys.executable, "-m", "newton_worker", "canary-inner", "--solver", solver]
    try:
        proc = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout_seconds, env=env
        )
    except subprocess.TimeoutExpired:
        return {"ok": False, "solver": solver, "error": f"canary timed out after {timeout_seconds}s"}
    except Exception as exc:
        return {"ok": False, "solver": solver, "error": f"{type(exc).__name__}: {exc}"}
    if proc.returncode == 0 and "CANARY_OK" in proc.stdout:
        return {"ok": True, "solver": solver, "error": None}
    if "CANARY_DEAD" in proc.stdout:
        return {
            "ok": False,
            "solver": solver,
            "error": "engine loaded but produced a frozen simulation (miscompile signature)",
        }
    tail = (proc.stderr.strip() or proc.stdout.strip()).splitlines()[-4:]
    return {
        "ok": False,
        "solver": solver,
        "error": f"exit code {proc.returncode}: " + " | ".join(tail) if tail else f"exit code {proc.returncode}",
    }


def capabilities() -> dict[str, Any]:
    # Silence warp before anything (newton!) imports and initializes it:
    # --probe's contract is exactly one JSON line on stdout.
    try:
        import warp as _wp

        _wp.config.quiet = True
    except Exception:
        pass

    newton = _package_status("newton")
    warp = _package_status("warp")
    mujoco = _package_status("mujoco")
    mujoco_warp = _package_status("mujoco_warp")
    cuda = _cuda_status() if warp["available"] else {"available": False, "device_count": 0, "device": None}

    solvers: list[str] = []
    if newton["available"] and mujoco["available"]:
        # CPU path (plain MuJoCo under SolverMuJoCo) works without a GPU.
        solvers.append("mujoco_cpu")
        if mujoco_warp["available"] and cuda["available"]:
            solvers.append("mujoco")

    return {
        "protocol": PROTOCOL_VERSION,
        "python": sys.version.split()[0],
        "msgpack": HAVE_MSGPACK,
        "newton": newton,
        "warp": warp,
        "mujoco": mujoco,
        "mujoco_warp": mujoco_warp,
        "cuda": cuda,
        "solvers": solvers,
    }
