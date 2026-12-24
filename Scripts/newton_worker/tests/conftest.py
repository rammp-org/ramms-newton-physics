"""Which solvers the engine tests run on.

Always on `mujoco_cpu`. On `mujoco` (MuJoCo Warp) as well wherever there is an
NVIDIA GPU, whether or not Warp can use it: an environment whose Warp is too new
for the driver has to fail here, with the probe's explanation, and not pass with
its GPU half skipped. The driver is asked for the GPU, not Warp, for that reason.

`RAMMS_NEWTON_GPU_TESTS=0` leaves the GPU out on purpose; `=1` demands it.
"""

from __future__ import annotations

import os

import pytest

from newton_worker.probe import nvidia_gpu


@pytest.fixture(scope="session", params=["mujoco_cpu", "mujoco"])
def solver(request) -> str:
    pytest.importorskip("newton")
    wanted = os.environ.get("RAMMS_NEWTON_GPU_TESTS", "")
    if request.param == "mujoco":
        if wanted == "0":
            pytest.skip("GPU tests left out (RAMMS_NEWTON_GPU_TESTS=0)")
        if wanted != "1" and nvidia_gpu() is None:
            pytest.skip("no NVIDIA GPU in this machine")
    return request.param
