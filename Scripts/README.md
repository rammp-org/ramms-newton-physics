# The Newton worker

A Python process that runs [Newton](https://github.com/newton-physics/newton) for the RammsNewtonPhysics plugin. It is
sent a compiled MuJoCo scene once, then controls and mocap poses for every step, and answers with `qpos`, `qvel` and
`act` in the **original MJCF's order**, so that the plugin can write them straight into URLab's `mjData`.

Setting it up is in the [plugin's README](../README.md#setting-it-up).

## Commands

```powershell
# What is installed and which solvers can run: one line of JSON, always exit 0
.venv/Scripts/python -m newton_worker --probe

# Loads and steps a small model in a process of its own. Packages that import are not proof that kernels compile, and
# a model that loads and never moves (a miscompile) counts as a failure.
.venv/Scripts/python -m newton_worker canary --solver mujoco        # or mujoco_cpu

# What the plugin starts; prints "READY <endpoint>" once it listens
.venv/Scripts/python -m newton_worker serve --endpoint tcp://127.0.0.1:5580

# The same controls through plain MuJoCo and through the worker, compared step by step
.venv/Scripts/python -m newton_worker parity --mjcf <model.xml> --solver mujoco --fix-base --out <report.json>
```

Two solvers: `mujoco` is MuJoCo Warp on the GPU, `mujoco_cpu` is MuJoCo itself run by Newton's solver class.

`parity` drives every actuator through a sine sweep that ramps in over 0.5 s. `--fix-base` welds a free base to the
world, for a robot without a floor, and excludes contacts between that base and the links jointed to it: MuJoCo does not
collide a body with its parent unless the parent is fixed, so without the excludes a welded arm rubs on its own base, in
plain MuJoCo. `--no-contact` switches contacts off on both sides. A report also lists what Newton's copy of the model
has different (`model_differences`).

## Tests

```powershell
.venv/Scripts/python -m pytest newton_worker/tests -q
```

Everything that runs the engine goes through a worker process, once per solver. `mujoco` is tested wherever the machine
has an NVIDIA GPU, whether or not Warp can use it: an environment whose Warp is too new for the driver fails, with the
reason. `RAMMS_NEWTON_GPU_TESTS=0` leaves the GPU out on purpose, `=1` demands it.

## Results

Threadripper 9960X, RTX 5090, driver 576.88, the versions in `requirements.txt`, 24 December 2026. Reports are in
`parity_artifacts/`; the figure is the largest difference of any joint at any step, over 4 s.

| Model | `mujoco_cpu` | `mujoco` |
| --- | --- | --- |
| Pendulum | 0.0006 | 0.0006 |
| Gen3 arm with 2F-85 gripper, base fixed | 0.00006 | 0.0001 |
| The same, contacts off | 0.00006 | 0.0001 |

In radians. The pendulum's difference is its integrator: the fixture leaves it at MuJoCo's default, Euler, and Newton
takes `implicitfast`; the report says so. The arm's two rows are the same because its sweep touches nothing.

Contacts are compared by objects at rest. `test_parity.py` drops a block and a tall bottle on a table and requires them
to land within 2 mm of where MuJoCo puts them, upright and still. In RAMMS's grasp scene, seven props end within 0.07 mm
of MuJoCo on the CPU and 0.9 mm on the GPU.

## How it works, and why

- **Newton writes its own model.** `SolverMuJoCo` imports the MJCF, then builds a new MuJoCo model from what it
  imported: names get a prefix, actuators lose theirs, mocap bodies can be added. The worker compiles the original with
  plain MuJoCo as well and maps joints and mocap bodies back to it by name (`_build_interchange_map`). Controls are in
  the original order by construction (`ctrl_direct=True`).
- **What the import reads differently is filled in first**, in `NewtonSim.load`:
  - *Masses.* A body without an `<inertial>` is weighed from its meshes. MuJoCo's default overcounts a concave mesh,
    Newton does not; in the grasp scene that made eight bodies lighter, one by 65 %. MuJoCo's figures are written into
    the XML. (They are the consistent ones, not the right ones: `inertia="exact"` on a mesh makes MuJoCo measure it.)
  - *Contacts.* `enable_multiccd` (Newton's default is one contact point per pair of meshes, and objects crept),
    `rigid_gap` 0 (its default is 10 cm), and `mesh_maxhullvert` -1 (its default trims every hull to 64 points, after
    which a round bottle's base is no longer flat and the bottle tips over).
  - *Shortened `solref` and `solimp`.* MuJoCo writes `solimp="0.98 0.999"` and fills in the rest; Newton takes the rest
    as 0, and MuJoCo Warp then divides by it (`normalize_sol_shorthand`).
- **What still differs is reported** (`fidelity.py`), as `load_model`'s warnings.
- **On the CPU, MuJoCo's mid-phase is off.** Newton rewrites the bodies' inertia frames after compiling, and the
  mid-phase's boxes are in those frames: a cupboard fell through the floor.
- **The GPU step is recorded once and replayed** as a CUDA graph. Launching the kernels one by one from Python takes
  about 10 ms for a model of any size.
- **The first load compiles kernels**, which takes minutes once per model and version. It is done inside `load_model`,
  whose time limit allows for it, and not in the first `step`.
- **Reading the state depends on the solver.** With `use_mujoco_cpu=True` the solver also makes the GPU's arrays, and
  never steps them (`_live_mjw_data`).

The protocol is ZeroMQ REQ/REP with msgpack or JSON: [`protocol.py`](newton_worker/protocol.py).

## Worth reporting upstream

- newton: a partial `solimp` is passed on unpadded; a single-value `solreflimit` becomes `[t, 0]`.
- newton: `SolverMuJoCo` rewrites `body_ipos` and `body_iquat` in a compiled `mjModel` without rebuilding its bounding
  volumes, so the CPU solver misses contacts.
- mujoco-warp: overflowing the constraint buffers is an illegal memory access, not an error.
