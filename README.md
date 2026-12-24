# ramms-newton-physics

A RAMMS plugin that lets the **[Newton](https://github.com/newton-physics/newton) physics engine** (Python on NVIDIA
Warp; not Newton Dynamics) step a scene in place of MuJoCo, behind
[UnrealRoboticsLab](https://github.com/rammp-org/UnrealRoboticsLab)'s (URLab's) MuJoCo data model. Newton has no C++
SDK, so it runs in a Python process of its own; the plugin starts it, talks to it, and writes its results back.

**What it is for.** An experiment, and the way in for what MuJoCo lacks: soft bodies such as seat cushions and cloth.
It is not a faster engine for one robot. One RAMMP Gen1 runs at 7,300 physics steps a second on one processor core in
MuJoCo and at about 430 here on an RTX 5090. The GPU pays off with thousands of robots at once, and RAMMS's training
work uses MuJoCo Warp directly for that, without Newton in between.

**What it will not do.** Newton is sent controls and mocap poses, nothing else. RAMMS's brakes, emergency stop, torque
limits and stiffened drives work by changing the MuJoCo model while it runs, so Newton would never see them. The plugin
checks for such a change before every step and leaves, or returns, the simulation to MuJoCo on the first one, in that
same step. Every RAMMS robot base has brakes, so **robot bases stay on MuJoCo**; loose objects and a plain URLab arm run
on Newton.

## How it works

```
UE game thread                URLab physics thread                Python worker (its own process)
--------------                --------------------                ------------------------------
URammsNewtonSolverComponent   per step:                           newton_worker:
  serializes the compiled       pre-step callbacks, controls        hello / load_model / step /
  scene, starts the worker,     anything changed that Newton        reset / set_state / shutdown
  installs a step handler         is not told of? -> MuJoCo
                                send ctrl + mocap  ------------>    SolverMuJoCo: MuJoCo Warp on
                                write back qpos/qvel/act <------      the GPU, or MuJoCo on the CPU
                                mj_forward: sensors, publishers
                                and rendering work as always
```

- **Optional at run time.** The plugin builds and loads everywhere. Without a working Python environment, or after any
  failure of the worker, URLab steps MuJoCo as usual and the component's status says why.
- **Always a separate process.** Warp compiles kernels natively, and a crash there must not take the editor with it.
- **The original model's layout on the wire.** Newton does not step the model it is given but one it writes from it,
  with other names and possibly another order. The worker compiles the original as well and maps everything back to it.
- **Differences are reported.** The worker compares Newton's copy of the model with the original (`fidelity.py`:
  masses, joints, actuators, contact settings, options) and lists what differs, in the log and in the editor's
  *Validate* action. For RAMMS's grasp and curb scenes the list is empty.

## When Newton is stepping, and when it is not

`URammsNewtonSolverComponent::GetStatusText()` (also in the log under `LogRammsNewton`, and `newton_status` in
`ramms_toolset`) says which it is:

| What happens | What the component does |
| --- | --- |
| The model is changed while running: a brake closes, a stop, a torque limit, a grasp's weld switches, gravity | Returns the simulation to MuJoCo for good and names the change. `ActivateNewtonSolver()` tries again. |
| A force is applied to a body or joint (mouse drag, `ApplyForce`) | MuJoCo takes those steps; Newton resumes from there when the force ends. |
| MuJoCo's noslip pass is raised (RAMMS does it for what is parked or held) | Mentioned once in the log. Newton has no such pass, so it may creep. |
| The simulation is reset, a snapshot restored, a pose written | The worker is given the new state, MuJoCo stepping meanwhile. |
| The model is recompiled | The worker is given the new model. |
| The worker fails, times out or returns a diverged state | MuJoCo takes over, with the reason. |

It needs URLab's Live step mode: a client that steps the simulation itself (Direct mode), and URLab's replay, use the
same hook.

## Setting it up

You need the RAMMS project building (URLab's dependencies include the ZeroMQ this plugin links) and Python 3.11 or
newer. From `Plugins/RammsNewtonPhysics/Scripts`:

```powershell
python -m venv .venv
.venv/Scripts/python -m pip install -r requirements.txt      # Linux, macOS: .venv/bin/python
```

Use `requirements.txt`, not the latest releases: Newton accepts any newer Warp, and Warp 1.18 and later find no GPU
under an NVIDIA driver older than R580. Then check it:

```powershell
.venv/Scripts/python -m newton_worker --probe                        # what is installed, and why a GPU is not used
.venv/Scripts/python -m newton_worker canary --solver mujoco         # loads and steps a model on the GPU
.venv/Scripts/python -m pytest newton_worker/tests -q
```

The first run compiles kernels and can take minutes. The tests run on both solvers wherever there is an NVIDIA GPU, and
**fail** if Warp cannot use it.

In the editor, **Tools > RAMMS Newton** has *Probe Newton Availability*, *Validate Scene Under Newton* (in a running
session: what Newton would change in this scene) and *Export Compiled Scene* (the MJCF and its meshes). Settings are
under **Project Settings > Plugins > RAMMS Newton Physics**. To use it, put a `RammsNewtonSolverComponent` on an actor
in a level with an `AMjManager` and play; `Map_NewtonTest_URL` in RAMMS is the smallest such level.

## How close it is

Largest difference from plain MuJoCo ([`Scripts/README.md`](Scripts/README.md) has how it is measured):

| | On the CPU | On the GPU |
| --- | --- | --- |
| Gen3 arm with gripper, every joint swept for 4 s | 0.00006 rad | 0.0001 rad |
| The grasp scene's loose objects, 4 s after being dropped | 0.07 mm | 0.9 mm |
| The same objects' creep once at rest | under 0.01 mm/s | up to 0.25 mm/s |
| RAMMP Gen1 driven for 2 s (outside RAMMS, so without its brakes) | 1.2 cm | 1.7 cm |

MuJoCo's own result for that drive moves by 1.3 cm when only the rounding changes.

Getting there took four corrections to what Newton does by default, all in `sim.py`: several contact points per pair of
meshes instead of one, no 10 cm contact gap, whole convex hulls instead of 64 points, and MuJoCo's masses written into
the scene (the two weigh concave meshes differently).

## Layout

| Path | What |
| --- | --- |
| `Source/RammsNewtonPhysics/` | `URammsNewtonSolverComponent` (the step handler and its lifecycle), `FRammsNewtonModelGuard` (has the model been changed?), `FRammsNewtonWorkerClient` (the process and its protocol), `URammsNewtonPhysicsSubsystem` (availability), settings |
| `Source/RammsNewtonPhysicsEditor/` | The Tools menu |
| `Scripts/newton_worker/` | The Python worker and its tests |
| `Scripts/requirements.txt` | The versions it is tested with |
| `ThirdParty/newton` | Newton's source at v1.5.0rc2, for reading; the worker uses the package of the same version |

Unreal's automation test `Ramms.Newton.ModelGuard` covers the check for changes.

## Known limits

- **Speed.** With one robot, the GPU mostly waits: about 330 steps a second in the editor for RAMMP Gen1, where real
  time needs 500.
- **Blackwell GPUs (RTX 50 series)** need mujoco-warp 3.11 or newer; 3.10 crashes on mesh contacts.
- **mujoco-warp's contact buffers** are sized once. Overflowing them is an illegal memory access and not an error, so
  the worker sizes them for the worst case (`nconmax`, `njmax` in `solver_options`).
- **Newton 1.9** (December 2026) needs Warp 1.19 or newer, and so driver R580. The worker's CPU tests pass on it.

To look at a scene that behaves differently in Newton, set `RAMMS_NEWTON_DUMP_DIR=<dir>` in the editor's environment, or
`Ramms.Newton.DumpShippedScene 1`: what the worker is sent is saved as files that the `parity` command can load.
