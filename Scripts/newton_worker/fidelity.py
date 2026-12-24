"""What Newton's copy of a model gets differently from the original MJCF.

SolverMuJoCo does not step the model it is given. It imports the MJCF into a
Newton model and writes a fresh MuJoCo model from that, and whatever the round
trip drops or changes is dropped or changed silently. This compares the two
compiled models and says, in one line per kind of difference, what the
simulation will do differently. The lines go back as `load_model`'s warnings.

Names, joint order and body order are not assumed equal: joints come in through
the interchange map the worker already builds, bodies are matched by name.
"""

from __future__ import annotations

from typing import Any

import numpy as np

# Relative difference below which two numbers are the same one written twice:
# Newton keeps its model in float32 and MuJoCo keeps its own in float64.
_REL_TOL = 1e-3

_INTEGRATORS = ("Euler", "RK4", "implicit", "implicitfast")
_CONES = ("pyramidal", "elliptic")


def _close(a, b, floor: float = 1e-9) -> np.ndarray:
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
    return np.abs(a - b) <= np.maximum(_REL_TOL * np.maximum(np.abs(a), np.abs(b)), floor)


def _some(names: list[str], limit: int = 3) -> str:
    shown = ", ".join(names[:limit])
    return shown + (f" and {len(names) - limit} more" if len(names) > limit else "")


def _body_map(ref, sol, name_of) -> dict[int, int]:
    """Original body id -> solver body id, for the bodies that match one to one."""
    sol_names = [name_of(sol, i) for i in range(sol.nbody)]
    out = {}
    for bi in range(1, ref.nbody):
        name = name_of(ref, bi)
        if not name:
            continue
        hits = [i for i, s in enumerate(sol_names) if s == name or s.endswith(("_" + name, "/" + name))]
        if len(hits) == 1:
            out[bi] = hits[0]
    return out


def compare_models(ref: Any, sol: Any, joints: dict[int, int]) -> list[str]:
    """One line per kind of difference between the original model and Newton's."""
    import mujoco

    def body_name(m, i):
        return mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i) or ""

    def joint_name(i):
        return mujoco.mj_id2name(ref, mujoco.mjtObj.mjOBJ_JOINT, i) or f"joint {i}"

    def actuator_name(i):
        return mujoco.mj_id2name(ref, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or f"actuator {i}"

    out: list[str] = []

    # ---- options
    changed = []
    if ref.opt.integrator != sol.opt.integrator:
        changed.append(f"integrator {_INTEGRATORS[ref.opt.integrator]} -> {_INTEGRATORS[sol.opt.integrator]}")
    if ref.opt.cone != sol.opt.cone:
        changed.append(f"friction cone {_CONES[ref.opt.cone]} -> {_CONES[sol.opt.cone]}")
    for field in ("impratio", "density", "viscosity"):
        a, b = float(getattr(ref.opt, field)), float(getattr(sol.opt, field))
        if not _close(a, b):
            changed.append(f"{field} {a:g} -> {b:g}")
    if not _close(ref.opt.gravity, sol.opt.gravity, 1e-6).all():
        changed.append(f"gravity {np.round(ref.opt.gravity, 4).tolist()} -> {np.round(sol.opt.gravity, 4).tolist()}")
    if ref.opt.noslip_iterations and not sol.opt.noslip_iterations:
        changed.append(f"noslip pass ({ref.opt.noslip_iterations} iterations) dropped")
    if changed:
        out.append("options: " + "; ".join(changed))

    # ---- bodies
    bodies = _body_map(ref, sol, body_name)
    unmatched = [body_name(ref, i) or f"body {i}" for i in range(1, ref.nbody) if i not in bodies]
    if unmatched:
        out.append(f"{len(unmatched)} bodies not found by name in Newton's model: {_some(unmatched)}")
    off, worst = [], 0.0
    for bi, si in bodies.items():
        # Bodies that never move have no use for a mass, and Newton drops it.
        if ref.body_weldid[bi] == 0 and ref.body_dofnum[bi] == 0:
            continue
        a, b = float(ref.body_mass[bi]), float(sol.body_mass[si])
        inertia = _close(np.sort(ref.body_inertia[bi]), np.sort(sol.body_inertia[si])).all()
        if not _close(a, b) or not inertia:
            off.append(body_name(ref, bi))
            worst = max(worst, abs(b - a) / max(a, 1e-12))
    if off:
        out.append(f"mass or inertia of {len(off)} bodies (mass up to {100 * worst:.1f}% off): {_some(off)}")

    # ---- joints and their degrees of freedom
    ndof = {0: 6, 1: 3, 2: 1, 3: 1}
    fields = {"damping": [], "armature": [], "friction loss": []}
    limits, springs = [], []
    for ri, si in sorted(joints.items()):
        ra, sa, n = int(ref.jnt_dofadr[ri]), int(sol.jnt_dofadr[si]), ndof[int(ref.jnt_type[ri])]
        for label, field in (("damping", "dof_damping"), ("armature", "dof_armature"), ("friction loss", "dof_frictionloss")):
            if not _close(getattr(ref, field)[ra : ra + n], getattr(sol, field)[sa : sa + n]).all():
                fields[label].append(joint_name(ri))
        if bool(ref.jnt_limited[ri]) != bool(sol.jnt_limited[si]) or (
            ref.jnt_limited[ri] and not _close(ref.jnt_range[ri], sol.jnt_range[si], 1e-5).all()
        ):
            limits.append(joint_name(ri))
        if not _close(ref.jnt_stiffness[ri], sol.jnt_stiffness[si]):
            springs.append(joint_name(ri))
    fields["limits"], fields["spring stiffness"] = limits, springs
    for label, names in fields.items():
        if names:
            out.append(f"joint {label} of {len(names)} joints: {_some(names)}")

    # ---- actuators, in the original order by construction
    if ref.nu == sol.nu:
        kinds = {
            "gain or bias": lambda m, i: np.concatenate([m.actuator_gainprm[i], m.actuator_biasprm[i]]),
            "gear": lambda m, i: m.actuator_gear[i],
            "force limit": lambda m, i: np.array([m.actuator_forcelimited[i], *(m.actuator_forcerange[i] if m.actuator_forcelimited[i] else (0, 0))]),
        }
        for label, get in kinds.items():
            names = [actuator_name(i) for i in range(ref.nu) if not _close(get(ref, i), get(sol, i)).all()]
            if names:
                out.append(f"actuator {label} of {len(names)} actuators: {_some(names)}")

    # ---- contact settings, body by body: geom names and order do not survive
    def contact_settings(m, body):
        rows = set()
        for g in range(int(m.body_geomadr[body]), int(m.body_geomadr[body]) + int(m.body_geomnum[body])):
            if m.geom_contype[g] or m.geom_conaffinity[g]:
                rows.add(
                    (
                        int(m.geom_condim[g]),
                        tuple(float(f"{v:.3g}") for v in m.geom_friction[g]),
                        tuple(float(f"{v:.3g}") for v in m.geom_solref[g]),
                        tuple(float(f"{v:.3g}") for v in m.geom_solimp[g]),
                        float(f"{m.geom_margin[g]:.3g}"),
                        float(f"{m.geom_gap[g]:.3g}"),
                    )
                )
        return rows

    labels = ("contact dimensions", "friction", "solref", "solimp", "margin", "gap")
    touched: dict[str, list[str]] = {}
    for bi, si in bodies.items():
        a, b = contact_settings(ref, bi), contact_settings(sol, si)
        if a and not b:
            touched.setdefault("whether they collide at all", []).append(body_name(ref, bi))
            continue
        for k, label in enumerate(labels):
            if {r[k] for r in a} != {r[k] for r in b}:
                touched.setdefault(label, []).append(body_name(ref, bi))
    for label, names in touched.items():
        out.append(f"contact settings, {label}, of {len(names)} bodies: {_some(names)}")

    # The flat faces of the hulls contacts are made with: fewer, and a mesh rests
    # on points it does not have.
    def hull_faces(m, body):
        geoms = range(int(m.body_geomadr[body]), int(m.body_geomadr[body]) + int(m.body_geomnum[body]))
        return sum(
            int(m.mesh_polynum[m.geom_dataid[g]])
            for g in geoms
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH and (m.geom_contype[g] or m.geom_conaffinity[g])
        )

    trimmed = [
        body_name(ref, bi) for bi, si in bodies.items() if hull_faces(sol, si) < 0.9 * hull_faces(ref, bi)
    ]
    if trimmed:
        out.append(f"collision meshes simplified on {len(trimmed)} bodies: {_some(trimmed)}")

    for label, field in (("equality constraints", "neq"), ("tendons", "ntendon")):
        a, b = int(getattr(ref, field)), int(getattr(sol, field))
        if a != b:
            out.append(f"{label}: {a} -> {b}")
    return out
