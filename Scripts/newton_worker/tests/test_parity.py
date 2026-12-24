"""Regression gate for the qpos-trace parity harness (parity.py).

Runs small fixtures through the full harness, an in-process plain-MuJoCo
reference against a worker subprocess over ZMQ, and requires the traces to
agree tightly. Guards the whole readback/interchange path: a solver-flavor
readback bug, a joint-map regression, or a ctrl-ordering slip all show up here
as gross divergence, not a subtle number.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("zmq")

from newton_worker import parity  # noqa: E402

FIXTURES = Path(__file__).parent / "fixtures"


def test_pendulum_qpos_parity(solver):
    report = parity.run_parity(FIXTURES / "pendulum.xml", solver, steps=500, tolerance=0.01)
    assert report["passed"], report["metrics"]
    assert report["metrics"]["nq"] == 1


def test_objects_land_and_stay_put(solver, tmp_path):
    """A block and a tall bottle dropped 4 cm onto a table, all of them meshes.
    With one contact point per pair, Newton's default, they do not stay put; and
    the bottle's concave visual mesh weighs something else to each importer."""
    traces = tmp_path / "traces.npz"
    report = parity.run_parity(FIXTURES / "resting.xml", solver, steps=1000, tolerance=0.002, save_traces=traces)
    assert report["passed"], report["metrics"]
    assert report["model_differences"] == []

    worker = np.load(traces)["worker"]
    for first, name in ((0, "block"), (7, "bottle")):
        end, halfway = worker[-1, first : first + 7], worker[500, first : first + 7]
        drift = np.linalg.norm(end[:2] - halfway[:2]) / 1.0  # over the last second
        assert drift < 2e-4, f"{name} slides at {1000 * drift:.2f} mm/s"
        up = 1.0 - 2.0 * (end[4] ** 2 + end[5] ** 2)  # the body's z axis against the world's
        assert up > 0.9998, f"{name} leans by {np.degrees(np.arccos(up)):.1f} degrees"


def test_strip_free_joints_removes_only_free_joints():
    xml = """
    <mujoco><worldbody>
      <body name="a"><freejoint/><geom type="sphere" size="0.1"/></body>
      <body name="b"><joint type="free"/><geom type="sphere" size="0.1"/></body>
      <body name="c"><joint name="h" type="hinge"/><geom type="sphere" size="0.1"/></body>
    </worldbody></mujoco>
    """
    out, removed = parity.strip_free_joints(xml)
    assert removed == 2
    assert "freejoint" not in out and 'type="free"' not in out
    assert 'name="h"' in out


def test_welding_a_base_adds_no_contacts():
    """MuJoCo collides a body with its parent once the parent is fixed to the
    world, so a welded robot would rub on its own base."""
    mujoco = pytest.importorskip("mujoco")
    xml = """
    <mujoco><worldbody>
      <body name="base" pos="0 0 1"><freejoint/><geom type="sphere" size="0.1"/>
        <body><geom type="sphere" size="0.02"/></body>
        <body name="mount"><geom type="box" size="0.05 0.05 0.05"/>
          <body name="arm"><joint type="hinge"/><geom type="sphere" size="0.1"/>
            <body name="tool"><geom type="sphere" size="0.05"/></body>
            <body name="far" pos="1 0 0"><joint type="hinge"/><geom type="sphere" size="0.1"/></body>
          </body>
        </body>
      </body>
    </worldbody><contact><exclude body1="mount" body2="arm"/></contact></mujoco>
    """

    def contacts(text):
        model = mujoco.MjModel.from_xml_string(text)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return data.ncon

    assert contacts(xml) == 0
    out, removed = parity.strip_free_joints(xml)
    assert removed == 1
    assert contacts(out) == 0
    assert out.count('body1="mount" body2="arm"') == 1, "an exclude the model already had is not repeated"
    assert 'body2="far"' not in out, "only the links jointed to the base were ever filtered"


def test_disable_contacts_adds_flag():
    out = parity.disable_contacts("<mujoco><worldbody/></mujoco>")
    assert 'contact="disable"' in out
