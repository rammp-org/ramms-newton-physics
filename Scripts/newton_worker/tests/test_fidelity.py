"""What Newton's importer reads differently: filled in beforehand, or reported.
Plain MuJoCo only; nothing here compiles a warp kernel."""

import pytest

mujoco = pytest.importorskip("mujoco")

from newton_worker.fidelity import compare_models  # noqa: E402
from newton_worker.sim import author_inertials  # noqa: E402

SCENE = """
<mujoco>
  <compiler inertiafromgeom="{from_geom}"/>
  <option integrator="{integrator}" noslip_iterations="{noslip}"/>
  <worldbody>
    <geom type="plane" size="1 1 1"/>
    <body name="crate" pos="0 0 1">
      <freejoint name="crate_free"/>
      <geom type="box" size="0.1 0.1 0.1" contype="0" conaffinity="0"/>
      <geom type="box" size="0.1 0.1 0.1" friction="{friction} 0.005 0.0001"/>
      <body name="lid" pos="0 0 0.1">
        <joint name="lid_hinge" type="hinge" damping="{damping}" range="0 90" limited="true"/>
        <inertial pos="0.01 0 0" mass="0.5" fullinertia="0.02 0.02 0.03 0.001 0 0"/>
        <geom type="box" size="0.1 0.1 0.01"/>
      </body>
    </body>
  </worldbody>
  <actuator><position name="lid_motor" joint="lid_hinge" kp="{kp}" forcerange="-{force} {force}"/></actuator>
</mujoco>
"""
AS_IS = dict(from_geom="auto", integrator="implicitfast", noslip=0, friction=1, damping=0.1, kp=10, force=5)


def model(**changes):
    return mujoco.MjModel.from_xml_string(SCENE.format(**{**AS_IS, **changes}))


@pytest.mark.parametrize("from_geom", ["auto", "true"])
def test_author_inertials_keeps_the_model(from_geom):
    xml = SCENE.format(**{**AS_IS, "from_geom": from_geom})
    ref = mujoco.MjModel.from_xml_string(xml)
    out = author_inertials(xml, ref)
    assert out.count("<inertial") == 2 and "inertiafromgeom" not in out
    # The authored numbers win over whatever the geoms add up to.
    lighter = out.replace('contype="0" conaffinity="0"', 'contype="0" conaffinity="0" mass="0"')
    again = mujoco.MjModel.from_xml_string(lighter)
    assert again.body_mass == pytest.approx(ref.body_mass)
    assert again.body_inertia == pytest.approx(ref.body_inertia)
    assert again.body_ipos == pytest.approx(ref.body_ipos)


def test_author_inertials_leaves_a_scene_it_cannot_pair():
    xml = SCENE.format(**AS_IS)
    other = mujoco.MjModel.from_xml_string("<mujoco><worldbody><body name='x'/></worldbody></mujoco>")
    assert author_inertials(xml, other) == xml


def test_the_same_model_has_no_differences():
    assert compare_models(model(), model(), {0: 0, 1: 1}) == []


@pytest.mark.parametrize(
    "changes, expected",
    [
        ({"integrator": "Euler"}, "options: integrator implicitfast -> Euler"),
        ({"friction": 0.5}, "contact settings, friction, of 1 bodies: crate"),
        ({"damping": 0.3}, "joint damping of 1 joints: lid_hinge"),
        ({"kp": 20}, "actuator gain or bias of 1 actuators: lid_motor"),
        ({"force": 2}, "actuator force limit of 1 actuators: lid_motor"),
    ],
)
def test_each_difference_is_named(changes, expected):
    assert compare_models(model(), model(**changes), {0: 0, 1: 1}) == [expected]


def test_a_dropped_noslip_pass_is_named():
    lines = compare_models(model(noslip=4), model(), {0: 0, 1: 1})
    assert lines == ["options: noslip pass (4 iterations) dropped"]


def test_lost_mass_is_named():
    xml = SCENE.format(**AS_IS)
    light = mujoco.MjModel.from_xml_string(xml.replace('contype="0" conaffinity="0"', 'contype="0" conaffinity="0" mass="0"'))
    (line,) = compare_models(model(), light, {0: 0, 1: 1})
    assert line == "mass or inertia of 1 bodies (mass up to 50.0% off): crate"
