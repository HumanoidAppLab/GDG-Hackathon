"""Validate imported USD limits through the standalone public joint names."""
from __future__ import annotations

import math
from pathlib import Path

import pytest
from pxr import Usd, UsdGeom, UsdPhysics

from mh3_genesis.config import DEFAULT_CAMERA_MOUNTS
from mh3_genesis.simulator import _public_joint_name, _public_link_name


def test_public_head_and_arm_bounds_use_radians_after_usd_conversion() -> None:
    """Check that simplified names expose the current effective head and arm bounds.
    :return: None after validating the authored USD limits in SI units.
    :rtype: None
    """
    stage = Usd.Stage.Open(str(Path(__file__).parents[1] / "assets/MH3.usd"))
    expected = {
        "head_yaw": (-1.39626, 3.14159265), "head_pitch": (-0.698132, 1.0472),
        "left_3": (-1.5708, 1.5708), "left_5": (-1.5708, 1.5708),
        "right_3": (-1.5708, 1.5708), "right_5": (-1.5708, 1.5708),
        "left_6": (-0.3, 0.3), "left_7": (-0.3, 0.3),
        "right_6": (-0.3, 0.3), "right_7": (-0.3, 0.3),
    }
    found = {}
    for prim in stage.Traverse():
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        name = _public_joint_name(prim.GetName())
        if name in expected:
            joint = UsdPhysics.RevoluteJoint(prim)
            found[name] = tuple(math.radians(value) for value in (
                joint.GetLowerLimitAttr().Get(), joint.GetUpperLimitAttr().Get()))
    assert found.keys() == expected.keys()
    for name, bounds in expected.items():
        assert found[name] == pytest.approx(bounds, abs=2e-6)


@pytest.mark.parametrize(
    ("rig", "parent_name", "assembly"),
    (
        ("base", "base_link", "mobile_base_link/base_zedx_camera_link/ZED_X/base_link/ZED_X"),
        ("head", "head_camera_base_frame", "head_zedxm_camera_link/ZED_XM/base_link/ZED_XM"),
    ),
)
def test_default_stereo_mounts_match_usd(rig: str, parent_name: str, assembly: str) -> None:
    """Verify that the renderer uses the bundled USD's camera transforms.
    :param rig: Configured stereo rig prefix.
    :type rig: str
    :param parent_name: Authored parent link name.
    :type parent_name: str
    :param assembly: Relative USD path to the stereo assembly.
    :type assembly: str
    :return: None after checking both eye transforms.
    :rtype: None
    """
    stage = Usd.Stage.Open(str(Path(__file__).parents[1] / "assets/MH3.usd"))
    cache = UsdGeom.XformCache()
    parent = stage.GetPrimAtPath(f"/MH3/{parent_name}")
    body_inverse = cache.GetLocalToWorldTransform(parent).GetInverse()
    for eye in ("left", "right"):
        camera = stage.GetPrimAtPath(f"/MH3/{parent_name}/{assembly}/Camera{eye.title()}")
        pose = (cache.GetLocalToWorldTransform(camera) * body_inverse).GetTranspose()
        link, reference = DEFAULT_CAMERA_MOUNTS[f"{rig}_{eye}"]
        assert link == _public_link_name(parent_name)
        for row, expected in enumerate(reference):
            assert list(pose[row]) == pytest.approx(expected, abs=1e-8)

def test_axle_reference_and_consumer_names() -> None:
    """Verify the physical axle, fixed chassis and standalone hand aliases.
    :return: None after checking the local displacement and public link identities.
    :rtype: None
    """
    stage = Usd.Stage.Open(str(Path(__file__).parents[1] / "assets/MH3.usd"))
    lift, = [UsdPhysics.PrismaticJoint(prim) for prim in stage.Traverse()
             if prim.IsA(UsdPhysics.PrismaticJoint) and _public_joint_name(prim.GetName()) == "slider"]
    assert (lift.GetLowerLimitAttr().Get(), lift.GetUpperLimitAttr().Get()) == pytest.approx((0., .20))
    axle = stage.GetPrimAtPath("/MH3/base_link")
    assert axle.IsA(UsdGeom.Xform) and axle.HasAPI(UsdPhysics.RigidBodyAPI)
    chassis = stage.GetPrimAtPath("/MH3/base_link/mobile_base_link")
    assert not chassis.HasAPI(UsdPhysics.RigidBodyAPI)
    assert tuple(UsdGeom.Xformable(chassis).GetLocalTransformation().ExtractTranslation()) == pytest.approx((-.2, 0., 0.))
    for name in ("L_gripper_base_link", "R_gripper_base_link", "L_miidle_1", "R_liitle_1"):
        assert stage.GetPrimAtPath("/MH3/" + name).HasAPI(UsdPhysics.RigidBodyAPI)
    assert _public_link_name("L_miidle_1") == _public_link_name("L_middle_1")
    assert _public_link_name("R_liitle_1") == _public_link_name("R_little_1")
