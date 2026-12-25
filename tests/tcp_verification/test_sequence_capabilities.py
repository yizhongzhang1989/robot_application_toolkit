"""Reject ambiguous execution contracts; retain observed values without substitution."""

from copy import deepcopy

import pytest
from robot_application_toolkit.sequence_capabilities import (
    describe_profile,
    observed_rates,
    sequence_endpoint,
    validate_profile,
)
from test_ros_sequence import scene


def test_pilz_contract_accepts_separate_endpoints_without_model_or_servo_assumptions():
    profile = scene()[-1]
    profile.update(
        planning_service="/planning/plan_sequence_path", sequence_action="/execution/sequence"
    )
    actual = validate_profile(profile, 7)
    assert "MoveIt 2 / Pilz" in describe_profile(actual)["implementation"]
    assert "FollowJointTrajectory" in describe_profile(actual)["implementation"]
    assert sequence_endpoint("/robot", actual["planning_service"]) == "/planning/plan_sequence_path"
    assert sequence_endpoint("/robot/", "sequence") == "/robot/sequence"
    actual["execution"]["planner"] = "driver_joint_spline"
    assert "Pilz" not in describe_profile(actual)["implementation"]
    assert profile["execution"]["planner"] == "moveit2_pilz"


@pytest.mark.parametrize(
    "key,value,reason",
    [
        ("execution", None, "规划、执行"),
        ("planned_trajectory_timing", "untimed_geometry", "不匹配"),
        ("producer_heartbeat", False, "心跳"),
        ("collision_checked", "true", "碰撞"),
        ("max_items", True, "段数"),
        ("velocity_scale", [True, 1.0], "倍率"),
        ("start_tolerances", [0.001] * 4, "关节"),
        ("planning_service", "../motion", "接口名称"),
    ],
)
def test_missing_or_contradictory_declarations_are_rejected(key, value, reason):
    profile = scene()[-1]
    profile[key] = value
    with pytest.raises(ValueError, match=reason):
        validate_profile(profile, 7)


def test_feedback_preserves_multiple_values_and_cannot_fall_back_to_requests():
    profile = scene()[-1]
    profile["observation"]["rates"] = [dict(key="rate", label="驱动倍率", unit="%")]
    record = dict(
        speed=100,
        acceleration=100,
        observed_rates=dict(
            source="test_actual_feedback", samples=12, values={"rate": [50, 100, 50]}
        ),
    )
    original = deepcopy(record)
    result = observed_rates(profile, record)
    assert result == [
        dict(
            key="rate",
            label="驱动倍率",
            unit="%",
            values=[50, 100],
            source="test_actual_feedback",
            samples=12,
        )
    ]
    assert record == original
    record["observed_rates"]["source"] = "commanded"
    assert observed_rates(profile, record) == []
    record["observed_rates"] = None
    assert observed_rates(profile, record) == []


@pytest.mark.parametrize(
    "samples,values", [(0, [100]), (True, [100]), (2, [float("nan")]), (2, []), (2, [True])]
)
def test_invalid_feedback_is_not_displayed(samples, values):
    profile = scene()[-1]
    profile["observation"]["rates"] = [dict(key="rate", label="倍率", unit="%")]
    assert (
        observed_rates(
            profile,
            dict(
                observed_rates=dict(
                    source="test_actual_feedback",
                    samples=samples,
                    values={"rate": values},
                )
            ),
        )
        == []
    )
