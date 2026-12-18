"""
Tests of the monitors of the drive of a robot.
"""

from __future__ import annotations

from datetime import timedelta

from cramph.context import StatechartContext
from cramph.data_types import LifeCycleValue
from cramph.executor import StatechartExecutor
from cramph.statechart import Statechart
from giskardpy.motion_control import MotionControl
from giskardpy.motion_statechart.monitors.drive_monitors import DriveStandstill
from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import OmniDrive

# %% moving a base from outside


def _compiled(world: World, *, standstill: DriveStandstill) -> StatechartExecutor:
    """
    :return: An executor with motion control, compiled with `standstill` alone.
    """
    executor = StatechartExecutor(
        context=StatechartContext(world=world), extensions=[MotionControl()]
    )
    statechart = Statechart(context=executor.context)
    statechart.add_node(node=standstill)
    executor.compile(statechart=statechart)
    return executor


def _move_base(drive: OmniDrive, *, x: float = 0.0, yaw: float = 0.0) -> None:
    """
    Put the base of `drive` somewhere, as the odometry of a real robot reports it.
    """
    drive.origin = HomogeneousTransformationMatrix.from_xyz_rpy(
        x=x, yaw=yaw, reference_frame=drive.parent
    )


def _tick_while_moving(
    executor: StatechartExecutor,
    drive: OmniDrive,
    *,
    tick_count: int,
    speed: float = 0.0,
    angular_speed: float = 0.0,
) -> None:
    """
    Tick `executor` while something else than it moves the base of `drive`.
    """
    tick_duration = executor.context.require_tick_duration()
    for tick in range(tick_count):
        elapsed = tick * tick_duration
        _move_base(drive, x=speed * elapsed, yaw=angular_speed * elapsed)
        executor.tick()


def _ticks_observed(
    executor: StatechartExecutor, *, standstill: DriveStandstill
) -> int:
    """
    :return: How many ticks `standstill` has to see the base stand still for.
    """
    return round(
        standstill.observed_duration.total_seconds()
        / executor.context.require_tick_duration()
    )


# %% observing a standstill


def test_a_drive_moved_from_outside_does_not_stand_still(
    cylinder_bot_world: World,
) -> None:
    """
    A base that rolls on counts as moving, although no command moves it.
    """
    [drive] = cylinder_bot_world.get_connections_by_type(OmniDrive)
    standstill = DriveStandstill(drive=drive)
    executor = _compiled(cylinder_bot_world, standstill=standstill)

    _tick_while_moving(executor, drive, tick_count=200, speed=0.1)

    assert standstill.life_cycle_state == LifeCycleValue.RUNNING


def test_a_turning_drive_does_not_stand_still(cylinder_bot_world: World) -> None:
    """
    A base that only turns counts as moving.
    """
    [drive] = cylinder_bot_world.get_connections_by_type(OmniDrive)
    standstill = DriveStandstill(drive=drive)
    executor = _compiled(cylinder_bot_world, standstill=standstill)

    _tick_while_moving(executor, drive, tick_count=200, angular_speed=0.3)

    assert standstill.life_cycle_state == LifeCycleValue.RUNNING


def test_a_drive_stands_still_once_it_stopped_for_the_observed_duration(
    cylinder_bot_world: World,
) -> None:
    """
    The monitor succeeds only after the base stood still for the whole observed
    duration.
    """
    [drive] = cylinder_bot_world.get_connections_by_type(OmniDrive)
    standstill = DriveStandstill(drive=drive, observed_duration=timedelta(seconds=1))
    executor = _compiled(cylinder_bot_world, standstill=standstill)
    _tick_while_moving(executor, drive, tick_count=50, speed=0.1)

    for _ in range(_ticks_observed(executor, standstill=standstill) - 5):
        executor.tick()
    assert standstill.life_cycle_state == LifeCycleValue.RUNNING

    for _ in range(10):
        executor.tick()
    assert standstill.life_cycle_state == LifeCycleValue.SUCCEEDED
