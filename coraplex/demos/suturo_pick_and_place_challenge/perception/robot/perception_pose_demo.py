"""
The real HSR looks at what lies in front of it, says what it sees there, such as *I see
a soda fanta can zero on the left and a milk milbona pack in the middle.*, and logs
where each of them stands: the textured objects of ``iai_objects`` as posed by
FoundationPose, the others by the box around their points.

With the YOLO weights in the ``models`` folder of the perception demos, start Giskard,
then RoboKudo and the demo from this folder, with ROS 2 and the HSR workspace sourced::

    python -m robokudo.scripts.main _ae pose_what_is_seen _ros_pkg perception_m1_robokudo
    python perception_pose_demo.py
"""

from __future__ import annotations

from dataclasses import dataclass

from coraplex.perception import RoboKudoQuerying
from coraplex.plans.executors import PlanExecutor
from robokudo_msgs.msg import ObjectDesignator
from semantic_digital_twin.world import World

from perception_m1_demo import SayWhatIsSeenDemonstration

# %% the demonstration


@dataclass(kw_only=True)
class PoseWhatIsSeenDemonstration(SayWhatIsSeenDemonstration):
    """
    Looks and asks RoboKudo like :class:`SayWhatIsSeenDemonstration`, but logs where
    each posed object stands in the world.
    """

    ros_node_name: str = "hsr_pose_what_is_seen_demo"
    """
    Name of the ROS node the demo registers.
    """

    def describe_seen_objects(
        self, *, world: World, seen_objects: list[ObjectDesignator]
    ) -> str:
        """
        Unlike :meth:`SayWhatIsSeenDemonstration.describe_seen_objects`, names each
        posed object with its position in the world's root frame, in meters; objects
        RoboKudo answered without a pose are left out.
        """
        posed_objects = []
        for seen_object in seen_objects:
            if not seen_object.pose:
                continue
            world_pose = world.transform(
                RoboKudoQuerying.pose_in(world, seen_object.pose[0]), world.root
            )
            position = world_pose.position.to_np()[:3].round(3).tolist()
            posed_objects.append(f"{seen_object.type} at {position}")
        return f"RoboKudo poses: {posed_objects}"


# %% running it


def main(
    executor_type: type[PlanExecutor] = PoseWhatIsSeenDemonstration.executor_type,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the robot looked around in.
    """
    return PoseWhatIsSeenDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
