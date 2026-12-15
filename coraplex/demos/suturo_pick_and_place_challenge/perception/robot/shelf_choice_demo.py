"""
The real HSR stands before the shelf and looks at its shelf layers from the top down,
saying what stands on each and where, such as *Shelf 3 has a milk ja pack on the left.*,
with shelf 1 at the top, then says on which shelf layer it would put the Fanta and the
mayonnaise, as :class:`~perception.shelf_ontology.ShelfMatch` chooses it.

Stand the HSR centered before the shelf, facing it. Start Giskard, then RoboKudo and the
demo from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the HSR
workspace sourced::

    python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception.robokudo_pipeline
    python -m perception.robot.shelf_choice_demo
"""

from __future__ import annotations

from dataclasses import dataclass, field

from coraplex.plans.executors import PlanExecutor
from krrood.patterns.called_positionally import called_positionally
from semantic_digital_twin.world import World

from perception.robokudo_pipeline.textured_objects import TexturedObject
from perception.shelf_ontology import (
    DetectedObjectCategory,
    ShelfMatch,
    ShelfNeighbour,
)
from perception.surfaces import (
    CupboardShelfLayer,
    LocatedObject,
    ShelfContents,
    SurfaceView,
)
from perception.robot.table_demo import SayWhatIsSeenDemonstration

# %% the demonstration


@dataclass(kw_only=True)
class ShelfChoiceDemonstration(SayWhatIsSeenDemonstration):
    """
    The HSR looks at each shelf layer of the cupboard from the top down and says what
    stands on it, then says onto which layer it would put each of
    :attr:`stored_class_names`, as :meth:`choose_shelf` finds.
    """

    ros_node_name: str = "hsr_shelf_choice_demo"
    """
    Name of the ROS node the demo registers.
    """

    stored_class_names: list[str] = field(
        default_factory=lambda: [
            TexturedObject.SODA_FANTA_CAN_ZERO,
            TexturedObject.MAYONNAISE_REMIA_BOTTLE,
        ]
    )
    """
    The classes of the objects the robot says where it would put, in the order it says
    them.
    """

    surfaces: list[SurfaceView] = field(
        default_factory=lambda: [layer.value for layer in CupboardShelfLayer]
    )
    """
    The shelf layers of the IKEA cupboard of the RoboCup lab, whose doors stay open.
    """

    camera_settling_time: float = 2.0
    """
    How long the robot waits after looking at a shelf layer before it asks RoboKudo what
    stands there, in seconds.
    """

    @called_positionally
    def perform_plan(self, world: World) -> None:
        """
        Does what :meth:`SayWhatIsSeenDemonstration.perform_plan` does without driving,
        the robot's base standing still while its torso, arm and head move.
        """
        [robot] = world.get_semantic_annotations_by_type(self.used_robot)
        robot.mobile_base.full_body_controlled = False
        super().perform_plan(world)

    def describe_surface(
        self, *, surface_number: int, objects: list[LocatedObject]
    ) -> str:
        return ShelfContents(shelf_number=surface_number, objects=objects).describe()

    def summarize_surfaces(
        self, *, objects_per_surface: list[list[LocatedObject]]
    ) -> str | None:
        all_shelf_contents = [
            ShelfContents(shelf_number=shelf_number, objects=objects)
            for shelf_number, objects in enumerate(objects_per_surface, start=1)
        ]
        return " ".join(
            self.choose_shelf(
                all_shelf_contents=all_shelf_contents,
                stored_class_name=stored_class_name,
            ).explain_choice(
                stored_spoken_name=LocatedObject.to_spoken_name(
                    class_name=stored_class_name
                )
            )
            for stored_class_name in self.stored_class_names
        )

    @staticmethod
    def choose_shelf(
        *, all_shelf_contents: list[ShelfContents], stored_class_name: str
    ) -> ShelfMatch:
        """
        :param all_shelf_contents: The objects on each shelf layer.
        :param stored_class_name: The class of the object to put away.
        :return: The shelf layer whose objects fit ``stored_class_name`` best.
        """
        stored_category = DetectedObjectCategory.categorize(
            class_name=stored_class_name
        )
        return ShelfMatch.select_best(
            matches=[
                ShelfMatch.from_neighbours(
                    shelf_number=shelf_contents.shelf_number,
                    neighbours=[
                        ShelfNeighbour(
                            spoken_name=LocatedObject.to_spoken_name(
                                class_name=shelf_object.class_name
                            ),
                            category=DetectedObjectCategory.categorize(
                                class_name=shelf_object.class_name
                            ),
                        )
                        for shelf_object in shelf_contents.objects
                    ],
                    stored_category=stored_category,
                )
                for shelf_contents in all_shelf_contents
            ]
        )


# %% running it


def main(
    executor_type: type[PlanExecutor] = ShelfChoiceDemonstration.executor_type,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the robot looked around in.
    """
    return ShelfChoiceDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
