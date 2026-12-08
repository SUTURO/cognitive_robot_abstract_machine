"""
The real HSR stands before the shelf and looks at its shelf layers from the top down,
saying what stands on each and where, such as *Shelf 3 has a milk ja pack on the left.*,
with shelf 1 at the top, then says on which shelf layer it would put the muesli, as
:class:`shelf_ontology.ShelfMatch` chooses it.

Stand the HSR centered before the shelf, facing it. With the YOLO weights in the
``models`` folder of the perception demos, start Giskard, then RoboKudo and the demo
from this folder, with ROS 2 and the HSR workspace sourced::

    python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
    python shelf_choice_demo.py
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from coraplex.plans.executors import PlanExecutor
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cup,
    Cutlery,
    Mug,
    Plate,
    Produce,
)
from semantic_digital_twin.world import World

from perception_m1_robokudo.textured_objects import TexturedObject
from shelf_ontology import (
    BreakfastCereal,
    BreakfastMilk,
    Condiment,
    Drink,
    PantryFood,
    ShelfMatch,
    ShelfNeighbour,
    Snack,
)
from surfaces import CupboardShelfLayer, LocatedObject, ShelfContents, SurfaceView
from table_demo import SayWhatIsSeenDemonstration

# %% the categories of the detected classes


@dataclass(kw_only=True, frozen=True)
class ClassNameCategory:
    """
    The category in the ontology of the classes whose names begin alike.
    """

    class_name_prefixes: tuple[str, ...]
    """
    The beginnings of the names of the classes in :attr:`category`.
    """

    category: type[IsGraspable]
    """
    The category of the classes.
    """


class DetectedObjectCategory(Enum):
    """
    The categories in the ontology of the classes the YOLO model detects.
    """

    BREAKFAST_CEREAL = ClassNameCategory(
        class_name_prefixes=("cereal_", "muesli_"), category=BreakfastCereal
    )
    BREAKFAST_MILK = ClassNameCategory(
        class_name_prefixes=("milk_", "buttermilk_", "sojadrink_"),
        category=BreakfastMilk,
    )
    DRINK = ClassNameCategory(
        class_name_prefixes=("soda_", "juice_", "water_", "icetea_", "energy"),
        category=Drink,
    )
    SNACK = ClassNameCategory(
        class_name_prefixes=(
            "chips_",
            "candy_",
            "cracker_",
            "wafer_",
            "honeywafers_",
            "liquorice_",
            "marshmallow_",
            "trail_mix",
        ),
        category=Snack,
    )
    CONDIMENT = ClassNameCategory(
        class_name_prefixes=(
            "mayonnaise_",
            "mustard_",
            "ketchup_",
            "salt_",
            "seasalt_",
            "mill_salt",
            "oregano_",
            "sauce_",
        ),
        category=Condiment,
    )
    PANTRY_FOOD = ClassNameCategory(
        class_name_prefixes=(
            "tomatosoup_",
            "soup_",
            "corn_",
            "fish_tuna",
            "pottedmeat_",
            "sausage_",
            "vegetables_",
            "pasta_",
            "spaghetti_",
            "rice_",
            "sugar_",
            "pancakemix_",
            "gelatine_",
            "pudding_",
            "groundcoffee_",
            "cappuccinopowder_",
            "tea_",
            "teabag_",
            "sprinkles_",
        ),
        category=PantryFood,
    )
    PRODUCE = ClassNameCategory(
        class_name_prefixes=(
            "apple",
            "banana",
            "cucumber",
            "grapes",
            "lemon",
            "orange",
            "peach",
            "pear",
            "plum",
            "strawberry",
            "tangerine",
            "zucchini",
        ),
        category=Produce,
    )
    CUP = ClassNameCategory(class_name_prefixes=("cup_",), category=Cup)
    MUG = ClassNameCategory(class_name_prefixes=("mug_",), category=Mug)
    BOWL = ClassNameCategory(class_name_prefixes=("bowl_",), category=Bowl)
    PLATE = ClassNameCategory(class_name_prefixes=("plate_", "saucer_"), category=Plate)
    CUTLERY = ClassNameCategory(
        class_name_prefixes=("fork_", "knife_", "spoon_"), category=Cutlery
    )

    @classmethod
    def categorize(cls, *, class_name: str) -> type[IsGraspable]:
        """
        :param class_name: A class the YOLO model detects.
        :return: The category of ``class_name``, or :class:`IsGraspable` if no member
            names it.
        """
        return next(
            (
                member.value.category
                for member in cls
                if class_name.startswith(member.value.class_name_prefixes)
            ),
            IsGraspable,
        )


# %% the demonstration


@dataclass(kw_only=True)
class ShelfChoiceDemonstration(SayWhatIsSeenDemonstration):
    """
    The HSR looks at each shelf layer of the cupboard from the top down and says what
    stands on it, then says onto which layer it would put :attr:`stored_class_name`, as
    :meth:`choose_shelf` finds.
    """

    ros_node_name: str = "hsr_shelf_choice_demo"
    """
    Name of the ROS node the demo registers.
    """

    stored_class_name: str = TexturedObject.MUESLI_VITALIS_BOX_NUTMIX
    """
    The class of the object the robot says where it would put.
    """

    surfaces: list[SurfaceView] = field(
        default_factory=lambda: [layer.value for layer in CupboardShelfLayer]
    )
    """
    The shelf layers of the IKEA cupboard of the RoboCup lab, whose doors stay open.
    """

    objects_said_per_shelf: int = 3
    """
    How many of the objects on a shelf layer the robot names at most; it only counts the
    others, which still count for :meth:`choose_shelf`.
    """

    def describe_surface(
        self, *, surface_number: int, objects: list[LocatedObject]
    ) -> str:
        return ShelfContents(shelf_number=surface_number, objects=objects).describe(
            objects_said=self.objects_said_per_shelf
        )

    def summarize_surfaces(
        self, *, objects_per_surface: list[list[LocatedObject]]
    ) -> str | None:
        return self.choose_shelf(
            all_shelf_contents=[
                ShelfContents(shelf_number=shelf_number, objects=objects)
                for shelf_number, objects in enumerate(objects_per_surface, start=1)
            ]
        ).explain_choice(stored_spoken_name=self.stored_class_name.replace("_", " "))

    def choose_shelf(self, *, all_shelf_contents: list[ShelfContents]) -> ShelfMatch:
        """
        :param all_shelf_contents: The objects on each shelf layer.
        :return: The shelf layer whose objects fit :attr:`stored_class_name` best.
        """
        stored_category = DetectedObjectCategory.categorize(
            class_name=self.stored_class_name
        )
        return ShelfMatch.select_best(
            matches=[
                ShelfMatch.from_neighbours(
                    shelf_number=shelf_contents.shelf_number,
                    neighbours=[
                        ShelfNeighbour(
                            spoken_name=shelf_object.spoken_class_name,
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
