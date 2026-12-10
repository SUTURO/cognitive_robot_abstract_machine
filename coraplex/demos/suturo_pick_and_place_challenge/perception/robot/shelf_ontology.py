"""
The categories the perception demos add to the ontology, the category of each class the
YOLO model detects, and the choice of the shelf layer whose objects are closest in the
ontology to an object to put away.
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from enum import Enum

import semantic_digital_twin
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cereal,
    Cup,
    Cutlery,
    Food,
    Milk,
    Mug,
    Plate,
    Produce,
)

# %% the categories the shelf demos add to the ontology


@dataclass(eq=False, kw_only=True)
class BreakfastFood(Food):
    """
    Food eaten at breakfast, which is stored together.
    """


@dataclass(eq=False, kw_only=True)
class SolidFood(Food):
    """
    Food that is eaten rather than drunk.
    """


@dataclass(eq=False, kw_only=True)
class Drink(Food):
    """
    Food that is drunk rather than eaten.
    """


@dataclass(eq=False, kw_only=True)
class Snack(SolidFood):
    """
    Food eaten between meals, such as chips and sweets.
    """


@dataclass(eq=False, kw_only=True)
class Condiment(SolidFood):
    """
    Food that seasons other food, such as sauces, mustard and salt.
    """


@dataclass(eq=False, kw_only=True)
class PantryFood(SolidFood):
    """
    Food kept in stock for cooking, such as pasta, rice and canned food.
    """


@dataclass(eq=False, kw_only=True)
class BreakfastCereal(Cereal, BreakfastFood, SolidFood):
    """
    Cereal or muesli, eaten with milk at breakfast.
    """


@dataclass(eq=False, kw_only=True)
class BreakfastMilk(Milk, BreakfastFood):
    """
    Milk or a milk drink, poured over cereal at breakfast.
    """


@dataclass(eq=False, kw_only=True)
class FreshProduce(Produce, SolidFood):
    """
    Fruit or vegetables.
    """


@dataclass(eq=False, kw_only=True)
class Soda(Drink):
    """
    A bottle or can of soda.
    """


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
        category=FreshProduce,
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

    @classmethod
    def categorize_in_semantic_digital_twin(
        cls, *, class_name: str
    ) -> type[IsGraspable]:
        """
        :param class_name: A class the YOLO model detects.
        :return: The most specific category of :meth:`categorize` that
            :mod:`semantic_digital_twin` defines, so that every process sharing the
            world, such as Giskard, knows it.
        """
        return next(
            category
            for category in cls.categorize(class_name=class_name).__mro__
            if category.__module__.startswith(semantic_digital_twin.__name__)
        )


# %% choosing the shelf layer


@dataclass(kw_only=True)
class ShelfNeighbour:
    """
    An object standing on a shelf layer, as the choice of the shelf layer sees it.
    """

    spoken_name: str
    """
    The object, as the robot says it.
    """

    category: type[IsGraspable]
    """
    The most specific category of the object in the ontology.
    """


@dataclass(kw_only=True)
class ShelfMatch:
    """
    How well an object fits onto a shelf layer: by the categories it shares with the
    object on the layer it is closest to in the ontology.
    """

    shelf_number: int
    """
    Which shelf layer it is, counted from 1 at the top.
    """

    closest_neighbour: ShelfNeighbour | None
    """
    The object on the layer that shares the most categories with the object to put away;
    ``None`` if no object on it shares any.
    """

    shared_categories: list[type[IsGraspable]]
    """
    The categories the object to put away shares with :attr:`closest_neighbour`, the
    most specific first, :class:`IsGraspable` left out.
    """

    shelf_is_empty: bool
    """
    Whether no object stands on the shelf layer.
    """

    @classmethod
    def from_neighbours(
        cls,
        *,
        shelf_number: int,
        neighbours: list[ShelfNeighbour],
        stored_category: type[IsGraspable],
    ) -> ShelfMatch:
        """
        :param shelf_number: Which shelf layer it is, counted from 1 at the top.
        :param neighbours: The objects on the shelf layer.
        :param stored_category: The category of the object to put away.
        :return: How well the object to put away fits onto the shelf layer.
        """
        matches = [
            cls(
                shelf_number=shelf_number,
                closest_neighbour=neighbour,
                shared_categories=[
                    category
                    for category in stored_category.__mro__
                    if issubclass(category, IsGraspable)
                    and category is not IsGraspable
                    and category in neighbour.category.__mro__
                ],
                shelf_is_empty=False,
            )
            for neighbour in neighbours
        ]
        best_match = max(
            matches, key=lambda match: len(match.shared_categories), default=None
        )
        if best_match is None or not best_match.shared_categories:
            return cls(
                shelf_number=shelf_number,
                closest_neighbour=None,
                shared_categories=[],
                shelf_is_empty=not neighbours,
            )
        return best_match

    @classmethod
    def select_best(cls, *, matches: list[ShelfMatch]) -> ShelfMatch:
        """
        :param matches: How well the object to put away fits onto each shelf layer.
        :return: The match sharing the most categories; if none shares any, an empty
            shelf layer before one holding only unrelated objects; of equally good ones,
            the one of the lowest shelf layer.
        """
        return max(
            matches,
            key=lambda match: (
                len(match.shared_categories),
                match.shelf_is_empty,
                match.shelf_number,
            ),
        )

    def explain_choice(self, *, stored_spoken_name: str) -> str:
        """
        :param stored_spoken_name: The object to put away, as the robot says it.
        :return: A sentence saying why the object to put away goes onto this shelf
            layer.
        """
        shelf = f"shelf {self.shelf_number}"
        if self.closest_neighbour is None:
            emptiness = ", which is empty," if self.shelf_is_empty else ","
            return (
                f"I would put the {stored_spoken_name} on {shelf}{emptiness} since "
                f"nothing on the shelves is related to it."
            )
        most_specific_category = re.sub(
            r"(?<!^)(?=[A-Z])", " ", self.shared_categories[0].__name__
        ).lower()
        return (
            f"I would put the {stored_spoken_name} on {shelf}, because it shares the "
            f"category {most_specific_category} with the "
            f"{self.closest_neighbour.spoken_name} there."
        )
