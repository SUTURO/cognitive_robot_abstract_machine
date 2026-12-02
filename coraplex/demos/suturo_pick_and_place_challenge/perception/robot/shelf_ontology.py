"""
The categories the shelf demos add to the ontology, and the choice of the shelf layer
whose objects are closest in it to an object to put away.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cereal,
    Food,
    Milk,
)

# %% the categories the shelf demos add to the ontology


@dataclass(eq=False, kw_only=True)
class BreakfastFood(Food):
    """
    Food eaten at breakfast, which is stored together.
    """


@dataclass(eq=False, kw_only=True)
class Drink(Food):
    """
    Food that is drunk rather than eaten.
    """


@dataclass(eq=False, kw_only=True)
class Snack(Food):
    """
    Food eaten between meals, such as chips and sweets.
    """


@dataclass(eq=False, kw_only=True)
class Condiment(Food):
    """
    Food that seasons other food, such as sauces, mustard and salt.
    """


@dataclass(eq=False, kw_only=True)
class PantryFood(Food):
    """
    Food kept in stock for cooking, such as pasta, rice and canned food.
    """


@dataclass(eq=False, kw_only=True)
class BreakfastCereal(Cereal, BreakfastFood):
    """
    Cereal or muesli, eaten with milk at breakfast.
    """


@dataclass(eq=False, kw_only=True)
class BreakfastMilk(Milk, BreakfastFood):
    """
    Milk or a milk drink, poured over cereal at breakfast.
    """


@dataclass(eq=False, kw_only=True)
class Soda(Drink):
    """
    A bottle or can of soda.
    """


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
            )
            for neighbour in neighbours
        ]
        best_match = max(
            matches, key=lambda match: len(match.shared_categories), default=None
        )
        if best_match is None or not best_match.shared_categories:
            return cls(
                shelf_number=shelf_number, closest_neighbour=None, shared_categories=[]
            )
        return best_match

    @classmethod
    def select_best(cls, *, matches: list[ShelfMatch]) -> ShelfMatch:
        """
        :param matches: How well the object to put away fits onto each shelf layer.
        :return: The match sharing the most categories; of equally good ones, the one
            of the lowest shelf layer.
        """
        return max(
            matches,
            key=lambda match: (len(match.shared_categories), match.shelf_number),
        )

    def explain_choice(self, *, stored_spoken_name: str) -> str:
        """
        :param stored_spoken_name: The object to put away, as the robot says it.
        :return: A sentence saying why the object to put away goes onto this shelf
            layer.
        """
        shelf = f"shelf {self.shelf_number} from the top"
        if self.closest_neighbour is None:
            return (
                f"I would put the {stored_spoken_name} on {shelf}, since nothing on "
                f"the shelves is related to it."
            )
        most_specific_category = re.sub(
            r"(?<!^)(?=[A-Z])", " ", self.shared_categories[0].__name__
        ).lower()
        return (
            f"I would put the {stored_spoken_name} on {shelf}, because like the "
            f"{self.closest_neighbour.spoken_name} there, it is "
            f"{most_specific_category}."
        )
