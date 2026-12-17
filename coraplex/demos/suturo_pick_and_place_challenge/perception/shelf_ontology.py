"""
The categories objects are stored by, as the RoboCup@Home rulebook names them, the class
in the ontology of each class the YOLO model detects, and the choice of the shelf layer
holding objects of the same category as an object to put away.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, StrEnum

import semantic_digital_twin
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Apple,
    Banana,
    Bowl,
    Cereal,
    Cookware,
    Cup,
    Cutlery,
    DishwasherTab,
    Food,
    Fork,
    Fruit,
    Knife,
    Milk,
    Mug,
    Orange,
    Plate,
    Pringles,
    Produce,
    Spoon,
    Tableware,
    TomatoSoup,
    Vegetable,
)

# %% the classes the ontology of semantic_digital_twin lacks


@dataclass(eq=False, kw_only=True)
class Drink(Food):
    """
    Food that is drunk rather than eaten, such as soda, juice, water and milk.
    """


@dataclass(eq=False, kw_only=True)
class Soda(Drink):
    """
    A bottle or can of soda.
    """


@dataclass(eq=False, kw_only=True)
class MilkDrink(Milk, Drink):
    """
    Milk, or a drink made and kept like it, such as buttermilk or soy drink.
    """


@dataclass(eq=False, kw_only=True)
class PantryFood(Food):
    """
    Food kept in stock in its packaging, such as cereal, canned food, pasta, sauces and
    spices.
    """


@dataclass(eq=False, kw_only=True)
class BreakfastCereal(Cereal, PantryFood):
    """
    Cereal or muesli, poured into a bowl to eat.
    """


@dataclass(eq=False, kw_only=True)
class TomatoSoupCan(TomatoSoup, PantryFood):
    """
    A can of tomato soup, kept in stock.
    """


@dataclass(eq=False, kw_only=True)
class Condiment(PantryFood):
    """
    Something to season food with, such as mayonnaise, ketchup, mustard, sauce, salt
    or spices.
    """


@dataclass(eq=False, kw_only=True)
class Snack(Food):
    """
    Food eaten between meals, such as chips, crackers and sweets.
    """


@dataclass(eq=False, kw_only=True)
class ChipsCan(Pringles, Snack):
    """
    A can of stacked chips.
    """


@dataclass(eq=False, kw_only=True)
class CleaningSupply(IsGraspable):
    """
    Something to clean with, such as a sponge, a cleanser or a dishwasher tab.
    """


@dataclass(eq=False, kw_only=True)
class DishwasherDetergent(DishwasherTab, CleaningSupply):
    """
    A dishwasher tab, which cleans the dishes in the dishwasher.
    """


@dataclass(eq=False, kw_only=True)
class Toy(IsGraspable):
    """
    Something to play with, such as a ball or a Rubik's cube.
    """


@dataclass(eq=False, kw_only=True)
class HandTool(IsGraspable):
    """
    A tool held in the hand for work about the house, such as a hammer or a marker.
    """


@dataclass(eq=False, kw_only=True)
class Decoration(IsGraspable):
    """
    Something that adorns a room, such as a vase or a candle.
    """


@dataclass(eq=False, kw_only=True)
class KitchenSupply(IsGraspable):
    """
    Something used up in the kitchen that is not eaten, such as freezer bags or coffee
    filters.
    """


# %% the categories of the rulebook


@dataclass(kw_only=True, frozen=True)
class StorageCategory:
    """
    A category objects are stored by, and the class its objects are instances of.
    """

    annotation_type: type[IsGraspable]
    """
    The class in the ontology the objects of the category are instances of.
    """

    spoken_name: str
    """
    The category in the plural, as the robot says it, such as "drinks".
    """


class ObjectCategory(Enum):
    """
    The categories objects are stored by, as the RoboCup@Home rulebook names them in its
    household objects and the Pick and Place Challenge: an object goes next to the
    objects of its category. An object in none goes onto an empty part of the shelf.
    """

    DRINKS = StorageCategory(annotation_type=Drink, spoken_name="drinks")
    FOOD = StorageCategory(annotation_type=PantryFood, spoken_name="food")
    SNACKS = StorageCategory(annotation_type=Snack, spoken_name="snacks")
    PRODUCE = StorageCategory(
        annotation_type=Produce, spoken_name="fruits and vegetables"
    )
    TABLEWARE = StorageCategory(annotation_type=Tableware, spoken_name="tableware")
    CUTLERY = StorageCategory(annotation_type=Cutlery, spoken_name="cutlery")
    CLEANING_SUPPLIES = StorageCategory(
        annotation_type=CleaningSupply, spoken_name="cleaning supplies"
    )
    TOYS = StorageCategory(annotation_type=Toy, spoken_name="toys")

    @classmethod
    def from_annotation_type(
        cls, *, annotation_type: type[IsGraspable]
    ) -> ObjectCategory | None:
        """
        :param annotation_type: The class of an object in the ontology.
        :return: The category of the most specific class ``annotation_type`` is a
            subclass of that a member names, such as :attr:`CUTLERY` rather than
            :attr:`TABLEWARE` for a fork; ``None`` if no member names one.
        """
        return next(
            (
                member
                for ancestor in annotation_type.__mro__
                for member in cls
                if ancestor is member.value.annotation_type
            ),
            None,
        )


# %% the classes of the detected objects


@dataclass(kw_only=True, frozen=True)
class ClassNameCategory:
    """
    The class in the ontology of the detected classes whose names begin alike.
    """

    class_name_prefixes: tuple[str, ...]
    """
    The beginnings of the names of the detected classes.
    """

    category: type[IsGraspable]
    """
    The class in the ontology of the detected classes.
    """


class DetectedObjectCategory(Enum):
    """
    The classes in the ontology of the classes the YOLO model detects.

    .. note:: A detected class belongs to the first member one of whose prefixes it
        begins with, so a member comes before those whose prefixes begin its own.
    """

    MILK_DRINK = ClassNameCategory(
        class_name_prefixes=("milk_", "buttermilk_", "sojadrink_"),
        category=MilkDrink,
    )
    SODA = ClassNameCategory(class_name_prefixes=("soda_",), category=Soda)
    DRINK = ClassNameCategory(
        class_name_prefixes=(
            "juice_",
            "water_",
            "icetea_",
            "energy",
            "lemonade_",
        ),
        category=Drink,
    )
    BREAKFAST_CEREAL = ClassNameCategory(
        class_name_prefixes=("cereal_", "muesli_"), category=BreakfastCereal
    )
    CHIPS_CAN = ClassNameCategory(
        class_name_prefixes=("chips_pringles_", "chips_stacked_"), category=ChipsCan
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
            "granolabar_",
            "mueslibar_",
            "chocolatewaffles_",
        ),
        category=Snack,
    )
    TOMATO_SOUP_CAN = ClassNameCategory(
        class_name_prefixes=("tomatosoup_",), category=TomatoSoupCan
    )
    CONDIMENT = ClassNameCategory(
        class_name_prefixes=(
            "mayonnaise_",
            "mustard_",
            "ketchup_",
            "sauce_",
            "salt_",
            "seasalt_",
            "mill_salt",
            "oregano_",
        ),
        category=Condiment,
    )
    PANTRY_FOOD = ClassNameCategory(
        class_name_prefixes=(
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
            "crispbread_",
        ),
        category=PantryFood,
    )
    APPLE = ClassNameCategory(class_name_prefixes=("apple",), category=Apple)
    BANANA = ClassNameCategory(class_name_prefixes=("banana",), category=Banana)
    ORANGE = ClassNameCategory(class_name_prefixes=("orange",), category=Orange)
    FRUIT = ClassNameCategory(
        class_name_prefixes=(
            "grapes",
            "lemon",
            "peach",
            "pear",
            "plum",
            "strawberry",
            "tangerine",
        ),
        category=Fruit,
    )
    VEGETABLE = ClassNameCategory(
        class_name_prefixes=("cucumber", "zucchini"), category=Vegetable
    )
    CUP = ClassNameCategory(class_name_prefixes=("cup_",), category=Cup)
    MUG = ClassNameCategory(class_name_prefixes=("mug_",), category=Mug)
    BOWL = ClassNameCategory(class_name_prefixes=("bowl_",), category=Bowl)
    PLATE = ClassNameCategory(class_name_prefixes=("plate_", "saucer_"), category=Plate)
    TABLEWARE = ClassNameCategory(
        class_name_prefixes=("wineglass_", "pitcher_", "tray_"), category=Tableware
    )
    FORK = ClassNameCategory(class_name_prefixes=("fork_",), category=Fork)
    KNIFE = ClassNameCategory(class_name_prefixes=("knife_",), category=Knife)
    SPOON = ClassNameCategory(class_name_prefixes=("spoon_",), category=Spoon)
    COOKWARE = ClassNameCategory(
        class_name_prefixes=("pot_", "skillet_", "spatula_"), category=Cookware
    )
    DISHWASHER_TAB = ClassNameCategory(
        class_name_prefixes=("dishwashertab",), category=DishwasherDetergent
    )
    CLEANING_SUPPLY = ClassNameCategory(
        class_name_prefixes=(
            "bleachcleanser_",
            "glasscleaner_",
            "sponge",
            "soap_",
        ),
        category=CleaningSupply,
    )
    TOY = ClassNameCategory(
        class_name_prefixes=(
            "baseball",
            "golfball",
            "tennisball",
            "softball",
            "racquetball",
            "soccerball_",
            "rubikscube",
            "woodblock",
            "foambrick",
        ),
        category=Toy,
    )
    HAND_TOOL = ClassNameCategory(
        class_name_prefixes=(
            "clamp_",
            "hammer_",
            "screwdriver_",
            "scissors_",
            "marker_",
        ),
        category=HandTool,
    )
    DECORATION = ClassNameCategory(
        class_name_prefixes=("candle_", "vase_"), category=Decoration
    )
    KITCHEN_SUPPLY = ClassNameCategory(
        class_name_prefixes=("freezerbags", "coffeefilter_"), category=KitchenSupply
    )

    @classmethod
    def categorize(cls, *, class_name: str) -> type[IsGraspable]:
        """
        :param class_name: A class the YOLO model detects.
        :return: The class in the ontology of ``class_name``, or :class:`IsGraspable`
            if no member names it.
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
        :return: The most specific class of :meth:`categorize` that
            :mod:`semantic_digital_twin` defines, so that every process sharing the
            world, such as Giskard, knows it.
        """
        return next(
            category
            for category in cls.categorize(class_name=class_name).__mro__
            if category.__module__.startswith(semantic_digital_twin.__name__)
        )


# %% choosing the shelf layer


class ShelfPhrase(StrEnum):
    """
    How the robot says a shelf layer, with its number, counted from 1 at the top, left
    open.
    """

    SHELF_LAYER = "shelf {shelf_number}"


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
    The most specific class of the object in the ontology.
    """


@dataclass(kw_only=True)
class ShelfMatch:
    """
    Whether an object fits onto a shelf layer: whether an object of its
    :class:`ObjectCategory` stands there.
    """

    shelf_number: int
    """
    Which shelf layer it is, counted from 1 at the top.
    """

    same_category_neighbour: ShelfNeighbour | None
    """
    An object on the layer in the same category as the object to put away; ``None`` if
    none is, or if the object to put away is in no category.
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
        :param stored_category: The class in the ontology of the object to put away.
        :return: Whether the object to put away fits onto the shelf layer.
        """
        object_category = ObjectCategory.from_annotation_type(
            annotation_type=stored_category
        )
        same_category_neighbour = next(
            (
                neighbour
                for neighbour in neighbours
                if object_category is not None
                and ObjectCategory.from_annotation_type(
                    annotation_type=neighbour.category
                )
                is object_category
            ),
            None,
        )
        return cls(
            shelf_number=shelf_number,
            same_category_neighbour=same_category_neighbour,
            shelf_is_empty=not neighbours,
        )

    @classmethod
    def select_best(
        cls,
        *,
        matches: list[ShelfMatch],
        preferred_shelf_numbers: tuple[int, ...] = (2, 3),
    ) -> ShelfMatch:
        """
        :param matches: Whether the object to put away fits onto each shelf layer.
        :param preferred_shelf_numbers: The shelf layers, counted from 1 at the top,
            chosen before the others that fit as well.
        :return: A match with an object of the same category; of equally good ones, a
            preferred shelf layer, then an empty one before one holding only objects of
            other categories, then the lowest.
        """
        return max(
            matches,
            key=lambda match: (
                match.same_category_neighbour is not None,
                match.shelf_number in preferred_shelf_numbers,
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
        shelf = ShelfPhrase.SHELF_LAYER.format(shelf_number=self.shelf_number)
        if self.same_category_neighbour is None:
            emptiness = ", which is empty," if self.shelf_is_empty else ","
            return (
                f"I will put the {stored_spoken_name} on {shelf}{emptiness} since "
                f"nothing on the shelves is in its category."
            )
        object_category = ObjectCategory.from_annotation_type(
            annotation_type=self.same_category_neighbour.category
        )
        return (
            f"I will put the {stored_spoken_name} on {shelf}, next to the "
            f"{self.same_category_neighbour.spoken_name}, because both are "
            f"{object_category.value.spoken_name}."
        )
