"""
Tests of the ontology the objects of the challenge are stored by.

Run it from the ``suturo_pick_and_place_challenge`` folder, with ROS 2 and the ROS
workspace sourced::

    python -m pytest m1/tests/shelf_ontology_test.py
"""

from __future__ import annotations

import pytest
from semantic_digital_twin.semantic_annotations.semantic_annotations import Food

from m1.robot_perception import ChallengeObjectClassNames
from m1.scene import ChallengeObject, KitchenScene
from perception.shelf_ontology import DetectedObjectCategory, ObjectCategory

# %% the category of each object of the challenge


@pytest.mark.parametrize(
    ("challenge_object", "object_category"),
    [
        (ChallengeObject.FANTA, ObjectCategory.DRINKS),
        (ChallengeObject.COLA, ObjectCategory.DRINKS),
        (ChallengeObject.CHIPS, ObjectCategory.SNACKS),
        (ChallengeObject.CEREAL, ObjectCategory.FOOD),
        (ChallengeObject.SOUP, ObjectCategory.FOOD),
        (ChallengeObject.MAYONNAISE, ObjectCategory.FOOD),
        (ChallengeObject.DISHWASHER_TAB, ObjectCategory.CLEANING_SUPPLIES),
    ],
    ids=str,
)
def test_challenge_object_is_stored_in_its_rulebook_category(
    challenge_object: ChallengeObject, object_category: ObjectCategory
) -> None:
    """
    Each object of the challenge setup is in the storage category the rulebook puts it
    in.
    """
    scene = KitchenScene.create_challenge_setup()
    [annotation_type] = [
        placement.annotation_type
        for placements in [*scene.table_objects.values(), *scene.shelf_objects]
        for placement in placements
        if placement.body_name is challenge_object
    ]
    assert (
        ObjectCategory.from_annotation_type(annotation_type=annotation_type)
        is object_category
    )


@pytest.mark.parametrize("member", list(ChallengeObjectClassNames), ids=str)
def test_detected_challenge_object_has_the_category_of_the_scene_object(
    member: ChallengeObjectClassNames,
) -> None:
    """
    An object of the challenge is in the same storage category whether the camera
    detects it or the scene places it.
    """
    scene = KitchenScene.create_challenge_setup()
    [annotation_type] = [
        placement.annotation_type
        for placements in [*scene.table_objects.values(), *scene.shelf_objects]
        for placement in placements
        if placement.body_name is member.value.challenge_object
    ]
    for class_name in member.value.class_names:
        assert ObjectCategory.from_annotation_type(
            annotation_type=DetectedObjectCategory.categorize(class_name=class_name)
        ) is ObjectCategory.from_annotation_type(annotation_type=annotation_type)


# %% the hierarchy of the categories


@pytest.mark.parametrize(
    "object_category",
    [
        ObjectCategory.DRINKS,
        ObjectCategory.FOOD,
        ObjectCategory.SNACKS,
        ObjectCategory.PRODUCE,
    ],
    ids=str,
)
def test_edible_category_is_food(object_category: ObjectCategory) -> None:
    """
    Drinks, snacks, fruits and vegetables and the stored food are all kinds of food.
    """
    assert issubclass(object_category.value.annotation_type, Food)


@pytest.mark.parametrize(
    "object_category",
    [
        ObjectCategory.TABLEWARE,
        ObjectCategory.CUTLERY,
        ObjectCategory.CLEANING_SUPPLIES,
        ObjectCategory.TOYS,
    ],
    ids=str,
)
def test_inedible_category_is_not_food(object_category: ObjectCategory) -> None:
    """
    Tableware, cutlery, cleaning supplies and toys are not food.
    """
    assert not issubclass(object_category.value.annotation_type, Food)
