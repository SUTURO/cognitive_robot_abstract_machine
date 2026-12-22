"""
Tests for the laundry basket annotation and the laundry it holds.
"""

from __future__ import annotations

import pytest

from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.semantic_annotations.mixins import IsPerceivable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cloth,
    Container,
    LaundryBasket,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.world import World

# %% fixtures


@pytest.fixture
def laundry_basket() -> LaundryBasket:
    """
    :return: A laundry basket in a world of its own.
    """
    world = World.create_with_root_body(root_body_name="root")
    with world.modify_world():
        return LaundryBasket.create_with_new_body_in_world(
            name="laundry_basket", world=world
        )


@pytest.fixture
def laundry(laundry_basket: LaundryBasket) -> Cloth:
    """
    :return: The laundry in the basket, a cloth without collision geometry hanging off
        the basket.
    """
    world = laundry_basket._world
    body = BodySpecification(name="laundry").spawn(
        world=world, parent=laundry_basket.root
    )
    with world.modify_world():
        cloth = Cloth(root=body)
        world.add_semantic_annotation(semantic_annotation=cloth)
    return cloth


# %% what a laundry basket is


def test_a_laundry_basket_is_perceivable(laundry_basket: LaundryBasket) -> None:
    """
    A laundry basket can be perceived.
    """
    assert isinstance(laundry_basket, IsPerceivable)


def test_a_laundry_basket_is_a_container(laundry_basket: LaundryBasket) -> None:
    """
    A laundry basket holds laundry and has an opening it goes in and out through.
    """
    assert isinstance(laundry_basket, Container)


# %% the laundry in the basket


def test_an_empty_laundry_basket_holds_no_laundry(
    laundry_basket: LaundryBasket,
) -> None:
    """
    Without a cloth hanging off it, a basket holds no laundry.
    """
    assert laundry_basket.laundry is None


def test_the_laundry_basket_holds_the_cloth_hanging_off_it(
    laundry_basket: LaundryBasket, laundry: Cloth
) -> None:
    """
    The cloth whose root hangs off the basket's root is the basket's laundry.
    """
    assert laundry_basket.laundry is laundry


def test_a_cloth_elsewhere_is_not_the_laundry_of_the_basket(
    laundry_basket: LaundryBasket,
) -> None:
    """
    A cloth that does not hang off the basket, such as one lying beside it, is not in
    the basket.
    """
    world = laundry_basket._world
    body = BodySpecification(name="t_shirt_on_the_floor").spawn(
        world=world,
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=1.0),
    )
    with world.modify_world():
        world.add_semantic_annotation(semantic_annotation=Cloth(root=body))

    assert laundry_basket.laundry is None
