from __future__ import annotations

from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Human,
    Milk,
)
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
    RegionSpecification,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Scale

# %% annotations in a region


def spawn_human(world: World, name: str, x: float) -> Human:
    """
    :return: A human whose root stands at ``x`` on the world's x axis.
    """
    return Human.get_annotation_specification(
        name=name,
        root_specification=BodySpecification.box(
            name=name,
            scale=Scale(x=0.2, y=0.2, z=0.2),
            parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=x),
        ),
    ).spawn(world=world)


def test_the_annotations_in_a_region_are_those_whose_root_lies_inside(
    mini_world: World,
):
    region = RegionSpecification.box(name="region", scale=Scale(x=1.0, y=1.0, z=1.0)).spawn(world=mini_world)
    inside = spawn_human(mini_world, "inside", x=0.2)
    spawn_human(mini_world, "outside", x=2.0)

    assert Human.get_instances_in_region(region) == [inside]


def test_annotations_of_other_types_are_left_out(mini_world: World):
    region = RegionSpecification.box(name="region", scale=Scale(x=1.0, y=1.0, z=1.0)).spawn(world=mini_world)
    Milk.get_annotation_specification(
        name="milk", root_specification=BodySpecification.box(name="milk", scale=Scale(x=0.1, y=0.1, z=0.2))
    ).spawn(world=mini_world)

    assert Human.get_instances_in_region(region) == []


def test_an_annotation_whose_body_carries_no_geometry_is_found_by_its_origin(
    mini_world: World,
):
    """
    A perception source reports where it saw a person, not how much space they fill, so
    the person it writes into the world has no geometry to measure an overlap with.
    """
    region = RegionSpecification.box(name="region", scale=Scale(x=1.0, y=1.0, z=1.0)).spawn(world=mini_world)
    inside = Human.get_annotation_specification(
        name="inside", root_specification=BodySpecification(name="inside")
    ).spawn(world=mini_world, parent=region)

    assert Human.get_instances_in_region(region) == [inside]


def test_a_region_away_from_the_world_root_holds_what_stands_in_it(mini_world: World):
    region = RegionSpecification.box(
        name="region",
        scale=Scale(x=1.0, y=1.0, z=1.0),
        parent_T_self=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(x=2.0),
    ).spawn(world=mini_world)
    inside = spawn_human(mini_world, "inside", x=2.2)
    spawn_human(mini_world, "outside", x=0.2)

    assert Human.get_instances_in_region(region) == [inside]
