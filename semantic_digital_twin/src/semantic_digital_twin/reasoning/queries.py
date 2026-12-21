"""
Queries over the semantic annotations of a world.
"""

from __future__ import annotations

from krrood.inheritance_path_length import (
    nearest_common_ancestor,
    inheritance_path_length,
    inheritance_distance,
)

from krrood.entity_query_language.factories import not_, set_of, type_
import math
import numpy as np
from krrood.entity_query_language.factories import (
    variable_from,
    entity,
    contains,
    variable,
    an,
)
from krrood.entity_query_language.query.query import Entity
from krrood.entity_query_language.predicate import symbolic_function, length
from krrood.utils import recursive_subclasses
from krrood_spatial_math.spatial_types import Vector3, Pose, Pose2D, Point2
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment

from semantic_digital_twin.reasoning.predicates import (
    SupportedBy,
    Supports,
    compute_euclidean_planar_distance,
    OverFloorPlan,
)
from semantic_digital_twin.robots.robot_parts import AbstractRobot
from semantic_digital_twin.semantic_annotations.mixins import (
    HasSupportingSurface,
    IsPerceivable,
    HasRootBody,
)
from semantic_digital_twin.semantic_annotations.semantic_annotations import Room, Sofa, Table, Shelf, CounterTop, Wall, \
    Bedroom, LivingRoom
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.geometry import Color

from semantic_digital_twin.world_description.world_entity import (
    Body,
    SemanticAnnotation,
)


def semantic_annotations_on_surfaces(
    supporting_surfaces: list[HasSupportingSurface], world: World
) -> list[HasRootBody]:
    """
    Queries a list of Semantic annotations that are on top of a given list of other
    annotations (ex.

    Tables). param: supporting_surfaces: List of SemanticAnnotations that are supporting other annotations.
    :param world: World object that contains the supporting_surfaces.
    return: List of SemanticAnnotations that are supported by the given supporting_surfaces.
    """
    objects = []
    with world.modify_world():
        for surface in supporting_surfaces:
            surface.infer_objects_on_surface()
            objects.extend(surface.objects)

    return objects


def get_next_object_using_planar_distance(
    main_body: Body,
    supporting_surface,
    ignore_dimension,
) -> Entity[SemanticAnnotation]:
    """
    Queries the next object based on Euclidean distance in x and y coordinates relative
    to the given main body and supporting surface. This function utilizes semantic
    annotations of objects and orders them by their Euclidean distances to the main
    body.

    :param main_body: The main body to which the Euclidean distance is computed.
    :param supporting_surface: The surface on which the semantic annotations of interest
        are queried.
    :return: A `QueryObjectDescriptor` containing semantic annotations ordered by
        Euclidean distance to the main body.
    """
    supported_semantic_annotations = variable_from(
        semantic_annotations_on_surfaces([supporting_surface], main_body._world)
    )
    return entity(supported_semantic_annotations).ordered_by(
        variable=compute_euclidean_planar_distance(
            body1=supported_semantic_annotations.bodies[0],
            body2=main_body,
            ignore_dimension=ignore_dimension,
        )
    )


def goal_surface_of_object(
    object_of_interest: SemanticAnnotation,
    supporting_surfaces: list[HasSupportingSurface],
    threshold: int = 1,
) -> HasSupportingSurface | None:
    """
    Finds the most similar object to a given semantic annotation among a list of tables
    based on the inheritance path length. If the similarity does not meet the provided
    threshold, the method attempts to return the table that is not supporting any
    object. The similarity metric leverages the class hierarchy to compute distances.

    :param object_of_interest: The semantic annotation to compare.
    :param supporting_surfaces: A list of supporting surfaces semantic annotations to
        search on top of them for similar objects to the object_of_interest.
    :param threshold: The maximum acceptable inheritance path length to classify objects
        as similar. Defaults to 1.
    :return: The semantic annotation of the most appropriate surface based on similarity
        metrics or the non-supporting table when no viable candidate is found, or None
        if there are no supporting surfaces.
    """
    if not supporting_surfaces:
        return None
    supporting_surface = variable(HasSupportingSurface, supporting_surfaces)
    supporting_body = supporting_surface.bodies[0]
    non_supporting_table = entity(supporting_surface).where(
        not_(Supports(supporting_body=supporting_body))
    )

    # Query annotations on the surfaces of the tables
    obj = variable(
        SemanticAnnotation,
        semantic_annotations_on_surfaces(
            supporting_surfaces, object_of_interest._world
        ),
    )

    query = (
        set_of(obj, supporting_surface)
        .where(
            (distance := inheritance_distance(object_of_interest, type_(obj)))
            <= threshold,
            SupportedBy(supported=obj.bodies[0], supporting=supporting_body),
        )
        .ordered_by(variable=distance)
    )
    return next(
        query[supporting_surface].evaluate(),
        next(non_supporting_table.evaluate(), None),
    )


def filter_annotations_by_color(
    color: Color, objects: list[SemanticAnnotation]
) -> Entity[SemanticAnnotation]:
    """
    Queries and retrieves a list of annotations from another one that match the
    specified color based on their visual properties.

    :param color: The color to filter annotations by.
    :param objects: The list of the unfiltered annotations.
    :return: A list of annotations from the world whose primary shape's visual color
        matches the specified color.
    """
    if len(objects) == 0:
        return entity(variable_from(objects))
    world = objects[0]._world
    object_var = variable_from(objects)
    body = object_var.bodies[0]

    matching_body = entity(body).where(
        body.visual != None,
        length(iterable=body.visual.shapes) > 0,
        body.visual.shapes[0].color == color,
    )
    semantic_annotation = variable(HasRootBody, world.semantic_annotations)
    return entity(semantic_annotation).where(semantic_annotation.root == matching_body)


def annotation_class_by_label(label: str) -> type | None:
    """
    Finds the class whose name is contained within the given label.

    It searches through all subclasses of IsPerceivable.

    :param label: The string input from perception (e.g.,
        "bowl_collapsable_yellowgrey").
    :return: The matching class (e.g., Bowl) or None if no match is found.
    """

    @symbolic_function
    def class_name_lowercased(semantic_class: type) -> str:
        """
        The class's own name, lowercased, for case-insensitive label matching.
        """
        return semantic_class.__name__.lower()

    semantic_class = variable_from(recursive_subclasses(IsPerceivable))
    matching_class = an(
        entity(semantic_class).where(
            contains(label.lower(), class_name_lowercased(semantic_class))
        )
    )
    return next(matching_class.evaluate(), None)


def sort_annotations_by_volume(
    annotations: list[HasRootBody], order: bool | None = True
) -> list[HasRootBody]:
    """
    Sorts a list of SemanticAnnotations by volume in descending order (largest to
    smallest). Volume is calculated by multiplying the scale dimensions (x * y * z) of
    the object's shape.

    :param annotations: List of annotations of type HasRootBody to sort.
    :param order: Whether to sort in ascending or descending order (default is True).
    :return: List of SemanticAnnotation objects sorted by volume (largest to smallest).
    """
    annotaion_var = entity(a := variable_from(annotations)).where(a.bodies)

    @symbolic_function
    def get_volume(annotation: SemanticAnnotation) -> float:
        """
        Calculate volume from the annotation's body scale.
        """
        body = annotation.bodies[0]

        # Get shapes from collision if available, otherwise from visual
        if body.collision is not None:
            return (
                body.collision.scale.x * body.collision.scale.y * body.collision.scale.z
            )
        else:
            return 0.0

    return entity(annotaion_var).ordered_by(
        variable=get_volume(annotaion_var), descending=not order
    )


def find_objects_in_room(
    *, object_type: type[HasRootBody], room_type: type[Room], world: World
) -> list[HasRootBody]:
    """
    Finds every semantic annotation of a type whose root body stands over the floor plan
    of a room.

    :param object_type: The type of the annotations to find, e.g. :class:`Apple`.
    :param room_type: The type of the room to search in, e.g. :class:`Kitchen`.
    :param world: The world holding the room and the annotations.
    :return: The annotations of the given type inside the room.
    """
    [room] = world.get_semantic_annotations_by_type(room_type)
    annotation = variable(object_type, world.semantic_annotations)
    query = entity(annotation).where(
        OverFloorPlan(pose=annotation.root.global_pose, floor=room.floor.root)
    )
    return list(query.evaluate())


def find_the_room_of_an_object(semantic_annotation: SemanticAnnotation) -> Room | None:
    """
    Finds the room whose floor plan the root body of a semantic annotation stands over.

    :param semantic_annotation: The annotation to locate.
    :return: The room the annotation is in, or None if it is in no room.
    """
    room = variable(Room, semantic_annotation._world.semantic_annotations)
    query = an(
        entity(room).where(
            OverFloorPlan(
                pose=semantic_annotation.root.global_pose, floor=room.floor.root
            )
        )
    )
    return next(query.evaluate(), None)

def closest_object_in_a_room(
    main_body: Body,
    object_type: type[HasRootBody] | tuple[type[HasRootBody], ...],
    ignore_dimension: Vector3 = Vector3.Z(),
    *,
    room_type: type[Room] | None = None,
) -> Entity[SemanticAnnotation]:
    """
    Queries the annotations of a type, nearest to the main body first in a room.

    :param main_body: The body the distance is measured to.
    :param object_type: The type of the annotations to order; annotations of any of
        several types are ordered together.
    :param ignore_dimension: The dimension left out of the distance.
    :param room_type: The type of the room whose floor plan the annotations have to
        stand over, or None to consider the whole world.
    :return: A query for the annotations, ordered by their planar distance to the main
        body.
    """
    world = main_body._world
    objects = variable_from(
        [
            annotation
            for annotation in world.semantic_annotations
            if isinstance(annotation, object_type)
        ]
    )

    query = entity(objects)
    if room_type is not None:
        room = variable(room_type, world.semantic_annotations)
        query = query.where(
            OverFloorPlan(pose=objects.root.global_pose, floor=room.floor.root)
        )

    return query.ordered_by(
        variable=compute_euclidean_planar_distance(
            body1=objects.bodies[0],
            body2=main_body,
            ignore_dimension=ignore_dimension,
        )
    )

def drive_to_free_space(
    *,
    robot: AbstractRobot,
    goal: SemanticAnnotation,
    start: Point2 | None = None,
    margin: float = 0.2,
    tolerance: float = 0.2,
) -> Pose2D | None:
    """
    Finds where the robot's base can stand near the middle of a goal, facing it: of the
    free spots at most ``tolerance`` farther from that middle than the nearest one, the
    spot nearest ``start``.

    :param robot: A robot with a mobile base, whose size decides where it fits.
    :param goal: The annotation to drive to, such as a room or a table.
    :param start: Where the robot comes from; ``None`` for where its base stands now.
    :param margin: How far, beyond its radius, the base is to keep from obstacles.
    :param tolerance: How much farther from the goal's middle than the nearest free
        spot the chosen spot may be, in meters.
    :return: The pose on the floor of the room the goal's middle lies over, or None if
        it lies over no room's floor.
    :raises MissingMobileBaseError: If the robot has no mobile base.
    """
    world = goal._world
    middle = goal.as_bounding_box_collection_in_frame(world.root).bounding_box().center
    room = variable(Room, world.semantic_annotations)
    goal_room = next(
        an(
            entity(room).where(
                OverFloorPlan(
                    pose=Pose(position=middle, reference_frame=world.root),
                    floor=room.floor.root,
                )
            )
        ).evaluate(),
        None,
    )
    if goal_room is None:
        return None
    if start is None:
        base_position = robot.root.global_pose.position
        start = Point2(base_position.x, base_position.y, reference_frame=world.root)
    start_coordinates = world.transform(start, world.root).to_np()[:2]
    free_space = goal_room.floor.navigable_space(robot=robot, margin=margin)
    position = min(
        (
            world.transform(candidate, world.root)
            for candidate in free_space.nearly_nearest_free_points(
                point=Point2(middle.x, middle.y, reference_frame=world.root),
                tolerance=tolerance,
            )
        ),
        key=lambda candidate: np.linalg.norm(candidate.to_np()[:2] - start_coordinates),
    )
    return Pose2D(
        position,
        yaw=math.atan2(float(middle.y - position.y), float(middle.x - position.x)),
    )


def drive_to_free_spaces(
    *,
    robot: AbstractRobot,
    goals: list[SemanticAnnotation],
    start: Point2 | None = None,
    margin: float = 0.2,
    tolerance: float = 0.2,
) -> list[Pose2D | None]:
    """
    Finds where the robot's base can stand at each goal of a route, as
    :func:`drive_to_free_space` does, coming to each goal from the pose at the goal
    before it that has one.

    :param robot: A robot with a mobile base, whose size decides where it fits.
    :param goals: The annotations to drive to, in the order the robot visits them.
    :param start: Where the robot comes from to the first goal; ``None`` for where its
        base stands now.
    :param margin: How far, beyond its radius, the base is to keep from obstacles.
    :param tolerance: See :func:`drive_to_free_space`.
    :return: For each goal, its pose, or None if it lies over no room's floor.
    :raises MissingMobileBaseError: If the robot has no mobile base.
    """
    poses: list[Pose2D | None] = []
    for goal in goals:
        pose = drive_to_free_space(
            robot=robot, goal=goal, start=start, margin=margin, tolerance=tolerance
        )
        poses.append(pose)
        if pose is not None:
            start = pose.position
    return poses
