"""
Queries over a world's semantic annotations: what lies on which surface, which object is
nearest, and filtering and sorting annotations by colour, label and volume.
"""

from __future__ import annotations

from collections import defaultdict

from krrood.inheritance_path_length import (
    nearest_common_ancestor,
    inheritance_path_length,
    inheritance_distance,
)

from krrood.entity_query_language.factories import not_, set_of, type_
import math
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
from krrood_spatial_math.spatial_types import Vector3Dimensional
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment

from semantic_digital_twin.reasoning.predicates import (
    InsideOf,
    SupportedBy,
    Supports,
    compute_euclidean_planar_distance,
    OverFloorPlan,
)
from semantic_digital_twin.robots.robot_parts import EndEffector
from semantic_digital_twin.semantic_annotations.mixins import (
    HasMovableJoint,
    HasSupportingSurface,
    IsGraspable,
    IsPerceivable,
    HasRootBody,
)
from semantic_digital_twin.semantic_annotations.part_whole.furniture_parts import (
    HasDoors,
)
from semantic_digital_twin.semantic_annotations.part_whole.relationship import HasParts
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bedroom,
    CounterTop,
    Door,
    Floor,
    Furniture,
    Handle,
    LivingRoom,
    Room,
    Shelf,
    Sink,
    Sofa,
    Table,
    Wall,
)
from semantic_digital_twin.spatial_computations.raytracer import RayTracer
from semantic_digital_twin.world import World
from krrood_image.color import Color
from typing_extensions import TYPE_CHECKING

from semantic_digital_twin.world_description.world_entity import (
    Body,
    SemanticAnnotation,
)

if TYPE_CHECKING:
    from semantic_digital_twin.world_description.world_entity import (
        KinematicStructureEntity,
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
    [room] = world.get_semantic_annotations_by_type(semantic_annotation_type=room_type)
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
    object_type: HasRootBody,
    ignore_dimension: Vector3Dimensional = Vector3Dimensional.Z(),
    *,
    room_type: type[Room] | None = None,
) -> Entity[SemanticAnnotation]:
    """
    Queries the annotations of a type, nearest to the main body first in a room.

    :param main_body: The body the distance is measured to.
    :param object_type: The type of the annotations to order.
    :param ignore_dimension: The dimension left out of the distance.
    :param room_type: The type of the room whose floor plan the annotations have to
        stand over, or None to consider the whole world.
    :return: A query for the annotations, ordered by their planar distance to the main
        body.
    """
    world = main_body._world
    objects = variable_from(
        world.get_semantic_annotations_by_type(semantic_annotation_type=object_type)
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


# %% furniture, support, containment and opening state
def find_top_level_furniture(*, world: World) -> list[HasRootBody]:
    """
    Find standalone furniture annotations in ``world``, excluding structural parts other
    than :class:`Sink`.

    :param world: The world to search.
    :return: The top-level furniture annotations that act as named places.
    """
    parts = {
        part
        for whole in world.semantic_annotations
        if isinstance(whole, HasParts)
        for part in whole.parts
        if not isinstance(part, Sink)
    }
    return [
        annotation
        for annotation in world.semantic_annotations
        if isinstance(annotation, (Furniture, HasDoors, Sink))
        and isinstance(annotation, HasRootBody)
        and annotation not in parts
    ]


@symbolic_function
def find_supporting_annotation(*, item: HasRootBody) -> SemanticAnnotation | None:
    """
    Find the semantic annotation directly supporting ``item``.

    :param item: The annotation whose direct support is queried.
    :return: The supporting object, furniture, part or floor annotation, or ``None``.
    """
    world = item._world
    item_bodies = item.bodies_with_collision
    if not item_bodies:
        return None
    excluded_bodies = set(item.bodies)
    candidates = [
        body for body in world.bodies_with_collision if body not in excluded_bodies
    ]
    support_body: Body | None = None
    if candidates:
        item_body = variable(Body, item_bodies)
        candidate = variable(Body, candidates)
        support_body = next(
            an(
                entity(candidate).where(
                    SupportedBy(supported=item_body, supporting=candidate)
                )
            ).evaluate(),
            None,
        )

    if support_body is None:
        root_P_origin = (
            item.bounding_box_collection_in_frame(reference_frame=world.root)
            .bounding_box()
            .center
        )
        root_P_target = root_P_origin - Vector3Dimensional.Z(reference_frame=world.root)
        hits = RayTracer(world=world).ray_test(
            origin_points=root_P_origin.to_np()[:3],
            target_points=root_P_target.to_np()[:3],
            multiple_hits=True,
        )
        support_body = max(
            (
                (hit_point[2], body)
                for hit_point, body in zip(hits.hit_points, hits.bodies)
                if body not in excluded_bodies
            ),
            key=lambda hit: hit[0],
            default=(0.0, None),
        )[1]

    if support_body is None:
        return None
    top_level_furniture = set(find_top_level_furniture(world=world))
    annotations_by_root: defaultdict[KinematicStructureEntity, list[HasRootBody]] = (
        defaultdict(list)
    )
    for annotation in world.semantic_annotations:
        if annotation is not item and isinstance(annotation, HasRootBody):
            annotations_by_root[annotation.root].append(annotation)
    chain = world.compute_chain_of_kinematic_structure_entities(
        root=world.root, tip=support_body
    )
    for ancestor in reversed(chain):
        matches = annotations_by_root.get(ancestor)
        if not matches:
            continue
        return min(
            matches,
            key=lambda match: (
                not (
                    isinstance(match, IsGraspable)
                    and not isinstance(match, (Door, Furniture, Handle))
                ),
                match not in top_level_furniture,
                not isinstance(match, Floor),
            ),
        )
    return None


@symbolic_function
def find_furniture_of_object(*, item: IsGraspable) -> HasRootBody | None:
    """
    Find the top-level furniture ``item`` belongs to via attachment or support.

    :param item: The graspable object to locate.
    :return: The owning furniture annotation, or ``None`` if on a floor or held.
    """
    world = item._world
    held_bodies = {
        body
        for end_effector in world.get_semantic_annotations_by_type(
            semantic_annotation_type=EndEffector
        )
        for body in end_effector.held_bodies
    }
    furniture_by_root = {
        furniture.root: furniture for furniture in find_top_level_furniture(world=world)
    }
    visited: set[SemanticAnnotation] = set()
    current: HasRootBody = item
    while current not in visited:
        if not held_bodies.isdisjoint(current.bodies):
            return None
        visited.add(current)
        chain = world.compute_chain_of_kinematic_structure_entities(
            root=world.root, tip=current.root
        )
        furniture = next(
            (
                furniture_by_root[ancestor]
                for ancestor in reversed(chain)
                if ancestor in furniture_by_root
            ),
            None,
        )
        if furniture is not None:
            return furniture
        support = find_supporting_annotation(item=current)
        if not isinstance(support, HasRootBody) or isinstance(support, Floor):
            return None
        current = support
    return None


@symbolic_function
def is_inside_furniture(
    *,
    item: IsGraspable,
    furniture: HasRootBody,
    minimum_containment_ratio: float = InsideOf.minimum_containment_ratio,
) -> bool:
    """
    Check whether ``item`` is enclosed inside the volume of ``furniture``.

    :param item: The graspable object to test.
    :param furniture: The furniture annotation whose owned bodies are checked.
    :param minimum_containment_ratio: Exclusive lower bound on the fraction of vertices
        inside a furniture body, defaulting to
        :attr:`InsideOf.minimum_containment_ratio`.
    :return: Whether any collision body of ``item`` lies inside ``furniture``.
    """
    item_bodies = item.bodies_with_collision
    if not item_bodies:
        return False
    if any(
        InsideOf(body=item_body, other=furniture.root).compute_containment_ratio()
        > minimum_containment_ratio
        for item_body in item_bodies
    ):
        return True
    if not isinstance(furniture, HasParts):
        return False
    return any(
        is_inside_furniture(
            item=item,
            furniture=part,
            minimum_containment_ratio=minimum_containment_ratio,
        )
        for part in furniture.parts
        if isinstance(part, HasRootBody) and not isinstance(part, Sink)
    )


@symbolic_function
def is_open(
    *, annotation: HasMovableJoint | HasParts, minimum_opening_ratio: float = 0.9
) -> bool:
    """
    Check whether a door, drawer or piece of furniture stands open.

    :param annotation: A closure or furniture annotation.
    :param minimum_opening_ratio: Minimum normalized travel from 0 (closed) to 1 (open).
    :return: Whether the closure, or any closure part, meets the ratio.
    """
    if isinstance(annotation, HasMovableJoint):
        joint = annotation.movable_joint
        if joint is None:
            return False
        limits = joint.dof.limits
        limit_positions = {limits.lower.position, limits.upper.position}
        if None in limit_positions or len(limit_positions) == 1:
            return False
        ratio = annotation.opening_ratio
        if abs(limits.upper.position) < abs(limits.lower.position):
            # It opens towards its lower limit, from which opening_ratio counts.
            ratio = 1 - ratio
        return ratio >= minimum_opening_ratio
    if not isinstance(annotation, HasParts):
        return False
    return any(
        is_open(annotation=part, minimum_opening_ratio=minimum_opening_ratio)
        for part in annotation.parts
        if isinstance(part, (HasMovableJoint, HasParts)) and not isinstance(part, Sink)
    )
