"""
Records the grasps on the laundry in detected baskets on the laundry in their laundry
baskets in the semantic digital twin.
"""

from __future__ import annotations

from py_trees.common import Status

from robokudo import world
from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.laundry.exceptions import LaundryBasketNotAnnotated
from robokudo.cas import CAS
from robokudo.types.laundry import LaundryGraspAnnotation
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cloth,
    LaundryBasket,
)
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)

# %% annotator


class LaundryGraspConnector(BaseAnnotator):
    """
    Records the latest grasp on the laundry of each believed basket as the pinch on the
    :attr:`LaundryBasket.laundry` of the basket's body, adding a cloth without collision
    geometry for the laundry if the basket holds none.
    """

    def __init__(
        self,
        name: str = "LaundryGraspConnector",
        descriptor: BaseAnnotator.Descriptor | None = None,
    ) -> None:
        """
        :param name: Name of the annotator instance.
        :param descriptor: Configuration descriptor, the default one if ``None``.
        """
        super().__init__(name, descriptor)

    def update(self) -> Status:
        """
        Record the grasp found on each basket's laundry on the laundry in its laundry
        basket.

        :raises LaundryBasketNotAnnotated: If a basket with a grasp has a body that is
            not annotated as a laundry basket.
        """
        perception_world = world.world_instance()
        for hypothesis in self.get_cas().filter_annotations_by_type(ObjectHypothesis):
            grasps = CAS.filter_by_type(LaundryGraspAnnotation, hypothesis.annotations)
            body = world.find_believed_body(hypothesis)
            if len(grasps) == 0 or body is None:
                continue
            laundry_basket = world.find_semantic_annotation(body, LaundryBasket)
            if laundry_basket is None:
                raise LaundryBasketNotAnnotated(body=body)
            laundry = laundry_basket.laundry
            if laundry is None:
                laundry_body = BodySpecification(
                    name=f"{laundry_basket.name.name}_laundry"
                ).spawn(perception_world, parent=laundry_basket.root)
                with perception_world.modify_world():
                    laundry = Cloth(root=laundry_body)
                    perception_world.add_semantic_annotation(laundry)
            with perception_world.modify_world():
                laundry.update_pinch_pose(pinch_pose=grasps[-1].grasp_pose)
        return Status.SUCCESS
