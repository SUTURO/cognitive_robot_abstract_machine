"""
Records the keypoints found on detected T-shirts as the landmarks of the T-shirts in the
semantic digital twin.
"""

from __future__ import annotations

from py_trees.common import Status

from robokudo import world
from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.laundry.exceptions import TShirtNotAnnotated
from robokudo.cas import CAS
from robokudo.types.scene import ObjectHypothesis
from robokudo.types.tshirt_keypoints import TShirtKeypointAnnotation
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    TShirt,
    TShirtLandmarkPosition,
)

# %% annotator


class TShirtKeypointConnector(BaseAnnotator):
    """
    Records the latest keypoints found on each believed T-shirt as landmarks of the
    :class:`TShirt` annotating its body, keeping the landmarks the keypoints left out
    where they were last known, since an arm or a fold may hide them.
    """

    def __init__(
        self,
        name: str = "TShirtKeypointConnector",
        descriptor: BaseAnnotator.Descriptor | None = None,
    ) -> None:
        """
        :param name: Name of the annotator instance.
        :param descriptor: Configuration descriptor, the default one if ``None``.
        """
        super().__init__(name, descriptor)

    def update(self) -> Status:
        """
        Record the keypoints found on each T-shirt as landmarks of its body's T-shirt
        annotation, keeping the landmarks they left out.

        :raises TShirtNotAnnotated: If a T-shirt with keypoints has a body that is not
            annotated as a T-shirt.
        """
        perception_world = world.world_instance()
        for hypothesis in self.get_cas().filter_annotations_by_type(ObjectHypothesis):
            keypoint_annotations = CAS.filter_by_type(
                TShirtKeypointAnnotation, hypothesis.annotations
            )
            body = world.find_believed_body(hypothesis)
            if len(keypoint_annotations) == 0 or body is None:
                continue
            t_shirt = world.find_semantic_annotation(body, TShirt)
            if t_shirt is None:
                raise TShirtNotAnnotated(body=body)
            known = {
                landmark_position.landmark: landmark_position
                for landmark_position in t_shirt.landmark_positions
            }
            for detected in keypoint_annotations[-1].keypoints:
                landmark = detected.position.keypoint.landmark
                known[landmark] = TShirtLandmarkPosition(
                    landmark=landmark, position=detected.position.point
                )
            with perception_world.modify_world():
                t_shirt.update_landmark_positions(
                    landmark_positions=list(known.values())
                )
        return Status.SUCCESS
