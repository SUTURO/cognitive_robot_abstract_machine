"""
Subtree that records the detected laundry baskets and the laundry in them as bodies of
the semantic digital twin.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.cluster_pose_bb import ClusterPoseBBAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.outlier_removal_objecthypothesis import (
    OutlierRemovalOnObjectHypothesisAnnotator,
)
from robokudo.annotators.semantic_annotation_connector import (
    SemanticAnnotationConnector,
)
from robokudo.annotators.semantic_world_connector import SemanticDigitalTwinConnector
from robokudo.types.laundry import LaundryBasketClassName, LaundryClassName
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Cloth,
    LaundryBasket,
)

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    Estimates the pose and size of each detected basket and laundry pile from its depth
    points, and keeps each as a body of RoboKudo's world: a basket annotated as a
    :class:`LaundryBasket`, the laundry as :class:`Cloth`.
    """

    behaviour_name_prefix: str
    """
    What the names of the subtree's behaviours begin with, keeping them apart from the
    behaviours of the subtree's other uses in one tree.
    """

    def name(self) -> str:
        """
        :return: ``laundry_world``, the name of the subtree.
        """
        return "laundry_world"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that estimates the poses of the detected baskets and
            laundry and records them in the semantic digital twin.
        """
        outlier_removal_descriptor = (
            OutlierRemovalOnObjectHypothesisAnnotator.Descriptor()
        )
        # wide enough that the basket's walls stay one cluster once the points smeared
        # behind its rim are removed, so its pose is not estimated from one wall
        outlier_removal_descriptor.parameters.dbscan_epsilon = 0.08

        annotation_descriptor = SemanticAnnotationConnector.Descriptor()
        annotation_descriptor.parameters.semantic_annotation_types = {
            **{classname: LaundryBasket for classname in LaundryBasketClassName},
            **{classname: Cloth for classname in LaundryClassName},
        }

        prefix = self.behaviour_name_prefix
        sequence = Sequence(f"{prefix}LaundryWorld", memory=True)
        sequence.add_children(
            [
                MaskPointCloudAnnotator(name=f"{prefix}MaskPointCloud"),
                OutlierRemovalOnObjectHypothesisAnnotator(
                    name=f"{prefix}OutlierRemoval",
                    descriptor=outlier_removal_descriptor,
                ),
                ClusterPoseBBAnnotator(name=f"{prefix}ClusterPoseBB"),
                SemanticDigitalTwinConnector(name=f"{prefix}SemanticWorldConnector"),
                SemanticAnnotationConnector(
                    name=f"{prefix}SemanticAnnotationConnector",
                    descriptor=annotation_descriptor,
                ),
            ]
        )
        return sequence
