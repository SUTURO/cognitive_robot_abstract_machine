"""
Subtree that estimates the poses of the detected laundry baskets and the laundry in
them.
"""

from __future__ import annotations

# %% Imports
from dataclasses import dataclass

from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.cluster_pose_bounding_box import (
    ClusterPoseBoundingBoxAnnotator,
)
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.outlier_removal_objecthypothesis import (
    OutlierRemovalOnObjectHypothesisAnnotator,
)

# %% subtree


@dataclass(kw_only=True)
class Subtree(SubtreeInterface):
    """
    Estimates the pose and size of each detected basket and laundry pile from its depth
    points.
    """

    behaviour_name_prefix: str
    """
    What the names of the subtree's behaviours begin with, keeping them apart from the
    behaviours of the subtree's other uses in one tree.
    """

    def name(self) -> str:
        """
        :return: ``laundry_poses``, the name of the subtree.
        """
        return "laundry_poses"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that estimates the poses of the detected baskets and
            laundry.
        """
        outlier_removal_descriptor = (
            OutlierRemovalOnObjectHypothesisAnnotator.descriptor_type()
        )
        # wide enough that the basket's walls stay one cluster once the points smeared
        # behind its rim are removed, so its pose is not estimated from one wall
        outlier_removal_descriptor.parameters.clustering_epsilon = 0.08

        prefix = self.behaviour_name_prefix
        sequence = Sequence(f"{prefix}LaundryPoses", memory=True)
        sequence.add_children(
            [
                MaskPointCloudAnnotator(name=f"{prefix}MaskPointCloud"),
                OutlierRemovalOnObjectHypothesisAnnotator(
                    name=f"{prefix}OutlierRemoval",
                    descriptor=outlier_removal_descriptor,
                ),
                ClusterPoseBoundingBoxAnnotator(name=f"{prefix}ClusterPoseBB"),
            ]
        )
        return sequence
