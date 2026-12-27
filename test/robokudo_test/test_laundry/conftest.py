"""
The laundry basket scene the laundry perception tests share, and what the detector finds
in it.
"""

from __future__ import annotations

# %% imports
import pytest
from robokudo.annotators.laundry.laundry_grasp_pose import LaundryGraspPoseAnnotator
from robokudo.cas import CAS
from robokudo.types.annotation import Classification
from robokudo.types.laundry import LaundryBasketClassName
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.robots.hsrb import HSRBGripper
from semantic_digital_twin.world import World

from ..dataset.laundry_basket_on_floor import LaundryBasketScene, detected_laundry

# %% fixtures


@pytest.fixture
def grasp_annotator(_hsr_world_setup: World) -> LaundryGraspPoseAnnotator:
    """
    :return: A laundry grasp annotator for the HSRB's hand.
    """
    [hand] = _hsr_world_setup.get_semantic_annotations_by_type(
        semantic_annotation_type=HSRBGripper
    )
    descriptor = LaundryGraspPoseAnnotator.descriptor_type()
    descriptor.parameters.gripper_maximum_opening = hand.separation_when_open
    return LaundryGraspPoseAnnotator(descriptor=descriptor)


@pytest.fixture
def scene(perception_world: World) -> LaundryBasketScene:
    """
    :return: A laundry basket seen from one metre above, posed in RoboKudo's world.
    """
    return LaundryBasketScene(world_frame=perception_world.root)


@pytest.fixture
def cas(scene: LaundryBasketScene) -> CAS:
    """
    :return: A CAS holding the scene's camera frame and the floor plane detected in it.
    """
    cas = scene.cas()
    cas.annotations.append(scene.floor_plane())
    return cas


@pytest.fixture
def basket(scene: LaundryBasketScene, cas: CAS) -> ObjectHypothesis:
    """
    :return: The basket as the open-vocabulary detector segments and classifies it.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.roi.roi = scene.basket_region
    hypothesis.roi.mask = scene.basket_mask()
    hypothesis.annotations.append(
        Classification(classname=LaundryBasketClassName.LAUNDRY_BASKET, confidence=0.9)
    )
    cas.annotations.append(hypothesis)
    return hypothesis


@pytest.fixture
def laundry(scene: LaundryBasketScene, cas: CAS) -> ObjectHypothesis:
    """
    :return: The laundry inside the basket, as the detector segments it.
    """
    return detected_laundry(cas, scene.laundry_region(), scene.laundry_mask())
