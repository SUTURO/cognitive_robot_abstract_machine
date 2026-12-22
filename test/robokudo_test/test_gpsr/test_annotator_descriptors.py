"""
Tests for GPSR annotator configuration.
"""

from __future__ import annotations

# %% Imports
from dataclasses import fields

from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.gpsr.sitting import HumanSittingAnnotatorDescriptor
import pytest
from robokudo.annotators.gpsr.filter_objects_by_area import FilterObjectsByArea
from robokudo.annotators.gpsr.lying import HumanLyingAnnotator
from robokudo.annotators.gpsr.sitting import HumanSittingAnnotator
from robokudo.annotators.gpsr.standing import HumanStandingAnnotator
from robokudo.annotators.gpsr.waving import HumanWavingAnnotator
from robokudo.descriptors.analysis_engines.gpsr.subtree_object_detection import (
    Subtree as ObjectDetectionSubtree,
)
from typing_extensions import TYPE_CHECKING

if TYPE_CHECKING:
    from rclpy.node import Node


# %% descriptor ownership
@pytest.mark.parametrize(
    "annotator_type",
    [
        HumanSittingAnnotator,
        HumanStandingAnnotator,
        HumanLyingAnnotator,
        HumanWavingAnnotator,
        FilterObjectsByArea,
    ],
)
def test_default_descriptors_are_independent(
    annotator_type: type[BaseAnnotator],
) -> None:
    """
    Each annotator receives its own default configuration.
    """
    first = annotator_type()
    second = annotator_type()

    assert first.descriptor is not second.descriptor
    assert first.descriptor.parameters is not second.descriptor.parameters


def test_supplied_descriptor_is_preserved() -> None:
    """
    An explicitly configured descriptor belongs to the annotator.
    """
    descriptor = HumanSittingAnnotatorDescriptor()
    annotator = HumanSittingAnnotator(descriptor=descriptor)

    assert annotator.descriptor is descriptor


# %% parameters a subtree sets


def test_the_object_detection_subtree_sets_only_declared_parameters(
    node: Node, semantic_type_mapping: dict[str, str]
) -> None:
    """
    Every parameter the object detection subtree sets is one its annotator reads, so
    none silently keeps its default.
    """
    tree = ObjectDetectionSubtree().implementation()

    for annotator in tree.iterate():
        if not isinstance(annotator, BaseAnnotator):
            continue
        parameters = annotator.descriptor.parameters
        declared = {parameter.name for parameter in fields(parameters)}
        assert set(vars(parameters)) - declared == set(), annotator.name
