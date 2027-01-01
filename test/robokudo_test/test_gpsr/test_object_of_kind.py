"""
Tests for the GPSR subtree that finds the objects of a queried kind.
"""

from __future__ import annotations

# %% imports
from unittest.mock import MagicMock

import pytest
from robokudo.annotators import open_vocabulary_object_detection_annotator
from robokudo.annotators.cluster_position import ClusterPositionAnnotator
from robokudo.annotators.gpsr.belief_state import BeliefStateAnnotator
from robokudo.annotators.lambda_function import LambdaFunctionAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
    Owlv2ForObjectDetection,
    Owlv2Processor,
)
from robokudo.annotators.query import GenerateQueryResult
from robokudo.descriptors.analysis_engines.gpsr.subtree_object_of_kind import Subtree
from robokudo.descriptors.analysis_engines.object_detection import AnalysisEngine
from robokudo.types.annotation import Classification
from typing_extensions import TYPE_CHECKING

from ._gpsr_routing import gpsr_query
from ._gpsr_scene import GpsrScene

if TYPE_CHECKING:
    from py_trees.behaviour import Behaviour
    from rclpy.node import Node
    from robokudo.annotators.outputs import AnnotatorOutputPerPipelineMap


# %% the steps of the subtree
@pytest.fixture
def steps(node: Node, monkeypatch: pytest.MonkeyPatch) -> list[Behaviour]:
    """
    The steps of the subtree, whose detection and segmentation models are stand-ins.
    """
    monkeypatch.setattr(Owlv2Processor, "from_pretrained", MagicMock())
    monkeypatch.setattr(Owlv2ForObjectDetection, "from_pretrained", MagicMock())
    monkeypatch.setattr(
        open_vocabulary_object_detection_annotator, "SegmentAnythingModel", MagicMock()
    )
    return Subtree().implementation().children


def test_what_is_found_is_masked_then_located_then_remembered_and_answered(
    steps: list[Behaviour],
) -> None:
    """
    The camera is not among the steps, since the GPSR tree has read it before.
    """
    assert [type(step) for step in steps] == [
        LambdaFunctionAnnotator,
        OpenVocabularyObjectDetectionAnnotator,
        LambdaFunctionAnnotator,
        MaskPointCloudAnnotator,
        ClusterPositionAnnotator,
        BeliefStateAnnotator,
        GenerateQueryResult,
    ]


@pytest.mark.parametrize("kind", ["milk", "saltcontainer", "toothpaste"])
def test_what_is_found_by_the_words_of_a_kind_is_labelled_with_the_kind(
    steps: list[Behaviour],
    annotator_output_buffer: AnnotatorOutputPerPipelineMap,
    kind: str,
) -> None:
    """
    The robot recognizes the answer by the kind it asked for.
    """
    detector = steps[1]
    search, label = [
        LambdaFunctionAnnotator(descriptor=step.descriptor)
        for step in (steps[0], steps[2])
    ]
    scene = GpsrScene(query=gpsr_query(kind))
    scene.place_in_pipeline(search)
    search.update()
    assert detector.classes == AnalysisEngine.describe_kind(kind=kind)

    scene.place_in_pipeline(label)
    classification = Classification(classname=detector.classes[-1])
    scene.add_object(classification)
    label.update()
    assert classification.classname == kind
