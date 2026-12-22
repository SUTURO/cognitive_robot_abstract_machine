"""
Tests for the analysis engine that finds the objects of the kind a query names.
"""

from __future__ import annotations

# %% imports
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionDescriptor,
)
from unittest.mock import MagicMock

import pytest
from typing_extensions import TYPE_CHECKING

from robokudo.annotators import open_vocabulary_object_detection_annotator
from robokudo.annotators.cluster_position import ClusterPositionAnnotator
from robokudo.annotators.lambda_function import LambdaFunctionAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
    Owlv2ForObjectDetection,
    Owlv2Processor,
)
from robokudo.annotators.query import GenerateQueryResult
from robokudo.types.annotation import Classification
from robokudo.defs import PACKAGE_NAME
from robokudo.descriptors.analysis_engines.object_detection import (
    AnalysisEngine,
    ObjectRoute,
    PackageWord,
)
from robokudo.utils.module_loader import ModuleLoader

from .test_gpsr._gpsr_routing import gpsr_query, scheduler_of
from .test_gpsr._gpsr_scene import GpsrScene

if TYPE_CHECKING:
    from rclpy.node import Node

    from robokudo.pipeline import Pipeline
    from robokudo.annotators.outputs import AnnotatorOutputPerPipelineMap


# %% the pipeline, without loading the models


@pytest.fixture
def pipeline_without_models(node: Node, monkeypatch: pytest.MonkeyPatch) -> Pipeline:
    """
    The pipeline of the engine, whose detection and segmentation models are stand-ins.
    """
    monkeypatch.setattr(Owlv2Processor, "from_pretrained", MagicMock())
    monkeypatch.setattr(Owlv2ForObjectDetection, "from_pretrained", MagicMock())
    monkeypatch.setattr(
        open_vocabulary_object_detection_annotator, "SegmentAnythingModel", MagicMock()
    )
    return AnalysisEngine().implementation()


def detector_of(pipeline: Pipeline) -> OpenVocabularyObjectDetectionAnnotator:
    """
    :return: The open-vocabulary detector of the pipeline.
    """
    return next(
        behaviour
        for behaviour in pipeline.iterate()
        if isinstance(behaviour, OpenVocabularyObjectDetectionAnnotator)
    )


# %% what the detector searches for


@pytest.mark.parametrize(
    ("kind", "searched_text"),
    [
        ("milk", "milk"),
        ("saltcontainer", "salt container"),
        ("cheezeit", "cheeze it"),
        ("thingwithoutclass", "thingwithoutclass"),
    ],
)
def test_a_query_makes_the_detector_search_for_the_words_of_its_kind(
    pipeline_without_models: Pipeline, kind: str, searched_text: str
) -> None:
    """
    The kind is the lowercase name of a semantic annotation class, whose name the
    detector searches for in words, alone and followed by each word for what it may come
    in; a kind no class is named after is searched as it is.
    """
    scheduler = scheduler_of(pipeline_without_models)

    assert scheduler.filter_function(gpsr_query(kind)) == ObjectRoute.DETECTION
    assert detector_of(pipeline_without_models).classes == [searched_text] + [
        f"{searched_text} {package_word}" for package_word in PackageWord
    ]


def test_a_query_without_a_kind_has_no_route(pipeline_without_models: Pipeline) -> None:
    """
    There is nothing to search for when the query names no kind.
    """
    scheduler = scheduler_of(pipeline_without_models)

    assert scheduler.filter_function(gpsr_query("")) is None


# %% from what is found to where it is


def test_what_is_found_is_masked_then_located_then_answered(
    pipeline_without_models: Pipeline,
) -> None:
    """
    The detector masks what it finds, the points inside the masks give the positions,
    and the answer carries them.
    """
    stages = (
        OpenVocabularyObjectDetectionAnnotator,
        MaskPointCloudAnnotator,
        ClusterPositionAnnotator,
        GenerateQueryResult,
    )

    order = [
        type(behaviour)
        for behaviour in pipeline_without_models.iterate()
        if isinstance(behaviour, stages)
    ]

    assert order == list(stages)
    assert detector_of(pipeline_without_models).descriptor.parameters.precision_mode


def test_the_masks_come_from_the_segmentation_model_of_robokudo(
    pipeline_without_models: Pipeline,
) -> None:
    """
    The segmentation model is the one shipped in the models of RoboKudo.
    """
    default_parameters = OpenVocabularyObjectDetectionDescriptor().parameters

    parameters = detector_of(pipeline_without_models).descriptor.parameters

    assert parameters.segment_anything_model_path == str(
        ModuleLoader.get_module_path(module_name=PACKAGE_NAME)
        / "models"
        / default_parameters.segment_anything_model_path
    )


# %% what the answer calls what was found


def test_what_is_found_is_labelled_with_the_queried_kind(
    pipeline_without_models: Pipeline,
    annotator_output_buffer: AnnotatorOutputPerPipelineMap,
) -> None:
    """
    An object found by one of the words of the queried kind is answered as that kind.
    """
    [labeller] = [
        behaviour
        for behaviour in pipeline_without_models.iterate()
        if isinstance(behaviour, LambdaFunctionAnnotator)
    ]
    scene = GpsrScene(query=gpsr_query("milk"))
    annotator = LambdaFunctionAnnotator(descriptor=labeller.descriptor)
    scene.place_in_pipeline(annotator)
    classification = Classification(
        classname=f"milk {PackageWord.BOX}",
        source=OpenVocabularyObjectDetectionAnnotator.__name__,
    )
    scene.add_object(classification)

    annotator.update()

    assert classification.classname == scene.query.obj.type
