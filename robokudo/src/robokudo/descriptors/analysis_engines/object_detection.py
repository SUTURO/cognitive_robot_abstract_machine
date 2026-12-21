"""
Answer queries for the objects of a kind using the HSR camera and open-vocabulary
detection.
"""

from __future__ import annotations

# %% imports
from robokudo.annotators.lambda_function import LambdaFunctionDescriptor
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionDescriptor,
)
from enum import StrEnum

from py_trees.composites import Sequence
from typing_extensions import TYPE_CHECKING

from krrood.utils import recursive_subclasses
from robokudo.analysis_engine import AnalysisEngineInterface
from robokudo.annotators.cluster_position import ClusterPositionAnnotator
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.lambda_function import LambdaFunctionAnnotator
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
)
from robokudo.annotators.query import GenerateQueryResult, QueryAnnotator
from robokudo.annotators.world_updating import WorldUpdatingAnnotator
from robokudo.defs import PACKAGE_NAME
from robokudo.descriptors.factories.cr_descriptor_factory import (
    CollectionReaderDescriptorFactory,
)
from robokudo.idioms import pipeline_init
from robokudo.pipeline import Pipeline
from robokudo.tree_components.query_based_task_scheduler import QueryBasedScheduler
from robokudo.types.annotation import Classification
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.module_loader import ModuleLoader
from semantic_digital_twin.utils import camel_case_split
from semantic_digital_twin.world_description.world_entity import SemanticAnnotation

if TYPE_CHECKING:
    from robokudo_msgs.action import Query


# %% what the detector searches for
class PackageWord(StrEnum):
    """
    Words for what an object of a kind may come in, which the detector searches for
    after the words of the kind.
    """

    BOX = "box"
    """A box, such as one of cereal."""

    CARTON = "carton"
    """A carton, such as one of milk."""

    PACKAGE = "package"
    """A package, such as one of noodles."""

    CAN = "can"
    """A can, such as one of soup."""

    BOTTLE = "bottle"
    """A bottle, such as one of cola."""

    BAG = "bag"
    """A bag, such as one of chips."""


# %% query routes
class ObjectRoute(StrEnum):
    """The supported kinds of object queries."""

    DETECTION = "detection"
    """Find the objects of the queried kind."""


# %% analysis engine
class AnalysisEngine(AnalysisEngineInterface):
    """
    Detect the objects of the kind a query names and answer with their positions.

    The type of the query names the kind as the lowercase name of a semantic annotation
    class, such as ``saltcontainer``, and each answer has that type.
    """

    def name(self) -> str:
        """
        :return: The name of this analysis engine.
        """
        return "object_detection"

    @staticmethod
    def describe_kind(*, kind: str) -> list[str]:
        """
        :param kind: The kind a query names, such as ``saltcontainer``.
        :return: The words of the annotation class name, or the kind if no class matches.
            Each is returned alone and followed by each :class:`PackageWord`.
        """
        named_class = next(
            (
                semantic_class
                for semantic_class in recursive_subclasses(SemanticAnnotation)
                if semantic_class.__name__.lower() == kind
            ),
            None,
        )
        words = (
            kind
            if named_class is None
            else " ".join(camel_case_split(named_class.__name__)).lower()
        )
        return [words] + [f"{words} {package_word}" for package_word in PackageWord]

    def implementation(self) -> Pipeline:
        """
        :return: The pipeline that reads the camera, searches for the words of the
            queried kind, and answers with where it found them.
        """
        camera = CollectionReaderAnnotator(
            descriptor=CollectionReaderDescriptorFactory.create_descriptor(
                camera="hsr_ros2"
            )
        )
        detector_descriptor = OpenVocabularyObjectDetectionDescriptor()
        detector_parameters = detector_descriptor.parameters
        detector_parameters.precision_mode = True
        detector_parameters.segment_anything_model_path = str(
            ModuleLoader.get_module_path(module_name=PACKAGE_NAME)
            / "models"
            / detector_parameters.segment_anything_model_path
        )
        detector = OpenVocabularyObjectDetectionAnnotator(
            descriptor=detector_descriptor
        )

        def select_route(query: Query.Goal) -> ObjectRoute | None:
            """
            Let the detector search for the descriptions of the queried kind.

            :param query: The requested object.
            :return: The detection route, or None if the query names no kind.
            """
            if not query.obj.type:
                return None
            detector.classes = self.describe_kind(kind=query.obj.type)
            return ObjectRoute.DETECTION

        def label_detections_with_the_queried_kind(
            annotator: LambdaFunctionAnnotator,
        ) -> None:
            """
            Label every detected object with the queried kind instead of the words it
            was found by.

            :param annotator: The annotator running this function.
            """
            cas = annotator.get_cas()
            for hypothesis in cas.filter_annotations_by_type(
                type_to_include=ObjectHypothesis
            ):
                for annotation in hypothesis.annotations:
                    if isinstance(annotation, Classification):
                        annotation.classname = cas.query.obj.type

        labelling_descriptor = LambdaFunctionDescriptor()
        labelling_descriptor.parameters.function = (
            label_detections_with_the_queried_kind
        )

        task_scheduling = Sequence(name="Task Scheduling", memory=True)
        task_scheduling.add_child(
            child=QueryBasedScheduler(
                tasks={ObjectRoute.DETECTION: Sequence(name="Detection", memory=True)},
                filter_function=select_route,
            )
        )
        pipeline = Pipeline("ObjectDetection")
        pipeline.add_children(
            [
                pipeline_init(),
                QueryAnnotator(),
                camera,
                ImagePreprocessorAnnotator(),
                task_scheduling,
                detector,
                LambdaFunctionAnnotator(
                    name="LabelDetectionsWithTheQueriedKind",
                    descriptor=labelling_descriptor,
                ),
                MaskPointCloudAnnotator(),
                ClusterPositionAnnotator(),
                WorldUpdatingAnnotator(),
                GenerateQueryResult(),
            ]
        )
        return pipeline
