"""
The GPSR subtree that finds the objects of the kind a query names, such as ``milk``,
with open-vocabulary detection.
"""

from __future__ import annotations

# %% imports
from py_trees.composites import Sequence

from robokudo.analysis_engine import SubtreeInterface
from robokudo.annotators.cluster_position import ClusterPositionAnnotator
from robokudo.annotators.gpsr.belief_state import BeliefStateAnnotator
from robokudo.annotators.lambda_function import (
    LambdaFunctionAnnotator,
    LambdaFunctionDescriptor,
)
from robokudo.annotators.mask_point_cloud import MaskPointCloudAnnotator
from robokudo.annotators.open_vocabulary_object_detection_annotator import (
    OpenVocabularyObjectDetectionAnnotator,
    OpenVocabularyObjectDetectionDescriptor,
)
from robokudo.annotators.query import GenerateQueryResult
from robokudo.defs import PACKAGE_NAME
from robokudo.descriptors.analysis_engines.object_detection import (
    AnalysisEngine as ObjectDetectionEngine,
)
from robokudo.types.annotation import Classification
from robokudo.types.scene import ObjectHypothesis
from robokudo.utils.module_loader import ModuleLoader


# %% subtree
class Subtree(SubtreeInterface):
    """
    Detects the objects of the queried kind and answers with their positions.
    """

    def name(self) -> str:
        """
        :return: The name of this subtree.
        """
        return "object_of_kind"

    def implementation(self) -> Sequence:
        """
        :return: The sequence that searches for the words of the queried kind and
            answers with where it found them.
        """
        detector_descriptor = OpenVocabularyObjectDetectionDescriptor()
        parameters = detector_descriptor.parameters
        parameters.precision_mode = True
        parameters.segment_anything_model_path = str(
            ModuleLoader.get_module_path(module_name=PACKAGE_NAME)
            / "models"
            / parameters.segment_anything_model_path
        )
        detector = OpenVocabularyObjectDetectionAnnotator(
            descriptor=detector_descriptor
        )

        def search_for_the_queried_kind(annotator: LambdaFunctionAnnotator) -> None:
            """
            Let the detector search for the words of the queried kind.

            :param annotator: The annotator running this function.
            """
            detector.classes = ObjectDetectionEngine.describe_kind(
                kind=annotator.get_cas().query.obj.type
            )

        def label_with_the_queried_kind(annotator: LambdaFunctionAnnotator) -> None:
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

        search_descriptor = LambdaFunctionDescriptor()
        search_descriptor.parameters.function = search_for_the_queried_kind
        label_descriptor = LambdaFunctionDescriptor()
        label_descriptor.parameters.function = label_with_the_queried_kind

        sequence = Sequence(name=self.name(), memory=True)
        sequence.add_children(
            [
                LambdaFunctionAnnotator(
                    name="SearchForTheQueriedKind", descriptor=search_descriptor
                ),
                detector,
                LambdaFunctionAnnotator(
                    name="LabelWithTheQueriedKind", descriptor=label_descriptor
                ),
                MaskPointCloudAnnotator(),
                ClusterPositionAnnotator(),
                BeliefStateAnnotator(),
                GenerateQueryResult(),
            ]
        )
        return sequence
