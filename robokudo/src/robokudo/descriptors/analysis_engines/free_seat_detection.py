"""
Analysis engine answering queries for the free seats in view of the HSR head camera.

On every query, the pipeline reads one camera image, takes the seat places of the shared
world in view, such as those of a sofa, detects chairs and humans, judges the posture of
the humans and answers with every seat within reach and whether a sitting human occupies
it.
"""

# %% imports

from __future__ import annotations

from robokudo.annotators.human_and_pose import HumanAndPoseDescriptor
from robokudo.annotators.gpsr.sitting import HumanSittingAnnotatorDescriptor
from robokudo.annotators.yolo_annotator import YoloDescriptor
from typing_extensions import TYPE_CHECKING

from robokudo.analysis_engine import AnalysisEngineInterface
from robokudo.annotators.cluster_position import ClusterPositionAnnotator
from robokudo.annotators.collection_reader import CollectionReaderAnnotator
from robokudo.annotators.gpsr.sitting import HumanSittingAnnotator
from robokudo.annotators.gpsr.standing import HumanStandingAnnotator
from robokudo.annotators.human_and_pose import HumanAndPoseAnnotator
from robokudo.annotators.image_preprocessor import ImagePreprocessorAnnotator
from robokudo.annotators.query import QueryAnnotator
from robokudo.annotators.world_updating import WorldUpdatingAnnotator
from robokudo.annotators.seat_occupancy import (
    SeatOccupancyAnnotator,
    SeatQueryAnswerAnnotator,
)
from robokudo.annotators.world_seat_regions import WorldSeatRegionAnnotator
from robokudo.annotators.yolo_annotator import YoloAnnotator
from robokudo.behaviours.action_server_checks import ActionServerCheck
from robokudo.descriptors.camera_configs.config_hsr_ros2 import HsrRos2CameraConfig
from robokudo.descriptors.factories.cr_descriptor_factory import (
    CollectionReaderDescriptorFactory,
)
from robokudo.idioms import pipeline_init
from robokudo.pipeline import Pipeline

if TYPE_CHECKING:
    from py_trees.behaviour import Behaviour

# %% analysis engine


class AnalysisEngine(AnalysisEngineInterface):
    """
    Analysis engine answering queries for the seats in view of the HSR head camera and
    whether a human occupies them.
    """

    def name(self) -> str:
        """
        :return: The name identifier of this analysis engine
        """
        return "free_seat_detection"

    def implementation(self) -> Pipeline:
        """
        Create a pipeline that waits for a query, reads one camera image, takes the seat
        places of the world in view, detects chairs and humans, locates them in 3D,
        annotates every seat within reach with whether it is occupied and answers with
        the seats.

        Every query starts the seat detection, whatever it asks for.

        :return: The configured pipeline
        """
        hsr_config = CollectionReaderDescriptorFactory.create_descriptor(
            camera=HsrRos2CameraConfig.registry_name
        )

        human_descriptor = HumanAndPoseDescriptor()
        human_descriptor.parameters.global_with_depth = True

        sitting_descriptor = HumanSittingAnnotatorDescriptor()
        sitting_descriptor.parameters.knee_at_hip_height_is_sitting = True

        seq = Pipeline("FreeSeatDetectionPipeline")
        seq.add_children(
            [
                pipeline_init(),
                QueryAnnotator(),
                CollectionReaderAnnotator(descriptor=hsr_config),
                ImagePreprocessorAnnotator(name="ImagePreprocessor"),
                *self.chair_detection(),
                HumanAndPoseAnnotator(descriptor=human_descriptor),
                ClusterPositionAnnotator(),
                HumanStandingAnnotator(),
                HumanSittingAnnotator(descriptor=sitting_descriptor),
                WorldSeatRegionAnnotator(),
                SeatOccupancyAnnotator(),
                WorldUpdatingAnnotator(),
                SeatQueryAnswerAnnotator(),
                ActionServerCheck(),
            ]
        )
        return seq

    def chair_detection(self) -> list[Behaviour]:
        """
        :return: The behaviours detecting the chairs in the camera image, which become
            seats next to the seat places of the world.
        """
        yolo_descriptor = YoloDescriptor()
        yolo_descriptor.parameters.pretrained_model = "chairs.pt"
        yolo_descriptor.parameters.threshold = 0.4
        yolo_descriptor.parameters.precision_mode = True
        yolo_descriptor.parameters.ignored_class_names = [
            yolo_descriptor.parameters.person_class_name
        ]
        return [YoloAnnotator(descriptor=yolo_descriptor)]
