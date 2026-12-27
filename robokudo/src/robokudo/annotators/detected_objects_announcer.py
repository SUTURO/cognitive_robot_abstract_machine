"""Says the detected objects as one English sentence through the robot's voice."""

# %% imports
from __future__ import annotations

from dataclasses import dataclass, field
from robokudo.datastructures.annotator_descriptor import AnnotatorDescriptor
from robokudo.datastructures.annotator_parameters import AnnotatorParameters

from collections import Counter
from importlib.util import find_spec

from py_trees.common import Status
from rclpy.publisher import Publisher
from rosidl_runtime_py.utilities import get_message
from typing_extensions import Any

from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.exceptions import RobotVoiceMessagesUnavailable
from robokudo.types.annotation import Classification
from robokudo.types.scene import ObjectHypothesis
from semantic_digital_twin.adapters.ros.node_registry import ROSNodeRegistry
from semantic_digital_twin.robots.hsrb import HSRBSpeechEngine


# %% announcer
@dataclass(kw_only=True)
class DetectedObjectsAnnouncerParameters(AnnotatorParameters):
    """
    Parameters of the :class:`DetectedObjectsAnnouncer`.
    """

    queue_size: int = 10
    """
    Depth of the publisher's message queue.
    """


@dataclass(kw_only=True)
class DetectedObjectsAnnouncerDescriptor(
    AnnotatorDescriptor[DetectedObjectsAnnouncerParameters]
):
    """
    Configuration of the :class:`DetectedObjectsAnnouncer`.
    """

    parameters: DetectedObjectsAnnouncerParameters = field(
        default_factory=DetectedObjectsAnnouncerParameters.from_defaults
    )
    """
    The settings of :class:`DetectedObjectsAnnouncer`, starting from the application defaults.
    """


class DetectedObjectsAnnouncer(BaseAnnotator[DetectedObjectsAnnouncerDescriptor]):
    """Has the robot say a sentence such as "I see a cup and 2 bottles." naming
    the classified object hypotheses in the CAS."""

    def __init__(
        self,
        name: str = "DetectedObjectsAnnouncer",
        descriptor: DetectedObjectsAnnouncerDescriptor | None = None,
    ) -> None:
        """
        :param name: Name of the annotator in the behaviour tree.
        :param descriptor: Configuration, the default one if not given.
        """
        super().__init__(name=name, descriptor=descriptor)
        self.publisher: Publisher | None = None
        """Publisher of the sentences, created in :meth:`setup`."""
        self.voice_message_type: Any = None
        """Message class of the robot's speech engine, loaded in :meth:`setup`."""

    def setup(self, **kwargs: Any) -> bool:
        """Create the publisher to the robot's speech engine on the shared
        RoboKudo node, see :meth:`BaseAnnotator.setup`.

        :raises RobotVoiceMessagesUnavailable: If the robot's ROS workspace
            is not sourced.
        """
        message_type = HSRBSpeechEngine.message_type
        if find_spec(message_type.split("/")[0]) is None:
            raise RobotVoiceMessagesUnavailable(message_type=message_type)
        self.voice_message_type = get_message(message_type)
        self.publisher = (
            ROSNodeRegistry()
            .get()
            .create_publisher(
                self.voice_message_type,
                HSRBSpeechEngine.topic,
                self.descriptor.parameters.queue_size,
            )
        )
        return True

    def update(self) -> Status:
        """Have the robot say the sentence describing the detected objects in
        English.

        :return: SUCCESS after publishing.
        """
        sentence = self.describe_detected_objects()
        self.publisher.publish(
            HSRBSpeechEngine.create_message(
                message_class=self.voice_message_type, sentence=sentence
            )
        )
        self.feedback_message = sentence
        return Status.SUCCESS

    def describe_detected_objects(self) -> str:
        """
        :return: A sentence naming every detected class with its count, in the order
            the classes were first detected.
        """
        class_counts = Counter(
            annotation.classname.replace("_", " ")
            for hypothesis in self.get_cas().filter_annotations_by_type(
                type_to_include=ObjectHypothesis
            )
            for annotation in hypothesis.annotations
            if isinstance(annotation, Classification)
        )
        if not class_counts:
            return "I do not see any objects."

        phrases = [
            self._count_phrase(classname=classname, count=count)
            for classname, count in class_counts.items()
        ]
        if len(phrases) == 1:
            return f"I see {phrases[0]}."
        return f"I see {', '.join(phrases[:-1])} and {phrases[-1]}."

    def _count_phrase(self, *, classname: str, count: int) -> str:
        """
        :return: The class name with its English article or count, such as "an apple"
            or "2 bottles".
        """
        if count > 1:
            return f"{count} {classname}s"
        article = "an" if classname[0].lower() in "aeiou" else "a"
        return f"{article} {classname}"
