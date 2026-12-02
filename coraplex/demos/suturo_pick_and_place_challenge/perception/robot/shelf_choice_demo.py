"""
The real HSR stands before the shelf and looks at its shelf layers from the top down,
saying what stands on each and where, such as *Shelf 3 from the top has a milk ja pack
on the left.*, then says on which shelf layer it would put the muesli, as
:class:`shelf_ontology.ShelfMatch` chooses it.

Stand the HSR centered before the shelf, facing it. With the YOLO weights in the
``models`` folder of the perception demos, start Giskard, then RoboKudo and the demo
from this folder, with ROS 2 and the HSR workspace sourced::

    python -m robokudo.scripts.main _ae shelf_objects _ros_pkg perception_m1_robokudo
    python shelf_choice_demo.py
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from importlib.util import find_spec

from coraplex.perception import RoboKudoQuerying
from coraplex.plans.context_extensions import RobotAccess
from coraplex.plans.executors import PlanExecutor
from coraplex.robot_plans.actions.core.navigation import LookAtAction
from coraplex.robot_plans.actions.core.robot_body import (
    MoveTorsoAction,
    ParkArmsAction,
)
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from krrood_spatial_math.spatial_types import Pose
from robokudo.annotators.detected_objects_announcer import RobotVoiceInput
from robokudo.annotators.exceptions import RobotVoiceMessagesUnavailable
from robokudo_msgs.msg import ObjectDesignator
from rosidl_runtime_py.utilities import get_message
from semantic_digital_twin.datastructures.definitions import TorsoState
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bowl,
    Cup,
    Cutlery,
    Mug,
    Plate,
    Produce,
)
from semantic_digital_twin.world import World

from perception_m1_demo import SayWhatIsSeenDemonstration
from perception_m1_robokudo.annotators.located_objects_announcer import (
    HorizontalRegion,
    LocatedObject,
)
from perception_m1_robokudo.textured_objects import TexturedObject
from shelf_ontology import (
    BreakfastCereal,
    BreakfastMilk,
    Condiment,
    Drink,
    PantryFood,
    ShelfMatch,
    ShelfNeighbour,
    Snack,
)

# %% the categories of the detected classes


@dataclass(kw_only=True, frozen=True)
class ClassNameCategory:
    """
    The category in the ontology of the classes whose names begin alike.
    """

    class_name_prefixes: tuple[str, ...]
    """
    The beginnings of the names of the classes in :attr:`category`.
    """

    category: type[IsGraspable]
    """
    The category of the classes.
    """


class DetectedObjectCategory(Enum):
    """
    The categories in the ontology of the classes the YOLO model detects.
    """

    BREAKFAST_CEREAL = ClassNameCategory(
        class_name_prefixes=("cereal_", "muesli_"), category=BreakfastCereal
    )
    BREAKFAST_MILK = ClassNameCategory(
        class_name_prefixes=("milk_", "buttermilk_", "sojadrink_"),
        category=BreakfastMilk,
    )
    DRINK = ClassNameCategory(
        class_name_prefixes=("soda_", "juice_", "water_", "icetea_", "energy"),
        category=Drink,
    )
    SNACK = ClassNameCategory(
        class_name_prefixes=(
            "chips_",
            "candy_",
            "cracker_",
            "wafer_",
            "honeywafers_",
            "liquorice_",
            "marshmallow_",
            "trail_mix",
        ),
        category=Snack,
    )
    CONDIMENT = ClassNameCategory(
        class_name_prefixes=(
            "mayonnaise_",
            "mustard_",
            "ketchup_",
            "salt_",
            "seasalt_",
            "mill_salt",
            "oregano_",
            "sauce_",
        ),
        category=Condiment,
    )
    PANTRY_FOOD = ClassNameCategory(
        class_name_prefixes=(
            "tomatosoup_",
            "soup_",
            "corn_",
            "fish_tuna",
            "pottedmeat_",
            "sausage_",
            "vegetables_",
            "pasta_",
            "spaghetti_",
            "rice_",
            "sugar_",
            "pancakemix_",
            "gelatine_",
            "pudding_",
            "groundcoffee_",
            "cappuccinopowder_",
            "tea_",
            "teabag_",
            "sprinkles_",
        ),
        category=PantryFood,
    )
    PRODUCE = ClassNameCategory(
        class_name_prefixes=(
            "apple",
            "banana",
            "cucumber",
            "grapes",
            "lemon",
            "orange",
            "peach",
            "pear",
            "plum",
            "strawberry",
            "tangerine",
            "zucchini",
        ),
        category=Produce,
    )
    CUP = ClassNameCategory(class_name_prefixes=("cup_",), category=Cup)
    MUG = ClassNameCategory(class_name_prefixes=("mug_",), category=Mug)
    BOWL = ClassNameCategory(class_name_prefixes=("bowl_",), category=Bowl)
    PLATE = ClassNameCategory(class_name_prefixes=("plate_", "saucer_"), category=Plate)
    CUTLERY = ClassNameCategory(
        class_name_prefixes=("fork_", "knife_", "spoon_"), category=Cutlery
    )

    @classmethod
    def categorize(cls, *, class_name: str) -> type[IsGraspable]:
        """
        :param class_name: A class the YOLO model detects.
        :return: The category of ``class_name``, or :class:`IsGraspable` if no member
            names it.
        """
        return next(
            (
                member.value.category
                for member in cls
                if class_name.startswith(member.value.class_name_prefixes)
            ),
            IsGraspable,
        )


# %% the shelf layers


@dataclass(kw_only=True)
class ShelfLayerView:
    """
    A shelf layer of the cupboard, and how the robot raises its torso to look at it.
    """

    height: float
    """
    How high above the floor the top of the shelf layer lies, in meters.
    """

    torso_state: TorsoState
    """
    How far the robot raises its torso while it looks at the shelf layer.
    """


@dataclass(kw_only=True)
class SeenObjectPose:
    """
    An object RoboKudo answered with, and where it stands relative to the robot's base.
    """

    class_name: str
    """
    The class the YOLO model detects the object as.
    """

    robot_T_object: Pose
    """
    The pose of the object in the frame of the robot's base.
    """


@dataclass(kw_only=True)
class ShelfContents:
    """
    The objects the robot sees on one shelf layer.
    """

    shelf_number: int
    """
    Which shelf layer it is, counted from 1 at the top.
    """

    objects: list[LocatedObject]
    """
    The objects on the shelf layer, from left to right.
    """

    def describe(self, *, objects_said: int) -> str:
        """
        :param objects_said: How many objects the sentence names at most; the others
            it only counts.
        :return: A sentence naming the objects on the shelf layer from left to right and
            where they stand, such as "Shelf 1 from the top has a milk ja pack on the
            left and 2 more objects."
        """
        shelf = f"Shelf {self.shelf_number} from the top"
        if not self.objects:
            return f"{shelf} is empty."
        enumeration = LocatedObject.join_descriptions(
            located_objects=self.objects[:objects_said],
            unnamed_object_count=max(len(self.objects) - objects_said, 0),
        )
        return f"{shelf} has {enumeration}."

    def to_shelf_match(self, *, stored_category: type[IsGraspable]) -> ShelfMatch:
        """
        :param stored_category: The category of the object to put away.
        :return: How well the object to put away fits onto this shelf layer.
        """
        return ShelfMatch.from_neighbours(
            shelf_number=self.shelf_number,
            neighbours=[
                ShelfNeighbour(
                    spoken_name=shelf_object.spoken_class_name,
                    category=DetectedObjectCategory.categorize(
                        class_name=shelf_object.class_name
                    ),
                )
                for shelf_object in self.objects
            ],
            stored_category=stored_category,
        )


# %% the demonstration


@dataclass(kw_only=True)
class ShelfChoiceDemonstration(SayWhatIsSeenDemonstration):
    """
    The HSR parks its arm, looks at each shelf layer of :attr:`shelf_layers` from the
    top down, asks RoboKudo what it sees there and says it, then says onto which layer
    it would put :attr:`stored_class_name`, as :meth:`choose_shelf` finds.
    """

    ros_node_name: str = "hsr_shelf_choice_demo"
    """
    Name of the ROS node the demo registers.
    """

    stored_class_name: str = TexturedObject.MUESLI_VITALIS_BOX_NUTMIX
    """
    The class of the object the robot says where it would put.
    """

    shelf_layers: list[ShelfLayerView] = field(
        default_factory=lambda: [
            ShelfLayerView(height=0.10, torso_state=TorsoState.LOW),
            ShelfLayerView(height=0.54, torso_state=TorsoState.LOW),
            ShelfLayerView(height=1.06, torso_state=TorsoState.MID),
            ShelfLayerView(height=1.47, torso_state=TorsoState.HIGH),
        ]
    )
    """
    The shelf layers of the IKEA cupboard of the RoboCup lab, whose doors stay open,
    from the lowest up.
    """

    objects_said_per_shelf: int = 3
    """
    How many of the objects on a shelf layer the robot names at most; it only counts the
    others, which still count for :meth:`choose_shelf`.
    """

    shelf_width: float = 0.8
    """
    How wide the shelf layers are, in meters, split into thirds to say where an object
    stands; the robot stands centered before them.
    """

    look_height_above_shelf: float = 0.1
    """
    How high above a shelf layer the robot looks, where the objects on it are, in
    meters.
    """

    voice_queue_size: int = 10
    """
    How many sentences the publisher to the robot's speech engine keeps when it cannot
    send them right away.
    """

    voice_connection_timeout: float = 2.0
    """
    How long the robot waits for its speech engine to listen before it speaks, in
    seconds.
    """

    voice_connection_check_interval: float = 0.1
    """
    How often the robot checks whether its speech engine listens, in seconds.
    """

    def build_shelf_look_statechart(
        self, *, context: StatechartContext, shelf_layer: ShelfLayerView
    ) -> Statechart:
        """
        :param context: The context the statechart runs in.
        :param shelf_layer: The shelf layer the robot looks at.
        :return: The statechart parking the arm, moving the torso to the state of
            ``shelf_layer`` and looking at it, :attr:`look_target_distance` in front of
            the robot.
        """
        hsrb = context.require_extension(extension_type=RobotAccess).robot
        statechart = Statechart(context=context)
        statechart.add_node(
            node=Sequence(
                nodes=[
                    ParkArmsAction(arms=hsrb.all_arms),
                    MoveTorsoAction(torso_state=shelf_layer.torso_state),
                    LookAtAction(
                        look_target=Pose.from_xyz_rpy(
                            x=self.look_target_distance,
                            z=shelf_layer.height + self.look_height_above_shelf,
                            reference_frame=hsrb.root,
                        )
                    ),
                ]
            )
        )
        return statechart

    def perform_plan(self, world: World) -> None:
        """
        Unlike :meth:`SayWhatIsSeenDemonstration.perform_plan`, looks at each shelf
        layer from the top down, asks RoboKudo there and says what stands on it, then
        says :meth:`choose_shelf`.
        """
        querying = RoboKudoQuerying(ros_node=self.ros_node)
        all_shelf_contents = []
        for shelf_number, shelf_layer in enumerate(
            sorted(
                self.shelf_layers,
                key=lambda shelf_layer_view: shelf_layer_view.height,
                reverse=True,
            ),
            start=1,
        ):
            self.execute_statechart(
                world,
                lambda context, viewed=shelf_layer: self.build_shelf_look_statechart(
                    context=context, shelf_layer=viewed
                ),
            )
            shelf_contents = ShelfContents(
                shelf_number=shelf_number,
                objects=self.locate_shelf_objects(
                    world=world,
                    seen_objects=querying.ask(ObjectDesignator()),
                    shelf_height=shelf_layer.height,
                ),
            )
            self.say(
                sentence=shelf_contents.describe(
                    objects_said=self.objects_said_per_shelf
                )
            )
            all_shelf_contents.append(shelf_contents)
        self.say(
            sentence=self.choose_shelf(
                all_shelf_contents=all_shelf_contents
            ).explain_choice(
                stored_spoken_name=self.stored_class_name.replace("_", " ")
            )
        )

    def locate_shelf_objects(
        self,
        *,
        world: World,
        seen_objects: list[ObjectDesignator],
        shelf_height: float,
    ) -> list[LocatedObject]:
        """
        :param world: The world the robot is in.
        :param seen_objects: What RoboKudo answered with.
        :param shelf_height: How high above the floor the shelf layer lies.
        :return: The objects of ``seen_objects`` that stand on the shelf layer at
            ``shelf_height``, from left to right, each with the third of
            :attr:`shelf_width` it stands in; objects without a pose are left out.
        """
        [hsrb] = world.get_semantic_annotations_by_type(self.used_robot)
        seen_object_poses = [
            SeenObjectPose(
                class_name=seen_object.type,
                robot_T_object=world.transform(
                    RoboKudoQuerying.pose_in(world, seen_object.pose[0]), hsrb.root
                ),
            )
            for seen_object in seen_objects
            if seen_object.pose
        ]
        poses_on_shelf_from_left = sorted(
            (
                seen_object_pose
                for seen_object_pose in seen_object_poses
                if self.supporting_shelf_height(
                    height=float(seen_object_pose.robot_T_object.z)
                )
                == shelf_height
            ),
            key=lambda seen_object_pose: float(seen_object_pose.robot_T_object.y),
            reverse=True,
        )
        return [
            LocatedObject(
                class_name=seen_object_pose.class_name,
                region=HorizontalRegion.from_horizontal_fraction(
                    horizontal_fraction=0.5
                    - float(seen_object_pose.robot_T_object.y) / self.shelf_width
                ),
            )
            for seen_object_pose in poses_on_shelf_from_left
        ]

    def supporting_shelf_height(self, *, height: float) -> float | None:
        """
        :param height: How high above the floor an object's center is, in meters.
        :return: How high the shelf layer of :attr:`shelf_layers` the object stands
            on lies; ``None`` below the lowest.
        """
        return max(
            (
                shelf_layer.height
                for shelf_layer in self.shelf_layers
                if shelf_layer.height <= height
            ),
            default=None,
        )

    def choose_shelf(self, *, all_shelf_contents: list[ShelfContents]) -> ShelfMatch:
        """
        :param all_shelf_contents: The objects on each shelf layer.
        :return: The shelf layer whose objects fit :attr:`stored_class_name` best.
        """
        stored_category = DetectedObjectCategory.categorize(
            class_name=self.stored_class_name
        )
        return ShelfMatch.select_best(
            matches=[
                shelf_contents.to_shelf_match(stored_category=stored_category)
                for shelf_contents in all_shelf_contents
            ]
        )

    def say(self, *, sentence: str) -> None:
        """
        Logs ``sentence`` and has the robot say it in English.

        :param sentence: What the robot says.
        :raises RobotVoiceMessagesUnavailable: If the robot's ROS workspace is not
            sourced.
        """
        self.ros_node.get_logger().info(sentence)
        if find_spec(RobotVoiceInput.MESSAGE.split("/")[0]) is None:
            raise RobotVoiceMessagesUnavailable(message_type=RobotVoiceInput.MESSAGE)
        voice_message_type = get_message(RobotVoiceInput.MESSAGE)
        publisher = self.ros_node.create_publisher(
            voice_message_type, RobotVoiceInput.TOPIC, self.voice_queue_size
        )
        deadline = time.monotonic() + self.voice_connection_timeout
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(self.voice_connection_check_interval)
        message = voice_message_type()
        message.language = voice_message_type.ENGLISH
        message.sentence = sentence
        publisher.publish(message)


# %% running it


def main(
    executor_type: type[PlanExecutor] = ShelfChoiceDemonstration.executor_type,
) -> World:
    """
    Run the demonstration.

    :param executor_type: The executor running the plan, which decides whether it drives
        the real robot or simulates it.
    :return: The world the robot looked around in.
    """
    return ShelfChoiceDemonstration(executor_type=executor_type).run()


if __name__ == "__main__":
    main()
