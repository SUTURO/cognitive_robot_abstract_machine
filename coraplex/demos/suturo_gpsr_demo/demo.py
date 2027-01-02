"""
The HSR carries out the instructions of an operator in a simulated kitchen; see the
README for how to run it and what happens inside, and ``real_demo.py`` for the real
robot.

Start reading at :meth:`GpsrDemonstration.perform_plan`.
"""

from __future__ import annotations

# %% imports
import logging
import re
from argparse import ArgumentParser
from contextlib import closing
from dataclasses import dataclass, field, replace
from datetime import timedelta
from enum import StrEnum
from functools import partial
from itertools import groupby, pairwise
from pathlib import Path

import mujoco
import numpy
from coraplex.demonstrations import RobotDemonstration
from coraplex.perception import RoboKudoQuerying
from coraplex.plans.context_extensions import RobotAccess, StatementGrounding
from coraplex.plans.executors import (
    ForwardDrivingPlanExecutor,
    KinematicallySimulatedPlanExecutor,
)
from coraplex.plans.plan_transformation import PlanRewriting
from coraplex.robot_plans.actions.core.navigation import (
    GetReadyToDriveAction,
    LookAtAction,
    NavigateAction,
)
from coraplex.robot_plans.actions.core.robot_body import (
    ParkArmsAction,
    SetGripperAction,
)
from coraplex.robot_plans.actions.core.speech import TalkAction
from coraplex.robot_plans.plan_transformations import (
    DetectWithRoboKudo,
    GetReadyToDriveToPickUp,
    LiftHandAboveSupportBeforePickUp,
)
from coraplex.robot_plans.task_definitions import Carry, Command, Step
from coraplex.robot_plans.transformation_by_room import RoomVisitPlanner
from cramph.composites import Sequence
from cramph.context import StatechartContext
from cramph.statechart import Statechart
from cramph.threaded_nodes import FunctionCall
from cramspeech.execution.introduction import RobotIntroduction
from cramspeech.execution.named_world import NamedWorld
from cramspeech.execution.step_mapper import StepMapper
from cramspeech.inference.plan_model import PlanModel
from cramspeech.piper import Speaker
from cramspeech.planning_core.exceptions import PlanLanguageError
from cramspeech.planning_core.plan_language import (
    CloseStep,
    CommandPlan,
    CountObjectsStep,
    CountPeopleStep,
    FindObjectStep,
    FindOutStep,
    FindPersonStep,
    GiveStep,
    InstructionPlan,
    NavigateToLocationStep,
    NavigateToPersonStep,
    OpenStep,
    PersonReference,
    PickUpStep,
    PlaceStep,
    SayStep,
    SayToken,
)
from cramspeech.speech_detection import SpeechDetector
from cramspeech.speech_recognizer import SpeechRecognizer
from cramspeech.transcription import Transcript
from giskardpy.motion_statechart.monitors.sensor_monitors import PassageClear
from huggingface_hub import hf_hub_download
from krrood.entity_query_language.verbalization.morphology import plural, singular
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
    Pose3Dimensional,
)
from krrood_spatial_math.spatial_types_2_dimensional import Pose2Dimensional
from robokudo.analysis_engine_process import AnalysisEngineModule, AnalysisEngineProcess
from robokudo.io.simulated_camera import RoboKudoSimulatedPerception
from semantic_digital_twin.adapters.multi_sim import MujocoSim
from semantic_digital_twin.adapters.package_resolver import (
    CompositePathResolver,
    PackageUriResolver,
    SearchPathFileResolver,
)
from semantic_digital_twin.adapters.urdf import URDFParser
from semantic_digital_twin.collision_checking.collision_rules import (
    AllowCollisionBetweenGroups,
)
from semantic_digital_twin.datastructures.definitions import GripperState
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.predefined_maps.kitchen_environment import KitchenEnvironment
from semantic_digital_twin.reasoning.queries import (
    closest_object_in_a_room,
    find_the_room_of_an_object,
)
from semantic_digital_twin.robots.hsrb import HSRB
from semantic_digital_twin.semantic_annotations.mixins import IsGraspable
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Bottle,
    Bowl,
    Bread,
    Cereal,
    Cup,
    Floor,
    Human,
    Knife,
    Milk,
    Room,
    Spoon,
)
from semantic_digital_twin.specifications.connections import Connection6DoFSpecification
from semantic_digital_twin.specifications.kinematic_structure_entities import (
    BodySpecification,
)
from semantic_digital_twin.specifications.robots import RobotSpecification
from semantic_digital_twin.specifications.worlds import WorldSpecification
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.contact import ContactParameters
from semantic_digital_twin.world_description.geometry import Color
from semantic_digital_twin.world_description.world_entity import PositionServo
from typing_extensions import TYPE_CHECKING, Callable, Iterator, Self

if TYPE_CHECKING:
    from threading import Event

    from coraplex.perception import RoboKudoQuery
    from coraplex.plans.executors import PlanExecutor, PlanOutcome
    from cramph.context import ContextExtension
    from cramph.node import StatechartNode
    from cramspeech.planning_core.plan_language import PlanStep
    from krrood.entity_query_language.query.match import Match
    from robokudo_msgs.msg import ObjectDesignator
    from semantic_digital_twin.robots.robot_parts import AbstractRobot
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification,
    )
    from semantic_digital_twin.world import World

logger = logging.getLogger(__name__)


# %% the scene
class FurnitureName(StrEnum):
    """
    The furniture of the kitchen that the scene changes.
    """

    COUNTER_TOP = "counter_top"
    KITCHEN_ISLAND = "sideboard"
    COFFEE_TABLE = "coffee_table"
    DESK = "desk"
    COOKING_TABLE = "cooking_table"
    CUPBOARD = "cupboard"


class SceneFile(StrEnum):
    """
    The models of the objects and people, in the coraplex resources or a ROS package.
    """

    BOTTLE = "package://iai_objects/objects/Static_CokeBottle.stl"
    BOWL = "package://iai_objects/objects/bowl.stl"
    BREAD = "package://iai_objects/objects/bread.stl"
    CEREAL = "objects/cereal_box.glb"
    CUP = "package://iai_objects/objects/jeroen_cup.stl"
    KNIFE = "package://iai_objects/objects/big-knife.stl"
    MILK = "objects/milk_carton.glb"
    SPOON = "package://iai_objects/objects/spoon.stl"
    HUMAN = "objects/human/human.urdf"

    @property
    def path(self) -> str:
        """
        :return: Where the file is read from.
        """
        resources = SearchPathFileResolver(
            root_directories=[str(Path(__file__).resolve().parents[2] / "resources")]
        )
        return CompositePathResolver(
            resolvers=[resources, PackageUriResolver()]
        ).resolve(uri=self.value)

    def object_specification(
        self,
        *,
        annotation_type: type[IsGraspable],
        mesh_height: float = 0.0,
        color: Color | None = None,
    ) -> SemanticAnnotationWithRootSpecification:
        """
        :param mesh_height: How high the mesh lies in the frame of the object, whose
            origin has to be in its middle, since RoboKudo reports the middle.
        :return: The specification of a loose object, named after the member.
        """
        name = self._name_.lower()
        return annotation_type.get_annotation_specification(
            name=name,
            root_specification=BodySpecification.mesh(
                name=name,
                filename=self.path,
                color=color,
                origin=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                    z=mesh_height
                ),
                connection_specification=Connection6DoFSpecification(),
            ),
        )


class PlanModelSource(StrEnum):
    """
    The Hugging Face repository and weights file of the default plan model.
    """

    REPOSITORY = "wijan/better-plan-v2"
    FILENAME = "plan_model_q4_k_m.gguf"


class CommandLineOption(StrEnum):
    """
    The command-line arguments accepted by this demonstration.
    """

    INSTRUCTIONS = "instructions"
    MICROPHONE = "--microphone"
    WITHOUT_WINDOWS = "--without-windows"


class ExampleInstruction(StrEnum):
    """
    What the operator asks for if nobody writes or says anything else, worded like the
    `official generator <https://github.com/RoboCupAtHome/CommandGenerator>`_ does.
    """

    TIDY_UP_AND_COUNT = (
        "Take a cereal from the cooking table and throw it in the trash, then tell me "
        "how many cups there are on the desk."
    )
    PUT_AWAY_AND_GREET = (
        "Take a cup from the desk and place it on the cupboard, then greet Robin in the "
        "living room and say the time."
    )
    FIND_BIGGEST_OBJECT = "Tell me what is the biggest object on the coffee table."
    SEARCH_AND_BRING = "Find a milk in the kitchen then take it and bring it to me."


# %% stored speech
@dataclass(kw_only=True)
class StoredSpeech(SpeechRecognizer):
    """
    Hears stored sentences instead of a microphone, such as instructions somebody wrote.
    """

    sentences: list[str]
    """
    What is said, in order.
    """

    @classmethod
    def from_tasks(cls, *, tasks: list[str]) -> Self:
        """
        :return: The speech of an operator who agrees to every task the robot repeats.
        """
        return cls(
            sentences=[said for task in tasks for said in (task, AgreeingWord.YES)]
        )

    def hear_utterances(
        self, *, stop_requested: Event | None = None
    ) -> Iterator[Transcript]:
        """
        Differs from :meth:`SpeechRecognizer.hear_utterances` in hearing
        :attr:`sentences`.
        """
        for sentence in self.sentences:
            if stop_requested is not None and stop_requested.is_set():
                return
            yield Transcript(text=sentence)


# %% the dialog with the operator
class AgreeingWord(StrEnum):
    """
    Words with which an operator agrees.
    """

    YES = "yes"
    YEAH = "yeah"
    YEP = "yep"
    SURE = "sure"
    OK = "ok"
    OKAY = "okay"
    CORRECT = "correct"
    RIGHT = "right"
    EXACTLY = "exactly"


class RefusingWord(StrEnum):
    """
    Words with which an operator refuses, which outweigh any :class:`AgreeingWord` in
    the same answer.
    """

    NO = "no"
    NOPE = "nope"
    NOT = "not"
    WRONG = "wrong"
    INCORRECT = "incorrect"


def read_words(*, sentence: str) -> list[str]:
    """
    :return: The words in lower case, with a contraction such as "isn't" as two words.
    """
    return re.findall(r"\w+", re.sub(r"n['’]t\b", " not", sentence.casefold()))


def is_agreement(*, answer: str, longest_agreement: int = 5) -> bool | None:
    """
    :param longest_agreement: How many words an answer that agrees has at most, since a
        longer one, such as "Take the cup on the right", is rather a task.
    :return: Whether the operator agrees, or ``None`` if the answer is neither.
    """
    words = read_words(sentence=answer)
    if not set(words).isdisjoint(RefusingWord):
        return False
    if len(words) <= longest_agreement and not set(words).isdisjoint(AgreeingWord):
        return True
    return None


def is_task(*, sentence: str) -> bool:
    """
    :return: Whether the sentence holds more than words that agree or refuse.
    """
    return not set(read_words(sentence=sentence)) <= {*AgreeingWord, *RefusingWord}


class TaskPosition(StrEnum):
    """
    The tasks the robot asks for before it starts, in order.
    """

    FIRST = "first"
    SECOND = "second"
    THIRD = "third"


class DialogSentence(StrEnum):
    """
    What the robot says to get its tasks, with format fields for what it fills in.
    """

    OFFER_HELP = (
        "How can I help you? Please tell me three tasks, one after the other. I will "
        "repeat each one."
    )
    NEXT_TASK = "What is the {position} task?"
    REPEAT_TASK = "I understood: {task} Is that correct?"
    TASK_MISUNDERSTOOD = "Sorry, please say the task again."
    ANSWER_MISUNDERSTOOD = "Please say yes or no."
    SKIP_TASK = (
        "Unfortunately, I cannot understand the {position} task. Let us rather continue "
        "with the next one, so that I can take care of everything else for you."
    )
    SKIP_LAST_TASK = (
        "Unfortunately, I cannot understand the {position} task. That was the last one."
    )
    PLANNING = "Thank you. One moment, I am planning."


@dataclass(kw_only=True)
class TaskDialog:
    """
    Asks an operator for tasks and repeats each, so that misunderstandings show.
    """

    transcripts: Iterator[Transcript]
    """
    What the operator says, which ends once nobody speaks any more.
    """

    say: Callable[[str], None]
    """
    Has the robot say a sentence without hearing itself.
    """

    attempts_per_question: int = 2
    """
    How often the robot tries to understand a task, and the answer whether it did.
    """

    is_over: bool = field(init=False, default=False)
    """
    Whether nobody speaks any more.
    """

    def ask_for_tasks(self) -> list[str | None]:
        """
        :return: A task per :class:`TaskPosition`, ``None`` for one that the robot did
            not understand, or fewer if nobody speaks any more.
        """
        self.say(DialogSentence.OFFER_HELP)
        tasks = []
        *_, last_position = TaskPosition
        for position in TaskPosition:
            task = self.ask_for_task(position=position)
            if self.is_over:
                break
            if task is None:
                skipping = (
                    DialogSentence.SKIP_LAST_TASK
                    if position is last_position
                    else DialogSentence.SKIP_TASK
                )
                self.say(skipping.format(position=position))
            tasks.append(task)
        if any(tasks):
            self.say(DialogSentence.PLANNING)
        return tasks

    def ask_for_task(self, *, position: TaskPosition) -> str | None:
        """
        :return: The task the operator agreed to, or ``None`` if there is none.
        """
        question = DialogSentence.NEXT_TASK.format(position=position)
        for _ in range(self.attempts_per_question):
            task = self.ask_question(question=question)
            if task is None:
                return None
            if is_task(sentence=task) and self.ask_for_agreement(task=task):
                return task
            question = DialogSentence.TASK_MISUNDERSTOOD
        return None

    def ask_for_agreement(self, *, task: str) -> bool:
        """
        :return: Whether the operator agrees that this is the task.
        """
        question = DialogSentence.REPEAT_TASK.format(task=task)
        for _ in range(self.attempts_per_question):
            answer = self.ask_question(question=question)
            if answer is None:
                return False
            agrees = is_agreement(answer=answer)
            if agrees is not None:
                return agrees
            question = DialogSentence.ANSWER_MISUNDERSTOOD
        return False

    def ask_question(self, *, question: str) -> str | None:
        """
        :return: The next thing the operator says, or ``None`` if nobody speaks any more.
        """
        self.say(question)
        logger.info("Listening")
        answer = next(self.transcripts, None)
        self.is_over = answer is None
        return None if answer is None else answer.text


# %% completing the steps of a plan
def add_return_to_operator(
    *, plan: InstructionPlan, instruction: str, operator_word: str = "me"
) -> InstructionPlan:
    """
    :param operator_word: How operators speak of themselves if they want something.
    :return: The plan, leading back to an operator who says so before it ends or reports
        something, if its last command goes to nobody.
    """
    *commands, last_command = plan.commands
    steps = list(last_command.steps)
    person_steps = (NavigateToPersonStep, FindPersonStep, GiveStep)
    goes_to_somebody = any(isinstance(step, person_steps) for step in steps)
    if goes_to_somebody or operator_word not in read_words(sentence=instruction):
        return plan
    steps.insert(
        len(steps) - isinstance(steps[-1], SayStep),
        NavigateToPersonStep(person=PersonReference.OPERATOR),
    )
    return InstructionPlan(commands=(*commands, CommandPlan(steps=tuple(steps))))


def replace_unnamed_furniture_by_its_room(
    *, plan: InstructionPlan, instruction: str, named_world: NamedWorld
) -> InstructionPlan:
    """
    :return: The plan, looking for an object in the whole room where the plan leads to
        furniture that the instruction does not name.
    """
    commands = []
    for command in plan.commands:
        steps = list(command.steps)
        for index, (step, next_step) in enumerate(pairwise(command.steps)):
            if not isinstance(step, NavigateToLocationStep) or not isinstance(
                next_step, FindObjectStep
            ):
                continue
            furniture = named_world.locations.get(step.location)
            if (
                furniture is None
                or isinstance(furniture, Room)
                or any(
                    re.search(rf"\b{re.escape(name)}\b", instruction.casefold())
                    for name in named_world.get_names(entity=furniture)
                )
            ):
                continue
            room_identifier = named_world.get_identifier(
                entity=named_world.get_room(identifier=step.location)
            )
            steps[index] = NavigateToLocationStep(location=room_identifier)
        commands.append(CommandPlan(steps=tuple(steps)))
    return InstructionPlan(commands=tuple(commands))


# %% reporting to the operator
def introduce_answers(
    *,
    introduction: RobotIntroduction,
    command: CommandPlan,
    position: TaskPosition | None,
) -> RobotIntroduction:
    """
    :param position: Which of several tasks this is, ``None`` for the only one.
    :return: The introduction, whose answers tell what they are the answer to.
    """
    answer = "the answer is {answer}"
    for step in command.steps:
        match step:
            case CountObjectsStep():
                objects = plural(singular(step.object_name))
                answer = f"the number of {objects} is {{answer}}"
            case FindObjectStep() if step.superlative is not None:
                answer = f"the {step.superlative} {step.object_name} is the {{answer}}"
            case CountPeopleStep():
                answer = f"the number of {step.person} is {{answer}}"
            case FindOutStep():
                answer = f"the {step.feature} of the {step.person} is {{answer}}"
    if position is None:
        return replace(introduction, answer=f"{answer[0].upper()}{answer[1:]}.")
    return replace(
        introduction,
        answer=f"For the {position} task, {answer}.",
        missing_answer=f"For the {position} task: {introduction.missing_answer}",
    )


# %% the steps of a command by room
@dataclass(kw_only=True, eq=False)
class StayInRoom(Step):
    """
    Consecutive steps of one command that the robot carries out in the same room.
    """

    plan_steps: list[PlanStep]
    """
    The steps in the order the robot carries them out.
    """

    mapper: StepMapper
    """
    Turns the steps of the command into actions once the robot gets to them.
    """

    @staticmethod
    def find_carries(*, stays: list[StayInRoom]) -> list[Carry]:
        """
        :param stays: The stays of one command, in order.
        :return: What is carried, up to the last stay unless it is put down or given to
            somebody before.
        """
        carries = []
        for stay in stays:
            for step in stay.plan_steps:
                if isinstance(step, PickUpStep):
                    carries.append(Carry(pick_up=stay, put_down=stays[-1]))
                if isinstance(step, (PlaceStep, GiveStep)) and carries:
                    carries[-1].put_down = stay
        return carries


# %% looking up objects
@dataclass(kw_only=True)
class LookupStepMapper(StepMapper):
    """
    Looks up in the world where an object is if the plan names the furniture it is on,
    as in "Take a cup from the desk", and lets the camera search a room for it.

    .. warning:: An object looked up has to stand where the world says, since no camera
        checks it.
    """

    def create_search(
        self, *, step: FindObjectStep
    ) -> list[StatechartNode | Match] | SayToken:
        """
        Differs from :meth:`StepMapper.create_search` in only looking at the closest
        such object on the furniture the plan named last and telling where it is, unless
        it is in the hand, inside the furniture or to be compared with others.
        """
        location = self.location_identifier
        if (
            isinstance(self.named_world.locations[location], Room)
            or step.superlative is not None
            or self.holds(words=step.object_name)
        ):
            return super().create_search(step=step)
        matches = self.named_world.find_objects(
            words=step.object_name, location_identifier=location
        )
        nearest_first = closest_object_in_a_room(
            main_body=self.robot.root,
            object_type=IsGraspable,
            room_type=type(self.named_world.get_room(identifier=location)),
        )
        item = next(
            (item for item in nearest_first.evaluate() if item in matches), None
        )
        if item is None or self.named_world.is_object_enclosed(item=item):
            return super().create_search(step=step)
        self.found_object = item
        label = self.named_world.get_label(entity=item)
        room = self.named_world.get_label(
            entity=find_the_room_of_an_object(semantic_annotation=item)
        )
        furniture = self.named_world.get_label(
            entity=self.named_world.locations[location]
        )
        return [
            LookAtAction(
                look_target=Pose3Dimensional(reference_frame=item.root),
                camera=self.camera,
            ),
            TalkAction(sentence=f"The {label} is in the {room}, on the {furniture}."),
        ]


# %% holding an object without attaching it
@dataclass(kw_only=True)
class FrictionStepMapper(LookupStepMapper):
    """
    Turns plan steps into actions of a robot in MuJoCo, where the fingers hold an object
    by friction alone, so that it is attached to no hand.
    """

    @property
    def held_object(self) -> IsGraspable | None:
        """
        Differs from :meth:`StepMapper.held_object` in finding what the hand encloses.
        """
        enclosed_bodies = self.arm.end_effector.enclosed_bodies
        return next(
            (item for item in self.named_world.objects if item.root in enclosed_bodies),
            None,
        )


# %% the demonstration
@dataclass(kw_only=True)
class GpsrDemonstration(RobotDemonstration):
    """
    The HSR carries out the instructions of an operator in the kitchen environment.
    """

    plan_model: PlanModel = field(
        default_factory=lambda: PlanModel(
            model_path=Path(
                hf_hub_download(
                    repo_id=PlanModelSource.REPOSITORY,
                    filename=PlanModelSource.FILENAME,
                )
            )
        )
    )
    """
    Writes the plan for an instruction.
    """

    recognizer: SpeechRecognizer = field(
        default_factory=lambda: StoredSpeech.from_tasks(tasks=list(ExampleInstruction))
    )
    """
    Hears what the operator asks for, one instruction after the other.
    """

    speaker: Speaker | None = field(default_factory=Speaker)
    """
    Says what the robot says out loud on this computer, ``None`` to only log it.
    """

    mapper_type: type[StepMapper] = FrictionStepMapper
    """
    Turns the steps of the plans into actions.
    """

    introduction: RobotIntroduction = field(
        default_factory=lambda: RobotIntroduction(
            greeting="Hello, I am Toya.",
            about_myself=(
                "I am Toya, the household robot of team SUTURO from the University "
                "of Bremen."
            ),
            team_name="My team is called SUTURO.",
            team_country="My team is from Germany.",
            team_affiliation="My team is from the University of Bremen.",
        )
    )
    """
    What the robot says about itself and its team.
    """

    robot_start: Pose3Dimensional = field(
        default_factory=lambda: Pose3Dimensional.from_xyz_rpy(x=-1.0)
    )
    """
    Where the robot starts: outside, facing the entrance.
    """

    doorway_x: float = -0.145
    """
    Where the middle of the entrance is in the kitchen, in meters.
    """

    doorway_clearance: float = 0.3
    """
    What an open door leaves free beside and behind :attr:`doorway_x`, in meters.
    """

    entry_goal_x: float = 0.6
    """
    Where the robot stops in the kitchen once it drove in, in meters.
    """

    people: dict[str, Pose3Dimensional] = field(
        default_factory=lambda: {
            PersonReference.OPERATOR: Pose3Dimensional.from_xyz_rpy(
                x=4.63, y=-1.135, yaw=numpy.pi
            ),
            "Robin": Pose3Dimensional.from_xyz_rpy(x=0.3, y=3.0),
        }
    )
    """
    Where everybody stands, by what plans call them, looking along the x axis.
    """

    objects: dict[FurnitureName, list[SemanticAnnotationWithRootSpecification]] = field(
        default_factory=lambda: {
            FurnitureName.DESK: [
                SceneFile.CUP.object_specification(
                    annotation_type=Cup, mesh_height=-0.08
                )
            ],
            FurnitureName.COFFEE_TABLE: [
                SceneFile.BOWL.object_specification(
                    annotation_type=Bowl,
                    color=Color.from_red_green_blue(red=0.2, green=0.45, blue=0.75),
                ),
                SceneFile.BOTTLE.object_specification(
                    annotation_type=Bottle,
                    mesh_height=-0.146,
                    color=Color.from_red_green_blue(red=0.35, green=0.1, blue=0.08),
                ),
            ],
            FurnitureName.COOKING_TABLE: [
                SceneFile.CEREAL.object_specification(annotation_type=Cereal),
            ],
            FurnitureName.COUNTER_TOP: [
                SceneFile.KNIFE.object_specification(
                    annotation_type=Knife,
                    color=Color.from_red_green_blue(red=0.45, green=0.47, blue=0.5),
                ),
            ],
            FurnitureName.KITCHEN_ISLAND: [
                SceneFile.SPOON.object_specification(
                    annotation_type=Spoon,
                    color=Color.from_red_green_blue(red=0.45, green=0.47, blue=0.5),
                ),
                SceneFile.BREAD.object_specification(
                    annotation_type=Bread,
                    color=Color.from_red_green_blue(red=0.72, green=0.45, blue=0.2),
                ),
                SceneFile.MILK.object_specification(annotation_type=Milk),
            ],
        }
    )
    """
    The objects in the scene, by the name of the surface they are spread along.
    """

    used_robot: type[AbstractRobot] = HSRB
    """
    The robot of the demonstration.
    """

    ros_node_name: str = "suturo_gpsr_demo"
    """
    The name of the ROS node of this demonstration.
    """

    executor_type: type[PlanExecutor] = ForwardDrivingPlanExecutor
    """
    Performs the plans in MuJoCo, driving the base the way it faces.
    """

    scene_joints_movable: bool = False
    """
    Whether the doors and drawers of the kitchen can move.
    """

    collision_avoidance: bool = True
    """
    Whether the motions of the robot keep clear of the furniture.
    """

    simulation_time_per_action: timedelta | None = timedelta(seconds=120)
    """
    The simulated time each action adds to what a step may take, enough for any drive.
    """

    # %% scene

    def scene_specification(self) -> WorldSpecification:
        return WorldSpecification(world_source=KitchenEnvironment())

    def robot_specification(self) -> RobotSpecification:
        return RobotSpecification(
            semantic_annotation_type=self.used_robot,
            odometry_T_robot_start=self.robot_start.to_coordinate_change(),
        )

    def is_scene_populated(self, *, world: World) -> bool:
        return bool(
            world.get_semantic_annotations_by_type(semantic_annotation_type=Human)
        )

    def populate_scene(self, *, world: World) -> None:
        """
        Differs from :meth:`RobotDemonstration.populate_scene` in taking the doors off
        the cupboard, adding :attr:`objects` and :attr:`people`, and letting a gripper
        hold every graspable object by friction.
        """
        self.remove_cupboard_doors(world=world)
        self.spawn_objects(world=world)
        for name, pose in self.people.items():
            self.spawn_human(name=name, pose=pose, world=world)
        ContactParameters.create_for_grasped_object().apply_to(
            bodies=[
                item.root
                for item in world.get_semantic_annotations_by_type(
                    semantic_annotation_type=IsGraspable
                )
            ]
        )

    def build_simulation(
        self, *, world: World, impedance_ratio: float = 10, no_slip_iterations: int = 10
    ) -> MujocoSim:
        """
        Differs from :meth:`RobotDemonstration.build_simulation` in holding objects
        between the fingers by friction.

        :param impedance_ratio: How much harder sliding is than pressing in.
        :param no_slip_iterations: Passes removing the slip that soft contacts leave.
        """
        return MujocoSim(
            world=world,
            headless=self.headless,
            cone=mujoco.mjtCone.mjCONE_ELLIPTIC,
            impratio=impedance_ratio,
            noslip_iterations=no_slip_iterations,
            integrator=mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
        )

    @staticmethod
    def remove_cupboard_doors(*, world: World) -> None:
        """
        Take the doors off the cupboard, so that the robot reaches its shelves.
        """
        cupboard = world.get_semantic_annotation_by_name(name=FurnitureName.CUPBOARD)
        with world.modify_world():
            for door in list(cupboard.doors):
                cupboard.remove(part=door)
                for annotation in (door.handle, door.entry_way, door):
                    world.remove_semantic_annotation(semantic_annotation=annotation)
                world.remove_branch_from_world(root=door.root)

    def spawn_objects(self, *, world: World) -> None:
        """
        Spread the objects of each surface evenly along its longer side.
        """
        for surface_name, specifications in self.objects.items():
            surface_box = (
                world.get_body_by_name(name=surface_name)
                .collision.bounding_box_collection_in_frame(reference_frame=world.root)
                .bounding_box()
            )
            middle, size = surface_box.center, surface_box.scale
            along_x = size.x > size.y
            for index, specification in enumerate(specifications, start=1):
                placed = specification.spawn(world=world)
                object_box = placed.root.collision.bounding_box_collection_in_frame(
                    reference_frame=placed.root
                ).bounding_box()
                share = index / (len(specifications) + 1) - 0.5
                shift = share * max(size.x, size.y)
                placed.root.parent_connection.origin = (
                    HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                        x=middle.x + (shift if along_x else 0.0),
                        y=middle.y + (0.0 if along_x else shift),
                        z=surface_box.max_z - object_box.min_z,
                        reference_frame=world.root,
                    )
                )

    @staticmethod
    def spawn_human(*, name: str, pose: Pose3Dimensional, world: World) -> None:
        """
        Add the model of a human to a world, annotated as a :class:`Human` of the name.
        """
        model_file = Path(SceneFile.HUMAN.path)
        human_world = URDFParser.from_file(
            file_path=model_file.name,
            prefix=name,
            path_resolver=SearchPathFileResolver(
                root_directories=[str(model_file.parent)]
            ),
        ).create_world()
        human_root = human_world.root
        connection = FixedConnection(
            parent=world.root,
            child=human_root,
            parent_T_connection_expression=pose.to_coordinate_change(),
        )
        world.merge_world(other=human_world, root_connection=connection)
        with world.modify_world():
            world.add_semantic_annotation(
                semantic_annotation=Human(name=PrefixedName(name=name), root=human_root)
            )

    def build_context_extensions(self, *, world: World) -> list[ContextExtension]:
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        transformations = [
            GetReadyToDriveToPickUp(),
            LiftHandAboveSupportBeforePickUp(),
        ]
        if self.simulated_perception is not None:
            transformations.append(DetectWithRoboKudo())
        return [
            RobotAccess(robot=robot),
            StatementGrounding(),
            PlanRewriting(transformations=transformations),
        ]

    def acquire_world(self) -> World:
        """
        Differs from :meth:`RobotDemonstration.acquire_world` in ignoring collisions
        between the robot and floors or graspable objects.
        """
        world = super().acquire_world()
        ignored_bodies = [
            item.root
            for annotation_type in (Floor, IsGraspable)
            for item in world.get_semantic_annotations_by_type(
                semantic_annotation_type=annotation_type
            )
        ]
        with world.modify_world():
            world.collision_manager.add_ignore_collision_rule(
                rule=AllowCollisionBetweenGroups(
                    body_group_a=world.robot_bodies_with_collision,
                    body_group_b=ignored_bodies,
                )
            )
        return world

    def build_statechart(self, *, context: StatechartContext) -> Statechart:
        return Statechart(context=context)

    # %% instructions

    def perform_plan(self, *, world: World) -> None:
        """
        Differs from :meth:`RobotDemonstration.perform_plan` in entering through the
        door, driving to the operator, asking for several tasks there and carrying them
        out together, until nobody speaks to :attr:`recognizer` any more.
        """
        self.enter_once_the_door_is_open(world=world)
        self.drive_to_operator(world=world)
        with closing(self.recognizer.hear_utterances()) as transcripts:
            while tasks := self.ask_for_tasks(transcripts=transcripts, world=world):
                with self.recognizer.microphone.mute():
                    self.perform_instructions(instructions=tasks, world=world)
                    self.drive_to_operator(world=world)

    def enter_once_the_door_is_open(self, *, world: World) -> None:
        """
        Wait until the lidar sees through the entrance, then drive in.

        A robot that is in a room already, as after a restart, stays where it is.

        :raises PlanFailure: If the robot did not get in.
        """
        [robot] = world.get_semantic_annotations_by_type(
            semantic_annotation_type=self.used_robot
        )
        if find_the_room_of_an_object(semantic_annotation=robot) is not None:
            return
        scene_root = world.get_body_by_name(
            name=FurnitureName.DESK
        ).parent_kinematic_structure_entity
        left, right = (
            Point3Dimensional(x=self.doorway_x, y=y, reference_frame=scene_root)
            for y in (self.doorway_clearance, -self.doorway_clearance)
        )
        door_is_open = PassageClear(
            lidar=robot.mobile_base.lidar,
            passage_start=left,
            passage_end=right,
            tolerance=self.doorway_clearance,
        )
        drive_in = NavigateAction(
            planar_goal_pose=Pose2Dimensional.from_xy_yaw(
                x=self.entry_goal_x, y=0.0, yaw=0.0, reference_frame=scene_root
            )
        )
        self.attempt_actions(
            actions=[
                GetReadyToDriveAction(camera=robot.get_default_camera()),
                ParkArmsAction(arms=robot.all_arms),
                door_is_open,
                drive_in,
            ],
            world=world,
        ).raise_if_failed()

    def ask_for_tasks(
        self, *, transcripts: Iterator[Transcript], world: World
    ) -> list[str | None]:
        """
        Ask the operator what to do, expecting the names of what is in the world.

        :return: The tasks as :meth:`TaskDialog.ask_for_tasks` returns them.
        """
        mapper = self.create_mapper(world=world)
        named_world = mapper.named_world
        names = [
            named_world.get_label(entity=entity)
            for entity in (
                *named_world.objects,
                *(room.floor for room in named_world.rooms),
                *named_world.furniture,
                *named_world.rooms,
            )
        ]
        self.recognizer.transcriber.hotwords = list(dict.fromkeys(names))

        def say(sentence: str) -> None:
            """
            :param sentence: What the robot says without hearing itself. Its angle
                brackets are left out, since they mark placeholders in a plan.
            """
            text = sentence.translate(str.maketrans("", "", "<>"))
            with self.recognizer.microphone.mute():
                self.perform_step(step=SayStep(text=text), mapper=mapper)

        return TaskDialog(transcripts=transcripts, say=say).ask_for_tasks()

    def drive_to_operator(self, *, world: World, look_limit: int = 5) -> None:
        """
        Drive to the front of the operator, and look for them until they are there.

        :param look_limit: How often to look before the robot goes on anyway.
        """
        for _ in range(look_limit):
            excuse = self.perform_step(
                step=NavigateToPersonStep(person=PersonReference.OPERATOR),
                mapper=self.create_mapper(world=world),
            )
            if excuse is None:
                return
            logger.warning("The operator is not there yet")

    def create_mapper(self, *, world: World) -> StepMapper:
        """
        :return: A step mapper for one command, starting where the robot is.
        """
        return self.mapper_type(
            context=StatechartContext.with_extensions(
                world=world, extensions=self.build_context_extensions(world=world)
            ),
            operator=world.get_semantic_annotation_by_name(
                name=PersonReference.OPERATOR
            ),
            introduction=self.introduction,
            asks_robokudo_for_people=not issubclass(
                self.executor_type, KinematicallySimulatedPlanExecutor
            ),
        )

    def perform_instructions(
        self, *, instructions: list[str | None], world: World
    ) -> None:
        """
        Carry out the commands of all instructions in as few room visits as possible,
        leaving out the rest of a command once a step of it cannot be done.

        :param instructions: At most one per :class:`TaskPosition`, ``None`` for one
            that the robot did not understand.
        """
        commands = []
        positions = TaskPosition if len(instructions) > 1 else [None]
        for position, instruction in zip(positions, instructions):
            if instruction is None:
                continue
            logger.info("Instruction: %s", instruction)
            plan = self.build_instruction_plan(instruction=instruction, world=world)
            if plan is not None:
                commands += self.split_by_room(
                    plan=plan, instruction=instruction, position=position, world=world
                )
        if not commands:
            return
        given_up = set()
        for room_visit in RoomVisitPlanner().transform_plan_by_rooms(commands=commands):
            logger.info("Room visit: %s", room_visit.room.__name__)
            for stay in room_visit.steps:
                [command] = [command for command in commands if stay in command.steps]
                if command not in given_up and not self.perform_stay(stay=stay):
                    given_up.add(command)

    def build_instruction_plan(
        self, *, instruction: str, world: World
    ) -> InstructionPlan | None:
        """
        Query :attr:`plan_model`, collapsing consecutive duplicate steps, searching the
        room unless the operator named the furniture and leading back to an operator who
        wants something.

        :return: The plan, or ``None`` after saying that planning failed.
        """
        named_world = NamedWorld(world=world)
        plan = self.plan_model.plan_instruction(
            instruction=instruction, named_world=named_world
        )
        if isinstance(plan, PlanLanguageError):
            logger.warning("The plan model wrote no plan: %s", plan)
            self.perform_step(
                step=SayStep(text=SayToken.CANNOT_DO),
                mapper=self.create_mapper(world=world),
            )
            return None
        # The plan model repeats a step many times when it does not understand.
        plan = InstructionPlan(
            commands=tuple(
                CommandPlan(steps=tuple(step for step, _ in groupby(command.steps)))
                for command in plan.commands
            )
        )
        plan = replace_unnamed_furniture_by_its_room(
            plan=plan, instruction=instruction, named_world=named_world
        )
        plan = add_return_to_operator(plan=plan, instruction=instruction)
        logger.info("Plan:\n%s", plan.to_python_text())
        return plan

    def split_by_room(
        self,
        *,
        plan: InstructionPlan,
        instruction: str,
        position: TaskPosition | None,
        world: World,
    ) -> list[Command]:
        """
        :param position: Which of several tasks this is, ``None`` for the only one.
        :return: The commands of the plan, each split into consecutive stays in a room
            and starting where the one before it ends.
        """
        location_tracker = self.create_mapper(world=world)
        commands = []
        for command in plan.commands:
            mapper = self.create_mapper(world=world)
            mapper.location_identifier = location_tracker.location_identifier
            mapper.introduction = introduce_answers(
                introduction=self.introduction, command=command, position=position
            )
            stays = [
                StayInRoom(
                    rooms={room}, actions=[], plan_steps=list(steps), mapper=mapper
                )
                for room, steps in groupby(
                    command.steps,
                    key=lambda step: self.find_next_room(
                        step=step, mapper=location_tracker
                    ),
                )
            ]
            commands.append(
                Command(
                    instruction=instruction,
                    steps=stays,
                    carries=StayInRoom.find_carries(stays=stays),
                )
            )
        return commands

    @staticmethod
    def find_next_room(*, step: PlanStep, mapper: StepMapper) -> type[Room]:
        """
        :param mapper: At the location of the step before; moves on to that of this one.
        :return: The kind of room the step is carried out in.
        """
        match step:
            case NavigateToLocationStep() | PlaceStep() | OpenStep() | CloseStep():
                mapper.location_identifier = step.location
            case NavigateToPersonStep() | FindPersonStep() | GiveStep():
                person = mapper.find_person(words=step.person)
                if person is not None:
                    mapper.location_identifier = mapper.find_room_identifier(
                        item=person
                    )
        return type(mapper.named_world.get_room(identifier=mapper.location_identifier))

    def perform_stay(self, *, stay: StayInRoom, attempts_per_step: int = 2) -> bool:
        """
        Carry out the steps of ``stay``, stopping and saying so at the first one that
        cannot be done. A search that finds nothing is not repeated, and what is still
        in the hand is put down before something else is picked up.

        :param attempts_per_step: How often a step is tried before it is given up.
        :return: Whether all of them were done.
        """
        for step in stay.plan_steps:
            if isinstance(step, PickUpStep):
                self.empty_hand(world=stay.mapper.context.world)
            for _ in range(attempts_per_step):
                excuse = self.perform_step(step=step, mapper=stay.mapper)
                if excuse is not SayToken.CANNOT_DO:
                    break
            if excuse is not None:
                logger.warning("Gave up at: %s", step.render_call())
                self.perform_step(step=SayStep(text=excuse), mapper=stay.mapper)
                return False
            if isinstance(step, GiveStep):
                self.have_person_take_object(world=stay.mapper.context.world)
        return True

    def have_person_take_object(self, *, world: World) -> None:
        """
        Let go of what is still in the hand and move it to the closest free spot in the
        room, as if the person took it and put it there, since nobody moves in
        simulation.
        """
        mapper = self.create_mapper(world=world)
        free_poses = mapper.find_placing_poses(identifier=mapper.location_identifier)
        if not free_poses:
            return
        taken_body = mapper.held_object.root
        open_hand = mapper.arm.end_effector.default_configuration(
            state_type=GripperState.OPEN
        )
        self.attempt_actions(
            actions=[SetGripperAction(gripper_configuration=open_hand)], world=world
        )
        world.move_branch(branch_root=taken_body, new_parent=world.root)
        taken_body.parent_connection.origin = free_poses[0].to_coordinate_change()

    def empty_hand(self, *, world: World) -> None:
        """
        Put what the robot still holds after a command it gave up, if anything, on the
        closest free spot in the room.
        """
        mapper = self.create_mapper(world=world)
        if mapper.held_object is None:
            return
        label = mapper.named_world.get_label(entity=mapper.held_object)
        self.perform_step(
            step=PlaceStep(object_name=label, location=mapper.location_identifier),
            mapper=mapper,
        )

    def perform_step(self, *, step: PlanStep, mapper: StepMapper) -> SayToken | None:
        """
        :return: What the robot has to say if it could not do the step, else ``None``.
        """
        logger.info("Step: %s", step.render_call())
        query = mapper.create_person_query(step=step)
        if query is not None:
            self.attempt_actions(
                actions=mapper.create_look_at_people(step=step),
                world=mapper.context.world,
            )
            mapper.remember_people(
                step=step, designators=self.ask_robokudo(query=query)
            )
        actions = mapper.create_actions(step=step)
        if isinstance(actions, SayToken):
            return actions
        outcome = self.attempt_actions(
            actions=self.add_sound(actions=actions), world=mapper.context.world
        )
        if outcome.succeeded:
            return None
        if isinstance(step, (FindObjectStep, FindPersonStep)):
            return SayToken.NOT_FOUND
        return SayToken.CANNOT_DO

    def ask_robokudo(self, *, query: RoboKudoQuery) -> list[ObjectDesignator]:
        """
        :param query: What to ask RoboKudo.
        :return: Everybody it sees now who fits the query.
        """
        if self.simulated_perception is not None:
            self.simulated_perception.capture_frame()
        return RoboKudoQuerying(ros_node=self.ros_node).ask(
            requested=query.to_object_designator()
        )

    def attempt_actions(
        self, *, actions: list[StatechartNode | Match], world: World
    ) -> PlanOutcome:
        """
        :return: How doing one action after the other ended.
        """
        with closing(self.create_executor(world=world)) as executor:
            statechart = self.build_statechart(context=executor.context)
            statechart.add_node(node=Sequence(nodes=actions))
            executor.compile(statechart=statechart)
            outcome = executor.attempt()
        if self.simulation is not None:
            self.limit_servo_commands()
        if not outcome.succeeded:
            logger.warning("The step failed: %s", outcome.failure)
        return outcome

    def limit_servo_commands(self) -> None:
        """
        Send no motor of :attr:`simulation` further past its joint than it pulls with
        all its force, so that a hand that squeezed for long lets go right away.
        """
        snapshot = self.simulation.take_snapshot()
        set_points = snapshot.servo_commands.position_set_points
        world = self.simulation.world
        for servo in world.actuators:
            if not isinstance(servo, PositionServo):
                continue
            [degree_of_freedom] = servo.dofs
            if degree_of_freedom.id not in set_points:
                continue
            position = world.state[degree_of_freedom.id].position
            furthest = servo.gains.torque_limit / servo.gains.stiffness
            set_points[degree_of_freedom.id] = float(
                numpy.clip(
                    set_points[degree_of_freedom.id],
                    position - furthest,
                    position + furthest,
                )
            )
        self.simulation.restore_snapshot(snapshot=snapshot)

    def add_sound(
        self, *, actions: list[StatechartNode | Match]
    ) -> list[StatechartNode | Match]:
        """
        :return: The actions, every sentence followed by :attr:`speaker` saying it.
        """
        nodes = []
        for action in actions:
            nodes.append(action)
            if self.speaker is not None and isinstance(action, TalkAction):
                say = partial(self.speaker.say, text=action.sentence)
                nodes.append(FunctionCall(function=say))
        return nodes


# %% running it
def main(
    *,
    create_demonstration: Callable[..., GpsrDemonstration],
    speech_threshold: float = 0.7,
) -> World:
    """
    Run a demonstration with the instructions written on the command line, those said
    into the microphone, or else every :class:`ExampleInstruction`.

    :param speech_threshold: How sure the microphone has to be that somebody speaks.
    :return: The world after carrying out the instructions.
    """
    parser = ArgumentParser(description=GpsrDemonstration.__doc__)
    parser.add_argument(
        CommandLineOption.INSTRUCTIONS,
        nargs="*",
        default=list(ExampleInstruction),
        help="what the operator asks for, the example instructions if left out",
    )
    parser.add_argument(
        CommandLineOption.MICROPHONE, action="store_true", help="hear the microphone"
    )
    parser.add_argument(
        CommandLineOption.WITHOUT_WINDOWS,
        dest="headless",
        action="store_true",
        help="keep the windows of MuJoCo and RoboKudo closed",
    )
    arguments = parser.parse_args()
    logging.getLogger().setLevel(logging.INFO)
    return create_demonstration(
        recognizer=(
            SpeechRecognizer(detector=SpeechDetector(speech_threshold=speech_threshold))
            if arguments.microphone
            else StoredSpeech.from_tasks(tasks=arguments.instructions)
        ),
        headless=arguments.headless,
        analysis_engine=AnalysisEngineProcess(
            analysis_engine=AnalysisEngineModule.GPSR,
            shows_views=not arguments.headless,
            startup_timeout=timedelta(minutes=10),
        ),
    ).run()


def create_simulated_demonstration(
    *,
    analysis_engine: AnalysisEngineProcess,
    recognizer: SpeechRecognizer,
    headless: bool,
) -> GpsrDemonstration:
    """
    :return: The demonstration in MuJoCo, whose robot sees through the simulated camera.
    """
    perception = RoboKudoSimulatedPerception(analysis_engine=analysis_engine)
    return GpsrDemonstration(
        recognizer=recognizer, headless=headless, simulated_perception=perception
    )


if __name__ == "__main__":
    main(create_demonstration=create_simulated_demonstration)
