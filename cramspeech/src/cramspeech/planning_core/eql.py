"""
Asking a world with queries of the entity query language: the views of the world they
range over, and the answers.
"""

from __future__ import annotations

import ast
from collections import defaultdict
from dataclasses import dataclass, field
from enum import StrEnum
from functools import cached_property, partial

from krrood.entity_query_language.factories import (
    an,
    and_,
    contains,
    entity,
    not_,
    or_,
    variable_from,
)
from semantic_digital_twin.reasoning.queries import (
    find_furniture_of_object,
    find_the_room_of_an_object,
    is_inside_furniture,
    is_open,
)
from semantic_digital_twin.reasoning.robot_predicates import is_annotation_held
from semantic_digital_twin.semantic_annotations.mixins import HasMovableJoint
from semantic_digital_twin.semantic_annotations.part_whole.relationship import HasParts
from semantic_digital_twin.semantic_annotations.semantic_annotations import Floor
from typing_extensions import TYPE_CHECKING, Any

from cramspeech.inference.named_world import NamedWorld, PlaceCapability
from cramspeech.planning_core.exceptions import UnsupportedQuerySyntax

if TYPE_CHECKING:
    from krrood.entity_query_language.query.query import Entity


# %% queries
class QueryVariable(StrEnum):
    """
    The variables of a query, each ranging over one kind of thing in the world.
    """

    ROOM = "room"
    """
    Ranges over the rooms.
    """

    PLACE = "place"
    """
    Ranges over the places.
    """

    ITEM = "item"
    """
    Ranges over the objects that are visible.
    """


@dataclass(frozen=True, kw_only=True)
class EqlQuery:
    """
    A query of the entity query language for the rooms, places or items of a world.
    """

    query_text: str
    """
    The query, such as ``an(entity(item).where(contains(item.names, 'apple')))``.
    """

    @property
    def variable(self) -> QueryVariable:
        """
        The kind of thing the query asks for.
        """
        return next(
            variable
            for variable in QueryVariable
            if self.query_text.startswith(f"an(entity({variable})")
        )


# %% views
@dataclass(frozen=True, kw_only=True)
class RoomView:
    """
    A room as a query sees it.
    """

    identifier: str
    """
    The name plans use for the room.
    """

    names: frozenset[str]
    """
    The words a query finds the room by, in lower case.
    """


@dataclass(frozen=True, kw_only=True)
class PlaceView:
    """
    A place as a query sees it.
    """

    identifier: str
    """
    The name plans use for the place.
    """

    names: frozenset[str]
    """
    The words a query finds the place by, in lower case.
    """

    room: RoomView
    """
    The room the place is in.
    """

    capabilities: frozenset[PlaceCapability]
    """
    What the place can be used for.
    """

    is_open: bool
    """
    Whether the place stands open.
    """


@dataclass(frozen=True, kw_only=True)
class ItemView:
    """
    A visible object as a query sees it.
    """

    identifier: str
    """
    The name plans use for the object.
    """

    names: frozenset[str]
    """
    The words a query finds the object by, in lower case.
    """

    place: PlaceView
    """
    The place the object is at.
    """

    @property
    def room(self) -> RoomView:
        """
        The room the object is in.
        """
        return self.place.room


# %% answers
class AnswerText(StrEnum):
    """
    The words of an answer that are no names, as the plan model has learned them.
    """

    NO_MATCHES = "No matches."
    """
    Nothing in the world matches the query.
    """

    MORE_MATCHES = "More matches"
    """
    Stands in front of the number of matches the answer leaves out.
    """

    HOLDING = "holding"
    """
    Stands in front of the objects in the hand of the robot.
    """

    OPEN = "[open]"
    """
    Marks a place that opens and stands open.
    """

    CLOSED = "[closed]"
    """
    Marks a place that opens and is closed.
    """


@dataclass(kw_only=True)
class WorldQueryEngine:
    """
    Answers the queries of one conversation and remembers which rooms and places it has
    revealed.
    """

    named_world: NamedWorld
    """
    The live CRAM world adapter when the conversation starts.
    """

    maximum_returned_matches: int = 16
    """
    How many matches one answer names at most.
    """

    revealed_location_identifiers: set[str] = field(init=False)
    """
    The location of the robot, and the rooms and places the answers so far have named.
    """

    def __post_init__(self) -> None:
        """
        Reveal where the robot stands, which the prompt tells.
        """
        self.revealed_location_identifiers = {
            self.named_world.get_robot_room_identifier()
        }

    @cached_property
    def room_views(self) -> tuple[RoomView, ...]:
        """
        Every room of the world, in the order of :attr:`named_world`.
        """
        return tuple(
            RoomView(
                identifier=self.named_world.get_identifier(entity=room),
                names=self.named_world.get_names(entity=room),
            )
            for room in self.named_world.rooms
        )

    @cached_property
    def place_views(self) -> tuple[PlaceView, ...]:
        """
        Every floor and top-level furniture place of the world.
        """
        room_view_by_room = dict(zip(self.named_world.rooms, self.room_views))
        places: list[PlaceView] = []
        for room, room_view in room_view_by_room.items():
            places.append(
                PlaceView(
                    identifier=self.named_world.get_identifier(entity=room.floor),
                    names=self.named_world.get_names(entity=room.floor),
                    room=room_view,
                    capabilities=self.named_world.get_capabilities(place=room.floor),
                    is_open=False,
                )
            )
        for furniture in self.named_world.furniture:
            room = find_the_room_of_an_object(furniture)
            if room not in room_view_by_room:
                continue
            place_is_open = (
                False
                if isinstance(furniture, Floor)
                else (
                    is_open(annotation=furniture)
                    if isinstance(furniture, (HasMovableJoint, HasParts))
                    else False
                )
            )
            places.append(
                PlaceView(
                    identifier=self.named_world.get_identifier(entity=furniture),
                    names=self.named_world.get_names(entity=furniture),
                    room=room_view_by_room[room],
                    capabilities=self.named_world.get_capabilities(place=furniture),
                    is_open=place_is_open,
                )
            )
        return tuple(places)

    @cached_property
    def item_views(self) -> tuple[ItemView, ...]:
        """
        Every object that is not held and not hidden inside a closed place.
        """
        place_view_by_identifier = {
            place.identifier: place for place in self.place_views
        }
        items: list[ItemView] = []
        for item in self.named_world.objects:
            if is_annotation_held(item=item):
                continue
            furniture = find_furniture_of_object(item=item)
            if furniture is not None:
                place_identifier = self.named_world.get_identifier(entity=furniture)
                place_view = place_view_by_identifier.get(place_identifier)
                if place_view is None:
                    continue
                if (
                    PlaceCapability.OPENABLE in place_view.capabilities
                    and is_inside_furniture(item=item, furniture=furniture)
                    and not place_view.is_open
                ):
                    continue
            else:
                room = find_the_room_of_an_object(item)
                if room is None:
                    continue
                place_view = place_view_by_identifier[
                    self.named_world.get_identifier(entity=room.floor)
                ]
            items.append(
                ItemView(
                    identifier=self.named_world.get_identifier(entity=item),
                    names=self.named_world.get_names(entity=item),
                    place=place_view,
                )
            )
        return tuple(items)

    @cached_property
    def held_item_identifiers(self) -> tuple[str, ...]:
        """
        Identifiers of objects held by the robot or resting on a held object.
        """
        return tuple(
            self.named_world.get_identifier(entity=item)
            for item in self.named_world.objects
            if is_annotation_held(item=item)
        )

    def answer_query(self, *, query: EqlQuery) -> str:
        """
        :param query: A query the grammar of a turn allows.
        :return: The first matches, for a query for items followed by what the robot
            holds. The rooms and places it names count as revealed from now on.
        """
        matches = self.compile_query(query=query).tolist()
        shown = matches[: self.maximum_returned_matches]
        rooms = self.group_by_room(matches=shown)
        self.revealed_location_identifiers.update(rooms)
        self.revealed_location_identifiers.update(
            place.identifier for places in rooms.values() for place in places
        )
        lines = [
            self.describe_room(room_identifier=identifier, places=places)
            for identifier, places in rooms.items()
        ] or [AnswerText.NO_MATCHES]
        if len(matches) > len(shown):
            lines.append(f"{AnswerText.MORE_MATCHES}: {len(matches) - len(shown)}")
        if self.held_item_identifiers and query.variable is QueryVariable.ITEM:
            lines.append(
                f"{AnswerText.HOLDING}: {', '.join(self.held_item_identifiers)}"
            )
        return "\n".join(lines)

    def group_by_room(
        self, *, matches: list[RoomView | PlaceView | ItemView]
    ) -> dict[str, dict[PlaceView, list[str]]]:
        """
        :param matches: Rooms, or places, or items.
        :return: For each room in the order of the matches, the places to name with the
            identifiers of the items to name at them. A matching room names all its
            places, a matching place all its visible items, a matching item itself.
        """
        rooms: defaultdict[str, dict[PlaceView, list[str]]] = defaultdict(dict)
        for match in matches:
            match match:
                case RoomView():
                    rooms[match.identifier].update(
                        {place: [] for place in self.place_views if place.room == match}
                    )
                case PlaceView():
                    rooms[match.room.identifier][match] = [
                        item.identifier
                        for item in self.item_views
                        if item.place == match
                    ]
                case ItemView():
                    rooms[match.room.identifier].setdefault(match.place, []).append(
                        match.identifier
                    )
        return rooms

    def describe_room(
        self, *, room_identifier: str, places: dict[PlaceView, list[str]]
    ) -> str:
        """
        :param room_identifier: The room to name.
        :param places: The places to name in it, with the items to name at them.
        :return: The room and its places, or the room alone if it has none.
        """
        if not places:
            return room_identifier
        return f"{room_identifier}: " + ", ".join(
            self.describe_place(place=place, item_identifiers=items)
            for place, items in places.items()
        )

    @staticmethod
    def describe_place(*, place: PlaceView, item_identifiers: list[str]) -> str:
        """
        :param place: The place to name.
        :param item_identifiers: The items to name at it.
        :return: Its identifier, whether it is open if it opens, and the items.
        """
        text = place.identifier
        if PlaceCapability.OPENABLE in place.capabilities:
            text += f" {AnswerText.OPEN if place.is_open else AnswerText.CLOSED}"
        if item_identifiers:
            text += f" ({', '.join(item_identifiers)})"
        return text

    # %% from text to a query expression

    def compile_query(self, *, query: EqlQuery) -> Entity:
        """
        :param query: A query the grammar of a turn allows.
        :return: The query as an expression of the entity query language.
        """
        names = {
            QueryVariable.ROOM: variable_from(self.room_views),
            QueryVariable.PLACE: variable_from(self.place_views),
            QueryVariable.ITEM: variable_from(self.item_views),
            **{
                function.__name__: function
                for function in (an, and_, contains, entity, not_, or_)
            },
        }
        return self.compile_node(
            node=ast.parse(query.query_text, mode="eval").body, names=names
        )

    def compile_node(self, *, node: ast.expr, names: dict[str, Any]) -> Any:
        """
        :param node: A part of a query.
        :param names: The variables and the functions of the query, by name.
        :return: The part as an expression of the entity query language.
        :raises UnsupportedQuerySyntax: If the part has no meaning in a query.
        """
        compile_part = partial(self.compile_node, names=names)
        match node:
            case ast.Name(id=name) if name in names:
                return names[name]
            case ast.Constant(value=str() as word):
                return word.casefold()
            case ast.Constant(value=value):
                return value
            case ast.Call(func=function, args=arguments):
                return compile_part(node=function)(
                    *(compile_part(node=argument) for argument in arguments)
                )
            case ast.Compare(left=left, ops=[ast.Eq()], comparators=[right]):
                return compile_part(node=left) == compile_part(node=right)
            case ast.Compare(left=left, ops=[ast.NotEq()], comparators=[right]):
                return compile_part(node=left) != compile_part(node=right)
            case ast.Attribute(value=owner, attr="where"):
                return compile_part(node=owner).where
            case ast.Attribute(value=owner, attr="names"):
                return compile_part(node=owner).names
            case ast.Attribute(value=owner, attr="room"):
                return compile_part(node=owner).room
            case ast.Attribute(value=owner, attr="place"):
                return compile_part(node=owner).place
            case ast.Attribute(value=owner, attr="capabilities"):
                return compile_part(node=owner).capabilities
            case ast.Attribute(value=owner, attr="is_open"):
                return compile_part(node=owner).is_open
            case _:
                raise UnsupportedQuerySyntax(query_part=ast.unparse(node))
