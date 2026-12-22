"""
The world a plan acts in: the rooms of a house, the places in them and the objects at
the places.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

from krrood.patterns.classproperty import classproperty


# %% vocabulary
class RoomKind(StrEnum):
    """
    What a room is for, in the words a person uses for it.
    """

    KITCHEN = "kitchen"
    """
    A room to cook in.
    """

    LIVING_ROOM = "living room"
    """
    A room to sit together in.
    """

    BEDROOM = "bedroom"
    """
    A room to sleep in.
    """

    BATHROOM = "bathroom"
    """
    A room to wash in.
    """

    LAUNDRY_ROOM = "laundryroom"
    """
    A room to wash clothes in.
    """

    APARTMENT = "apartment"
    """
    All of a world that is not divided into rooms.
    """


class PlaceCapability(StrEnum):
    """
    What a place can be used for.
    """

    OPENABLE = "openable"
    """
    It has doors or drawers, which hide what is inside while they are closed.
    """

    SUPPORTING_SURFACE = "supporting_surface"
    """
    Objects can be put on top of it.
    """

    SEAT = "seat"
    """
    A person can sit on it.
    """

    BED = "bed"
    """
    A person can lie on it.
    """

    TRASH_RECEPTACLE = "trash_receptacle"
    """
    Trash is thrown into it.
    """

    FLOOR = "floor"
    """
    It is the floor of its room, where the objects lie that are at no furniture.
    """


# %% graph
@dataclass(frozen=True, kw_only=True)
class RoomNode:
    """
    A room of the world.
    """

    identifier: str
    """
    The name plans use for the room, such as ``living_room_1``.
    """

    kind: RoomKind
    """
    What the room is for.
    """

    @property
    def names(self) -> frozenset[str]:
        """
        The words that name the room, in lower case.
        """
        return frozenset({self.identifier.casefold(), self.kind.casefold()})


@dataclass(frozen=True, kw_only=True)
class HouseholdItemNode:
    """
    A place or an object, with the words a person can name it by.
    """

    identifier: str
    """
    The name plans use for the item, such as ``side_table_2``.
    """

    label: str
    """
    The words for its type, such as ``side table``.
    """

    category_labels: tuple[str, ...] = ()
    """
    The words for the more general types it belongs to, the closest first, such as
    ``table`` and ``furniture``.
    """

    @property
    def names(self) -> frozenset[str]:
        """
        The words that name the item, in lower case.
        """
        return frozenset(
            name.casefold()
            for name in (self.identifier, self.label, *self.category_labels)
        )


@dataclass(frozen=True, kw_only=True)
class PlaceNode(HouseholdItemNode):
    """
    A piece of furniture or a floor, where objects can be.
    """

    room_identifier: str
    """
    The room the place is in.
    """

    capabilities: frozenset[PlaceCapability] = frozenset()
    """
    What the place can be used for.
    """


@dataclass(frozen=True, kw_only=True)
class ObjectNode(HouseholdItemNode):
    """
    An object the robot can pick up.
    """

    place_identifier: str
    """
    The place the object is at.
    """

    is_enclosed: bool = False
    """
    Whether the object is inside a place that opens, so that it is out of sight while
    the place is closed. An object on top of such a place is not enclosed.
    """

    @classproperty
    def general_name(cls) -> str:
        """
        The word that names every object.
        """
        return "object"

    @property
    def names(self) -> frozenset[str]:
        """
        Differs from :attr:`HouseholdItemNode.names` in adding :attr:`general_name`.
        """
        return super().names | {self.general_name}


@dataclass(frozen=True, kw_only=True)
class WorldGraph:
    """
    All rooms, places and objects of one world, and the objects the robot holds. No two
    of them share an identifier.
    """

    rooms: tuple[RoomNode, ...]
    """
    The rooms of the world.
    """

    places: tuple[PlaceNode, ...]
    """
    The floors and the furniture of all rooms.
    """

    objects: tuple[ObjectNode, ...]
    """
    The objects at all places.
    """

    held_objects: tuple[HouseholdItemNode, ...] = ()
    """
    The objects in the hands of the robot, which are at no place.
    """


@dataclass(frozen=True, kw_only=True)
class WorldSnapshot:
    """
    The world at the moment an instruction is given, as far as a planner may know it.
    """

    world_graph: WorldGraph
    """
    The world as the map shows it, with the objects the robot holds.
    """

    robot_location: str
    """
    The room or place the robot stands at.
    """

    open_containers: frozenset[str] = frozenset()
    """
    The identifiers of the places that stand open.
    """
