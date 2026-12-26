"""
Exceptions of the physics simulators.
"""

from __future__ import annotations

from dataclasses import dataclass

from krrood.exceptions import DataclassException

# %% cloth engines


@dataclass(kw_only=True)
class ClothNotFoundError(DataclassException):
    """
    Raised when a cloth engine is asked about a cloth it does not simulate.
    """

    cloth_name: str
    """
    The name asked for.
    """

    known_cloth_names: list[str]
    """
    The names of the cloths the engine simulates.
    """

    def error_message(self) -> str:
        return f"The cloth engine simulates no cloth named {self.cloth_name}."

    def suggest_correction(self) -> str:
        return f"Use one of {self.known_cloth_names}."


@dataclass(kw_only=True)
class ClothPassesThroughItselfError(DataclassException):
    """
    Raised when a cloth is handed over with parts that cross each other so much that a
    cloth engine that keeps layers apart cannot separate them.
    """

    cloth_names: list[str]
    """
    The cloths handed over together.
    """

    crossing_vertex_count: int
    """
    How many vertices belong to parts that cross.
    """

    def error_message(self) -> str:
        return (
            f"The cloths {self.cloth_names} pass through themselves or each other at "
            f"{self.crossing_vertex_count} vertices."
        )

    def suggest_correction(self) -> str:
        return "Lay the cloth out with its layers apart, e.g. as its mesh was made."


@dataclass(kw_only=True)
class ClothSimulationDivergedError(DataclassException):
    """
    Raised when a cloth engine computes positions that are not finite.
    """

    simulated_time: float
    """
    When it happened, in seconds of simulated time.
    """

    def error_message(self) -> str:
        return f"The cloth has no finite positions at {self.simulated_time:.3f} s."

    def suggest_correction(self) -> str:
        return (
            "Use a smaller step size or more solver iterations, or a cloth that "
            "stretches more easily."
        )


@dataclass(kw_only=True)
class ColliderWithoutSurfaceError(DataclassException):
    """
    Raised when a geom of a type that cannot be turned into triangles has to push cloth.
    """

    geom_id: int
    """
    The id of the geom in the model.
    """

    geom_type: str
    """
    The name of its type.
    """

    def error_message(self) -> str:
        return (
            f"Geom {self.geom_id} is of type {self.geom_type}, which has no triangles "
            f"for cloth to touch."
        )

    def suggest_correction(self) -> str:
        return "Describe its shape by a box, sphere, capsule, cylinder or mesh."
