"""
Running a single annotator in a pipeline of its own, holding a prepared CAS.
"""

from __future__ import annotations

# %% imports
from py_trees.blackboard import Blackboard
from py_trees.common import Status
from robokudo.annotators.core import BaseAnnotator
from robokudo.annotators.outputs import AnnotatorOutputs
from robokudo.cas import CAS
from robokudo.pipeline import Pipeline
from semantic_digital_twin.world import World

# %% placing an annotator


def place_in_pipeline(
    annotator: BaseAnnotator, cas: CAS, *, world: World | None = None
) -> None:
    """
    Put the annotator in a pipeline holding the CAS, with somewhere to draw its output.

    :param world: The world the pipeline perceives into, an empty one if ``None``.
    """
    pipeline = Pipeline()
    pipeline.add_child(annotator)
    pipeline.cas = cas
    if world is not None:
        pipeline.world = world
    Blackboard().get("annotator_output_pipeline_map_buffer").map[pipeline.name] = (
        AnnotatorOutputs()
    )


def update_in_pipeline(
    annotator: BaseAnnotator, cas: CAS, *, world: World | None = None
) -> Status:
    """
    :param world: The world the pipeline perceives into, an empty one if ``None``.
    :return: The status of updating the annotator in a pipeline holding the CAS.
    """
    place_in_pipeline(annotator, cas, world=world)
    return annotator.update()
