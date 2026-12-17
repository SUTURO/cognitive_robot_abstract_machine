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

# %% placing an annotator


def place_in_pipeline(annotator: BaseAnnotator, cas: CAS) -> None:
    """
    Put the annotator in a pipeline holding the CAS, with somewhere to draw its output.
    """
    pipeline = Pipeline()
    pipeline.add_child(annotator)
    pipeline.cas = cas
    Blackboard().get("annotator_output_pipeline_map_buffer").map[pipeline.name] = (
        AnnotatorOutputs()
    )


def update_in_pipeline(annotator: BaseAnnotator, cas: CAS) -> Status:
    """
    :return: The status of updating the annotator in a pipeline holding the CAS.
    """
    place_in_pipeline(annotator, cas)
    return annotator.update()
