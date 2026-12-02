"""
Tests of the announcer that has the HSR say the detected objects one by one, each with
where it lies.

Run it from the ``robot`` folder, with ROS 2 and the ROS workspace sourced::

    python -m pytest tests/located_objects_announcer_test.py
"""

from __future__ import annotations

import numpy as np
import pytest
from robokudo.annotators.detected_objects_announcer import DetectedObjectsAnnouncer
from robokudo.cas import CASViews
from robokudo.pipeline import Pipeline
from robokudo.types.annotation import Classification
from robokudo.types.cv import Rect
from robokudo.types.scene import ObjectHypothesis

from perception_m1_robokudo.annotators.located_objects_announcer import (
    HorizontalRegion,
    LocatedObjectsAnnouncer,
)

# %% helpers


@pytest.fixture
def announcer() -> LocatedObjectsAnnouncer:
    """
    :return: An announcer inside a pipeline, whose CAS holds a 600 pixel wide color
        image.
    """
    pipeline = Pipeline("Sequence")
    located_objects_announcer = LocatedObjectsAnnouncer()
    pipeline.add_child(located_objects_announcer)
    located_objects_announcer.get_cas().set(
        CASViews.COLOR_IMAGE, np.zeros((400, 600, 3), dtype=np.uint8)
    )
    return located_objects_announcer


def classified_hypothesis(*, classname: str, left: int, right: int) -> ObjectHypothesis:
    """
    :param classname: The class the hypothesis is classified as.
    :param left: The left edge of its bounding box, in pixels.
    :param right: The right edge of its bounding box, in pixels.
    :return: A classified object hypothesis spanning the given columns.
    """
    hypothesis = ObjectHypothesis()
    hypothesis.annotations.append(Classification(classname=classname))
    hypothesis.roi.roi = Rect.from_corner_points(x1=left, y1=100, x2=right, y2=200)
    return hypothesis


# %% the sentence


def test_objects_are_named_from_left_to_right_with_where_they_lie(
    announcer: LocatedObjectsAnnouncer,
) -> None:
    announcer.get_cas().annotations = [
        classified_hypothesis(classname="cup_small", left=500, right=560),
        classified_hypothesis(classname="apple", left=280, right=320),
        classified_hypothesis(classname="cup_small", left=20, right=80),
    ]
    assert announcer.describe_detected_objects() == (
        f"I see a cup small {HorizontalRegion.LEFT}, "
        f"an apple {HorizontalRegion.MIDDLE} "
        f"and a cup small {HorizontalRegion.RIGHT}."
    )


def test_single_object_is_named_with_where_it_lies(
    announcer: LocatedObjectsAnnouncer,
) -> None:
    announcer.get_cas().annotations = [
        classified_hypothesis(classname="milk_milbona_pack", left=10, right=90)
    ]
    assert (
        announcer.describe_detected_objects()
        == f"I see a milk milbona pack {HorizontalRegion.LEFT}."
    )


def test_without_objects_the_sentence_of_the_base_announcer_is_said(
    announcer: LocatedObjectsAnnouncer,
) -> None:
    assert announcer.describe_detected_objects() == (
        DetectedObjectsAnnouncer.describe_detected_objects(announcer)
    )


# %% the image regions


@pytest.mark.parametrize(
    ("horizontal_fraction", "region"),
    [
        (0.0, HorizontalRegion.LEFT),
        (0.3, HorizontalRegion.LEFT),
        (0.4, HorizontalRegion.MIDDLE),
        (0.6, HorizontalRegion.MIDDLE),
        (0.7, HorizontalRegion.RIGHT),
        (1.0, HorizontalRegion.RIGHT),
    ],
)
def test_image_is_divided_into_thirds(
    horizontal_fraction: float, region: HorizontalRegion
) -> None:
    assert (
        HorizontalRegion.from_horizontal_fraction(
            horizontal_fraction=horizontal_fraction
        )
        == region
    )
