"""RoboKudo's ``live_yolo`` pipeline, which detects the objects in the head
camera image and has the HSR say them out loud, with the YOLO weights from the
``models`` folder of the perception demos."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

from krrood.patterns.path_enumeration import PathEnumeration
from robokudo.descriptors.analysis_engines.yolo_object_detection_announcer import (
    AnalysisEngine as LiveYoloAnalysisEngine,
)

# %% the weights


class ModelFile(PathEnumeration):
    """The YOLO weights in the ``models`` folder next to the perception
    demos."""

    ULTIMATE_MODEL_V8 = (
        Path(__file__).resolve().parents[4] / "models" / "ultimate_model_v8_1.26.2.pt"
    )
    """The SUTURO YOLO model with 148 classes of household objects, such as
    ``cup_small`` and ``muesli_koelln_box_honeynut``."""


# %% the analysis engine


@dataclass(kw_only=True)
class AnalysisEngine(LiveYoloAnalysisEngine):
    """RoboKudo's ``live_yolo`` analysis engine with the weights of
    :attr:`ModelFile.ULTIMATE_MODEL_V8` instead of those in RoboKudo's own
    models directory."""

    pretrained_model: str = str(ModelFile.ULTIMATE_MODEL_V8)
    """Absolute path of the YOLO weights, so RoboKudo's own models directory is
    not read."""
