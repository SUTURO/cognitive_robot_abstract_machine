"""
RoboKudo pipeline that answers each query like
:mod:`perception_m1_robokudo.descriptors.analysis_engines.pose_what_is_seen`, but
without saying the detected objects, which the shelf choice demo says itself.
"""

from __future__ import annotations

from dataclasses import dataclass

from perception_m1_robokudo.descriptors.analysis_engines.pose_what_is_seen import (
    AnalysisEngine as PoseWhatIsSeenAnalysisEngine,
)

# %% the analysis engine


@dataclass(kw_only=True)
class AnalysisEngine(PoseWhatIsSeenAnalysisEngine):
    """
    The analysis engine of :mod:`pose_what_is_seen`, silent.
    """

    announces_objects: bool = False
    """
    Overrides :attr:`PoseWhatIsSeenAnalysisEngine.announces_objects`, since the demo
    says what it sees itself.
    """

    def name(self) -> str:
        return "shelf_objects"
