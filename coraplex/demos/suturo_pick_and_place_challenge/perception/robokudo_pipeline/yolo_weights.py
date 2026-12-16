"""
The YOLO weights the RoboKudo pipeline of the challenge detects objects with.
"""

from __future__ import annotations

from pathlib import Path

from krrood.patterns.path_enumeration import PathEnumeration

# %% the weights


class ModelFile(PathEnumeration):
    """
    The YOLO weights in the ``models`` folder of this package.
    """

    ULTIMATE_MODEL_V26 = (
        Path(__file__).resolve().parent / "models" / "ultimate_model_v26_1.26.5.pt"
    )
    """
    The SUTURO YOLO model with 152 classes of household objects, such as ``cup_small``
    and ``muesli_koelln_box_honeynut``.
    """

    ULTIMATE_MODEL_V11 = (
        Path(__file__).resolve().parent / "models" / "ultimate_model_v11_1.26.4.pt"
    )
    """
    The SUTURO YOLO model, version 11, with the classes of :attr:`ULTIMATE_MODEL_V26`,
    except that it calls ``granolabar_corny_pack_chocolate``
    ``mueslibar_corny_pack_chocolate``.
    """
