"""
The textured objects of the ROS package ``iai_objects`` and the meshes FoundationPose
poses them with.
"""

from __future__ import annotations

from enum import StrEnum
from pathlib import Path

import trimesh

from robokudo.annotators.foundation_pose import ObjectClassMesh
from robokudo.utils.file_loader import FileLoader
from semantic_digital_twin.world_description.geometry import Mesh, MeshFileFormat

# %% textured objects


class TexturedObject(StrEnum):
    """
    The objects of ``iai_objects`` that have a textured mesh, by the class name the YOLO
    model detects them as.

    A member's value is also the name of the object's directory in ``iai_objects``,
    unless :attr:`mesh_directory_name` names another.
    """

    CHIPS_STACKED_CAN_ORIGINAL = "chips_stacked_can_original"
    CRACKER_CHEEZIT_BOX_ORIGINAL = "cracker_cheezit_box_original"
    DISHWASHERTAB = "dishwashertab"
    MAYONNAISE_REMIA_BOTTLE = "mayonnaise_remia_bottle"
    MILK_MILSANI_PACK_LACTOSEFREE = "milk_milsani_pack_lactosefree"
    MUESLI_VITALIS_BOX_NUTMIX = "muesli_vitalis_box_nutmix"
    MUSTARD_FRENCHS_BOTTLE = "mustard_frenchs_bottle"
    SODA_FANTA_CAN_ZERO = "soda_fanta_can_zero"
    SUGAR_DOMINO_BOX = "sugar_domino_box"
    TOMATOSOUP_CAMPBELLI_CAN = "tomatosoup_campbelli_can"

    @property
    def mesh_directory_name(self) -> str:
        """
        The name of the object's directory in ``iai_objects``.
        """
        if self is TexturedObject.DISHWASHERTAB:
            return "dishwasher_tab"
        return self.value

    @property
    def mesh_file(self) -> Path:
        """
        The textured mesh of the object, in meters.

        :raises OSError: If ``iai_objects`` or the mesh is not installed.
        """
        return FileLoader.get_path_to_file_in_ros_package(
            ros_package_name="iai_objects",
            relative_path=f"objects/{self.mesh_directory_name}/textured.obj",
        )

    @property
    def untextured_mesh_file(self) -> Path:
        """
        A temporary STL copy of :attr:`mesh_file` without its texture, for MuJoCo, which
        reads no JPEG texture.

        :raises OSError: If ``iai_objects`` or the mesh is not installed.
        """
        untextured_mesh = Mesh.from_trimesh(
            mesh=trimesh.load(self.mesh_file, force="mesh"),
            file_type=MeshFileFormat.STL,
        )
        return Path(untextured_mesh.filename)

    @property
    def class_mesh(self) -> ObjectClassMesh:
        """
        The mesh FoundationPose poses the detections of this object with.
        """
        return ObjectClassMesh(
            class_name=self.value, shape=Mesh(filename=str(self.mesh_file))
        )
