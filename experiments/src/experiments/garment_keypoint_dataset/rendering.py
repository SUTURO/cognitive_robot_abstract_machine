"""
Renders scenes of the synthetic dataset offscreen with MuJoCo.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum

import mujoco
import numpy as np
import numpy.typing as npt

from experiments.garment_keypoint_dataset.scene import (
    Distractor,
    DistractorShape,
    TShirtScene,
)

# %% names in the rendered model


class SceneElement(StrEnum):
    """
    The names of the elements of a rendered scene's MuJoCo model.
    """

    GARMENT = "garment"
    GARMENT_TEXTURE = "garment_texture"
    GARMENT_MATERIAL = "garment_material"
    TABLE = "table"
    TABLE_TEXTURE = "table_texture"
    TABLE_MATERIAL = "table_material"
    TABLE_BODY = "table_body"
    FLOOR = "floor"
    FLOOR_TEXTURE = "floor_texture"
    FLOOR_MATERIAL = "floor_material"
    CAMERA = "camera"


# %% rendered frames


@dataclass(kw_only=True)
class RenderedFrame:
    """
    What the camera sees of a scene.
    """

    color: npt.NDArray[np.uint8]
    """
    The (height, width, 3) RGB image.
    """

    depth: npt.NDArray[np.float64]
    """
    The (height, width) distance of each pixel's surface along the viewing direction, in
    metres.
    """

    garment_mask: npt.NDArray[np.bool_]
    """
    The (height, width) pixels that show the garment.
    """


# %% rendering


@dataclass(kw_only=True)
class MujocoSceneRenderer:
    """
    Renders scenes offscreen with MuJoCo, through the OpenGL backend that the
    environment variable ``MUJOCO_GL`` chose when MuJoCo was imported; ``egl`` needs no
    display.
    """

    texture_repeats_per_metre: float = 1.5
    """
    How often the table's and the floor's textures repeat along each metre.
    """

    floor_size: float = 10.0
    """
    The width and length of the floor, in metres.
    """

    table_top_gap: float = 0.001
    """
    How far below z = 0, in metres, the table's top is drawn, so that it never covers
    the edges of cloth lying on it.
    """

    headlight_intensity: float = 0.3
    """
    The diffuse intensity of the light shining from the camera, between 0 and 1.
    """

    def render(self, *, scene: TShirtScene) -> RenderedFrame:
        """
        :param scene: The scene to render.
        :return: What the scene's camera sees.
        """
        resolution = scene.camera_model.resolution
        model = self.model(scene=scene).compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, resolution.height, resolution.width)
        renderer.update_scene(data, camera=SceneElement.CAMERA)
        color = renderer.render().copy()
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera=SceneElement.CAMERA)
        depth = renderer.render().astype(np.float64)
        renderer.disable_depth_rendering()
        renderer.enable_segmentation_rendering()
        renderer.update_scene(data, camera=SceneElement.CAMERA)
        segmentation = renderer.render()
        renderer.close()
        garment = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_GEOM, SceneElement.GARMENT
        )
        return RenderedFrame(
            color=color,
            depth=depth,
            garment_mask=(segmentation[:, :, 0] == garment)
            & (segmentation[:, :, 1] == mujoco.mjtObj.mjOBJ_GEOM),
        )

    def model(self, *, scene: TShirtScene) -> mujoco.MjSpec:
        """
        :param scene: The scene to render.
        :return: The MuJoCo model of the scene: the floor, the table, the garment, the
            things around it, the lights and the camera.
        """
        spec = mujoco.MjSpec()
        resolution = scene.camera_model.resolution
        spec.visual.global_.offwidth = resolution.width
        spec.visual.global_.offheight = resolution.height
        spec.visual.headlight.diffuse = [self.headlight_intensity] * 3
        for texture_name, material_name, texture in (
            (
                SceneElement.TABLE_TEXTURE,
                SceneElement.TABLE_MATERIAL,
                scene.table_texture,
            ),
            (
                SceneElement.FLOOR_TEXTURE,
                SceneElement.FLOOR_MATERIAL,
                scene.floor_texture,
            ),
        ):
            material = self.add_textured_material(
                spec=spec,
                texture_name=texture_name,
                material_name=material_name,
                texture=texture,
            )
            material.texuniform = True
            material.texrepeat = [self.texture_repeats_per_metre] * 2
        table = scene.table
        spec.worldbody.add_geom(
            name=SceneElement.TABLE,
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            pos=[*table.middle, -self.table_top_gap],
            size=[*table.half_extents, 0.01],
            material=SceneElement.TABLE_MATERIAL,
            contype=0,
            conaffinity=0,
        )
        body_height = table.height - 2.0 * self.table_top_gap
        spec.worldbody.add_geom(
            name=SceneElement.TABLE_BODY,
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[*table.middle, -2.0 * self.table_top_gap - body_height / 2.0],
            size=[*table.half_extents, body_height / 2.0],
            material=SceneElement.TABLE_MATERIAL,
            contype=0,
            conaffinity=0,
        )
        spec.worldbody.add_geom(
            name=SceneElement.FLOOR,
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            pos=[*table.middle, -table.height],
            size=[self.floor_size / 2.0, self.floor_size / 2.0, 0.01],
            material=SceneElement.FLOOR_MATERIAL,
            contype=0,
            conaffinity=0,
        )
        for distractor in scene.distractors:
            self.add_distractor(spec=spec, distractor=distractor)
        self.add_garment(spec=spec, scene=scene)
        for light in scene.lights:
            spec.worldbody.add_light(
                pos=light.position.tolist(), diffuse=light.diffuse.tolist()
            )
        self.add_camera(spec=spec, scene=scene)
        return spec

    @staticmethod
    def add_textured_material(
        *,
        spec: mujoco.MjSpec,
        texture_name: str,
        material_name: str,
        texture: npt.NDArray[np.uint8],
    ) -> mujoco.MjsMaterial:
        """
        :param spec: The model to add to.
        :param texture_name: The name of the texture to add.
        :param material_name: The name of the material to add.
        :param texture: The RGB texture image.
        :return: The added material, showing the texture.
        """
        height, width = texture.shape[:2]
        spec.add_texture(
            name=texture_name,
            type=mujoco.mjtTexture.mjTEXTURE_2D,
            width=width,
            height=height,
            nchannel=3,
            data=np.ascontiguousarray(texture).ravel().tolist(),
        )
        material = spec.add_material(name=material_name)
        material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = texture_name
        return material

    @staticmethod
    def add_distractor(*, spec: mujoco.MjSpec, distractor: Distractor) -> None:
        """
        Add one of the things around the garment as a plainly colored geom.

        :param spec: The model to add to.
        :param distractor: The thing to add.
        """
        geom_types = {
            DistractorShape.BOX: mujoco.mjtGeom.mjGEOM_BOX,
            DistractorShape.CYLINDER: mujoco.mjtGeom.mjGEOM_CYLINDER,
            DistractorShape.SPHERE: mujoco.mjtGeom.mjGEOM_SPHERE,
            DistractorShape.CABLE: mujoco.mjtGeom.mjGEOM_CAPSULE,
        }
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, distractor.world_R_distractor.ravel())
        spec.worldbody.add_geom(
            type=geom_types[distractor.shape],
            pos=distractor.position.tolist(),
            quat=quaternion.tolist(),
            size=distractor.size.tolist(),
            rgba=[*distractor.color, 1.0],
            contype=0,
            conaffinity=0,
        )

    def add_garment(self, *, spec: mujoco.MjSpec, scene: TShirtScene) -> None:
        """
        Add the garment as a textured mesh visible from both sides, since a fold turns
        part of it over.

        :param spec: The model to add to.
        :param scene: The scene whose garment to add.
        """
        garment = scene.garment
        vertex_count = len(garment.vertices)
        self.add_textured_material(
            spec=spec,
            texture_name=SceneElement.GARMENT_TEXTURE,
            material_name=SceneElement.GARMENT_MATERIAL,
            texture=scene.garment_texture,
        )
        mesh = spec.add_mesh(
            name=SceneElement.GARMENT,
            uservert=np.vstack([garment.vertices, garment.vertices]).ravel().tolist(),
            userface=np.vstack([garment.faces, garment.faces[:, ::-1] + vertex_count])
            .ravel()
            .tolist(),
            usertexcoord=np.vstack(
                [garment.texture_coordinates, garment.texture_coordinates]
            )
            .ravel()
            .tolist(),
        )
        mesh.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        spec.worldbody.add_geom(
            name=SceneElement.GARMENT,
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=SceneElement.GARMENT,
            material=SceneElement.GARMENT_MATERIAL,
            contype=0,
            conaffinity=0,
        )

    @staticmethod
    def add_camera(*, spec: mujoco.MjSpec, scene: TShirtScene) -> None:
        """
        Add the scene's camera, with the scene camera model's focal lengths and
        principal point.

        :param spec: The model to add to.
        :param scene: The scene whose camera to add.
        """
        camera_model = scene.camera_model
        resolution = camera_model.resolution
        intrinsics = camera_model.intrinsic_matrix
        # MuJoCo cameras look along their -z axis with y up; the optical frame looks
        # along z with y down
        world_R_camera = scene.world_T_camera[:3, :3] @ np.diag([1.0, -1.0, -1.0])
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, world_R_camera.ravel())
        camera = spec.worldbody.add_camera(
            name=SceneElement.CAMERA,
            pos=scene.world_T_camera[:3, 3].tolist(),
            quat=quaternion.tolist(),
        )
        camera.resolution = [resolution.width, resolution.height]
        # MuJoCo takes intrinsics in pixels only with a sensor size, whose scale cancels
        camera.sensor_size = [resolution.width * 1e-5, resolution.height * 1e-5]
        camera.focal_pixel = [intrinsics[0, 0], intrinsics[1, 1]]
        # MuJoCo measures the principal point from the image's middle, its axes
        # opposite to the image's, and to pixel edges where calibrations use centres
        camera.principal_pixel = [
            resolution.width / 2.0 - intrinsics[0, 2] - 0.5,
            resolution.height / 2.0 - intrinsics[1, 2] - 0.5,
        ]
