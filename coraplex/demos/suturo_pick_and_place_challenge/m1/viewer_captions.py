"""
Labels in the MuJoCo viewer: the name above every challenge object, and the last
sentence the robot said as a caption above its head.
"""

from __future__ import annotations

import textwrap
import threading
import time
from dataclasses import dataclass, field

import mujoco
import mujoco.viewer
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from m1.scene import ChallengeObject

# %% the labels


@dataclass(kw_only=True)
class ViewerCaptions:
    """
    Keeps labels over the challenge objects and a caption of the robot's last sentence
    above its head in an open viewer, following them as they move, until :meth:`stop`.
    """

    viewer: mujoco.viewer.Handle
    """
    The open viewer the labels are drawn in.
    """

    caption_font_file: str = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    """
    The TrueType font the caption is drawn in.
    """

    caption_font_size: int = 26
    """
    The height of the caption's letters, in pixels.
    """

    caption_margin: int = 10
    """
    The space around the caption's text, in pixels.
    """

    speaker_body_name: str = "head_tilt_link"
    """
    The name of the robot's body, in the simulation, above which the caption is shown.
    """

    caption_height: float = 0.35
    """
    How far above :attr:`speaker_body_name` the caption's bottom edge is, in meters.
    """

    label_height: float = 0.12
    """
    How far above an object's origin its label is, in meters.
    """

    line_length: int = 40
    """
    The most characters in one line of the caption.
    """

    caption_duration: float = 8.0
    """
    How long a sentence stays shown after the robot said it, in seconds.
    """

    refresh_period: float = 0.1
    """
    How often the labels are moved to where their bodies are, in seconds.
    """

    sentence: str = ""
    """
    The last sentence the robot said.
    """

    sentence_time: float = 0.0
    """
    The monotonic time at which :attr:`sentence` was said.
    """

    _is_running: bool = field(default=False, init=False, repr=False)
    """
    Whether the labels are still kept up to date.
    """

    def show_sentence(self, *, sentence: str) -> None:
        """
        Shows ``sentence`` above the robot's head for :attr:`caption_duration`.
        """
        self.sentence = sentence
        self.sentence_time = time.monotonic()

    def start(self) -> None:
        """
        Starts keeping the labels up to date, on a thread of their own.
        """
        self._is_running = True
        threading.Thread(target=self._keep_up_to_date, daemon=True).start()

    def stop(self) -> None:
        """
        Stops keeping the labels up to date; the last drawn ones stay.
        """
        self._is_running = False

    def _keep_up_to_date(self) -> None:
        """
        Redraws the labels every :attr:`refresh_period` while the viewer is open.
        """
        while self._is_running and self.viewer.is_running():
            self._draw()
            time.sleep(self.refresh_period)

    def _draw(self) -> None:
        """
        Replaces the viewer's extra shapes with the labels, at the bodies' current
        positions, and shows or clears the caption.
        """
        with self.viewer.lock():
            model, data, scene = self.viewer.m, self.viewer.d, self.viewer.user_scn
            scene.ngeom = 0
            for challenge_object in ChallengeObject:
                body = mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_BODY, challenge_object.value
                )
                if body < 0:
                    continue
                self._add_label(
                    scene=scene,
                    text=challenge_object.value,
                    position=data.xpos[body] + np.array([0, 0, self.label_height]),
                )
        is_recent = time.monotonic() - self.sentence_time < self.caption_duration
        caption = self._draw_caption() if self.sentence and is_recent else None
        if caption is None:
            self.viewer.clear_images()
            return
        self.viewer.set_images(caption)

    def _draw_caption(self) -> tuple[mujoco.MjrRect, np.ndarray] | None:
        """
        :return: Where in the viewer the caption goes, centred above the robot's head,
            and the caption as an image of white text on a dark box; None if the head
            is not in view.
        """
        head = self._project_onto_screen(position=self._caption_anchor())
        if head is None:
            return None
        font = ImageFont.truetype(self.caption_font_file, self.caption_font_size)
        text = "\n".join(textwrap.wrap(self.sentence, self.line_length))
        measuring = ImageDraw.Draw(Image.new("RGB", (1, 1)))
        _, _, text_width, text_height = measuring.multiline_textbbox(
            (0, 0), text, font=font
        )
        window = self.viewer.viewport
        width = min(text_width + 2 * self.caption_margin, window.width)
        height = min(text_height + 2 * self.caption_margin, window.height)
        image = Image.new("RGB", (width, height), (20, 20, 20))
        ImageDraw.Draw(image).multiline_text(
            (self.caption_margin, self.caption_margin),
            text,
            font=font,
            fill=(255, 255, 255),
            align="center",
        )
        left = int(np.clip(head[0] - width / 2, 0, window.width - width))
        bottom = int(np.clip(head[1], 0, window.height - height))
        return (
            mujoco.MjrRect(window.left + left, window.bottom + bottom, width, height),
            np.asarray(image),
        )

    def _caption_anchor(self) -> np.ndarray | None:
        """
        :return: The point in the world frame that the caption's bottom edge is centred
            on, or None if the simulation has no body :attr:`speaker_body_name`.
        """
        body = mujoco.mj_name2id(
            self.viewer.m, mujoco.mjtObj.mjOBJ_BODY, self.speaker_body_name
        )
        if body < 0:
            return None
        return self.viewer.d.xpos[body] + np.array([0, 0, self.caption_height])

    def _project_onto_screen(
        self, *, position: np.ndarray | None
    ) -> tuple[float, float] | None:
        """
        :return: The pixel of the viewer, counted from its bottom left corner, that the
            free camera shows ``position`` at, or None if it is behind the camera.
        """
        if position is None:
            return None
        camera = self.viewer.cam
        azimuth, elevation = np.radians(camera.azimuth), np.radians(camera.elevation)
        forward = np.array(
            [
                np.cos(elevation) * np.cos(azimuth),
                np.cos(elevation) * np.sin(azimuth),
                np.sin(elevation),
            ]
        )
        right = np.cross(forward, [0.0, 0.0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, forward)
        offset = position - (np.array(camera.lookat) - camera.distance * forward)
        depth = offset @ forward
        if depth <= 0:
            return None
        window = self.viewer.viewport
        focal_length = (
            window.height / 2 / np.tan(np.radians(self.viewer.m.vis.global_.fovy) / 2)
        )
        return (
            window.width / 2 + focal_length * (offset @ right) / depth,
            window.height / 2 + focal_length * (offset @ up) / depth,
        )

    @staticmethod
    def _add_label(*, scene: mujoco.MjvScene, text: str, position: np.ndarray) -> None:
        """
        Appends an invisible point carrying ``text`` to ``scene``, unless it is full.
        """
        if scene.ngeom >= scene.maxgeom:
            return
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            size=np.array([0.001, 0, 0]),
            pos=position,
            mat=np.eye(3).flatten(),
            rgba=np.array([0, 0, 0, 0]),
        )
        geom.label = text
        scene.ngeom += 1
