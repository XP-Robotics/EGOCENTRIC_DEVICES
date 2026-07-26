import numpy as np
import pickle
import pyvista as pv
from abc import ABC, abstractmethod
from .utils import forward_kinematics, DEFAULT_GT_ORDER
import torch
import threading
import time
from typing import Any


class BaseHandVisualizer(ABC):
    """
    Abstract base class for hand model visualization.

    Defines the interface all hand model implementations must follow.
    """

    @abstractmethod
    def __init__(self, model_path: str):
        """
        Args:
            model_path (str): Path to the hand model file.
        """
        self.hand_model_path = model_path

    @abstractmethod
    def update(self, pose: np.ndarray, hand_type: str = 'right') -> None:
        """
        Args:
            pose (np.ndarray): Array of joint angles.
            hand_type (str): 'left' or 'right'.
        """
        pass

    @abstractmethod
    def close(self) -> None:
        """Close the visualization viewer if active."""
        pass


class HandVisualizer(BaseHandVisualizer):
    """
    Visualizes a hand model in 3D using PyVista.

    Joint positions are computed via forward kinematics from a pose vector,
    then rendered as spheres connected by cylindrical bones. The plotter runs
    in interactive-update mode so `update()` can be called repeatedly from a
    loop to animate the hand.
    """

    HAND_CONNECTIONS = [
        (0, 1),   (1, 2),   (2, 3),   (3, 4),
        (0, 5),   (5, 6),   (6, 7),   (7, 8),
        (0, 9),   (9, 10),  (10, 11), (11, 12),
        (0, 13),  (13, 14), (14, 15), (15, 16),
        (0, 17),  (17, 18), (18, 19), (19, 20),
    ]

    def __init__(self, model_path: str):
        """
        Args:
            model_path (str): Path to the hand model pickle file.
        """
        super().__init__(model_path)
        self.hand_model = self._load_hand_model()

        self.joint_radius = self.hand_model.get('joint_radius', 0.005)
        self.bone_radius = self.hand_model.get('bone_radius', 0.0025)

        # PyVista takes RGB in 0-1 range; strip alpha if present.
        joint_color = self.hand_model.get('joint_color', [0.9, 0.1, 0.1, 1.0])
        bone_color = self.hand_model.get('bone_color', [0.1, 0.1, 0.9, 1.0])
        self.joint_color = list(joint_color[:3])
        self.bone_color = list(bone_color[:3])

        # Create the plotter. `interactive_update=True` lets us call
        # plotter.update() repeatedly from an animation loop.
        self.plotter = pv.Plotter(window_size=(900, 900))
        self.plotter.set_background('white')

        # Maps a per-joint or per-bone key -> the actor rendering it.
        # We update these in place (SetPosition for spheres, swap for bones)
        # instead of clearing and re-adding every frame.
        self.node_map: dict = {}

        self._camera_configured = False
        self._is_open = True

        # Non-blocking show: opens the window but returns immediately so the
        # caller can drive the update loop.
        self.plotter.show(interactive_update=True, auto_close=False)

    # ---------- setup ----------

    def _load_hand_model(self) -> dict:
        try:
            with open(self.hand_model_path, 'rb') as f:
                return pickle.load(f)
        except FileNotFoundError:
            raise FileNotFoundError(f"Hand model file not found: {self.hand_model_path}")
        except Exception as e:
            raise RuntimeError(f"Error loading hand model from {self.hand_model_path}: {e}")

    def _configure_camera(self) -> None:
        """
        Frame both hands. Called once, right after the first update, so we
        already know the joint scale.
        """
        left_joints = np.asarray(self.hand_model['left']['joint_pos']) / 1000.0
        right_joints = np.asarray(self.hand_model['right']['joint_pos']) / 1000.0
        all_joints = np.vstack([left_joints, right_joints])
        max_spread = float(np.max(np.ptp(all_joints, axis=0)))
        distance = max(0.3, max_spread * 3.0)

        # (camera position, focal point, view-up). Y-down matches the
        # convention used in the original Open3D setup.
        self.plotter.camera_position = [
            (0.0, 0.0, distance),
            (0.0, 0.0, 0.0),
            (0.0, -1.0, 0.0),
        ]
        self._camera_configured = True

    def _init_hand_model(self) -> None:
        """Prime the scene with a zero-angle pose for both hands."""
        init_angles = np.zeros(len(DEFAULT_GT_ORDER))
        self.update(init_angles, hand_type='right')
        self.update(init_angles, hand_type='left')

    # ---------- kinematics ----------

    def get_joints(
        self,
        pose: np.ndarray,
        hand_type: str = 'right',
        backend: Any = np,
        dtype: torch.dtype = torch.float32,
        device: str = 'cpu',
    ) -> np.ndarray:
        """
        Run forward kinematics and return joint positions in meters.
        """
        angle_dict: dict = {}
        for i, angle_name in enumerate(DEFAULT_GT_ORDER):
            finger, joint, dof = angle_name.split('_')
            angle_dict.setdefault(finger, {}).setdefault(joint, {})[dof] = pose[..., i]
        joints, _ = forward_kinematics(
            self.hand_model[hand_type], angle_dict, hand_type, backend, dtype, device
        )
        return np.asarray(joints) / 1000.0  # mm -> m

    # ---------- per-frame update ----------

    def update(self, pose: np.ndarray, hand_type: str = 'right') -> None:
        """
        Push a new pose into the scene and redraw.

        Args:
            pose (np.ndarray): Joint-angle vector in the DEFAULT_GT_ORDER layout.
            hand_type (str): 'left' or 'right'.
        """
        if not self._is_open:
            return

        joints = self.get_joints(pose, hand_type)

        # Joints (spheres) — position update only, no mesh rebuild.
        for idx, pos in enumerate(joints):
            key = f'joint_{hand_type}_{idx}'
            self._update_sphere(key, pos)

        # Bones (cylinders) — mesh must be rebuilt because length changes.
        for i, j in self.HAND_CONNECTIONS:
            key = f'bone_{hand_type}_{i}_{j}'
            self._update_bone(key, joints[i], joints[j])

        if not self._camera_configured:
            self._configure_camera()

        # Equivalent of Open3D's poll_events() + update_renderer().
        self.plotter.update()

    def _update_sphere(self, key: str, position: np.ndarray) -> None:
        """
        Add a sphere at `position` on first call; on subsequent calls just move
        the existing actor via SetPosition. Much cheaper than re-adding.
        """
        pos = [float(v) for v in position]
        actor = self.node_map.get(key)

        if actor is None:
            sphere = pv.Sphere(radius=self.joint_radius, center=(0.0, 0.0, 0.0))
            actor = self.plotter.add_mesh(
                sphere, color=self.joint_color, smooth_shading=True
            )
            actor.SetPosition(*pos)
            self.node_map[key] = actor
        else:
            actor.SetPosition(*pos)

    def _update_bone(self, key: str, start: np.ndarray, end: np.ndarray) -> None:
        """
        Replace the cylinder connecting two joints. Because both endpoints
        (and therefore the length) change every frame, we build a fresh
        cylinder and swap the actor. Only ~20 bones per hand, so the cost is
        negligible at 120 Hz.
        """
        direction = end - start
        length = float(np.linalg.norm(direction))
        if length < 1e-6:
            return

        center = (start + end) / 2.0
        dir_unit = direction / length

        cylinder = pv.Cylinder(
            center=center.tolist(),
            direction=dir_unit.tolist(),
            radius=self.bone_radius,
            height=length,
        )

        if key in self.node_map:
            self.plotter.remove_actor(self.node_map[key], render=False)

        self.node_map[key] = self.plotter.add_mesh(
            cylinder, color=self.bone_color, smooth_shading=True
        )

    # ---------- lifecycle ----------

    def close(self) -> None:
        """Close the plotter window."""
        if not self._is_open:
            return
        self._is_open = False
        try:
            self.plotter.close()
        except Exception:
            pass

    # ---------- tuning panel ----------

    def enable_tuning_panel(self, glove, model, hand_type: str) -> None:
        """
        Launch a PyVista window with sliders that write directly into
        `glove.custom_tuning`, alongside a live hand preview.

        Notes on layout: PyVista's slider widgets live inside the 3D scene, not
        in a separate Qt panel. With MODEL_OUTPUT_SIZE=22 that's a lot of
        sliders and they'll be tightly packed along the left edge. If you want
        a proper docked side panel with real Qt widgets, install pyvistaqt
        (`pip install pyvistaqt pyqt5`) and swap `pv.Plotter` below for
        `pyvistaqt.BackgroundPlotter` — its `main_menu` / `.app_window` gives
        you a real QMainWindow you can add a QVBoxLayout of QSliders to.

        Args:
            glove: Glove instance whose custom_tuning we're editing.
            model: ONNX model for inference.
            hand_type (str): 'left' or 'right'.
        """
        num_outputs = glove.MODEL_OUTPUT_SIZE

        # Replace the plotter with a fresh one that owns the sliders too.
        try:
            self.plotter.close()
        except Exception:
            pass

        self.plotter = pv.Plotter(window_size=(1100, 900))
        self.plotter.set_background('white')
        self.node_map = {}
        self._camera_configured = False
        self._is_open = True
        self.plotter.show(interactive_update=True, auto_close=False)

        # Stack sliders vertically along the left edge. Coordinates are
        # fractional viewport units, (0,0) bottom-left, (1,1) top-right.
        slot = 0.95 / max(num_outputs, 1)
        for i in range(num_outputs):
            y = 0.98 - i * slot

            def make_cb(idx):
                def cb(value):
                    glove.custom_tuning[idx] = float(value)
                return cb

            self.plotter.add_slider_widget(
                callback=make_cb(i),
                rng=[0.7, 1.3],
                value=float(glove.custom_tuning[i]),
                title=f"S{i + 1}",
                pointa=(0.02, y),
                pointb=(0.16, y),
                style='modern',
                title_height=0.012,
            )

        # Keyboard shortcut: 'r' resets all tuning parameters. (PyVista slider
        # widgets don't expose a public setter for the displayed value in all
        # versions, so we can't cleanly snap the on-screen sliders back — the
        # underlying values do reset, and closing/reopening reflects them.)
        def on_reset():
            for i in range(num_outputs):
                glove.custom_tuning[i] = 1.0
            print("[Tuning] custom_tuning reset to 1.0 for all sensors.")

        self.plotter.add_key_event('r', on_reset)
        self.plotter.add_text(
            "Press 'r' to reset all sliders",
            position='lower_right',
            font_size=9,
            color='gray',
        )

        # Background thread pulls glove data and pushes updates. VTK/PyVista
        # rendering isn't strictly thread-safe, so if you hit crashes on your
        # platform, move `self.update(...)` to the main thread via a
        # queue+timer_event pattern.
        running = threading.Event()
        running.set()

        def update_loop():
            while running.is_set():
                try:
                    data = glove.get_data()
                    angles = glove.inference(data, method='model', model=model)
                    self.update(angles, hand_type=hand_type)
                except Exception as e:
                    print(f"[Error] in visualizer update loop: {e}")
                time.sleep(1 / 120)  # ~120 Hz

        thread = threading.Thread(target=update_loop, daemon=True)
        thread.start()

        # Block on the window until the user closes it, then stop the thread.
        try:
            self.plotter.show(auto_close=True)
        finally:
            running.clear()
            thread.join(timeout=1.0)
            self._is_open = False