"""
Live hand-skeleton visualization matching the CyberOrigin demo aesthetic.

Layout expected:
  <project_root>/
    sim.py                       (this file)
    model/
      best.pth                   (ONNX inference model, despite the .pth extension)
      hand_model.pkl             (hand geometry for the visualizer)
    open_cyber_glove/            (the package)
"""

from open_cyber_glove.sdk import OpenCyberGlove
from open_cyber_glove.visualizer import HandVisualizer
import time

# ---------- config ----------
LEFT_PORT  = '/dev/ttyUSB0'          # set to None if not using the left glove
RIGHT_PORT = None                    # e.g. '/dev/ttyUSB1' when both are plugged in
CALIB_PATH = 'model/hand_model.pkl'
MODEL_PATH = 'model/best.pth'
UPDATE_HZ  = 120

# ---------- SDK setup ----------
sdk = OpenCyberGlove(
    left_port=LEFT_PORT,
    right_port=RIGHT_PORT,
    model_path=MODEL_PATH,
)
sdk.start()

print("Starting calibration — follow the prompts (relax hand, then fully flex).")
sdk.calibrate()
print("Calibration finished.")

# Report which sensors look dead / stuck before rendering
sdk.diagnose()

# ---------- visualizer ----------
visualizer = HandVisualizer(model_path=CALIB_PATH)

# ---- appearance tuning to match the CyberOrigin demo look ----
# Larger joints and thicker bones than the packaged defaults.
visualizer.joint_radius = 0.009          # red dot radius (meters)
visualizer.bone_radius  = 0.004          # blue bone radius (meters)
visualizer.joint_color  = [0.86, 0.13, 0.13]   # matte red
visualizer.bone_color   = [0.18, 0.32, 0.85]   # blue

# ---- camera: palm-facing front view ----
# We set this AFTER HandVisualizer.__init__ but before the first update(),
# and disable the auto-camera-fit so our view sticks.
visualizer.plotter.camera_position = [
    (0.0, 0.0, 0.45),   # camera position (in front of the hand, along +Z)
    (0.0, 0.0, 0.0),    # focal point (origin, where the hand renders)
    (0.0, -1.0, 0.0),   # view-up (Y-down matches the FK convention)
]
visualizer._camera_configured = True     # stop update() from overriding this

# Set a lighter background so red/blue pop like the demo
visualizer.plotter.set_background('white')

# ---------- real-time loop ----------
try:
    print("Live visualization running. Move your hand. Ctrl-C to quit.")
    period = 1.0 / UPDATE_HZ
    while True:
        if sdk.left_glove is not None:
            angles = sdk.get_angles(hand_type='left', method='model')
            visualizer.update(angles, hand_type='left')

        if sdk.right_glove is not None:
            angles = sdk.get_angles(hand_type='right', method='model')
            visualizer.update(angles, hand_type='right')

        time.sleep(period)

except KeyboardInterrupt:
    print("\nStopping...")

finally:
    sdk.stop()
    visualizer.close()