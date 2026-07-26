import os
import shutil
import cv2
import pandas as pd
import rosbag2_py

from sensor_msgs.msg import Imu
from sensor_msgs.msg import CompressedImage
from rclpy.serialization import serialize_message

VIDEO_PATH = "/mnt/d/Downloads/video.mp4"
CSV_PATH = "/mnt/d/Downloads/imu.csv"
OUTPUT = "camera_imu"

if os.path.exists(OUTPUT):
    shutil.rmtree(OUTPUT)

cap = cv2.VideoCapture(VIDEO_PATH)
fps = cap.get(cv2.CAP_PROP_FPS)
nframes = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
period = int(1e9 / fps)  # Nanoseconds per frame

print("FPS:", fps)
print("Frames:", nframes)

imu = pd.read_csv(CSV_PATH)
# FIXED: Read initial time as float to preserve decimals
t0 = float(imu.iloc[0]['timestamp'])
print("IMU Samples:", len(imu))

# FIXED: Safely detect timestamp unit using floats
sample_diff = float(imu.iloc[1]['timestamp']) - t0
if sample_diff < 1.0:
    time_multiplier = 1_000_000_000  # Seconds to Nanoseconds
    print("Detected IMU unit: Seconds")
elif sample_diff < 1000.0:
    time_multiplier = 1_000_000      # Milliseconds to Nanoseconds
    print("Detected IMU unit: Milliseconds")
else:
    time_multiplier = 1              # Already Nanoseconds
    print("Detected IMU unit: Nanoseconds")

writer = rosbag2_py.SequentialWriter()

storage = rosbag2_py.StorageOptions(
    uri=OUTPUT,
    storage_id='mcap'
)

converter = rosbag2_py.ConverterOptions(
    input_serialization_format='cdr',
    output_serialization_format='cdr'
)

writer.open(storage, converter)

cam_topic = rosbag2_py.TopicMetadata(
    name='/camera/image/compressed',
    type='sensor_msgs/msg/CompressedImage',
    serialization_format='cdr'
)

imu_topic = rosbag2_py.TopicMetadata(
    name='/imu',
    type='sensor_msgs/msg/Imu',
    serialization_format='cdr'
)

writer.create_topic(cam_topic)
writer.create_topic(imu_topic)

camera_events = []
for i in range(nframes):
    ts = int(i * period)
    camera_events.append((ts, 'cam', i))
print("Camera Events:", len(camera_events))

imu_events = []
for idx, row in imu.iterrows():
    # FIXED: Math is done as floats first, then multiplied, THEN cast to integer
    ts = int((float(row['timestamp']) - t0) * time_multiplier)
    imu_events.append((ts, 'imu', idx))
print("IMU Events:", len(imu_events))

events = camera_events + imu_events
events.sort(key=lambda x: x[0])
print("Total Merged Events:", len(events))

frames = []
cap = cv2.VideoCapture(VIDEO_PATH)
while True:
    ret, frame = cap.read()
    if not ret:
        break
    frames.append(frame)
cap.release()
print("Buffered Frames:", len(frames))

count = 0
for ts, typ, idx in events:

    ##########################################
    # CAMERA
    ##########################################
    if typ == 'cam':
        if idx >= len(frames):
            continue
        frame = frames[idx]

        success, jpg = cv2.imencode('.jpg', frame)
        if not success:
            continue

        msg = CompressedImage()
        msg.header.stamp.sec = int(ts // 1000000000)
        msg.header.stamp.nanosec = int(ts % 1000000000)
        msg.header.frame_id = 'camera'
        msg.format = 'jpeg'
        msg.data = jpg.tobytes()

        serialized = serialize_message(msg)
        writer.write('/camera/image/compressed', serialized, ts)

    ##########################################
    # IMU
    ##########################################
    else:
        row = imu.iloc[idx]

        msg = Imu()
        msg.header.stamp.sec = int(ts // 1000000000)
        msg.header.stamp.nanosec = int(ts % 1000000000)
        msg.header.frame_id = 'imu'

        msg.linear_acceleration.x = float(row['ax'])
        msg.linear_acceleration.y = float(row['ay'])
        msg.linear_acceleration.z = float(row['az'])

        msg.angular_velocity.x = float(row['gx'])
        msg.angular_velocity.y = float(row['gy'])
        msg.angular_velocity.z = float(row['gz'])

        msg.orientation.w = 1.0  

        serialized = serialize_message(msg)
        writer.write('/imu', serialized, ts)

    count += 1
    if count % 1000 == 0:
        print(f"Processed {count}/{len(events)} events...")

writer.close()
print("\nDONE\nMCAP Output Location:", OUTPUT)