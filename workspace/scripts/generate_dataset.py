#!/usr/bin/env python3
"""
Take photos of the obstacles from random camera poses, with bounding boxes.

Needs worlds/dataset_pool.sdf running and PAUSED (in another terminal):
    gz sim worlds/dataset_pool.sdf
Then:
    python3 scripts/generate_dataset.py --count 500
    python3 scripts/generate_dataset.py --count 500 --underwater   # with water

For every photo the script:
  1. every --per-layout photos rearranges the obstacles (random_layout), then
     picks a target and a camera pose around it (random_pose),
  2. moves the camera there (Gazebo service set_pose),
  3. advances the paused simulation by --steps physics steps, which is exactly
     one camera frame (update_rate 10 Hz = 100 steps of 1 ms),
  4. waits for the boxes and the image of that frame (same time stamp) and
     saves them to dataset/raw:
         images/image_0000000.png
         boxes/boxes_0000000.csv    label,x_center,y_center,width,height (pixels)
     The numbers go on after the files already there, so runs add up.
scripts/convert_to_yolo.py turns them into a YOLO dataset.

The image is the clean image of the camera (models/dataset_camera/model.sdf).
With --underwater it is the same image after the underwater camera
post-processing (src/underwater_camera_proc, issue #4) with the water of
params/underwater_camera.yaml, so it looks like the drone's front camera.
"""

import argparse
import math
import random
import subprocess
import tempfile
import threading
import time
import uuid
from pathlib import Path

import cv2
import numpy as np
import yaml
from gz.msgs10 import image_pb2
from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

WORLD = "dataset_pool"
CAMERA = "dataset_camera"
WORKSPACE = Path.home() / "workspace"
RAW_DIR = WORKSPACE / "dataset/raw"

# Topics of the camera (models/dataset_camera/model.sdf)
BOXES_TOPIC = "/dataset_camera/boxes"
RGBD_TOPIC = "/dataset_camera/rgbd"  # .../image, .../depth_image, .../camera_info
UNDERWATER_TOPIC = "/dataset_camera/underwater/image"

# Underwater camera post-processing (issue #4)
UNDERWATER_BUILD = WORKSPACE / "scripts/build_underwater_camera.sh"
UNDERWATER_RUN = WORKSPACE / "scripts/run_underwater_camera.sh"
UNDERWATER_CONFIG = WORKSPACE / "params/underwater_camera.yaml"

# Obstacles that can be used, by their <name> in worlds/dataset_pool.sdf.
#   base_z   - z of the model origin [m]
#   center_z - height of the point to aim at, above the origin [m]
#   radius   - space the object needs around its origin, seen from above [m]
#   distance - (min, max) distance of the camera from the object [m], optional
#   keepout  - the camera stays this far from the origin of every part [m], default 0.5
#   aim_jitter - (sideways, vertical) how far from the centre the camera may aim [m], optional
#   parts    - for an obstacle made of several models: {model name: (dx, dy)},
#              the offsets from the group centre in the group's own frame [m]
#              (each part is a separate model, because it needs its own box)
# A new obstacle needs an entry here, otherwise it is never moved.

# The slalom: 9 pipes in 3 rows, red in the middle of each row (the positions
# of the pipes of the Fuel model robosub25_slalom, around the middle of the group).
SLALOM_PARTS = {
    "slalom_p0": (-1.5, -2.0), "slalom_p1": (0.0, -2.0), "slalom_p2": (1.5, -2.0),
    "slalom_p3": (-2.0, 0.0), "slalom_p4": (-0.5, 0.0), "slalom_p5": (1.0, 0.0),
    "slalom_p6": (-1.0, 2.0), "slalom_p7": (0.5, 2.0), "slalom_p8": (2.0, 2.0),
}
OBJECTS = {
    "gate25": {"base_z": -2.0, "center_z": 0.76, "radius": 1.6},
    "slalom": {"base_z": -2.0, "center_z": 0.45, "radius": 3.0,
               "distance": (3.0, 9.0), "parts": SLALOM_PARTS},
    # Bin: 0.30 x 0.61 m, 0.15 m tall, origin at the floor of the bin.
    "bin": {"base_z": -1.99, "center_z": 0.08, "radius": 0.6,
            "distance": (1.0, 5.0), "aim_jitter": (0.6, 0.3), "keepout": 0.7},
    # Torpedo boards: 0.6 x 0.6 m, between 0.5 and 1.1 m above the origin (floor).
    "torpedo_v1": {"base_z": -2.0, "center_z": 0.8, "radius": 0.5,
                   "distance": (1.5, 6.0), "aim_jitter": (0.6, 0.4), "keepout": 0.6},
    "torpedo_v2": {"base_z": -2.0, "center_z": 0.8, "radius": 0.5,
                   "distance": (1.5, 6.0), "aim_jitter": (0.6, 0.4), "keepout": 0.6},
    # Octagon: ring 2.74 m across at the surface (z = 0), pictures 0.2 m below it.
    # The camera stays 3 m or more from the centre, so never inside a picture.
    "octagon": {"base_z": 0.0, "center_z": -0.2, "radius": 1.6,
                "distance": (3.0, 9.0), "aim_jitter": (0.8, 0.3), "keepout": 1.8},
    # Table: 1.18 x 0.66 m, origin on the table top, legs 0.86 m below it.
    "table": {"base_z": -1.14, "center_z": -0.3, "radius": 0.8,
              "distance": (1.5, 6.0), "aim_jitter": (0.8, 0.4), "keepout": 0.9},
    # Small objects lying on the floor: close photos only, they get tiny quickly.
    "bottle": {"base_z": -1.97, "center_z": 0.0, "radius": 0.3,
               "distance": (0.8, 3.5), "aim_jitter": (0.3, 0.15)},
    "ladle": {"base_z": -1.973, "center_z": 0.0, "radius": 0.3,
              "distance": (0.8, 3.5), "aim_jitter": (0.3, 0.15)},
}
MAX_OBJECTS = 3           # most obstacles visible in one layout
LAYOUT_X = (-3.0, 3.0)    # where obstacle origins may be [m]
LAYOUT_Y = (-3.0, 3.0)

# Where the camera may be. Water is between the floor (z = -2) and the surface (z = 0).
CAMERA_X = (-6.0, 6.0)    # check against the pool size
CAMERA_Y = (-8.0, 8.0)
DISTANCE = (1.0, 8.0)     # from the target, along its local y [m]
SIDEWAYS = (-3.0, 3.0)    # along its local x [m]
DEPTH = (-1.8, -0.2)      # z [m]
AIM_JITTER = (1.5, 0.6)   # look at a point up to this far from the target centre (sideways, z) [m]
MAX_ROLL = math.radians(10)
EMPTY_SHARE = 0.1         # share of photos looking away from the target (others may be visible)


def part_points(name, pose):
    """World (x, y) of every model of obstacle `name`, placed at pose (x, y, yaw)."""
    ox, oy, oyaw = pose
    c, s = math.cos(oyaw), math.sin(oyaw)
    parts = OBJECTS[name].get("parts") or {name: (0.0, 0.0)}
    return {model: (ox + c * dx - s * dy, oy + s * dx + c * dy)
            for model, (dx, dy) in parts.items()}


def random_layout(rng, uses):
    """Return {name: (x, y, yaw)} of the obstacles shown in the next layout.

    uses: {name: how many photos aimed at it so far}. The least used obstacle
    is always included, the others are random.
    """
    least = min(OBJECTS, key=lambda n: (uses[n], rng.random()))
    others = [n for n in OBJECTS if n != least]
    extra = rng.randint(0, min(MAX_OBJECTS - 1, len(others)))
    names = [least] + rng.sample(others, extra)

    while True:
        for _ in range(300):
            layout = {}
            for name in names:
                x, y = rng.uniform(*LAYOUT_X), rng.uniform(*LAYOUT_Y)
                if any(math.hypot(x - ox, y - oy) < OBJECTS[name]["radius"] + OBJECTS[o]["radius"]
                       for o, (ox, oy, _) in layout.items()):
                    break  # overlap: start the whole layout again
                layout[name] = (x, y, rng.uniform(-math.pi, math.pi))
            if len(layout) == len(names):
                return layout
        if len(names) == 1:
            raise SystemExit(f"Cannot place {names[0]}. Check LAYOUT_X/Y and its radius.")
        names.pop()  # too crowded: leave out the last of the extra obstacles


def random_pose(rng, name, layout):
    """Return (x, y, z, roll, pitch, yaw) of a camera aimed at obstacle `name`."""
    ox, oy, oyaw = layout[name]
    c, s = math.cos(oyaw), math.sin(oyaw)
    distance = OBJECTS[name].get("distance", DISTANCE)
    jitter = OBJECTS[name].get("aim_jitter", AIM_JITTER)
    obstacles = [(px, py, OBJECTS[n].get("keepout", 0.5)) for n, pose in layout.items()
                 for px, py in part_points(n, pose).values()]
    center_z = OBJECTS[name]["base_z"] + OBJECTS[name]["center_z"]

    for _ in range(1000):
        side = rng.choice((-1, 1))  # in front of or behind the target
        u, v = rng.uniform(*SIDEWAYS), side * rng.uniform(*distance)
        x, y = ox + c * u - s * v, oy + s * u + c * v
        if (CAMERA_X[0] <= x <= CAMERA_X[1] and CAMERA_Y[0] <= y <= CAMERA_Y[1]
                and all(math.hypot(x - px, y - py) >= k for px, py, k in obstacles)):
            break
    else:
        raise SystemExit(f"No camera position for {name}. Check CAMERA_X/Y.")
    z = rng.uniform(*DEPTH)

    # Aim at a random point around the target centre, so it is not always
    # in the middle of the image and is sometimes cut off by the image border.
    a = rng.uniform(-jitter[0], jitter[0])
    tz = center_z + rng.uniform(-jitter[1], jitter[1])
    dx, dy, dz = ox + c * a - x, oy + s * a - y, tz - z

    # The camera looks along its own +x axis: yaw turns it left/right,
    # a positive pitch tilts it down (hence the minus sign).
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    if rng.random() < EMPTY_SHARE:
        yaw += rng.uniform(math.radians(90), math.radians(270))  # look away
    roll = rng.uniform(-MAX_ROLL, MAX_ROLL)
    return x, y, z, roll, pitch, yaw


def quaternion(roll, pitch, yaw):
    """Roll/pitch/yaw (as in SDF poses) to a quaternion (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def stamp(msg):
    """Sim time of a message [ns]; the frames of one render share it."""
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec


class Camera:
    """Moves the dataset camera and collects the boxes and images it publishes."""

    def __init__(self, image_topic, helper=None):
        """helper: process the images come through (underwater post-processing), or None."""
        self.node = Node()
        self.helper = helper
        self.lock = threading.Lock()
        self.boxes = {}   # time stamp -> [(label, x_min, y_min, x_max, y_max)]
        self.images = {}  # time stamp -> image (BGR, as OpenCV saves it)
        self.newest = -1  # newest time stamp received
        # Subscribing also makes Gazebo render the sensors: it skips sensors
        # that nobody listens to.
        if not (self.node.subscribe(AnnotatedAxisAligned2DBox_V, BOXES_TOPIC, self._on_boxes)
                and self.node.subscribe(image_pb2.Image, image_topic, self._on_image)):
            raise SystemExit("Cannot subscribe to the camera topics.")

    def _on_boxes(self, msg):
        boxes = [(b.label, b.box.min_corner.x, b.box.min_corner.y,
                  b.box.max_corner.x, b.box.max_corner.y) for b in msg.annotated_box]
        with self.lock:
            self.boxes[stamp(msg)] = boxes
            self.newest = max(self.newest, stamp(msg))

    def _on_image(self, msg):
        if msg.pixel_format_type not in (image_pb2.RGB_INT8, image_pb2.BGR_INT8):
            print(f"\nSkipping an image in pixel format {msg.pixel_format_type}")
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = image[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        if msg.pixel_format_type == image_pb2.RGB_INT8:
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        with self.lock:
            self.images[stamp(msg)] = image
            self.newest = max(self.newest, stamp(msg))

    def _call(self, service, request, request_type):
        ok, reply = self.node.request(f"/world/{WORLD}/{service}", request,
                                      request_type, Boolean, 3000)
        if not (ok and reply.data):
            raise SystemExit(f"Gazebo service {service} failed. "
                             "Is worlds/dataset_pool.sdf running?")

    def move(self, x, y, z, roll, pitch, yaw, name=CAMERA):
        """Move a model (by default the camera)."""
        pose = Pose(name=name)
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        o = pose.orientation
        o.x, o.y, o.z, o.w = quaternion(roll, pitch, yaw)
        self._call("set_pose", pose, Pose)

    def apply_layout(self, layout):
        """Place the obstacles of the layout, move all the others far away."""
        for i, (name, obj) in enumerate(OBJECTS.items()):
            if name in layout:
                yaw = layout[name][2]
                for model, (x, y) in part_points(name, layout[name]).items():
                    self.move(x, y, obj["base_z"], 0, 0, yaw, name=model)
            else:
                for j, model in enumerate(obj.get("parts") or [name]):
                    self.move(1000.0 + 10 * i, 1000.0 + 10 * j, -50.0, 0, 0, 0, name=model)

    def take_photo(self, steps, timeout=30.0, retry=3.0):
        """Run one camera frame of simulation; return its (boxes, image).

        Frames received before the step (older poses) are ignored. A frame is
        a boxes message and an image with the same time stamp, so the boxes
        always belong to the image they are saved with.
        """
        with self.lock:
            after = self.newest
        deadline = time.time() + timeout
        while time.time() < deadline:
            self._call("control", WorldControl(pause=True, multi_step=steps), WorldControl)
            # Step again if no frame comes within `retry` s: at the start the
            # subscriptions (or the underwater post-processing) may still be
            # getting ready. The camera pose stays the same.
            step_deadline = min(time.time() + retry, deadline)
            while time.time() < step_deadline:
                if self.helper is not None and self.helper.poll() is not None:
                    raise SystemExit("The underwater camera post-processing stopped (exit code "
                                     f"{self.helper.returncode}), see its error above.")
                with self.lock:
                    done = [s for s in self.boxes if s > after and s in self.images]
                    if done:
                        s = max(done)
                        frame = self.boxes[s], self.images[s]
                        self.boxes = {k: v for k, v in self.boxes.items() if k > s}
                        self.images = {k: v for k, v in self.images.items() if k > s}
                        return frame
                time.sleep(0.02)
        raise SystemExit("No frame from the camera. Is worlds/dataset_pool.sdf running "
                         "and paused?")


def start_underwater():
    """Start the underwater post-processing on the dataset camera.

    Uses the water of params/underwater_camera.yaml (the drone's front camera)
    with the topics switched to the dataset camera, in a temporary config file.
    Returns (process, path of that file); stop_underwater() stops and removes them.
    """
    missing = [p for p in (UNDERWATER_BUILD, UNDERWATER_RUN, UNDERWATER_CONFIG) if not p.exists()]
    if missing:
        raise SystemExit("--underwater needs the underwater camera post-processing "
                         f"(issue #4), missing: {', '.join(str(p) for p in missing)}")
    config = yaml.safe_load(UNDERWATER_CONFIG.read_text())
    config["topics"].update({
        "input_rgb_topic": f"{RGBD_TOPIC}/image",
        "input_depth_topic": f"{RGBD_TOPIC}/depth_image",
        "input_camera_info_topic": f"{RGBD_TOPIC}/camera_info",
        "output_image_topic": UNDERWATER_TOPIC,
    })
    print("Building the underwater camera post-processing...")
    subprocess.run(["bash", str(UNDERWATER_BUILD)], check=True, stdout=subprocess.DEVNULL)
    with tempfile.NamedTemporaryFile("w", prefix="dataset_underwater_", suffix=".yaml",
                                     delete=False) as f:
        yaml.safe_dump(config, f)
    config_path = Path(f.name)
    try:
        # Its errors go to stderr, so they show in this terminal.
        process = subprocess.Popen(["bash", str(UNDERWATER_RUN), str(config_path)],
                                   stdout=subprocess.DEVNULL)
    except OSError:
        config_path.unlink()
        raise
    return process, config_path


def stop_underwater(process, config_path):
    """Stop the underwater post-processing and remove its temporary config file."""
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
    config_path.unlink(missing_ok=True)


def next_number():
    """Number for the next frame: one after the highest already in RAW_DIR."""
    numbers = [int(p.stem.split("_")[1]) for p in (RAW_DIR / "boxes").glob("boxes_*.csv")]
    return max(numbers, default=-1) + 1


def save_frame(number, boxes, image, layout_id):
    """Save one frame in the layout scripts/convert_to_yolo.py reads."""
    for folder in ("images", "boxes", "layouts"):
        (RAW_DIR / folder).mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(RAW_DIR / f"images/image_{number:07d}.png"), image):
        raise SystemExit(f"Cannot write images to {RAW_DIR}")
    lines = ["label,x_center,y_center,width,height"]
    for label, x0, y0, x1, y1 in boxes:
        lines.append(f"{label},{(x0 + x1) / 2:.6f},{(y0 + y1) / 2:.6f},"
                     f"{x1 - x0:.6f},{y1 - y0:.6f}")
    # Photos of one layout must end up in the same train/val split.
    (RAW_DIR / f"layouts/layout_{number:07d}.txt").write_text(layout_id + "\n")
    # Written after the image: a boxes file always has its image.
    (RAW_DIR / f"boxes/boxes_{number:07d}.csv").write_text("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    parser.add_argument("--count", type=int, default=500, help="number of photos")
    parser.add_argument("--underwater", action="store_true",
                        help="add the water of the drone's front camera (issue #4)")
    parser.add_argument("--steps", type=int, default=100,
                        help="physics steps per photo = one camera frame (default 100)")
    parser.add_argument("--seed", type=int, default=None,
                        help="random seed, to get the same poses again")
    parser.add_argument("--per-layout", type=int, default=10,
                        help="photos before the obstacles are rearranged")
    args = parser.parse_args()
    if args.per_layout < 1:
        parser.error("--per-layout must be at least 1")

    rng = random.Random(args.seed)
    underwater, config_path = start_underwater() if args.underwater else (None, None)
    try:
        camera = Camera(UNDERWATER_TOPIC if underwater else f"{RGBD_TOPIC}/image", underwater)
        # The first frames after the start are often dark or black (the renderer
        # is not ready yet): take two and drop them.
        for _ in range(2):
            camera.take_photo(args.steps)
        first = next_number()
        uses = dict.fromkeys(OBJECTS, 0)
        run_id = uuid.uuid4().hex[:8]  # not from the seed: unique in every run
        for i in range(args.count):
            if i % args.per_layout == 0:
                layout = random_layout(rng, uses)
                layout_id = f"{run_id}-{i // args.per_layout}"
                camera.apply_layout(layout)
            target = min(layout, key=lambda n: (uses[n], rng.random()))
            uses[target] += 1
            camera.move(*random_pose(rng, target, layout))
            save_frame(first + i, *camera.take_photo(args.steps), layout_id)
            print(f"\r{i + 1}/{args.count} photos", end="", flush=True)
    finally:
        if underwater:
            stop_underwater(underwater, config_path)
    print(f"\nSaved in {RAW_DIR}. Next: python3 scripts/convert_to_yolo.py")


if __name__ == "__main__":
    main()
