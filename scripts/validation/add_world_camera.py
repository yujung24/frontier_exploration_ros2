#!/usr/bin/env python3
"""Add a static overhead camera to a disposable validation world."""
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from coverage_monitor import parse_pgm


world_path, reference_path, output_path = map(Path, sys.argv[1:])
metadata = yaml.safe_load(reference_path.read_text())
pixels = parse_pgm(reference_path.parent / metadata["image"])[::-1]
rows, cols = np.nonzero((255 - pixels) / 255 <= metadata["free_thresh"])
resolution = metadata["resolution"]
ox, oy, _ = metadata["origin"]
x = ox + (cols.min() + cols.max() + 1) * resolution / 2
y = oy + (rows.min() + rows.max() + 1) * resolution / 2
width = (cols.max() - cols.min() + 1) * resolution
height = (rows.max() - rows.min() + 1) * resolution
hfov = 1.05
z = 1.15 * max(width, height * 4/3) / (2 * math.tan(hfov / 2))
tree = ET.parse(world_path)
world = tree.getroot().find("world")
rate = os.getenv("FRONTIER_PHYSICS_UPDATE_RATE")
if rate is not None and os.getenv("FRONTIER_PHYSICS_USE_COMMAND") != "1":
    physics = world.find("physics")
    if physics is None:
        physics = ET.SubElement(world, "physics", name="validation_physics", type="ode")
    rate_node = physics.find("real_time_update_rate")
    if rate_node is None:
        rate_node = ET.SubElement(physics, "real_time_update_rate")
    rate_node.text = str(float(rate))
camera = ET.fromstring(f"""
<model name="validation_camera">
  <static>true</static>
  <pose>{x} {y} {z} 0 {math.pi / 2} {math.pi / 2}</pose>
  <link name="camera">
    <sensor name="overhead" type="camera">
      <always_on>true</always_on><update_rate>6</update_rate>
      <camera>
        <horizontal_fov>{hfov}</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.1</near><far>100</far></clip>
      </camera>
      <plugin name="validation_camera" filename="libgazebo_ros_camera.so">
        <camera_name>validation_camera</camera_name>
      </plugin>
    </sensor>
  </link>
</model>
""")
world.append(camera)
tree.write(output_path, encoding="utf-8")
