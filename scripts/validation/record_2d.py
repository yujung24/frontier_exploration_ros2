#!/usr/bin/env python3
"""Record live SLAM, robot TF and the mission's exact ComputePathToPose result."""
import json
import math
import os
import time
from pathlib import Path
import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image as CameraImage
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from tf2_ros import Buffer, TransformListener

cv2.setNumThreads(1)

class Recorder(Node):
    def __init__(self):
        super().__init__('validation_video')
        self.grid = None
        self.plan = []
        self.trail = []
        self.start = time.monotonic()
        self.global_writer = None
        self.camera_writer = None
        self.camera_final_writer = None
        self.video_label = os.getenv('FRONTIER_VIDEO_LABEL', Path.cwd().name)
        self.create_subscription(CameraImage, '/validation_camera/image_raw', self.camera_cb,
                                 QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.writer = self.open_video('exploration_and_global.mp4', 12)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, qos)
        self.create_subscription(NavPath, '/mission/global_path', self.path_cb, qos)
        self.create_timer(.5, self.frame)
        self.last_image = None
    def open_video(self, name, fps):
        writer = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*'mp4v'), fps, (960,720))
        if not writer.isOpened(): raise RuntimeError(f'Cannot open video: {name}')
        return writer
    def camera_cb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = image[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        frame = image.copy() if msg.encoding == 'bgr8' else cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        cv2.putText(frame, self.video_label, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    .6, (255, 255, 255), 2, cv2.LINE_AA)
        if self.camera_writer is None:
            self.camera_writer = self.open_camera_video('gazebo_exploration_and_global.mp4', msg)
        self.camera_writer.write(frame)
        if self.plan:
            if self.camera_final_writer is None:
                self.camera_final_writer = self.open_camera_video('gazebo_final_navigation.mp4', msg)
            self.camera_final_writer.write(frame)

    def open_camera_video(self, name, msg):
        writer = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*'mp4v'), 12, (msg.width, msg.height))
        if not writer.isOpened():
            raise RuntimeError(f'Cannot open video: {name}')
        return writer

    def map_cb(self, msg):
        self.grid = msg
    def path_cb(self, msg):
        self.plan = [(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        Path('global_path_xy.json').write_text(json.dumps(self.plan))
        if self.global_writer is None:
            self.global_writer = self.open_video('global_planning_and_navigation.mp4', 2)
    def frame(self):
        if self.grid is None:
            return
        m = self.grid
        cells = np.asarray(m.data).reshape(m.info.height,m.info.width)
        colors = np.full((*cells.shape,3), (60,72,88), dtype=np.uint8)
        colors[cells==0] = (225,229,235)
        colors[cells>=65] = (15,22,33)
        # Crop known space with padding so the map remains readable.
        yy,xx = np.nonzero(cells>=0)
        if not len(xx):return
        x0,x1=max(0,int(xx.min())-8), min(m.info.width,int(xx.max())+9)
        y0,y1=max(0,int(yy.min())-8), min(m.info.height,int(yy.max())+9)
        scale=min(880/(x1-x0),550/(y1-y0))
        w,h=int((x1-x0)*scale),int((y1-y0)*scale)
        image=Image.new('RGB',(960,720),(22,30,45))
        image.paste(Image.fromarray(colors[y0:y1,x0:x1][::-1]).resize((w,h),Image.NEAREST),((960-w)//2,100))
        draw=ImageDraw.Draw(image)
        origin=m.info.origin
        yaw=math.atan2(2*(origin.orientation.w*origin.orientation.z+origin.orientation.x*origin.orientation.y),
                       1-2*(origin.orientation.y**2+origin.orientation.z**2))
        def pix(p):
            dx,dy=p[0]-origin.position.x,p[1]-origin.position.y
            gx=(math.cos(yaw)*dx+math.sin(yaw)*dy)/m.info.resolution
            gy=(-math.sin(yaw)*dx+math.cos(yaw)*dy)/m.info.resolution
            return ((960-w)//2+(gx-x0)*scale,100+(y1-gy)*scale)
        try:
            tf=self.buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
            point=(tf.transform.translation.x,tf.transform.translation.y)
            if not self.trail or math.dist(point,self.trail[-1])>.03:self.trail.append(point)
        except Exception:pass
        if len(self.trail)>1: draw.line([pix(p) for p in self.trail],fill=(43,124,181),width=2)
        if len(self.plan)>1:
            draw.line([pix(p) for p in self.plan],fill=(230,45,135),width=4)
            for p,c in [(self.plan[0],(80,220,110)),(self.plan[-1],(255,180,40))]:
                x,y=pix(p);draw.ellipse((x-6,y-6,x+6,y+6),fill=c)
        if self.trail:
            x,y=pix(self.trail[-1]);draw.ellipse((x-5,y-5,x+5,y+5),fill=(0,220,210))
        font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',22)
        phase='Global planning + final navigation' if self.plan else 'Exploration / moving to fixed start'
        draw.text((24,20),self.video_label,font=font,fill='white')
        draw.text((24,55),phase,font=font,fill='white')
        draw.text((24,675),'Blue: robot trail    Pink: exact mission global path',font=font,fill='white')
        Path('video_ready').touch()
        if os.getenv('FRONTIER_SIM_DEADLINE'):
            Path('sim_seconds.tmp').write_text(str(self.get_clock().now().nanoseconds / 1e9))
            Path('sim_seconds.tmp').replace('sim_seconds')
        self.last_image=cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR)
        self.writer.write(self.last_image)
        if self.global_writer:self.global_writer.write(self.last_image)
    def close(self):
        for writer in (self.camera_writer, self.camera_final_writer):
            if writer is not None:
                writer.release()
        for writer,fps in [(self.writer,12),(self.global_writer,2)]:
            if writer:
                if self.last_image is not None:
                    for _ in range(fps*4):writer.write(self.last_image)
                writer.release()

rclpy.init()
node=Recorder()
try:
    while rclpy.ok() and not Path('finished').exists():
        rclpy.spin_once(node, timeout_sec=0.25)
except KeyboardInterrupt:pass
finally:
    node.close()
    node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
