#!/usr/bin/env python3
"""Pinky Pro front camera (Raspberry Pi CSI, ov5647) -> ROS 2 sensor_msgs/CompressedImage (JPEG).

Runs ON THE ROBOT (picamera2 + OpenCV + rclpy are there). The dashboard copies it over SSH and starts it
(실행 탭 '로봇 카메라', or 실물로 시작). Publishes camera/image_raw/compressed in the robot's ROS_DOMAIN_ID;
the dashboard shows it on the 관제 card. JPEG, not raw: two robots over Wi-Fi (raw 640x480 = ~9 MB/s each).

    python3 pi_camera_pub.py [--width 640 --height 480 --fps 10 --quality 70 --rotate 180]
"""
import argparse
import time

import cv2
import rclpy
from libcamera import Transform
from picamera2 import Picamera2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--quality', type=int, default=70)
    ap.add_argument('--topic', default='camera/image_raw/compressed')
    ap.add_argument('--frame', default='camera_link')
    ap.add_argument('--rotate', type=int, default=180, choices=(0, 180),
                    help='Pinky Pro: the camera module is mounted upside down -> 180 (2026-12-26)')
    a = ap.parse_args()

    cam = Picamera2()
    # 'RGB888' in picamera2 is B, G, R in memory = what OpenCV expects
    flip = a.rotate == 180
    cam.configure(cam.create_video_configuration(main={'size': (a.width, a.height), 'format': 'RGB888'},
                                                 transform=Transform(hflip=flip, vflip=flip),
                                                 controls={'FrameRate': a.fps}))
    cam.start()

    rclpy.init()
    node = Node('pi_camera_pub')
    pub = node.create_publisher(CompressedImage, a.topic, qos_profile_sensor_data)
    node.get_logger().info(f'{a.width}x{a.height} @ {a.fps:g} fps JPEG {a.quality} -> {a.topic}')
    period = 1.0 / a.fps
    try:
        while rclpy.ok():
            t0 = time.monotonic()
            frame = cam.capture_array('main')
            ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, a.quality])
            if ok:
                msg = CompressedImage()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = a.frame
                msg.format = 'jpeg'
                msg.data = jpg.tobytes()
                pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0)
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
