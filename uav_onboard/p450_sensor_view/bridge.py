#!/usr/bin/env python3
"""Send sensor messages over an SSH stream and publish them to local ROS 2."""

import argparse
import os
from pathlib import Path
import selectors
import struct
import subprocess
import sys
import threading

import cv2
from geometry_msgs.msg import TransformStamped
import lz4.frame
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from tf2_ros import StaticTransformBroadcaster


LIDAR, COLOR, CAMERA_INFO = 1, 2, 3
SIGNATURE = b'P450'
HEADER = struct.Struct('!4sBI')
MAX_PAYLOAD = 16 * 1024 * 1024
SENSOR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
)


def bgr_image(message):
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    image = rows[:, :message.width * 3].reshape(message.height, message.width, 3)
    if message.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if message.encoding == 'bgr8':
        return image
    raise ValueError(f'Unexpected RGB camera encoding {message.encoding}')


def send(node):
    condition = threading.Condition()
    pending = {}
    stopping = False

    def enqueue(channel, message):
        # Keep only the latest message on each channel when the link is slow.
        with condition:
            pending[channel] = message
            condition.notify()

    def write_stream():
        try:
            while True:
                with condition:
                    condition.wait_for(lambda: stopping or pending, timeout=1)
                    if stopping:
                        return
                    batch = list(pending.items())
                    pending.clear()

                if not batch:
                    sys.stdout.buffer.write(HEADER.pack(SIGNATURE, 0, 0))
                for channel, message in batch:
                    if channel == COLOR:
                        image = bgr_image(message)
                        success, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
                        if not success:
                            node.get_logger().warning('Could not encode the RGB frame')
                            continue
                        message = CompressedImage(header=message.header, format='jpeg', data=jpeg.tobytes())

                    payload = serialize_message(message)
                    if channel == LIDAR:
                        payload = lz4.frame.compress(payload)
                    if len(payload) > MAX_PAYLOAD:
                        node.get_logger().warning(f'Skipping oversized sensor packet on channel {channel}')
                        continue
                    sys.stdout.buffer.write(HEADER.pack(SIGNATURE, channel, len(payload)))
                    sys.stdout.buffer.write(payload)
                sys.stdout.buffer.flush()
        except BrokenPipeError:
            pass
        except Exception as error:
            node.get_logger().error(f'Sensor stream stopped: {error}')
        finally:
            node.context.try_shutdown()

    node.create_subscription(PointCloud2, '/p450_capture/lidar',
                             lambda message: enqueue(LIDAR, message), SENSOR_QOS)
    node.create_subscription(Image, '/p450_capture/d435i/color/image_raw',
                             lambda message: enqueue(COLOR, message), SENSOR_QOS)
    node.create_subscription(CameraInfo, '/p450_capture/d435i/color/camera_info',
                             lambda message: enqueue(CAMERA_INFO, message), SENSOR_QOS)
    writer = threading.Thread(target=write_stream, daemon=True)
    writer.start()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        with condition:
            stopping = True
            condition.notify()
        writer.join(timeout=1)


def packets(stream, rviz, context):
    buffer = bytearray()
    with selectors.DefaultSelector() as selector:
        selector.register(stream, selectors.EVENT_READ)
        while context.ok() and rviz.poll() is None:
            if not selector.select(timeout=0.5):
                continue
            chunk = os.read(stream.fileno(), 65536)
            if not chunk:
                if buffer:
                    raise RuntimeError('The aircraft disconnected partway through a sensor packet')
                return
            buffer.extend(chunk)
            while len(buffer) >= HEADER.size:
                signature, channel, length = HEADER.unpack_from(buffer)
                if signature != SIGNATURE or length > MAX_PAYLOAD:
                    raise RuntimeError('Invalid sensor packet header from the aircraft')
                packet_length = HEADER.size + length
                if len(buffer) < packet_length:
                    break
                if channel:
                    yield channel, bytes(buffer[HEADER.size:packet_length])
                del buffer[:packet_length]


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def view(node):
    lidar = node.create_publisher(PointCloud2, '/p450_sensors/lidar', SENSOR_QOS)
    color = node.create_publisher(Image, '/p450_sensors/realsense/image_raw', SENSOR_QOS)
    camera_info = node.create_publisher(CameraInfo, '/p450_sensors/realsense/camera_info', SENSOR_QOS)
    # The visualization origin is coincident with the LiDAR frame.
    origin = TransformStamped()
    origin.header.frame_id = 'livox_frame'
    origin.child_frame_id = 'p450_view_origin'
    origin.transform.rotation.w = 1.0
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(origin)
    received = set()
    ssh_args = [
        'ssh', '-F', '/dev/null', '-nT', '-b', '192.168.1.123',
        '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=5',
        '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
    ]
    control_path = os.environ.get('P450_SSH_CONTROL')
    if control_path:
        ssh_args.extend(['-S', control_path, '-o', 'BatchMode=yes'])
    ssh_args.extend(['amov@192.168.1.11', 'exec /home/amov/MrJQ_develop/p450_sensor_view/aircraft.sh'])

    aircraft = subprocess.Popen(ssh_args, stdout=subprocess.PIPE)
    try:
        config = Path(__file__).with_name('p450_sensors.rviz')
        rviz = subprocess.Popen(['rviz2', '-d', str(config)])
        try:
            for channel, payload in packets(aircraft.stdout, rviz, node.context):
                if channel == LIDAR:
                    message = deserialize_message(lz4.frame.decompress(payload), PointCloud2)
                    lidar.publish(message)
                    description = f'MID-360S: {message.width * message.height} points ({message.header.frame_id})'
                elif channel == COLOR:
                    compressed = deserialize_message(payload, CompressedImage)
                    image = cv2.imdecode(np.frombuffer(compressed.data, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if image is None:
                        node.get_logger().warning('Could not decode the RealSense JPEG')
                        continue
                    height, width = image.shape[:2]
                    message = Image(header=compressed.header, height=height, width=width,
                                    encoding='bgr8', step=width * 3, data=image.tobytes())
                    color.publish(message)
                    description = f'RealSense RGB: {message.width}x{message.height}'
                elif channel == CAMERA_INFO:
                    message = deserialize_message(payload, CameraInfo)
                    camera_info.publish(message)
                    description = 'RealSense camera intrinsics'
                else:
                    raise RuntimeError(f'Unknown sensor channel {channel}')

                if channel not in received:
                    node.get_logger().info(f'Received {description}')
                    received.add(channel)
            if rviz.poll() is None and node.context.ok():
                raise RuntimeError(f'The aircraft sensor stream closed (SSH status {aircraft.wait()})')
        finally:
            stop(rviz)
    finally:
        stop(aircraft)
        aircraft.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['send', 'view'])
    mode = parser.parse_args().mode
    rclpy.init(args=[])
    node = rclpy.create_node(f'p450_sensor_{mode}')
    try:
        if mode == 'send':
            send(node)
        else:
            view(node)
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
