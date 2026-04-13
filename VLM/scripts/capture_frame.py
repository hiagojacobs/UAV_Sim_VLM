#!/usr/bin/env python3
"""
VLM VLM Benchmark - Frame Capture Script
Captures a single frame from /camera/down/image_raw (or any fallback topic)
and saves it to VLM/dataset/vlm_test_frame.jpg

Usage (with simulation running):
  python3 VLM/scripts/capture_frame.py

Options:
  --topic TOPIC     ROS2 image topic (default: /camera/down/image_raw)
  --output PATH     Output image path (default: VLM/dataset/vlm_test_frame.jpg)
  --timeout SEC     Max seconds to wait for a frame (default: 30)
  --qos reliable    QoS profile: 'reliable' or 'best_effort' (default: best_effort)
"""

import argparse
import os
import sys
import time

def main():
    parser = argparse.ArgumentParser(description='Capture a frame from Gazebo simulation via ROS2')
    parser.add_argument('--topic', default='/camera/down/image_raw',
                        help='ROS2 image topic to subscribe to')
    parser.add_argument('--output', default=None,
                        help='Output image path (default: VLM/dataset/vlm_test_frame.jpg)')
    parser.add_argument('--timeout', type=float, default=30.0,
                        help='Max seconds to wait for a frame')
    parser.add_argument('--qos', default='best_effort', choices=['reliable', 'best_effort'],
                        help='QoS reliability profile')
    parser.add_argument('--list-topics', action='store_true',
                        help='List all active image topics and exit')
    args = parser.parse_args()

    # Resolve output path relative to project root
    script_dir = os.path.dirname(os.path.abspath(__file__))
    project_root = os.path.abspath(os.path.join(script_dir, '..', '..'))
    dataset_dir = os.path.join(project_root, 'VLM', 'dataset')
    os.makedirs(dataset_dir, exist_ok=True)

    if args.output is None:
        output_path = os.path.join(dataset_dir, 'vlm_test_frame.jpg')
    else:
        output_path = args.output

    # Import ROS2 dependencies
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
        from sensor_msgs.msg import Image
        from cv_bridge import CvBridge
        import cv2
    except ImportError as e:
        print(f"[ERROR] Missing dependency: {e}")
        print("Make sure ROS2 environment is sourced:")
        print("  source /opt/ros/humble/setup.bash")
        print("  source ~/VLM_UAV_Sim/ros2_ws/install/setup.bash")
        sys.exit(1)

    rclpy.init()
    node = rclpy.create_node('vlm_frame_capture')
    bridge = CvBridge()
    captured = {'frame': None, 'topic_used': None}

    if args.list_topics:
        print("[INFO] Listing active image topics (waiting 5s for ROS2 graph)...")
        time.sleep(3)
        topic_list = node.get_topic_names_and_types()
        image_topics = [(t, ty) for t, ty in topic_list if 'sensor_msgs/msg/Image' in ty]
        if image_topics:
            print(f"[INFO] Found {len(image_topics)} image topic(s):")
            for t, ty in image_topics:
                print(f"  {t}")
        else:
            print("[WARN] No image topics found. Is the simulation running with the bridge?")
        node.destroy_node()
        rclpy.shutdown()
        return

    qos_reliability = (QoSReliabilityPolicy.RELIABLE if args.qos == 'reliable'
                       else QoSReliabilityPolicy.BEST_EFFORT)
    qos = QoSProfile(
        reliability=qos_reliability,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1
    )

    # Priority list of topics to try
    topics_to_try = [args.topic]
    fallbacks = [
        '/camera/down/image_raw',
        '/camera/forward/image_raw',
        '/vlm/vision/debug_image',
        '/camera/depth/image_raw',
    ]
    for t in fallbacks:
        if t not in topics_to_try:
            topics_to_try.append(t)

    print(f"[INFO] Looking for image topics (primary: {args.topic})")
    print(f"[INFO] Timeout: {args.timeout}s | QoS: {args.qos}")
    print(f"[INFO] Output: {output_path}")
    print()

    subscriptions = []
    for topic in topics_to_try:
        def make_callback(t):
            def callback(msg):
                if captured['frame'] is None:
                    try:
                        cv_image = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
                        captured['frame'] = cv_image
                        captured['topic_used'] = t
                        print(f"[✓] Frame captured from: {t}")
                        print(f"    Size: {cv_image.shape[1]}x{cv_image.shape[0]} px")
                    except Exception as e:
                        print(f"[WARN] Failed to convert image from {t}: {e}")
            return callback

        try:
            sub = node.create_subscription(Image, topic, make_callback(topic), qos)
            subscriptions.append(sub)
            print(f"[INFO] Subscribed to: {topic}")
        except Exception as e:
            print(f"[WARN] Could not subscribe to {topic}: {e}")

    print()
    print("[INFO] Waiting for a frame... (is the simulation + bridge running?)")

    start = time.time()
    while rclpy.ok() and captured['frame'] is None:
        rclpy.spin_once(node, timeout_sec=0.5)
        elapsed = time.time() - start
        if elapsed > args.timeout:
            print(f"\n[TIMEOUT] No frame received after {args.timeout}s")
            print()
            print("=== DIAGNOSTIC CHECKLIST ===")
            print("1. Is Gazebo running?")
            print("   → Run: gz sim --help")
            print("   → Run: gz topic -l | grep camera")
            print()
            print("2. Is the Gz-ROS2 bridge running?")
            print("   → Run: ros2 topic list | grep camera")
            print("   → Check bridge log: cat /tmp/vlm_bridge.log")
            print()
            print("3. Was the simulation launched via launch_vlm.sh?")
            print("   → Run: bash ros2_ws/src/uav_simulator/scripts/launch_vlm.sh x500_vlm arena")
            print()
            print("4. Check bridge package:")
            print("   → Run: ros2 pkg list | grep -E 'ros_gz|gzharmonic'")
            break
        # Progress indicator every 5s
        if int(elapsed) % 5 == 0 and elapsed > 0 and int(elapsed) != int(elapsed - 0.5):
            print(f"  [{elapsed:.0f}s] Still waiting...")

    node.destroy_node()
    rclpy.shutdown()

    if captured['frame'] is not None:
        # Save the image
        cv2.imwrite(output_path, captured['frame'])
        print(f"\n[✓] Saved to: {output_path}")
        
        # Also save a debug copy with timestamp
        ts = int(time.time())
        debug_path = os.path.join(dataset_dir, f'vlm_frame_{ts}.jpg')
        cv2.imwrite(debug_path, captured['frame'])
        print(f"[✓] Debug copy: {debug_path}")
        
        print()
        print("=== FRAME READY FOR VLM BENCHMARK ===")
        print(f"Topic used: {captured['topic_used']}")
        print(f"Image path: {output_path}")
        print(f"Shape: {captured['frame'].shape}")
    else:
        sys.exit(1)


if __name__ == '__main__':
    main()
