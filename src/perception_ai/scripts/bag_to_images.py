#!/usr/bin/env python3

import os
import argparse
import cv2
import numpy as np
import rosbag2_py
from sensor_msgs.msg import CompressedImage
from rclpy.serialization import deserialize_message

def get_rosbag_options(path, storage_id, serialization_format='cdr'):
    storage_options = rosbag2_py.StorageOptions(uri=path, storage_id=storage_id)
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format=serialization_format,
        output_serialization_format=serialization_format)
    return storage_options, converter_options

def slugify(value):
    """Simple slugify to create valid folder names from topics."""
    return value.strip('/').replace('/', '_')

def main():
    parser = argparse.ArgumentParser(description='Extract images from a ROS2 bag.')
    parser.add_argument('--bag', type=str, required=True, help='Path to the ROS2 bag directory')
    parser.add_argument('--topics', type=str, nargs='*', help='Topics to extract. If none, extracts all image topics.')
    parser.add_argument('--output', type=str, default='output_frames', help='Output directory for images')
    parser.add_argument('--video', action='store_true', help='Also create an MP4 video for each topic')
    parser.add_argument('--fps', type=int, default=10, help='FPS for the video')

    args = parser.parse_args()

    # Create base output directory
    if not os.path.exists(args.output):
        os.makedirs(args.output)
        print(f"Created output directory: {args.output}")

    bag_path = args.bag
    if not os.path.exists(bag_path):
        print(f"Bag path {bag_path} does not exist.")
        return

    storage_options, converter_options = get_rosbag_options(bag_path, 'mcap')

    reader = rosbag2_py.SequentialReader()
    try:
        reader.open(storage_options, converter_options)
    except Exception as e:
        print(f"Failed to open bag: {e}")
        return

    topic_types = reader.get_all_topics_and_types()
    available_image_topics = [t.name for t in topic_types if t.type == 'sensor_msgs/msg/CompressedImage']

    if not available_image_topics:
        print("No CompressedImage topics found in bag.")
        return

    selected_topics = []
    if not args.topics:
        selected_topics = available_image_topics
    else:
        for t in args.topics:
            if t in available_image_topics:
                selected_topics.append(t)
            else:
                print(f"Warning: Topic {t} not found or not a CompressedImage. Skipping.")

    if not selected_topics:
        print("No valid topics selected for extraction.")
        return

    print(f"Selected topics for extraction: {selected_topics}")

    # Prepare directories and structures
    topic_info = {}
    for topic in selected_topics:
        folder_name = slugify(topic)
        topic_dir = os.path.join(args.output, folder_name)
        if not os.path.exists(topic_dir):
            os.makedirs(topic_dir)
        
        topic_info[topic] = {
            'dir': topic_dir,
            'count': 0,
            'video_writer': None
        }

    msg_type = CompressedImage
    
    print(f"Reading bag and extracting frames...")

    while reader.has_next():
        (topic, data, t) = reader.read_next()
        if topic in topic_info:
            info = topic_info[topic]
            msg = deserialize_message(data, msg_type)
            
            # Decode compressed image
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_img = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            
            if cv_img is not None:
                filename = os.path.join(info['dir'], f"frame_{info['count']:06d}.jpg")
                cv2.imwrite(filename, cv_img)
                
                if args.video:
                    if info['video_writer'] is None:
                        height, width, _ = cv_img.shape
                        video_path = os.path.join(info['dir'], 'video.mp4')
                        # Use mp4v for MP4
                        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
                        info['video_writer'] = cv2.VideoWriter(video_path, fourcc, args.fps, (width, height))
                    
                    info['video_writer'].write(cv_img)
                
                info['count'] += 1
                if info['count'] % 50 == 0:
                    print(f"[{topic}] Extracted {info['count']} frames...")
            else:
                print(f"Failed to decode frame for topic {topic}")

    # Clean up
    for topic, info in topic_info.items():
        if info['video_writer']:
            info['video_writer'].release()
            print(f"Video for {topic} saved to {os.path.join(info['dir'], 'video.mp4')}")
        print(f"Finished {topic}: Extracted {info['count']} frames to {info['dir']}")

if __name__ == '__main__':
    main()
