#!/usr/bin/python3

import argparse
import json
import os
import sys
import threading

import rospy
from std_msgs.msg import Float32MultiArray, UInt8MultiArray


EXPECTED_SIZE = 11 * 17


class TerrainSequenceCollector:
    def __init__(self, height_topic, valid_topic, frame_count):
        self.frame_count = frame_count
        self.frames = []
        self.valid_frames = []
        self.latest_valid = None
        self.error = None
        self.done = threading.Event()
        self.lock = threading.Lock()
        self.valid_sub = rospy.Subscriber(
            valid_topic, UInt8MultiArray, self._valid_callback, queue_size=1
        )
        self.height_sub = rospy.Subscriber(
            height_topic, Float32MultiArray, self._height_callback, queue_size=1
        )

    def _valid_callback(self, msg):
        valid = [int(value) for value in msg.data]
        if len(valid) != EXPECTED_SIZE:
            self.error = "Expected {} validity values, got {}".format(
                EXPECTED_SIZE, len(valid)
            )
            self.done.set()
            return
        with self.lock:
            self.latest_valid = valid

    def _height_callback(self, msg):
        heights = [float(value) for value in msg.data]
        if len(heights) != EXPECTED_SIZE:
            self.error = "Expected {} height values, got {}".format(
                EXPECTED_SIZE, len(heights)
            )
            self.done.set()
            return

        with self.lock:
            if self.latest_valid is None or len(self.frames) >= self.frame_count:
                return
            self.frames.append(heights)
            self.valid_frames.append(list(self.latest_valid))
            count = len(self.frames)

        if count % 50 == 0 or count == self.frame_count:
            print("Recorded {}/{} frames".format(count, self.frame_count))
        if count >= self.frame_count:
            self.done.set()

    def wait(self, timeout):
        if not self.done.wait(timeout):
            raise RuntimeError(
                "Timed out after {:.1f}s with {}/{} frames".format(
                    timeout, len(self.frames), self.frame_count
                )
            )
        if self.error:
            raise RuntimeError(self.error)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Record 11x17 terrain frames for wbc_fsm replay."
    )
    parser.add_argument(
        "--topic",
        default="/unitree/elevation_height_array",
        help="Height-array topic.",
    )
    parser.add_argument(
        "--valid-topic",
        default="/unitree/elevation_height_array_valid",
        help="Validity-mask topic.",
    )
    parser.add_argument(
        "--output",
        default="terrain_replay_static.json",
        help="Output JSON path.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=10.0,
        help="Seconds to wait for each topic.",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=1,
        help="Number of consecutive terrain frames to record.",
    )
    parser.add_argument(
        "--min-valid-ratio",
        type=float,
        default=0.5,
        help="Reject the recording if its mean valid ratio is lower.",
    )
    return parser.parse_args(rospy.myargv(argv=sys.argv)[1:])


def main():
    args = parse_args()
    rospy.init_node("terrain_frame_recorder", anonymous=True, disable_signals=True)

    if args.frames < 1:
        raise RuntimeError("--frames must be at least 1")

    print("Recording {} frame(s). Start moving the robot now...".format(args.frames))
    collector = TerrainSequenceCollector(args.topic, args.valid_topic, args.frames)
    collector.wait(args.timeout + args.frames / 25.0)
    frames = collector.frames
    valid_frames = collector.valid_frames
    valid_ratios = [
        float(sum(1 for value in valid if value != 0)) / EXPECTED_SIZE
        for valid in valid_frames
    ]

    mean_valid_ratio = sum(valid_ratios) / len(valid_ratios)
    if mean_valid_ratio < args.min_valid_ratio:
        raise RuntimeError(
            "Mean valid ratio {:.1%} is below required {:.1%}".format(
                mean_valid_ratio, args.min_valid_ratio
            )
        )

    result = {
        "description": "Real-robot elevation sequence for loop replay",
        "rows": 11,
        "cols": 17,
        "ordering": "xy",
        "x_range_m": [-0.3, 1.3],
        "y_range_m": [-0.5, 0.5],
        "flat_value": 0.3285,
        "source_rate_hz": 50.0,
        "valid_ratio_mean": mean_valid_ratio,
        "valid_ratio_min": min(valid_ratios),
        "valid_frames": valid_frames,
        "frames": frames,
    }

    output_path = os.path.abspath(os.path.expanduser(args.output))
    output_dir = os.path.dirname(output_path)
    if output_dir and not os.path.isdir(output_dir):
        os.makedirs(output_dir)
    with open(output_path, "w") as output_file:
        json.dump(result, output_file, indent=2)
        output_file.write("\n")

    print("Saved: {}".format(output_path))
    all_heights = [value for frame in frames for value in frame]
    print("Frames: {}, points/frame: {}".format(len(frames), EXPECTED_SIZE))
    print(
        "Valid ratio: mean={:.1%}, min={:.1%}".format(
            mean_valid_ratio, min(valid_ratios)
        )
    )
    print(
        "Range: min={:.6f}, max={:.6f}, mean={:.6f}".format(
            min(all_heights),
            max(all_heights),
            sum(all_heights) / len(all_heights),
        )
    )


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError) as exc:
        print("record_terrain_frame: {}".format(exc), file=sys.stderr)
        sys.exit(1)
