"""Publish a WAV file on /voice/audio_in at real-time rate, as a microphone would."""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.utilities import remove_ros_args

from rover_interfaces.msg import AudioChunk
from rover_voice.audio import read_wav
from rover_voice.nodes.common import AUDIO_QOS, audio_message

CHUNK_S = 0.1


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", nargs="+", help="16-bit PCM WAV files, sent one after another")
    parser.add_argument("--topic", default="/voice/audio_in")
    parser.add_argument("--wait", type=float, default=10.0, help="seconds to wait for a listener")
    args = parser.parse_args(remove_ros_args(argv or sys.argv)[1:])
    clips = [read_wav(path) for path in args.wav]

    rclpy.init()
    node = rclpy.create_node("play_wav")
    try:
        publisher = node.create_publisher(AudioChunk, args.topic, AUDIO_QOS)
        deadline = time.monotonic() + args.wait
        while publisher.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                sys.exit(f"nothing is listening on {args.topic}")
            time.sleep(0.1)
        for pcm, rate in clips:
            step = round(rate * CHUNK_S)
            due = time.monotonic()
            for start in range(0, len(pcm), step):
                block = pcm[start : start + step]
                publisher.publish(audio_message(node, block, rate, start + step >= len(pcm)))
                due += len(block) / rate
                time.sleep(max(0.0, due - time.monotonic()))
        publisher.wait_for_all_acked()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
