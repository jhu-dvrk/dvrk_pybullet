# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Johns Hopkins University
import os
import socket
import time

import numpy as np
import pytest

from dvrk_pybullet.camera import CameraOptions, VideoFrame
from dvrk_pybullet.errors import PyBulletBackendError
from dvrk_pybullet.video import UnixFdVideoSink


def test_unixfd_sink_accepts_memfd_rgba_and_cleans_socket(tmp_path):
    path = tmp_path / "camera.sock"
    options = CameraOptions(socket_path=path, width=16, height=12, rate_hz=30.0)
    sink = UnixFdVideoSink(options)
    try:
        sink.start()
        assert path.is_socket()
        rgba = np.full((12, 16, 4), [10, 20, 30, 255], dtype=np.uint8)
        sink.push(VideoFrame(rgba, 0.0, 0))
        assert sink.frames_pushed == 1
    finally:
        sink.close()
    assert not path.exists()


def test_unixfd_sink_accepts_dvrk_abstract_socket():
    reference = f"@dvrk:pybullet:pytest-{os.getpid()}"
    options = CameraOptions(socket_path=reference, width=16, height=12)
    sink = UnixFdVideoSink(options)
    try:
        sink.start()
        rgba = np.full((12, 16, 4), [10, 20, 30, 255], dtype=np.uint8)
        sink.push(VideoFrame(rgba, 0.0, 0))
        assert sink.frames_pushed == 1
    finally:
        sink.close()


def test_unixfd_sink_reports_busy_abstract_socket():
    reference = f"@dvrk:pybullet:pytest-busy-{os.getpid()}"
    blocker = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    blocker.bind(f"\0{reference[1:]}")
    blocker.listen()
    sink = UnixFdVideoSink(CameraOptions(socket_path=reference, width=16, height=12))
    try:
        with pytest.raises(PyBulletBackendError, match="abstract socket is already in use"):
            sink.start()
    finally:
        sink.close()
        blocker.close()


def test_push_rendered_without_pool_falls_back_to_capture_and_push(tmp_path):
    options = CameraOptions(
        renderer="moderngl", socket_path=tmp_path / "fallback.sock", width=16, height=12
    )
    sink = UnixFdVideoSink(options)

    class PreShmAllocators:
        """GStreamer before 1.24: everything except ShmAllocator."""

        def __getattr__(self, name, allocators=sink.GstAllocators):
            if name == "ShmAllocator":
                raise AttributeError(name)
            return getattr(allocators, name)

    sink.GstAllocators = PreShmAllocators()
    gst = sink.Gst
    receiver = gst.parse_launch(
        f"unixfdsrc socket-path={options.socket_path} ! appsink name=reader sync=false async=false"
    )
    reader = receiver.get_by_name("reader")
    captured, pushed = [], []
    push = sink.push
    sink.push = lambda frame: (pushed.append(frame), push(frame))

    class Camera:
        @staticmethod
        def capture_into(pose, output):
            raise AssertionError("the pooled path must not run without a pool")

        @staticmethod
        def capture(pose, timestamp):
            captured.append((pose, timestamp))
            rgba = np.full((12, 16, 4), [10, 20, 30, 255], dtype=np.uint8)
            return VideoFrame(rgba, timestamp, 7)

    try:
        sink.start()
        assert sink._pool is None
        receiver.set_state(gst.State.PLAYING)
        assert receiver.get_state(gst.SECOND)[1] == gst.State.PLAYING
        pose = object()
        assert sink.push_rendered(Camera, pose, 1.25) is True
        assert captured == [(pose, 1.25)]
        assert [(frame.sequence, frame.simulation_time) for frame in pushed] == [(7, 1.25)]
        assert sink.frames_pushed == 1
        sample = reader.emit("try-pull-sample", gst.SECOND)
        assert sample is not None
        pixels = sample.get_buffer().extract_dup(0, 16 * 12 * 4)
        assert pixels == bytes([10, 20, 30, 255]) * (16 * 12)
    finally:
        receiver.set_state(gst.State.NULL)
        sink.close()


def test_shared_camera_pool_does_not_overwrite_retained_frames(tmp_path):
    options = CameraOptions(
        renderer="moderngl", socket_path=tmp_path / "pool.sock", width=16, height=12
    )
    sink = UnixFdVideoSink(options)
    gst = sink.Gst
    receiver = gst.parse_launch(
        f"unixfdsrc socket-path={options.socket_path} ! appsink name=reader sync=false async=false"
    )
    reader = receiver.get_by_name("reader")
    held = []

    class Camera:
        @staticmethod
        def capture_into(value, output):
            output[:] = bytes([value]) * len(output)

    try:
        sink.start()
        if not hasattr(sink.GstAllocators, "ShmAllocator"):
            pytest.skip("GStreamer shared memory allocator unavailable")
        receiver.set_state(gst.State.PLAYING)
        assert receiver.get_state(gst.SECOND)[1] == gst.State.PLAYING
        for i in range(sink._POOL_LIMIT):
            assert sink.push_rendered(Camera, i, 0)
            sample = reader.emit("try-pull-sample", gst.SECOND)
            assert sample is not None
            held.append(sample)
        assert not sink.push_rendered(Camera, 42, 0)
        for i, sample in enumerate(held):
            buffer = sample.get_buffer()
            assert buffer.extract_dup(0, 16 * 12 * 4) == bytes([i]) * (16 * 12 * 4)
        # Client releases arrive over the socket asynchronously.
        del held[0]
        deadline = time.monotonic() + 1
        while not sink.push_rendered(Camera, 42, 0):
            assert time.monotonic() < deadline
            time.sleep(0.005)
        assert held[0].get_buffer().extract_dup(0, 1) == bytes([1])
    finally:
        held.clear()
        receiver.set_state(gst.State.NULL)
        sink.close()
