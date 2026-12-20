# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Johns Hopkins University
"""Low-latency GStreamer Unix-FD video output backed by Linux memfd buffers."""

from __future__ import annotations

import mmap
import os
from typing import Any

from .errors import PyBulletBackendError
from dvrk_simulator_base.video import UnixFdVideoSink as _BaseUnixFdVideoSink


class UnixFdVideoSink(_BaseUnixFdVideoSink):
    """PyBullet specialization of the shared Unix-FD GStreamer video sink."""

    _POOL_LIMIT = 8

    def __init__(self, options: Any) -> None:
        super().__init__(
            options,
            pipeline_name="dvrk-camera",
            memfd_name="dvrk-pybullet-camera",
            error_cls=PyBulletBackendError,
        )
        self._pool = None
        self._maps = {}

    def start(self) -> None:
        super().start()
        if self.options.renderer != "moderngl" or self._pool is not None:
            return
        # GStreamer 1.24+: the pool only recycles a buffer when unixfdsink
        # has released it, including references from connected clients.
        allocator = getattr(self.GstAllocators, "ShmAllocator", None)
        if allocator is None:
            return
        allocator.init_once()
        pool = self.Gst.BufferPool.new()
        config = pool.get_config()
        self._size = self.options.transport_width * self.options.height * 4
        self.Gst.BufferPool.config_set_params(config, None, self._size, 2, self._POOL_LIMIT)
        self.Gst.BufferPool.config_set_allocator(config, allocator.get(), None)
        if pool.set_config(config) and pool.set_active(True):
            self._pool = pool
            self._params = self.Gst.BufferPoolAcquireParams()
            self._params.flags = self.Gst.BufferPoolAcquireFlags.DONTWAIT

    def push_rendered(self, camera, pose, timestamp) -> bool:
        """Read the framebuffer directly into an exclusively acquired shared FD."""
        if self._pool is None:
            self.push(camera.capture(pose, timestamp))
            return True
        result, buffer = self._pool.acquire_buffer(self._params)
        if result == self.Gst.FlowReturn.EOS:
            # A stalled client must not block the camera process or shutdown.
            self._raise_bus_error()
            return False
        if result != self.Gst.FlowReturn.OK:
            raise PyBulletBackendError(f"camera buffer pool: {result.value_nick}")
        memory = buffer.peek_memory(0)
        size, offset, _ = memory.get_sizes()
        if offset != 0 or size != self._size:
            raise PyBulletBackendError("unexpected camera shared memory layout")
        fd = self.GstAllocators.fd_memory_get_fd(memory)
        stat = os.fstat(fd)
        key = (stat.st_dev, stat.st_ino)
        if key not in self._maps:
            if len(self._maps) == self._POOL_LIMIT:
                self._maps.pop(next(iter(self._maps))).close()
            self._maps[key] = mmap.mmap(fd, self._size, access=mmap.ACCESS_WRITE)
        camera.capture_into(pose, self._maps[key])
        buffer.duration = round(self.Gst.SECOND / self.options.rate_hz)
        flow = self.source.emit("push-buffer", buffer)
        if flow != self.Gst.FlowReturn.OK:
            raise PyBulletBackendError(f"camera pipeline rejected frame: {flow.value_nick}")
        self.frames_pushed += 1
        self._raise_bus_error()
        return True

    def close(self) -> None:
        super().close()
        if self._pool is not None:
            self._pool.set_active(False)
            self._pool = None
        for mapping in self._maps.values():
            mapping.close()
        self._maps.clear()
