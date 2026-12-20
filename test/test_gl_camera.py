# SPDX-License-Identifier: MIT
"""Exercise optical geometry independent of the ROS frontend."""
import numpy as np
import pytest

from dvrk_simulator_base.types import Pose
from dvrk_pybullet.camera import CameraOptions
from dvrk_pybullet.gl_camera import ModernGLCamera, _geometry, projection


def _write_mesh(path, vertices, faces):
    """Write a mesh fixture; DAE follows the dVRK model files (meter units, Z up)."""
    trimesh = pytest.importorskip("trimesh")
    if path.suffix != ".dae":
        trimesh.Trimesh(vertices, faces, process=False).export(path)
        return path
    numbers = " ".join(map(str, vertices.ravel()))
    path.write_text(f"""<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_geometries><geometry id="mesh"><mesh>
    <source id="positions">
      <float_array id="array" count="{vertices.size}">{numbers}</float_array>
      <technique_common><accessor source="#array" count="{len(vertices)}" stride="3">
        <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
      </accessor></technique_common>
    </source>
    <vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>
    <triangles count="{len(faces)}">
      <input semantic="VERTEX" source="#vertices" offset="0"/>
      <p>{" ".join(map(str, faces.ravel()))}</p>
    </triangles>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene"><node id="node">
    <instance_geometry url="#mesh"/>
  </node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
""")
    return path


@pytest.mark.parametrize("suffix", [".obj", ".stl", ".dae"])
def test_mesh_files_load_with_nonuniform_scale(tmp_path, suffix):
    p = pytest.importorskip("pybullet")
    if suffix == ".dae":
        pytest.importorskip("collada")
    # Distinct extents per axis and slanted faces expose swapped or missing scale.
    corners = np.array([[0, 0, 0], [0.01, 0, 0], [0, 0.02, 0], [0, 0, 0.03]])
    faces = np.array([[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]])
    path = _write_mesh(tmp_path / f"tetra{suffix}", corners, faces)
    scale = np.array([2.0, 0.5, 3.0])

    vertices, indices = _geometry(p, p.GEOM_MESH, tuple(scale), str(path).encode())

    assert vertices.dtype == np.float32 and vertices.shape == (12, 6)
    # Sharp edges: each face owns its vertices, so normals are per face.
    np.testing.assert_array_equal(np.sort(indices.ravel()), np.arange(12))
    position, normal = vertices[indices, :3], vertices[indices, 3:]
    np.testing.assert_allclose(position.reshape(-1, 3).min(0), 0, atol=1e-7)
    np.testing.assert_allclose(position.reshape(-1, 3).max(0), [0.02, 0.01, 0.09], rtol=1e-6)
    # Normals must follow the scaled surface, not the unscaled file.
    expected = np.cross(position[:, 1] - position[:, 0], position[:, 2] - position[:, 0])
    expected /= np.linalg.norm(expected, axis=1, keepdims=True)
    for corner in range(3):
        np.testing.assert_allclose(np.abs(np.sum(normal[:, corner] * expected, 1)), 1, atol=1e-5)


@pytest.mark.parametrize("suffix", [".obj", ".dae"])
def test_camera_renders_nonuniformly_scaled_mesh_visual(tmp_path, suffix):
    p = pytest.importorskip("pybullet")
    pytest.importorskip("moderngl")
    trimesh = pytest.importorskip("trimesh")
    if suffix == ".dae":
        pytest.importorskip("collada")
    plate = trimesh.creation.box(extents=(0.1, 0.1, 0.002))
    path = _write_mesh(tmp_path / f"plate{suffix}", plate.vertices, plate.faces)
    options = CameraOptions(
        renderer="moderngl", width=320, height=240, horizontal_fov_degrees=90,
        light_enabled=False,
    )
    client = p.connect(p.DIRECT)
    camera = None
    try:
        camera = ModernGLCamera(p, client, options)
        shape = p.createVisualShape(
            p.GEOM_MESH, fileName=str(path), meshScale=[1.0, 0.5, 2.0],
            rgbaColor=(1, 0, 0, 1), physicsClientId=client,
        )
        p.createMultiBody(
            baseVisualShapeIndex=shape, basePosition=[0, 0, 0.4], physicsClientId=client
        )
        rgba = camera.capture(Pose(np.zeros(3), np.eye(3)), 0).rgba
        y, x = np.nonzero(rgba[:, :, 1] < 50)
        # 160 px focal length at 400 mm depth: 100 mm x 50 mm => 40 px x 20 px.
        assert abs(np.ptp(x) + 1 - 40) <= 1
        assert abs(np.ptp(y) + 1 - 20) <= 1
        np.testing.assert_allclose([x.mean() + 0.5, y.mean() + 0.5], [160, 120], atol=0.6)
    finally:
        if camera is not None:
            camera.close()
        p.disconnect(client)


def test_projection_uses_horizontal_fov_and_optical_axes():
    options = CameraOptions(width=320, height=240, horizontal_fov_degrees=90)
    clip = projection(options)
    for distance, expected_depth in [(options.near_m, -1), (options.far_m, 1)]:
        p = clip @ np.array([distance, -0.75 * distance, distance, 1])
        np.testing.assert_allclose(p[:3] / p[3], [1, -1, expected_depth], atol=1e-6)


@pytest.mark.parametrize("mode, shadows", [("mono", False), ("stereo", True)])
def test_camera_updates_pose_and_preserves_rectified_disparity(mode, shadows):
    p = pytest.importorskip("pybullet")
    pytest.importorskip("moderngl")
    pytest.importorskip("trimesh")
    options = CameraOptions(
        mode=mode, renderer="moderngl", width=320, height=240, horizontal_fov_degrees=90,
        baseline_m=0.02, light_enabled=shadows,
    )
    client = p.connect(p.DIRECT)
    camera = None
    try:
        camera = ModernGLCamera(p, client, options)
        shape = p.createVisualShape(
            p.GEOM_BOX, halfExtents=(0.025, 0.025, 0.001), rgbaColor=(1, 0, 0, 1),
            physicsClientId=client,
        )
        body = p.createMultiBody(
            baseVisualShapeIndex=shape, basePosition=[0, -0.05, 0.4],
            baseInertialFramePosition=[0.03, 0, 0], physicsClientId=client,
        )
        optical = Pose(np.zeros(3), np.eye(3))

        def centers():
            frame = camera.capture(optical, 0)
            assert frame.rgba.shape == (240, options.transport_width, 4)
            for eye in np.hsplit(frame.rgba, options.transport_width // options.width):
                y, x = np.nonzero(eye[:, :, 1] < 50)
                yield (x.mean() + 0.5, y.mean() + 0.5)

        # 160 px focal length, 20 mm baseline at 400 mm depth => 8 px disparity.
        expected = [[164, 100], [156, 100]] if mode == "stereo" else [[160, 100]]
        np.testing.assert_allclose(list(centers()), expected, atol=0.6)
        p.resetBasePositionAndOrientation(
            body, [0.08, 0, 0.4], [0, 0, 0, 1], physicsClientId=client
        )
        np.testing.assert_allclose(list(centers()), np.array(expected) + 20, atol=0.6)
        p.removeBody(body, physicsClientId=client)
        assert camera.capture(optical, 0).rgba[:, :, 1].min() > 200
    finally:
        if camera is not None:
            camera.close()
        p.disconnect(client)
