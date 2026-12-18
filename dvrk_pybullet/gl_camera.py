# SPDX-License-Identifier: MIT
"""RGB-only offscreen EGL renderer for the PyBullet camera process."""

from __future__ import annotations

import math

import numpy as np

from dvrk_simulator_base.types import Pose
from dvrk_simulator_base.video import VideoFrame

from .camera import CameraOptions
from .errors import PyBulletBackendError, PyBulletDependencyError


_DEPTH = """
#version 330
uniform mat4 model, clip;
in vec3 position;
void main() {
    gl_Position = clip * model * vec4(position, 1);
}
"""

_VERTEX = """
#version 330
uniform mat4 model, clip;
in vec3 position, normal;
out vec3 world_normal, world_pos;
void main() {
    vec4 p = model * vec4(position, 1);
    world_pos = p.xyz;
    world_normal = mat3(model) * normal;
    gl_Position = clip * p;
}
"""

_FRAGMENT = """
#version 330
uniform vec3 color, eye, light, coefficients;
uniform bool shadows;
uniform mat4 light_clip;
uniform sampler2DShadow depth_map;
in vec3 world_normal, world_pos;
out vec4 rgba;
void main() {
    vec3 n = normalize(world_normal);
    vec3 v = normalize(eye - world_pos);
    if (dot(n, v) < 0.) n = -n;
    float diffuse = max(dot(n, light), 0.);
    float specular = pow(max(dot(n, normalize(v + light)), 0.), 40.);
    float visibility = 1.;
    if (shadows) {
        vec4 q = light_clip * vec4(world_pos, 1.);
        vec3 uv = q.xyz / q.w * .5 + .5;
        if (all(greaterThan(uv, vec3(0))) && all(lessThan(uv, vec3(1)))) {
            uv.z -= .00008 + .00035 * (1. - diffuse);
            vec2 texel = 1. / vec2(textureSize(depth_map, 0));
            float lit = 0.;
            for (int i = -1; i <= 1; ++i)
                for (int j = -1; j <= 1; ++j)
                    lit += texture(depth_map, uv + vec3(vec2(i, j) * texel, 0));
            visibility = mix(.32, 1., lit / 9.);
        }
    }
    rgba = vec4(color * (coefficients.x + coefficients.y * diffuse * visibility)
                + coefficients.z * specular * visibility, 1.);
}
"""


def projection(options: CameraOptions) -> np.ndarray:
    """Project ROS optical +Z forward, +Y down directly into top-down RGBA bytes."""
    n, f = options.near_m, options.far_m
    x = 1 / math.tan(math.radians(options.horizontal_fov_degrees) / 2)
    y = x * options.width / options.height
    # GL reads the bottom row first. Map negative optical Y to that row.
    return np.array([[x, 0, 0, 0], [0, y, 0, 0],
                     [0, 0, (f + n) / (f - n), -2 * f * n / (f - n)],
                     [0, 0, 1, 0]], dtype="f4")


def _transform(p, position, quaternion) -> np.ndarray:
    matrix = np.eye(4, dtype="f4")
    matrix[:3, :3] = np.reshape(p.getMatrixFromQuaternion(quaternion), (3, 3))
    matrix[:3, 3] = position
    return matrix


def _geometry(p, kind, size, path):
    """Build one mesh per distinct visual geometry, with scale baked into normals."""
    import trimesh

    if kind == p.GEOM_MESH:
        mesh = trimesh.load_mesh(path.decode(), process=False, skip_materials=True)
        mesh.apply_scale(size)
        # Preserve sharp edges (e.g. flat-sided blocks) across shared vertices.
        mesh.unmerge_vertices()
    elif kind == p.GEOM_BOX:
        mesh = trimesh.creation.box(extents=size)
        mesh.unmerge_vertices()
    elif kind == p.GEOM_CYLINDER:
        mesh = trimesh.creation.cylinder(radius=size[1], height=size[0], sections=48)
        mesh.unmerge_vertices()
    elif kind == p.GEOM_SPHERE:
        mesh = trimesh.creation.icosphere(radius=size[0], subdivisions=3)
    elif kind == p.GEOM_CAPSULE:
        mesh = trimesh.creation.capsule(radius=size[1], height=size[0])
    else:
        raise PyBulletBackendError(f"unsupported ModernGL visual geometry {kind}")
    vertices = np.column_stack((mesh.vertices, mesh.vertex_normals)).astype("f4")
    return vertices, np.ascontiguousarray(mesh.faces, dtype="u4")


class ModernGLCamera:
    """Keep visuals on the GPU and read both eyes back as a single color attachment."""

    def __init__(self, pybullet, connection: int, options: CameraOptions):
        try:
            import moderngl
            import trimesh  # noqa: F401 - check optional dependency before starting EGL
        except ImportError as exc:
            raise PyBulletDependencyError(
                "renderer: moderngl requires moderngl, trimesh and pycollada"
            ) from exc
        self.pybullet = pybullet
        self.connection = connection
        self.options = options
        self.sequence = 0
        self._projection = projection(options)
        self._bodies = {}
        self._meshes = {}
        try:
            self.ctx = moderngl.create_standalone_context(backend="egl", require=330)
        except Exception as exc:
            raise PyBulletBackendError(
                f"ModernGL needs an EGL OpenGL 3.3 context: {exc}"
            ) from exc
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.program = self.ctx.program(vertex_shader=_VERTEX, fragment_shader=_FRAGMENT)
        self.program["coefficients"].value = (
            options.light_ambient, options.light_diffuse, options.light_specular
        )
        size = (options.transport_width, options.height)
        self.fbo = self.ctx.framebuffer(self.ctx.renderbuffer(size))
        self.target = self.ctx.simple_framebuffer(size, samples=4)
        self.program["shadows"].value = options.light_enabled
        if options.light_enabled:
            self.depth_program = self.ctx.program(
                vertex_shader=_DEPTH, fragment_shader="#version 330\nvoid main() {}"
            )
            self.depth_map = self.ctx.depth_texture((2048, 2048))
            self.depth_map.repeat_x = self.depth_map.repeat_y = False
            self.shadow = self.ctx.framebuffer(depth_attachment=self.depth_map)
        self._sync_visuals()

    def _upload_geometry(self, kind, size, path):
        vertices, indices = _geometry(self.pybullet, kind, size, path)
        vbo, ibo = self.ctx.buffer(vertices), self.ctx.buffer(indices)
        color = self.ctx.vertex_array(
            self.program, [(vbo, "3f 3f", "position", "normal")], ibo
        )
        depth = None
        if self.options.light_enabled:
            depth = self.ctx.vertex_array(
                self.depth_program, [(vbo, "3f 12x", "position")], ibo
            )
        return color, depth

    def _load_visuals(self, body):
        p = self.pybullet
        visuals = {}
        for _, link, kind, size, path, pos, quat, color in p.getVisualShapeData(
            body, physicsClientId=self.connection
        ):
            if color[3] == 0:
                continue
            key = (kind, size, path)
            if key not in self._meshes:
                self._meshes[key] = self._upload_geometry(*key)
            local = _transform(p, pos, quat)
            if link == -1:
                # Base state is the inertial frame, URDF visuals are in the link frame.
                inertial = p.getDynamicsInfo(body, -1, physicsClientId=self.connection)[3:5]
                local = _transform(p, *p.invertTransform(*inertial)) @ local
            visuals.setdefault(link, []).append((self._meshes[key], local, color[:3]))
        return visuals

    def _sync_visuals(self):
        # Grasps can add or remove marker bodies between completed simulation steps.
        p = self.pybullet
        ids = {p.getBodyUniqueId(i, physicsClientId=self.connection)
               for i in range(p.getNumBodies(physicsClientId=self.connection))}
        for body in self._bodies.keys() - ids:
            del self._bodies[body]
        for body in ids - self._bodies.keys():
            self._bodies[body] = self._load_visuals(body)

    def _draw_list(self):
        self._sync_visuals()
        p = self.pybullet
        for body, links in self._bodies.items():
            for link, visuals in links.items():
                if link == -1:
                    pose = p.getBasePositionAndOrientation(body, physicsClientId=self.connection)
                else:
                    pose = p.getLinkState(body, link, computeForwardKinematics=True,
                                          physicsClientId=self.connection)[4:6]
                world = _transform(p, *pose)
                for mesh, local, rgb in visuals:
                    yield mesh, (world @ local).T.copy(), rgb

    def capture_into(self, optical_pose: Pose, output) -> None:
        """Render one complete snapshot into a contiguous RGBA destination."""
        opts = self.options
        draws = list(self._draw_list())
        view = np.eye(4, dtype="f4")
        view[:3, :3] = optical_pose.orientation.T
        light = optical_pose.orientation @ np.array([-0.4, -0.25, -1.0])
        self.program["light"].value = tuple(light / np.linalg.norm(light))
        if opts.light_enabled:
            # Share a wider frustum across the eyes. Offset the light from the
            # optical axis to keep contact shadows visible under the grippers.
            offset = np.array([-0.04, -0.03, 0.0]) * opts.light_distance_m
            lamp = optical_pose.position + optical_pose.orientation @ offset
            view[:3, 3] = -view[:3, :3] @ lamp
            clip = self._projection @ view
            clip[:2] *= 0.65
            self.shadow.use()
            self.shadow.clear(depth=1.0)
            self.depth_program["clip"].write(clip.T.copy())
            for (_, depth), model, _ in draws:
                self.depth_program["model"].write(model)
                depth.render()
            self.program["light_clip"].write(clip.T.copy())
            self.depth_map.use(0)
        self.target.use()
        self.target.clear(0.95, 0.95, 0.95, 1.0, depth=1.0)
        half = opts.baseline_m / 2
        offsets = (-half, half) if opts.mode == "stereo" else (0.0,)
        for i, offset in enumerate(offsets):
            eye = optical_pose.position + offset * optical_pose.orientation[:, 0]
            view[:3, 3] = -view[:3, :3] @ eye
            self.ctx.viewport = (i * opts.width, 0, opts.width, opts.height)
            self.program["clip"].write((self._projection @ view).T.copy())
            self.program["eye"].value = tuple(eye)
            for (vao, _), model, rgb in draws:
                self.program["model"].write(model)
                self.program["color"].value = rgb
                vao.render()
        self.ctx.copy_framebuffer(self.fbo, self.target)
        self.fbo.read_into(output, components=4)

    def capture(self, optical_pose: Pose, simulation_time: float) -> VideoFrame:
        image = np.empty((self.options.height, self.options.transport_width, 4), dtype=np.uint8)
        self.capture_into(optical_pose, image)
        frame = VideoFrame(image, float(simulation_time), self.sequence)
        self.sequence += 1
        return frame

    def close(self) -> None:
        self._bodies.clear()
        self._meshes.clear()
        self.ctx.release()
