"""Backend-independent perspective cameras and offscreen PNG rendering.

Pass the result of ``HeadlessHuman.get_visible_mesh()`` to a renderer's
``render_png(mesh, path, camera=None)``. The returned Camera is the exact
camera used; retain it to project landmarks or render subsequent frames.
The software backend needs only NumPy. Open3D runs in a child process because
graphics initialization can terminate the interpreter on some systems.
Neither renderer opens a window. Colors are opaque RGB floats in [0, 1].
"""

from dataclasses import dataclass
import math
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from typing import Protocol
import zlib

import numpy as np


def _vector(value, name, size=3):
    a = np.asarray(value, dtype=np.float64)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f'{name} must contain {size} finite numbers')
    return a


def _color(value, name):
    a = _vector(value, name)
    if np.any((a < 0) | (a > 1)):
        raise ValueError(f'{name} components must be in [0, 1]')
    return a


def _dimensions(width, height):
    if any(isinstance(v, bool) or not isinstance(v, (int, np.integer)) or v <= 0
           for v in (width, height)):
        raise ValueError('width and height must be positive integers')
    return int(width), int(height)


def _mesh_arrays(mesh):
    """Validate the common indexed mesh contract without changing its arrays."""
    vertices = np.asarray(mesh['vertices'], dtype=np.float64)
    triangles = np.asarray(mesh['triangles'])
    uvs = np.asarray(mesh['uvs'], dtype=np.float64)
    triangle_uvs = np.asarray(mesh['triangle_uvs'])
    if vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all():
        raise ValueError('vertices must be finite Nx3 coordinates')
    if uvs.ndim != 2 or uvs.shape[1] != 2 or not np.isfinite(uvs).all():
        raise ValueError('uvs must be finite Ux2 coordinates')
    for arr, limit, name in ((triangles, len(vertices), 'triangles'),
                             (triangle_uvs, len(uvs), 'triangle_uvs')):
        if arr.ndim != 2 or arr.shape[1] != 3 or not np.issubdtype(arr.dtype, np.integer):
            raise ValueError(f'{name} must be an integer Tx3 array')
        if arr.size and (np.any(arr < 0) or np.any(arr >= limit)):
            raise ValueError(f'{name} contains out-of-range indices')
    if not len(triangles) or triangle_uvs.shape != triangles.shape:
        raise ValueError('mesh must have triangles and one UV index per triangle corner')
    return vertices, triangles.astype(np.int64), uvs, triangle_uvs.astype(np.int64)


@dataclass(frozen=True)
class Camera:
    """Perspective camera: +Y up, looking from eye to target.

    ``project`` returns (x, y, depth), with pixel coordinates measured from
    the top-left image edge and positive depth along the viewing direction.
    Pixels have centers at (x+0.5, y+0.5). Points behind the eye have NaN x/y;
    callers can check depth against near/far and image bounds for visibility.
    Projection does not test occlusion.
    """
    width: int
    height: int
    eye: tuple
    target: tuple
    up: tuple = (0.0, 1.0, 0.0)
    fov_y: float = 40.0
    near: float = 0.01
    far: float = 1000.0

    def __post_init__(self):
        width, height = _dimensions(self.width, self.height)
        eye = _vector(self.eye, 'eye')
        target = _vector(self.target, 'target')
        up = _vector(self.up, 'up')
        forward = target - eye
        if np.linalg.norm(forward) < 1e-12 or np.linalg.norm(np.cross(forward, up)) < 1e-12:
            raise ValueError('camera direction and up must be nonzero and nonparallel')
        if not (math.isfinite(self.fov_y) and 0 < self.fov_y < 180 and
                math.isfinite(self.near) and math.isfinite(self.far) and 0 < self.near < self.far):
            raise ValueError('invalid camera field of view or clipping planes')
        object.__setattr__(self, 'width', width)
        object.__setattr__(self, 'height', height)
        for name, value in (('eye', eye), ('target', target), ('up', up)):
            object.__setattr__(self, name, tuple(value))

    def _basis(self):
        forward = np.asarray(self.target) - self.eye
        forward /= np.linalg.norm(forward)
        right = np.cross(forward, self.up)
        right /= np.linalg.norm(right)
        return right, np.cross(right, forward), forward

    @property
    def intrinsic_matrix(self):
        """3x3 pixel-coordinate pinhole matrix, with image Y pointing down."""
        f = self.height / (2 * math.tan(math.radians(self.fov_y) / 2))
        return np.array([[f, 0, self.width / 2], [0, f, self.height / 2], [0, 0, 1]])

    @property
    def extrinsic_matrix(self):
        """World-to-camera 4x4 matrix, with X right, Y down, Z forward."""
        right, up, forward = self._basis()
        rotation = np.stack((right, -up, forward))
        result = np.eye(4)
        result[:3, :3] = rotation
        result[:3, 3] = -rotation @ self.eye
        return result

    def project(self, points):
        points = np.asarray(points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError('points must be finite Nx3 coordinates')
        camera = points @ self.extrinsic_matrix[:3, :3].T + self.extrinsic_matrix[:3, 3]
        result = np.full_like(camera, np.nan)
        result[:, 2] = camera[:, 2]
        valid = camera[:, 2] > 0
        result[valid, :2] = ((camera[valid, :2] / camera[valid, 2, None]) *
                             self.intrinsic_matrix[0, 0] + (self.width / 2, self.height / 2))
        return result

    @classmethod
    def fit_front(cls, mesh, width=512, height=512, fov_y=40.0, margin=1.15):
        """Frame referenced geometry from +Z (the MakeHuman front), +Y up."""
        width, height = _dimensions(width, height)
        vertices, triangles, _, _ = _mesh_arrays(mesh)
        if not math.isfinite(margin) or margin < 1:
            raise ValueError('margin must be finite and at least 1')
        if not math.isfinite(fov_y) or not 0 < fov_y < 180:
            raise ValueError('fov_y must be between 0 and 180 degrees')
        visible = vertices[np.unique(triangles)]
        lo, hi = visible.min(axis=0), visible.max(axis=0)
        center = (lo + hi) / 2
        radius = np.linalg.norm(visible - center, axis=1).max()
        if radius <= 1e-12:
            raise ValueError('cannot fit camera to a point-sized mesh')
        half_y = math.radians(fov_y) / 2
        half_x = math.atan(math.tan(half_y) * width / height)
        distance = margin * radius / math.sin(min(half_x, half_y))
        return cls(width, height, tuple(center + (0, 0, distance)), tuple(center),
                   fov_y=fov_y, near=max(radius * 0.001, distance - radius * 1.5),
                   far=distance + radius * 1.5)


class Renderer(Protocol):
    """Implementations return the Camera used after writing an opaque PNG."""
    def render_png(self, mesh, path, camera=None) -> Camera: ...


def _clip_polygon(polygon, plane, keep_greater):
    """Clip camera-space vertices and their intensity against a Z plane."""
    result = []
    previous = polygon[-1]
    prev_inside = previous[2] >= plane if keep_greater else previous[2] <= plane
    for current in polygon:
        inside = current[2] >= plane if keep_greater else current[2] <= plane
        if inside != prev_inside:
            t = (plane - previous[2]) / (current[2] - previous[2])
            result.append(previous + t * (current - previous))
        if inside:
            result.append(current)
        previous, prev_inside = current, inside
    return result


def _write_png(path, image):
    def chunk(tag, data):
        return struct.pack('!I', len(data)) + tag + data + struct.pack('!I', zlib.crc32(tag + data))
    h, w, _ = image.shape
    raw = b''.join(b'\0' + row.tobytes() for row in image)
    with open(path, 'wb') as output:
        output.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!IIBBBBB', w, h, 8, 2, 0, 0, 0)) +
                     chunk(b'IDAT', zlib.compress(raw)) + chunk(b'IEND', b''))


class SoftwareRenderer:
    """NumPy z-buffer rasterizer; smooth, headlight-shaded untextured mesh."""
    def __init__(self, width=512, height=512, background=(0.12, 0.14, 0.18),
                 color=(0.76, 0.61, 0.52)):
        self.width, self.height = _dimensions(width, height)
        self.background = _color(background, 'background')
        self.color = _color(color, 'color')

    def render(self, mesh, camera=None):
        """Return (uint8 RGB image, Camera), without writing a file."""
        vertices, triangles, _, _ = _mesh_arrays(mesh)
        camera = camera if camera is not None else Camera.fit_front(mesh, self.width, self.height)
        if not isinstance(camera, Camera) or (camera.width, camera.height) != (self.width, self.height):
            raise ValueError('camera dimensions must match renderer dimensions')
        right, up, forward = camera._basis()
        xyz = (vertices - camera.eye) @ np.stack((right, -up, forward)).T

        # Smooth normals use shared position indices, not independent UV indices.
        face = vertices[triangles]
        face_normals = np.cross(face[:, 1] - face[:, 0], face[:, 2] - face[:, 0])
        normals = np.zeros_like(vertices)
        for corner in range(3):
            np.add.at(normals, triangles[:, corner], face_normals)
        lengths = np.linalg.norm(normals, axis=1)
        normals /= np.maximum(lengths[:, None], 1e-30)
        intensity = 0.3 + 0.7 * np.clip(normals @ -forward, 0, 1)
        data = np.column_stack((xyz, intensity))
        image = np.empty((self.height, self.width, 3), dtype=np.uint8)
        image[:] = np.rint(self.background * 255).astype(np.uint8)
        depth = np.full((self.height, self.width), np.inf)
        focal = camera.intrinsic_matrix[0, 0]
        for indices in triangles:
            polygon = list(data[indices])
            if max(p[2] for p in polygon) < camera.near or min(p[2] for p in polygon) > camera.far:
                continue
            if min(p[2] for p in polygon) < camera.near:
                polygon = _clip_polygon(polygon, camera.near, True)
            if polygon and max(p[2] for p in polygon) > camera.far:
                polygon = _clip_polygon(polygon, camera.far, False)
            for i in range(1, len(polygon) - 1):
                p = np.asarray((polygon[0], polygon[i], polygon[i + 1]))
                xy = p[:, :2] / p[:, 2, None] * focal + (self.width / 2, self.height / 2)
                x0 = max(0, math.ceil(xy[:, 0].min() - 0.5))
                x1 = min(self.width - 1, math.floor(xy[:, 0].max() - 0.5))
                y0 = max(0, math.ceil(xy[:, 1].min() - 0.5))
                y1 = min(self.height - 1, math.floor(xy[:, 1].max() - 0.5))
                if x0 > x1 or y0 > y1:
                    continue
                a, b, c = xy
                denom = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
                if abs(denom) < 1e-12:
                    continue
                x, y = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
                w0 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / denom
                w1 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / denom
                w2 = 1 - w0 - w1
                invz = w0 / p[0, 2] + w1 / p[1, 2] + w2 / p[2, 2]
                z = 1 / np.maximum(invz, 1e-30)
                region = depth[y0:y1 + 1, x0:x1 + 1]
                mask = (w0 >= -1e-10) & (w1 >= -1e-10) & (w2 >= -1e-10) & (z < region)
                if not mask.any():
                    continue
                shade = (w0 * p[0, 3] / p[0, 2] + w1 * p[1, 3] / p[1, 2] +
                         w2 * p[2, 3] / p[2, 2]) * z
                pixels = np.rint(np.clip(shade[..., None] * self.color * 255, 0, 255)).astype(np.uint8)
                image[y0:y1 + 1, x0:x1 + 1][mask] = pixels[mask]
                region[mask] = z[mask]
        return image, camera

    def render_png(self, mesh, path, camera=None):
        image, camera = self.render(mesh, camera)
        _write_png(path, image)
        return camera


def to_open3d_mesh(mesh):
    """Convert to Open3D with per-corner UVs intact; no textures are assigned."""
    import open3d as o3d
    vertices, triangles, uvs, triangle_uvs = _mesh_arrays(mesh)
    result = o3d.geometry.TriangleMesh()
    result.vertices = o3d.utility.Vector3dVector(vertices)
    result.triangles = o3d.utility.Vector3iVector(triangles.astype(np.int32))
    result.triangle_uvs = o3d.utility.Vector2dVector(uvs[triangle_uvs].reshape(-1, 2))
    result.compute_vertex_normals()
    return result


class Open3DRenderer(SoftwareRenderer):
    """Open3D offscreen backend, isolated per render; requires working graphics.

    Raises RuntimeError (including child diagnostics) on initialization failure,
    crash, or timeout. No automatic fallback hides backend failures.
    """
    def __init__(self, width=512, height=512, background=(0.12, 0.14, 0.18),
                 color=(0.76, 0.61, 0.52), timeout=120):
        super().__init__(width, height, background, color)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout must be positive and finite')
        self.timeout = timeout

    def render(self, mesh, camera=None):
        vertices, triangles, uvs, triangle_uvs = _mesh_arrays(mesh)
        camera = camera if camera is not None else Camera.fit_front(mesh, self.width, self.height)
        if not isinstance(camera, Camera) or (camera.width, camera.height) != (self.width, self.height):
            raise ValueError('camera dimensions must match renderer dimensions')
        with tempfile.TemporaryDirectory(prefix='mh-render-') as directory:
            src, dst = Path(directory) / 'mesh.npz', Path(directory) / 'image.npy'
            np.savez(src, vertices=vertices, triangles=triangles, uvs=uvs, triangle_uvs=triangle_uvs,
                     eye=camera.eye, target=camera.target, up=camera.up,
                     camera=(camera.width, camera.height, camera.fov_y, camera.near, camera.far),
                     background=self.background, color=self.color)
            try:
                process = subprocess.run([sys.executable, '-B', str(Path(__file__).resolve()),
                                          '--open3d-worker', str(src), str(dst)],
                                         capture_output=True, timeout=self.timeout)
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError('Open3D offscreen renderer timed out') from exc
            if process.returncode != 0 or not dst.is_file():
                details = (process.stderr + b'\n' + process.stdout).decode(errors='replace').strip()
                raise RuntimeError(f'Open3D offscreen renderer failed (exit {process.returncode}): {details}')
            image = np.load(dst, allow_pickle=False)
            if image.dtype != np.uint8 or image.shape != (self.height, self.width, 3):
                raise RuntimeError('Open3D returned an invalid image')
            return image, camera


def _open3d_worker(src, dst):
    import open3d as o3d
    with np.load(src, allow_pickle=False) as data:
        width, height, fov, near, far = data['camera']
        renderer = o3d.visualization.rendering.OffscreenRenderer(int(width), int(height))
        renderer.scene.set_background(np.append(data['background'], 1.0))
        renderer.scene.show_skybox(False)
        material = o3d.visualization.rendering.MaterialRecord()
        material.shader = 'defaultLit'
        material.base_color = np.append(data['color'], 1.0)
        renderer.scene.add_geometry('mesh', to_open3d_mesh(data), material)
        renderer.setup_camera(float(fov), data['target'], data['eye'], data['up'], float(near), float(far))
        image = np.asarray(renderer.render_to_image()).copy()
        np.save(dst, image, allow_pickle=False)


if __name__ == '__main__' and len(sys.argv) == 4 and sys.argv[1] == '--open3d-worker':
    _open3d_worker(sys.argv[2], sys.argv[3])