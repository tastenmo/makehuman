"""In-process, single-session access to the MakeHuman base character.

The session changes process-wide state and is not suitable for concurrent use
with the GUI or other threads using MakeHuman. Close it, preferably with a
``with`` statement, to restore the previous working directory, path and app.
"""

import importlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import threading
from collections.abc import Mapping

import numpy as np


_session_lock = threading.Lock()
_MISSING = object()


class _App:
    selectedHuman = None
    _headless_session_marker = True

    @staticmethod
    def progress(*args, **kwargs):
        pass


class HeadlessHuman:
    """A context-managed base human, with local wxyz bone rotations.

    Construction starts the session. ``set_pose`` updates only the named bones;
    ``clear_pose`` resets all of them. Returned arrays are independent copies.
    """

    def __init__(self):
        if not _session_lock.acquire(blocking=False):
            raise RuntimeError('Only one HeadlessHuman session may be active')
        self._closed = False
        self._cwd = os.getcwd()
        self._path_object = sys.path
        self._path = sys.path[:]
        self._core = None
        self._app_before = _MISSING
        self._package_changes = {}
        self._target_state = None
        self._pose_quaternions = {}
        try:
            self._bootstrap()
        except BaseException:
            self.close()
            raise

    def _bootstrap(self):
        root = Path(__file__).resolve().parent
        sys.path[:0] = [str(root / p) for p in ('', 'lib', 'apps', 'shared', 'apps/gui', 'core')]
        os.chdir(root)

        # A checkout imported as makehuman.headless is a namespace package,
        # whereas the legacy modules expect the adjacent makehuman.py module.
        package = importlib.import_module('makehuman')
        self._package = package
        if not hasattr(package, 'getAssetLicense'):
            spec = importlib.util.spec_from_file_location('_headless_makehuman_entry', root / 'makehuman.py')
            entry = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(entry)
            for name in dir(entry):
                if not name.startswith('_') and not hasattr(package, name):
                    self._package_changes[name] = _MISSING
                    setattr(package, name, getattr(entry, name))

        from core import G
        self._core = G
        self._app_before = G.app
        if getattr(G.app, '_headless_session_marker', False):
            raise RuntimeError('Only one HeadlessHuman session may be active')
        G.app = _App()

        files3d = importlib.import_module('files3d')
        human = importlib.import_module('human')
        humanmodifier = importlib.import_module('humanmodifier')
        skeleton = importlib.import_module('skeleton')
        targets = importlib.import_module('targets')
        algos3d = importlib.import_module('algos3d')
        target_class = algos3d.Target
        self._target_state = (targets, targets._targets, algos3d,
                              algos3d._targetBuffer, target_class.npzfile,
                              target_class.npztime, target_class.npzdir)
        targets._targets = None
        algos3d._targetBuffer = {}
        target_class.npzfile = target_class.npztime = target_class.npzdir = None

        # Index targets before constructing modifiers, and reject incomplete data.
        target_index = targets.getTargets()
        if not target_index.targets:
            raise RuntimeError('No MakeHuman targets found in checkout data')
        mesh = files3d.loadMesh('data/3dobjs/base.obj', maxFaces=5)
        self._human = human.Human(mesh)
        G.app.selectedHuman = self._human
        rig = skeleton.load('data/rigs/default.mhskel', mesh)
        self._human.setBaseSkeleton(rig)
        humanmodifier.loadModifiers('data/modifiers/modeling_modifiers.json', self._human)
        self._human.updateMacroModifiers()
        self._human.applyAllTargets()

    def __enter__(self):
        self._require_open()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def close(self):
        """Close once and restore the process state saved at construction."""
        if self._closed:
            return
        self._closed = True
        try:
            if self._target_state is not None:
                targets, old_targets, algos3d, old_buffer, old_npz, old_time, old_dir = self._target_state
                archive = algos3d.Target.npzfile
                if archive is not None and archive is not False and archive is not old_npz:
                    archive.close()
                targets._targets = old_targets
                algos3d._targetBuffer = old_buffer
                algos3d.Target.npzfile = old_npz
                algos3d.Target.npztime = old_time
                algos3d.Target.npzdir = old_dir
            if self._core is not None and self._app_before is not _MISSING:
                self._core.app = self._app_before
            if hasattr(self, '_package'):
                for name in self._package_changes:
                    delattr(self._package, name)
        finally:
            try:
                os.chdir(self._cwd)
            finally:
                self._path_object[:] = self._path
                sys.path = self._path_object
                _session_lock.release()

    def _require_open(self):
        if self._closed:
            raise RuntimeError('HeadlessHuman session is closed')

    def list_modifiers(self):
        """Return modifier names in MakeHuman definition order."""
        self._require_open()
        return list(self._human.getModifierNames())

    def get_modifier(self, name):
        self._require_open()
        return float(self._human.getModifier(name).getValue())

    def get_modifier_bounds(self, name):
        self._require_open()
        modifier = self._human.getModifier(name)
        return float(modifier.getMin()), float(modifier.getMax())

    def _validate_modifiers(self, values):
        if not isinstance(values, Mapping):
            raise TypeError('Modifiers must be a mapping of names to numbers')
        result = {}
        for name, value in values.items():
            modifier = self._human.getModifier(name)
            if isinstance(value, (bool, str, bytes)):
                raise ValueError(f'Invalid value for modifier {name!r}')
            try:
                value = float(value)
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f'Invalid value for modifier {name!r}') from exc
            if not math.isfinite(value) or not modifier.getMin() <= value <= modifier.getMax():
                raise ValueError(f'Modifier {name!r} must be between {modifier.getMin()} and {modifier.getMax()}')
            result[name] = value
        return result

    def set_modifier(self, name, value):
        self.set_modifiers({name: value})

    def set_modifiers(self, values):
        """Validate the entire batch, apply it, then rebuild and repose once."""
        self._require_open()
        values = self._validate_modifiers(values)
        for name, value in values.items():
            self._human.getModifier(name).setValue(value)
        if values:
            self._human.applyAllTargets()
            self._apply_pose()

    def list_bones(self):
        self._require_open()
        return [bone.name for bone in self._human.getBaseSkeleton().getBones()]

    def _validate_pose(self, rotations):
        if not isinstance(rotations, Mapping):
            raise TypeError('Pose must be a mapping of bone names to quaternions')
        names = set(self.list_bones())
        result = {}
        for name, value in rotations.items():
            if name not in names:
                raise KeyError(name)
            try:
                q = np.asarray(value, dtype=np.float64)
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f'Invalid quaternion for {name!r}') from exc
            if q.shape != (4,) or not np.isfinite(q).all():
                raise ValueError(f'Quaternion for {name!r} must have four finite components')
            scale = np.max(np.abs(q))
            if scale == 0:
                raise ValueError(f'Quaternion for {name!r} must be nonzero')
            q = q / scale
            result[name] = (q / np.linalg.norm(q)).tolist()
        return result

    def set_pose(self, rotations):
        """Update named local bone rotations, accepting quaternions in wxyz order."""
        self._require_open()
        self._pose_quaternions.update(self._validate_pose(rotations))
        self._apply_pose()

    def clear_pose(self):
        self._require_open()
        self._pose_quaternions.clear()
        self._apply_pose()

    def _apply_pose(self):
        human = self._human
        rig = human.getBaseSkeleton()
        rig.setToRestPose()
        for name, quat in self._pose_quaternions.items():
            rig.getBone(name).setPoseQuaternion(quat)
        rig.update()
        rest = human.getRestCoordinates(human.meshData.name)
        weights = human.getVertexWeights()
        coords = rig.skinMesh(rest, weights.data) if self._pose_quaternions else rest
        human.meshData.changeCoords(coords)
        human.meshData.calcNormals()
        human.meshData.update()

    def get_vertices(self):
        """Return all posed base mesh vertices, including hidden helpers."""
        self._require_open()
        return self._human.meshData.coord.copy()

    def get_visible_mesh(self):
        """Return copied vertices, triangle indices, UV coordinates and UV indices.

        Vertices and UVs retain their original indexing; triangles exclude
        hidden faces. UV indices are per corner, preserving texture seams.
        """
        self._require_open()
        mesh = self._human.meshData
        faces = mesh.fvert[mesh.face_mask]
        uvfaces = mesh.fuvs[mesh.face_mask]
        # MakeHuman represents triangles as quads with the first index repeated.
        first = faces[:, [0, 1, 2]]
        quad = faces[:, 0] != faces[:, 3]
        triangles = np.concatenate((first, faces[quad][:, [0, 2, 3]]))
        uvtriangles = np.concatenate((uvfaces[:, [0, 1, 2]], uvfaces[quad][:, [0, 2, 3]]))
        return {'vertices': mesh.coord.copy(), 'triangles': triangles.copy(),
                'uvs': mesh.texco.copy(), 'triangle_uvs': uvtriangles.copy()}

    def get_bone_landmarks(self):
        """Map bone names to copied posed head and tail coordinates."""
        self._require_open()
        return {bone.name: {'head': bone.getHead().copy(), 'tail': bone.getTail().copy()}
                for bone in self._human.getBaseSkeleton().getBones()}

    def render_png(self, path, renderer=None, camera=None):
        """Render the visible posed mesh and return the camera used.

        A renderer implements ``render_png(mesh, path, camera)``. The default
        software renderer requires no display or graphics context.
        """
        self._require_open()
        if renderer is None:
            from .headless_render import SoftwareRenderer
            renderer = SoftwareRenderer()
        return renderer.render_png(self.get_visible_mesh(), path, camera)

    def snapshot(self):
        """Return a JSON-safe, versioned record of modifiers and local pose."""
        self._require_open()
        return {'version': 1,
                'modifiers': {name: self.get_modifier(name) for name in self.list_modifiers()},
                'pose': {name: list(q) for name, q in self._pose_quaternions.items()}}

    def save_state(self, path):
        """Save a versioned API snapshot as JSON (not a MakeHuman MHM file)."""
        with open(path, 'w', encoding='utf-8') as output:
            json.dump(self.snapshot(), output, indent=2, allow_nan=False)

    def load_state(self, path):
        """Load a snapshot previously written by :meth:`save_state`."""
        with open(path, encoding='utf-8') as source:
            self.restore(json.load(source))

    def restore(self, record):
        """Restore a complete snapshot after validating all names and values."""
        self._require_open()
        if not isinstance(record, Mapping) or record.get('version') != 1:
            raise ValueError('Unsupported snapshot')
        values = self._validate_modifiers(record.get('modifiers'))
        if set(values) != set(self.list_modifiers()):
            raise ValueError('Snapshot must contain all modifiers')
        pose = self._validate_pose(record.get('pose'))
        # Restore ethnic components independently rather than renormalizing each
        # one as it is assigned. Recompute macro target dependencies afterwards.
        self._human.blockEthnicUpdates = True
        try:
            for name, value in values.items():
                self._human.getModifier(name).setValue(value)
        finally:
            self._human.blockEthnicUpdates = False
        self._human.updateMacroModifiers()
        self._pose_quaternions = pose
        self._human.applyAllTargets()
        self._apply_pose()