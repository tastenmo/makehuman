# Headless MakeHuman API (experimental)

This source-checkout API creates the base character without starting the GUI.
From the repository root, use the existing Poetry environment:

```python
from makehuman.headless import HeadlessHuman
from makehuman.headless_render import SoftwareRenderer

with HeadlessHuman() as character:
    print(character.list_modifiers())
    print(character.get_modifier_bounds('macrodetails/Gender'))
    character.set_modifiers({'macrodetails/Gender': 0.8,
                             'macrodetails/Age': 0.5})
    print(character.list_bones())
    character.set_pose({'upperarm02.L': [0.9238795, 0, 0, 0.3826834]})
    vertices = character.get_vertices()
    landmarks = character.get_bone_landmarks()
    camera = character.render_png('character.png', SoftwareRenderer(512, 512))
    projected = camera.project([landmarks['head']['head']])
    character.save_state('character-state.json')
```

Run scripts and tests with Poetry, e.g. `poetry run python my_script.py` and
`poetry run python -m unittest discover -s tests -v`. Use absolute output
paths if files must be written relative to the caller's original directory:
the session changes the process working directory to MakeHuman's data root.

Modifier names are those in the modeling definitions, including body and face
modifiers. Values must be finite and within each modifier's reported bounds;
macro and ethnicity values may have dependent effects. `set_pose()` updates
named bones, normalizes nonzero local-space quaternions in `[w, x, y, z]`
order, and preserves them across modifier edits. `clear_pose()` resets all
rotations. `get_visible_mesh()` returns copied vertices, triangle indices,
UV coordinates and per-corner triangle UV indices; `get_vertices()` also
includes hidden helper geometry. `Camera.project()` returns image coordinates
and depth, not an occlusion test.

The software renderer is display-free and uses an untextured, simply shaded
mesh. It is intended for basic images rather than viewport visual parity or
fast population-scale fitting. `Open3DRenderer` is an alternative backend;
it runs in a child process and raises an error if its graphics environment is
unavailable. The local Windows Open3D build reports that EGL headless is not
supported, so use the software renderer there. Both backends accept the same
`Camera`, and `render_png()` returns the camera actually used.

`snapshot()`/`restore()` and `save_state()`/`load_state()` preserve modifiers
and local rotations in a versioned API-specific JSON format. This is **not**
an MHM character or a MakeHuman-compatible pose file. MHM/BVH export and
round-trip validation remain future work. Camera settings are not included in
the snapshot; retain the returned `Camera` separately.

MakeHuman uses process-wide globals and relative asset paths. Only one
`HeadlessHuman` session may be active at a time; it must not run concurrently
with the GUI or other MakeHuman users in the same process. Always close the
session, preferably with `with`, to restore the previous working directory,
Python import path and application state. This API currently targets the
source checkout and its bundled data, not an independently packaged library.