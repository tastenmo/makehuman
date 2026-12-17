## Plan: Headless MakeHuman Python API

Create a small in-process API that initializes a MakeHuman character without starting the GUI, applies macro edits and named-bone rotations, and renders a PNG. Keep rendering behind a backend interface; use Open3D as the first candidate, but verify that the workspace’s Windows setup can produce an offscreen image before committing to it.

**Steps**
1. Add a headless bootstrap and session API that sets up MakeHuman’s paths and initializes the base mesh, default rig, weights, and modifier definitions without constructing `MHApplication`. The existing startup and model setup are in [makehuman.py](makehuman/makehuman.py#L137-L155) and [mhmain.py](makehuman/core/mhmain.py#L411-L418).
2. Add character operations for creating a default character and setting common macro parameters. Load the modifier definitions currently provided by [0_modeling_0_modifiers.py](makehuman/plugins/0_modeling_0_modifiers.py#L35-L52), and use the modifier and target update flow in [humanmodifier.py](makehuman/apps/humanmodifier.py#L153-L220) and [human.py](makehuman/apps/human.py#L1147-L1197). Validate parameter names and values.
3. Add a pose operation accepting bone names mapped to local-space normalized quaternions in `[w, x, y, z]` order. Apply rotations through the skeleton APIs in [skeleton.py](makehuman/shared/skeleton.py#L1059-L1075), then implement the needed pose update and skinning path. Direct bone edits currently lack a Human-level apply-and-skin method, and `refreshPose()` can reset them; account for this explicitly.
4. Define a renderer interface and a basic PNG render operation with configurable dimensions and simple camera/background defaults. Prototype Open3D offscreen rendering using MakeHuman mesh data from [module3d.py](makehuman/core/module3d.py#L480-L505) and Open3D’s [render-to-image example](Open3D/examples/python/visualization/render_to_image.py#L13-L58). Handle quad triangulation and per-corner UV seams; map only the initial material features needed. Keep backend-specific details out of the character API.
5. Add focused headless tests for initialization, parameter changes, pose application, and PNG output. Place them outside the current GUI-dependent test entry point, [testsuite/__init__.py](makehuman/testsuite/__init__.py#L35-L48).

**Verification**
- Run the new tests without launching a Qt window.
- Confirm that setting a parameter changes the character mesh and that applying bone rotations changes the posed mesh without resetting to rest.
- Render a PNG and verify dimensions and non-empty output.
- Test offscreen rendering with the actual Windows Open3D environment. If it cannot create an image there, select and validate another backend before treating rendering as supported.

**Decisions**
- Interface: Python library, not an HTTP service or CLI-first API.
- Controls: common macro parameters and direct bone rotations; no pose-file loading in this initial scope.
- Bone input: named bones with local-space normalized quaternions, rotation only.
- Rendering: backend-neutral API with a basic configurable PNG contract; Open3D is the first feasibility candidate, not an assumed working dependency.
