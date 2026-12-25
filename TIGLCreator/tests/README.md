# TiGLCreator smoke regressions

`ZoomSmoke.cpp` covers animated wheel zoom, fine-grained angle and pixel deltas, reverse zoom, rapid-event accumulation, empty events, and cancellation by direct camera commands.

`ReferenceImageManagerSmoke.cpp` covers model-only export and fitting, reference-safe model operations, remove/undo order and selection, failed-add redo preservation, camera twist rejection, rotated/DPR-aware fitting, positive-X movement, overlapping-image order, BotOSD/TopOSD layer assignment, model occlusion on both sides of the image plane, and model transparency revealing the image.

`ReferenceImageRenderingSmoke.cpp` covers asymmetric texture orientation in all six standard views, positive rotation, assigned-view changes while the old presentation is erased, cache/undo behavior, and drag/corner-resize gestures.

Each harness uses a temporary QSettings path, and the runner also assigns a unique `XDG_CONFIG_HOME`, so the tests cannot read or modify the developer's real alignment cache. Screenshot checks assert the expected quadrant orientation in every standard view and after rotation.

These are opt-in Xvfb smoke tests, not a new GUI test framework. After configuring the normal creator build with Ninja, run:

```bash
python3 TIGLCreator/tests/run_reference_image_smoke.py \
  --build-dir build-feature \
  --pixi-prefix /path/to/pixi/env
```

To repeat the physical-pixel checks at DPR 2:

```bash
python3 TIGLCreator/tests/run_reference_image_smoke.py \
  --build-dir build-feature \
  --pixi-prefix /path/to/pixi/env \
  --dpr 2
```

The runner reuses the existing `tiglcreator` Ninja objects and writes screenshots and exported test data to a temporary directory (override with `--output-dir`). `xvfb-run` is required on a headless Linux host.
