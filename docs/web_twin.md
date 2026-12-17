# Browser twin in the Blazor control UI

The Blazor console (`src/PoRobotTrain.Client`) shows a live 3D twin of the Unitree R1 on its stand, lying flat, or in the open field. Everything here displays or checks poses. Headless MuJoCo (Python) owns all physics, and nothing in the browser commands the robot. Slider writes and behaviour runs go through the API, gates, and confirm dialogs.

## Build the assets

```
.venv\Scripts\python.exe scripts\build_web_twin.py --compress     # needs Node (npx) for Draco
```

This writes `src/PoRobotTrain.Client/wwwroot/twin/` from `mjcf/scene_stand.xml`:

| file | what | checked by |
|---|---|---|
| `r1_stand.glb` | MuJoCo's visual meshes, one node per body, Draco-compressed | `RobotControl/tests/test_web_twin.py` |
| `twin_manifest.json` | joints in `r1_joint_map.yaml` policy order, axes, limits, defaults, body tree, MuJoCo collision capsules, stand geoms, golden FK poses | Python + C# tests, `/diag` |

Rerun `build_web_twin.py` whenever the MJCF or joint map changes.

## What each library does here

| library | used for |
|---|---|
| three.js (`WebGPURenderer`, WebGL2 fallback) | live 3D pose view with camera presets matching `robot_view.py` |
| glTF 2.0 + Draco | robot mesh asset decoded locally in the browser |
| TSL node materials | per-link status tint with a pulsing rim (near/at limit, sim ≠ real > 2°, motor ≥ 55 °C, proposed-pose contact) and ghost shader |
| Rapier (WASM) | shape-level contact queries only while dragging a single-joint slider (display-only warning against MuJoCo collision capsules and the stand frame) |
| Silk.NET.Maths | C# forward kinematics (`PoRobotTrain.Shared/Kinematics`) for hand and face coordinates, unit-tested against MuJoCo |

## Self-hosted assets & fallbacks

- All JavaScript and WASM libraries (`three@0.187.0`, `@dimforge/rapier3d-compat`) are self-hosted in `src/PoRobotTrain.Client/wwwroot/lib/` (mapped in `wwwroot/index.html`, zero external CDNs).
- WebGPU is optional; without it, the renderer falls back to WebGL2.
- A still robot is redrawn every 100 ms (50 ms while a status colour pulses); anything moving (joints easing, camera motion, walk mode) is drawn per frame. On a software rasteriser (SwiftShader, llvmpipe, Microsoft Basic Render) the twin drops MSAA, shadow map, and PMREM studio light, uses pixel ratio 1, and caps redraw rate to keep headless CI responsive.
- `/diag` live-probes the 3D assets, WebGPU/WebGL2 path, Rapier collision worker, and Silk.NET FK self-test. (ONNX policy parity is verified natively in Python via `RobotControl/tests/test_onnx_pipeline.py`.)

## Tests

```
.venv\Scripts\python.exe -m pytest RobotControl/tests/test_web_twin.py
dotnet test tests/PoRobotTrain.Unit --filter "FullyQualifiedName~Kinematics|FullyQualifiedName~Twin"
```
