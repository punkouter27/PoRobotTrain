# Self-hosted browser libraries

Served from here so the console never loads code from a CDN (offline robot laptop, no DNS flakes). Fetched with
`npm pack <pkg>@<version>` (no install scripts) and trimmed to the files the app imports. Each folder keeps the
package's license. To upgrade: pack the new version, copy the same files, rename the folder, and update the importmap
in `../index.html` (and `web/build.py` for the showcase subset).

| Package | Files kept | Used by |
| --- | --- | --- |
| three@0.187.0 (MIT) | `build/three.{core,webgpu,tsl}.js`, the 7 addon modules imported and their relative deps, Draco decoder | `js/twin/*`, showcase |
| @dimforge/rapier3d-compat@0.21.0 (Apache-2.0) | `dist/rapier.mjs` (WASM inlined) | `js/twin/collide*.js` |
| onnxruntime-web@1.31.1 (MIT) | `dist/ort.bundle.min.mjs`, `ort-wasm-simd-threaded.jsep.{mjs,wasm}` | `js/twin/policy.js` |
