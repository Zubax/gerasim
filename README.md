# Zubax Gerasim

A playground for solid parts that runs in the browser: drop STEP models into the page, and they become
rigid bodies that fall, collide, and can be picked up, moved, and mated. It is meant for quick questions
like "does this part fit into that one" and "how does this assembly move".

## Running

Requires Rust with the `wasm32-unknown-unknown` target, `wasm-bindgen-cli` of the version found in
`Cargo.lock`, and Node.js.

    cd web
    npm install
    npm run wasm        # build the simulation core
    npm run dev         # development server
    npm run build       # core, type check, and the static site in web/dist

`web/dist` can be served by any static server that sends these headers, which are needed for shared memory:

    Cross-Origin-Opener-Policy: same-origin
    Cross-Origin-Embedder-Policy: require-corp

The browsers also insist on HTTPS unless it is served from localhost. Only their current versions are supported. Nothing is uploaded anywhere.

## Usage

Press `?` in the application for the list of controls. The camera orbits a center marked with colored axes; set
it with a middle click or by panning, which moves it to the dragged point. The essentials: shift-click picks a part up and
releases it. The part hangs on the point it is held by; `Q E`, `R F`, `Z X` grip it firmly and turn it, `G`
switches between the two, and the wheel moves it away or closer.

Mates are in the toolbar, one button for each kind. Click a face of the part that stays, then a face of the part
that moves:

- *Coaxial* aligns the axes of round faces. A flat face stands for the line through its center, so a square pin
  can be put into a round hole by clicking its end. If the parts would overlap, the moving one is placed at the
  entrance, such that it can be inserted. Two such mates align a connector.
- *Coplanar* puts two flat faces against each other or at a distance.
- *Parallel* aligns the directions of axes and faces.
- *Lock* joins the parts as they are.

If one of the parts would end up under the ground, both of them are raised to make room, unless they are fixed.

The import dialog defines the mass (by density or directly), the division into bodies, and the accuracy: the
deviation of curved surfaces, and the thickness below which solids that lie on or inside of a larger one are
displayed but do not collide and are not counted in the mass. The former is suggested based on the size of the
model, and both of them are larger for complex ones.

*Save* writes the whole scene into a `.gerasim` file: the parts with their meshes, positions, and masses, the
mates, and the view. *Open* restores it without the original STEP files. The format changes along with the
application, and files saved by incompatible versions are rejected.

## How it works

| Where | What |
| --- | --- |
| `crates/core/src/step.rs` | Reads the structure, the colors, and the extents from the STEP text and cuts it into small files. |
| `crates/core/src/geom.rs` | Collision meshes with the convex edges and vertex cones, bounding volumes, mass properties. |
| `crates/core/src/contact.rs` | Contacts between arbitrary polyhedra. |
| `crates/core/src/solver.rs` | Implicit velocity solver. |
| `crates/core/src/sim.rs` | Bodies, the hand, islands, sleeping, time stepping. |
| `crates/core/src/sim/mates.rs` | Mates: placement of the bodies, and the constraints. |
| `crates/core/src/shapes.rs` | Simple shapes for the tests. |
| `crates/wasm` | JavaScript bindings. |
| `web/src/workers/import.ts` | Import of one file, distributed over a pool of CAD kernels. |
| `web/src/workers/kernel.ts`, `web/src/kernel.ts` | One of these kernels: its worker and the tessellation as such. |
| `web/src/workers/physics.ts`, `web/src/physics.ts` | Real-time loop, which publishes the poses through shared memory, and its client. |
| `web/src/model.ts`, `protocol.ts` | Imported models with the recognition of faces; messages between the threads. |
| `web/src/viewer.ts`, `navigation.ts` | Rendering and the camera. |
| `web/src/scene.ts`, `web/src/workers/scene.ts` | The format of the saved scenes. |
| `web/src/ui.ts`, `icons.ts`, `main.ts` | Dialogs and the application logic. |

**Import.** OpenCASCADE cannot tessellate a complex 200 MB model within the 4 GB available to WebAssembly,
and it takes a minute to try. The core splits the file into pieces of about a megabyte, which are processed
in parallel. Whatever collides comes first; thin layers are added to the view later.

**Contacts.** Convex decomposition would fill in the very slots and holes that matter, and voxels are too
coarse, so the contacts are found between the vertices, edges, and faces of the actual meshes. Features that
cross each other during a step are detected by comparing with the previous step, and the steps are divided when
something moves fast near something else, which prevents tunneling unless a large part is moved very fast.
Features that overlap from the outset are ignored, since CAD models often overlap by design, e.g., screws in
threaded holes; such parts pass through each other where they overlap. The chords that approximate concave
curves are moved behind them, so a pin enters a hole of the same nominal diameter and turns in it.

**Dynamics.** Every step minimizes a convex function of the velocities with Newton's method and a sparse
Cholesky factorization. Unlike the iterative solvers used in games, it is not sensitive to mass ratios or to
redundant contacts: a kilogram resting on a 0.1 g shim sinks by less than a micrometer.

Units are millimeters, grams, and seconds; Z is up.

## Limitations

- Bodies are rigid. Curved surfaces are faceted within the chosen deviation.
- A round pin enters a hole of exactly the same size, but a part with flat sides needs a few micrometers of clearance.
- A flat part that slides from one body onto another one of the same height may catch on its edge. Adjacent solids of
  the same body are not affected.
- A mate that cannot be satisfied is marked and gives up after five seconds.
- Dividing a complex assembly into loose bodies is slow: an impact may take seconds to compute. It takes hundreds of
  simple parts, or tens of detailed ones with many round surfaces that fit each other, such as pins and bearings.
- Friction is the same for all parts (0.3), and collisions are inelastic. Mates have a little friction too.
- There are no screw or gear mates, no limits on mates, and no static interference report yet.
- Nothing is saved automatically.

## Tests

    cargo test --release                                  # core
    cargo run --release --example spike                   # accuracy and speed in tight clearances
    cargo run --release --example stress                  # random scenes, run it after changing the contacts
    cd web
    npm run shapes                                        # simple shapes made by the CAD kernel, in Node
    npm run models -- a.step b.step                       # import and physics on real models, in Node
    npm run e2e -- [a.step b.step]                        # the built application in Chrome
    npm run split -- a.step                               # one body per component

## Deployment

Every commit to `master` goes live at <https://gerasim.zubax.com> if the tests pass, see `.github/workflows/ci.yml`.
The build is installed by `deploy/gerasim-deploy` on the server, which checks that it is served properly and returns
to the previous version otherwise. `deploy/setup.sh` sets up the server. The runners have no GPU, so neither WebGPU
nor the speed is tested there; run `npm run e2e` and `npm run models` locally after changing something related.

## Third-party components

OpenCASCADE is used through [occt-wasm](https://github.com/andymai/occt-wasm) under LGPL-2.1 with an
exception; three.js is under MIT. `npm run build` puts the licenses into `web/dist/licenses`.
