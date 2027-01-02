# Zubax Gerasim

A playground for solid parts that runs in the browser: drop STEP, STL, or 3MF models into the page, and they become
rigid bodies that fall, collide, and can be picked up, moved, and mated. It is meant for quick questions
like "does this part fit into that one", "how does this assembly move", and "how thick is this wall".

## Running

Requires [rustup](https://rustup.rs), which installs the right version of Rust on its own, `wasm-bindgen-cli` of the version
found in `Cargo.lock`, and Node.js.

    cd web
    npm install
    npm run wasm        # build the simulation core
    npm run dev         # development server
    npm run build       # core, type check, and the static site in web/dist

`web/dist` can be served by any static server that sends these headers, which are needed for shared memory:

    Cross-Origin-Opener-Policy: same-origin
    Cross-Origin-Embedder-Policy: require-corp

The browsers also insist on HTTPS unless it is served from localhost. Only their current versions are supported, and phones are not. Nothing is uploaded anywhere.

## Usage

Press `?` in the application for the list of controls. The camera orbits a center marked with colored axes; set
it with a middle click or by panning, which moves it to the dragged point. The essentials: shift-click picks a part up and
releases it. The part hangs on the point it is held by; `Q E`, `R F`, `Z X` grip it firmly and turn it, `G`
switches between the two, and the wheel moves it away or closer. `X`, `Y`, and `Z` align the view with the axes, and the
same with Shift do this from the opposite side, unless a part is held.

Mates are in the toolbar, one button for each kind. Click a face of the part that stays, then a face of the part
that moves:

- *Coaxial* aligns the axes of round faces. A flat face stands for the line through its center, so a square pin
  can be put into a round hole by clicking its end. If the parts would overlap, the moving one is placed at the
  entrance, such that it can be inserted. Two such mates align a connector.
- *Coplanar* puts two flat faces against each other or at a distance.
- *Parallel* aligns the directions of axes and faces.

Click a mate in the list to highlight its faces; Delete removes it.

There are more kinds, which cannot be made by hand yet: balls, gears, belts, racks, and paths, which permit any motion that
is given by a table, with stops at its ends. They are added where the parts are, see `addMatesInPlace` in
`web/src/mating.ts`, which is available in the console of the browser as `gerasim.addMatesInPlace`.

If one of the parts would end up under the ground, both of them are raised to make room, unless they are fixed.

The panel on the left shows the structure of the imported files. A file is one or several rigid bodies (in blue),
which consist of parts; the number at the top is that of the bodies. Click a part in the view to select its body, and
click again to select the component inside of it, one level deeper each time. Ctrl-click selects several bodies, or
several parts of the body if only something inside of it is selected; a hint at the bottom tells what can be done
next. *Glue* makes one body of the selected ones, even if they are from different files; they stay where they are,
keep their materials, and are fixed if any of them has been. *Split* is the opposite: it takes apart what has been
glued last, or otherwise divides a body into the components of the next level, which can be divided further. The
bodies keep their motion, mates, and measurements in either case; a mate between parts of the same body has no effect
until they are split.

Files are seldom structured the way a machine moves: the screws that hold a hinge may belong to the wrong side of it.
If only some parts of a body are selected, *Split* makes another body of them, and *Glue* moves them to the other body
that is selected. The component that they have been taken out of stays in one piece, and its row in the tree stands
for what is left of it; the parts are listed under the body that they have been moved to. If that one is divided, they
stay with whatever is next to them.

*Bodies* colors everything by the body that it belongs to, in the view and in the tree, so that it is obvious what is
glued together and what is not. The context menu changes the opacity of what is selected, hides or isolates it; whole
bodies can also be fixed and removed. *Show all* shows everything that is hidden or almost transparent.

*Export* saves what is selected for 3D printing: every selected body is a 3MF file, and so is everything that is
selected inside of a body; if there are several of them, they are in a ZIP archive. The parts are oriented the way
they are in their file rather than how they lie in the scene; if they come from several files, this applies to the
first one. Their round surfaces are made much more precise than the ones in the simulation, but this needs the
original STEP file, so it does not work after a saved scene is opened, in which case the accuracy is the one that was
chosen when the file was imported. Surfaces that do not enclose any volume and thin layers that do not collide are
left out.

*Cut* cuts either what is selected or everything if nothing is. The plane is moved by its handle, by the slider, or by
entering its position; it stays in the world when the parts move. The handle sticks to the directions of the axes, and to
the flat faces of the parts, unless Alt is held. The axes are those of the body that is cut, the heaviest one if there are
several, or of the world if everything is cut. The buttons in the list apply it to another selection, display the
outline of what is cut away, and turn the cut off.

*Measure* displays the size of the feature that is clicked, such as the diameter of a circle, the length of an edge,
or the area of a flat face. The next click turns this into the distance or the angle between the two features; click
the same one again, or stop the tool, to keep the size. It snaps to corners, edges, their middles, centers of arcs,
axes, flat faces, and the points where the extensions of nearby edges meet, such as corners that have been rounded or
beveled. The edges that appear where a part is cut can be measured too; such a dimension stays at the same place of
the part when the plane is moved. The measurements follow the parts. Click a dimension to highlight what it is about;
Delete removes it, and the same applies to a cut whose handle is displayed.

The panel under the tree shows the material, the density, and the mass of the selected bodies, and any of them can be
changed. The total mass of several bodies is divided in proportion to their masses. Split a body to make its components
of different materials.

The import dialog defines the mass (by material, density, or directly), the division into bodies, and the accuracy: the
deviation of curved surfaces, and the thickness below which solids that lie on or inside of a larger one are
displayed but do not collide and are not counted in the mass. The former is suggested based on the size of the
model, and both of them are larger for complex ones.

Some STEP files list the subassemblies of a machine once more beside the machine itself. These copies would end up in the
middle of it, so they are left out unless the import dialog is told to include them.

STL and 3MF files consist of triangles, so there is nothing to tessellate. Flat, cylindrical, and conical faces are
recognized in them, so that they can be mated and measured as usual; the rest of the surface is only good for
collisions. This works well for what has been exported from a CAD, but not for scans. The round faces remain as rough as
they are in the file, and polygons with up to ten sides are not round. Every separate piece is a solid of its own. Small
holes in the surfaces are closed, and what is still open becomes a thin sheet. STL files have no units, so choose them
in the dialog. Slicers may add their own data to 3MF files: names of the parts are used, modifiers are left out, and so
are negative volumes, which are not subtracted.

*Undo* brings back how everything was before the last change, including the positions of the parts if the change could
affect them.

*Save* writes the whole scene into a `.gerasim` file: the parts with their meshes, positions, and masses, the
mates, the cuts, the measurements, and the view. *Open* restores it without the original files. The format
changes along with the application, and files saved by incompatible versions are rejected.

## How it works

| Where | What |
| --- | --- |
| `crates/core/src/step.rs` | Reads the structure, the colors, and the extents from the STEP text and cuts it into small files. |
| `crates/core/src/stl.rs`, `threemf.rs`, `zip.rs` | Read the files that consist of triangles. |
| `crates/core/src/mesh.rs`, `surfaces.rs` | Divide the triangles into solids and recognize flat and round faces. |
| `crates/core/src/geom.rs` | Collision meshes with the convex edges and vertex cones, bounding volumes, mass properties. |
| `crates/core/src/contact.rs` | Contacts between arbitrary polyhedra. |
| `crates/core/src/solver.rs` | Implicit velocity solver. |
| `crates/core/src/pool.rs` | Loops divided among several threads. |
| `crates/core/src/sim.rs` | Bodies, the hand, islands, sleeping, time stepping. |
| `crates/core/src/sim/mates.rs` | Mates: placement of the bodies, and the constraints. |
| `crates/core/src/sim/path.rs`, `coupling.rs` | The mate that permits any motion given by tables; gears, belts, and racks. |
| `crates/core/src/sim/twist.rs` | Motions and forces of bodies, and how they are compared with each other. |
| `crates/core/src/shapes.rs` | Simple shapes for the tests. |
| `crates/wasm` | JavaScript bindings. |
| `web/src/workers/import.ts` | Import of one file; the tessellation is distributed over a pool of CAD kernels. |
| `web/src/workers/kernel.ts`, `occt.ts`, `web/src/kernel.ts` | One of these kernels: its worker, how it is started, and the tessellation as such. |
| `web/src/workers/physics.ts`, `web/src/physics.ts` | Real-time loop, which publishes the poses through shared memory, and its client. |
| `web/src/workers/helper.ts`, `web/src/loading.ts` | Additional threads of the simulation; loading of WebAssembly, and what to tell the user about errors. |
| `web/src/model.ts`, `protocol.ts` | Imported models with the recognition of faces; messages between the threads. |
| `web/src/viewer.ts`, `materials.ts`, `navigation.ts` | Rendering and the camera. |
| `web/src/render.ts`, `section.ts` | Meshes to be displayed, which consist of many parts; surfaces of the cuts. |
| `web/src/features.ts`, `measure.ts` | Edges and corners recovered from the meshes; distances and angles between them. |
| `web/src/app.ts` | Sources, bodies, selection, and what everything looks like. The rest is built on top of it. |
| `web/src/importing.ts`, `dialog.ts`, `saving.ts`, `files.ts`, `playback.ts` | Files and the state of the simulation. |
| `web/src/exporting.ts`, `threemf.ts`, `zip.ts`, `web/src/workers/export.ts` | Files for 3D printing. |
| `web/src/tree.ts`, `menu.ts`, `actions.ts`, `hints.ts`, `picker.ts`, `densities.ts` | The panel, the context menu, and what they do; the hints; the materials. |
| `web/src/tools.ts`, `mating.ts`, `measuring.ts`, `snapping.ts`, `faces.ts` | The tools that take over the clicks. |
| `web/src/cuts.ts`, `alignment.ts`, `holding.ts`, `marks.ts` | The planes and what they stick to, the hand, and the lines and points on top of the view. |
| `web/src/history.ts`, `world.ts` | Undo and redo; the bodies and the mates at some moment, which can be brought back. |
| `web/src/scene.ts`, `web/src/workers/scene.ts` | The format of the saved scenes. |
| `web/src/ui.ts`, `icons.ts`, `main.ts`, `boot.ts`, `report.ts`, `web/index.html` | Dialogs, the handling of the input, and the check of the browser before everything else. |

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
redundant contacts: a kilogram resting on a 0.1 g shim sinks by a couple of micrometers. The contacts are springs that
remember the force they carried at the previous step (this is known as the augmented Lagrangian method). So they hold
almost as well as rigid ones while being soft enough for the method to converge quickly.

**Mates in place.** The mates that are added where the parts are must not be disturbed by the shapes, which seldom fit
perfectly. So a contact is left out if its force does no work at any motion that the mates between the two bodies permit,
because the mates bear it anyway, whereas the stops keep working. Parts that overlap when the mate is added do not touch
each other near that place either, seen from any of the two: what rubs there keeps rubbing there, whereas most stops are hit
somewhere else. Parts that merely touch each other do not overlap. Gears and racks replace the contacts of their teeth, but
not those next to them. Real parts that graze each other in the drawing get past with their play, which the mates do not have,
so the bodies may get into each other by 0.1 mm, or by 1 % of the size of the smaller one, before they stop each other.

**Threads.** The contacts are searched for by several threads that share the memory of WebAssembly. The result does not
depend on their number. The standard library of Rust has to be built from source for this, see `web/build-wasm.sh`.

**Rendering.** WebGPU is used if the browser has it, otherwise WebGL 2. The simulation
runs on the CPU in either case.

Units are millimeters, grams, and seconds; Z is up.

## Limitations

- Bodies are rigid. Curved surfaces are faceted within the chosen deviation.
- If solids of the same body overlap, their common volume is counted twice in the mass.
- A round pin enters a hole of exactly the same size, but a few micrometers of clearance are needed if there are flat sides
  or if the hole is in a curved surface.
- A flat part that slides from one body onto another one of the same height may catch on its edge. Adjacent solids of
  the same body are not affected.
- A mate that cannot be satisfied is marked and gives up after five seconds.
- An assembly divided into more than a hundred loose bodies that fit each other is simulated in slow motion while it
  falls or while a part is being pulled out of it. The more round surfaces there are, the slower it is.
- Friction is the same for all parts (0.3), and collisions are inelastic. Mates have a little friction too.
- Screws, gears, and limits on the motion cannot be added by hand yet, and there is no static interference report.
- If the parts were more than 0.1 mm deep in each other when a mate was added in place, a stop within 3 mm of that place may not
  work. For instance, a sleeve that is that much too tight for its shaft slides over a collar that is less than 3 mm high and
  made in one piece with the shaft.
- What is mated in place hits its stops up to 0.1 mm too late, and square edges that graze each other are still stops.
- What is next to the teeth of a gear, such as a flange, is no stop if it is not farther from the axis than teeth could be, which
  is 38 % of the radius of the smaller wheel above or below the place where they roll on each other.
- Nothing spins faster than 96 rad/s. So if large reduction gears are pulled at their slow side, the fast one holds them back.
- Thin layers and surfaces are open where they are cut. The surfaces made by a cut cannot be measured or mated, only their
  edges can be measured. The edges that a cut makes on balls, fillets of curved edges, and other surfaces that are neither
  flat nor cylindrical nor conical are only as accurate as the mesh.
- What is hidden or cut away still collides. The edges of hidden parts are displayed faintly while they are moving.
- Translucent parts are not transparent to the mouse; hide or cut them to reach what is inside.
- Thin layers, which do not collide, are not listed; they look the same as the part that they are on. Their edges are
  not displayed, and they cannot be measured.
- Nothing is saved automatically; the page only asks before it is closed.

## Tests

    cargo test --release                                  # core
    cargo run --release --example spike                   # accuracy and speed in tight clearances
    cargo run --release --example stress                  # random scenes, run it after changing the contacts or the mates
    cd web
    npm run shapes                                        # simple shapes made by the CAD kernel, in Node
    npm run meshes                                        # solids and faces in STL and 3MF files, in Node
    npm run models -- a.step b.step                       # import and physics on real models, in Node
    npm run e2e -- [a.step b.step]                        # the built application in Chrome
    npm run inspect                                       # the same for the tree, cuts, and measurements
    npm run masses                                        # the same for the masses and the materials
    npm run glue                                          # the same for gluing and splitting
    npm run guests                                        # the same for moving parts from one body to another
    npm run mates                                         # the same for the mates that are added where the parts are
    npm run imports                                       # the same for STL and 3MF files
    npm run exports                                       # the same for the files for 3D printing
    npm run faults                                        # what the user is told if something is wrong
    npm run split -- a.step solids                        # speed of an assembly divided into loose bodies

## Deployment

Every commit to `master` goes live at <https://gerasim.zubax.com> if the tests pass, see `.github/workflows/ci.yml`.
The build is installed by `deploy/gerasim-deploy` on the server, which checks that it is served properly and returns
to the previous version otherwise. The page shows its commit and the time when it was built above the button *Bug
report*. `deploy/setup.sh` sets up the server. The runners have no GPU, so neither WebGPU
nor the speed is tested there; run `npm run e2e`, `npm run inspect`, and `npm run models` locally after changing
something related.

## Third-party components

OpenCASCADE is used through [occt-wasm](https://github.com/andymai/occt-wasm) under LGPL-2.1 with an
exception; three.js is under MIT. `npm run build` puts the licenses into `web/dist/licenses`.
