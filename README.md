# HD — procedural 3D VFX environment

HD is a node-based procedural 3D program in the spirit of Houdini. It's a native C++ desktop app for macOS, Windows and Linux. You build geometry by wiring nodes together in a network. Every change re-cooks live in an OpenGL viewport, and any parameter can be animated with expressions.

![HD with an animated wrangle network](docs/screenshot-ripples.png)

So far it has the **procedural core** (geometry engine, node graph, a VEX-like snippet language, viewport, Houdini-style UI), a **particle system** (POP solver), **smoke and fire** (Pyro solver with volume rendering), **destruction** (Voronoi Fracture and an RBD solver with breakable glue), **liquids** (FLIP solver, fluid meshing and an ocean), **Vellum** (cloth, ropes, hair and pressure soft bodies), **rigging and animation** (skeletons, FK/IK, skinning, blend shapes, BVH motion capture), **compositing** (image nodes for grading, keying, roto, depth compositing and lens effects), **USD export and import**, and a **path-traced renderer** with physically based materials (glass, metal, subsurface, textures), HDRI lighting, depth of field, motion blur, render passes, OpenEXR output and denoising.

[STATUS.md](STATUS.md) lists what's working, what's partial and what's still planned, measured against the full product spec.

## Features

- **Network editor.** Nodes flow top to bottom as in Houdini. Press **Tab** (or right-click) to open a searchable node menu. Drag from an output to an input to connect; drag a wire onto empty space to add a node that's already connected. The **blue flag** sets the display node and the **yellow flag** bypasses a node. Also: box select, duplicate, rename, error badges and per-node cook stats.
- **133 node types**:
  - Generators: Box, Sphere, Grid, Tube, Torus, Circle, Line, **Platonic Solids**, **Curve**, File (OBJ)
  - Modifiers: Transform, Merge, Subdivide (Catmull-Clark), PolyExtrude, **Boolean** (union, intersect, subtract, shatter), Clip, Fuse, Facet, Reverse, Blast, PolyWire, **Sweep**, **Revolve**, **Resample**, **Carve**, **Mirror**, **Divide** (triangulate), **Clean**, **Match Size**, **Ray** (project onto a surface)
  - Deformers: Mountain (fractal noise), Smooth, Peak, Point Jitter, **Bend** (bend, twist, taper)
  - Scene: **Ground Plane** (a checker floor that is always shown in the viewport and renders, whichever node is displayed; Create shelf)
  - Points: Scatter (area weighted), Copy to Points (orients to `N`/`up`, scales by `pscale`/`scale`, transfers `Cd`, optional Pack and Instance), Pack, Unpack
  - Attributes: Attribute Wrangle, Attribute Create, **Attribute Noise**, **Attribute Randomize**, **Attribute Promote**, **Attribute Transfer**, **Attribute Blur**, **Group Create**, **Connectivity**, **Measure**, **Sort**, **Rest Position**, **Point Velocity**, Color, Normal, Material, **Material Builder**, UV Project
  - Shading (inside a Material Builder): Shader Output, Global Variables, Time, Constant Color/Float, Bind Attribute, Math, Function, Mix, Fit Range, Clamp, Smooth Step, Noise, Voronoi, Checker, Color Ramp, Texture, Combine XYZ, Separate, Random, Wave
  - Utility: Null, Switch, Subnetwork, Subnet Input, Output, Time Shift
  - Lights and Cameras: Camera, Point Light, Spot Light, Area Light, Distant Light, Environment Light
  - Simulation: POP Solver, Trail, Pyro Solver, and the forces **Gravity**, **Wind**, **Drag**, **Curl Noise**, **Attract** and **Vortex**, which chain together into the **Forces** input of the POP, Vellum, RBD, FLIP, Whitewater and Pyro solvers
  - Destruction: Voronoi Fracture, RBD Solver, RBD Constraints
  - Fluids: FLIP Solver, Whitewater Solver, Particle Fluid Surface, Ocean
  - Vellum: Vellum Solver
  - Rigging: Skeleton, Joint Pose (FK), IK Chain, Capture, Bone Deform, Blend Shapes, Motion Capture (BVH), Retarget
  - Compositing: Render, Image File, Constant/Ramp, Color Correct, Blur, Glow, Merge Images, Z Composite, Chroma Key, Shape Mask (Roto), Transform Image, Lens Effects, Defocus (Z), Resize, Write Image
  - Volumes: Fog Volume
- **VEX-lite.** A small snippet language for Attribute Wrangle, expression groups and parameter expressions. It supports `@P`, `@N`, `@Cd`, `v@foo`/`f@foo`, `@ptnum`, `@Time`, `@Frame`, `if`/`for`, vector math, `noise`, `curlnoise`, `rand`, `fit`, `hsvtorgb` and more.
- **Particles.** The POP Solver emits from any surface or point set (continuous or a single burst) and simulates frame by frame: gravity, wind, air resistance, curl-noise turbulence, ground and sphere collisions (bounce, stick or die), and color and size over life. A **POP wrangle** snippet runs every substep with `@v`, `@age`, `@life`, `@id` and `@TimeInc`. Simulated frames are cached, so scrubbing back is instant; the blue bar on the timeline shows what's cached. Changing the solver or anything upstream re-simulates. Trail turns velocities into streaks.
- **Smoke and fire.** The Pyro Solver is a grid fluid simulation. Smoke is emitted from any closed mesh (or points), rises with buoyancy, swirls (vorticity confinement plus curl-noise turbulence), fades and cools, and flows around an optional collider mesh. Turn up **Fire Intensity** to make hot gas glow. Frames are cached like particles. Fog Volume fills a mesh with static fog. Volumes are raymarched in the viewport with self-shadowing and are correctly hidden behind solid geometry. Volumes follow Transform (move and scale, not rotate) and Merge; they aren't written by OBJ/PLY export.
- **Destruction.** **Voronoi Fracture** cuts any closed mesh into pieces around the points on its second input, or around random points inside it. Cut faces are closed off (with holes where needed, so a torus works), get `inside = 1` and their own color, and every piece gets a `piece` number. The **RBD Solver** simulates the pieces as rigid bodies. Each connected part is a piece that collides as its convex hull, with mass and spin inertia from its volume. Pieces bounce, slide with friction, pile up and fall asleep when they come to rest. Pieces that touch at the start are glued and move as one until an impact is stronger than **Glue Strength**. Part of the impact passes on to glued neighbors (**Impact Propagation**), so a hit cracks a region rather than a single piece. A `v` point attribute gives a piece its starting velocity (useful for projectiles), `active = 0` pins a piece in place, and the second input takes static colliders. The third input takes **constraints**: pins (ball joints), hinges (with an optional motor) and springs, each breakable above a force. **RBD Constraints** builds them between nearby pieces, along a chain, or to fixed points in the world. Packed prims are simulated as pieces and stay packed. Frames are cached like the other solvers. Try the `destruction` and `wreckingball` examples.
- **Liquids.** The **FLIP Solver** fills a closed source mesh with particles (eight per voxel) and simulates them as an incompressible liquid inside a box container. Each substep transfers particle velocities to a staggered grid, applies gravity and viscosity, removes divergence with a pressure solve (preconditioned conjugate gradient), and blends the change back onto the particles (**FLIP Ratio**: 1 is lively, 0 is calm). A **Particle Separation** pass keeps particles from bunching up, so the liquid keeps its volume. A second input takes a static collider, the top can be open, and the source can keep emitting. Frames are cached. **Particle Fluid Surface** meshes the particles into a closed, smooth surface and carries `v` onto it. **Ocean** displaces a grid (its own, or yours) with hundreds of wind-driven waves. Wave height follows the wind speed, and the node outputs choppy crests, exact normals and a `foam` attribute where the surface folds.
- **Vellum.** The **Vellum Solver** uses XPBD with many small substeps. Polygons become cloth (stretch and bend), open curves become ropes or hair, and closed meshes can be held inflated by **Pressure** to make soft bodies. Pin points with a `pin` attribute or a group pattern such as `@P.y > 1.9`. Pinned points follow the input, so you can animate them. The cloth collides with the ground, a sphere, the collider input (each connected part as its convex hull; it may be animated) and itself (point to point). Frames are cached.
- **Rigging and animation.** Skeletons are geometry: one point per joint with a `parent` attribute and a 2-point line per bone. Posed skeletons also carry each joint's rotation, so twist survives.
  - **Skeleton** builds a joint chain or turns your curves into bones.
  - **Joint Pose** rotates joints (FK), with keyframes, expressions or a `rot` attribute from a wrangle.
  - **IK Chain** bends a chain toward a target with FABRIK, keeping bone lengths, with a pole vector for the bend direction.
  - **Capture** computes skin weights automatically, and **Bone Deform** skins the mesh (linear blend skinning).
  - **Blend Shapes** mixes up to four targets. **Motion Capture** loads BVH files as animated skeletons. **Retarget** puts that motion on another skeleton with the same joints. **Time Shift** evaluates anything at another frame.
- **Compositing.** Images flow through the same network as geometry and show in the Scene View, so a comp can start from a **Render** of any node.
  - **Render** path-traces any node into an image with a transparent background and depth. **Image File** reads PNG, EXR (with Z) or HDR, and `$F4`-style frame numbers in the name read a sequence.
  - Grading and merging: **Color Correct**, **Blur**, **Glow**, and **Merge Images** (over, add, multiply, screen, inside...).
  - Depth and keying: **Z Composite** (nearest pixel wins by depth), **Chroma Key** with despill, and **Shape Mask** (anti-aliased, feathered masks from curves; animate the curves to rotoscope).
  - Finishing: **Transform Image**, **Lens Effects** (distortion, chromatic aberration, vignette, grain), **Defocus** (depth of field from Z) and **Resize**.
  - **Write Image** saves PNG or EXR while it's enabled, and `hdc image` writes frames from the command line.
- **USD.** **File → Export → USD (.usda)** writes the displayed node as a USD stage: a mesh with normals, colours and uvs, UsdPreviewSurface materials (with their texture maps, one GeomSubset per material), curves and points, the scene's cameras and lights (UsdLux, including the HDRI dome), and time-sampled animation over the timeline. Import (or a File node) reads meshes, curves and points from `.usda` files. `hdc usd scene.hdg out.usda --frames 1 48` does it from the command line.
- **Render View.** A progressive CPU path tracer renders the displayed node from the Scene View camera or a camera node.
  - **Materials** (Material node) follow a principled model: base color, roughness, metallic, specular, glow, **transmission** (glass and water: rough or smooth refraction with exact Fresnel and an index of refraction), and **subsurface scattering** (a random walk inside closed meshes, with a per-channel scatter distance, for wax, skin and marble). Reflections use GGX microfacets with visible-normal sampling.
  - **Sequence Player**: plays rendered PNG / EXR / HDR sequences in a tab next to the Render View, like Houdini's MPlay: loop / once / ping-pong at any frame rate, scrub, step, zoom, channels, exposure. Frames load in the background ahead of the playhead.
  - **Movies**: save sequences as H.264 **MP4** or **MOV** (Sequence Player > Save Movie..., or Render Sequence to `out.mp4`), with a built-in encoder: no ffmpeg needed. `hdc movie frame.0001.png out.mp4` does it from the command line.
  - **Shader networks** (Material Builder): build a surface from Shading nodes (noise, Voronoi cells, waves, checkers, ramps, textures, maths, bound attributes) wired into a principled Shader Output, as with Houdini's material builder. The Render View evaluates the network at every shading point, with bump mapping; the viewport shows it baked onto the points.
  - **Texture maps**: base color, roughness, metallic and tangent-space normal maps from PNG, OpenEXR or Radiance HDR files, read through the `uv` attribute. **UV Project** makes planar, box, cylindrical or spherical uvs. Put `<UDIM>` in a file name for UDIM tiles, and `$HIP` at the start of a path for the scene's folder.
  - **Lighting**: point, spot, area, distant, sky and environment lights. An Environment Light can use an **HDRI** (lat-long .hdr or .exr), which is importance sampled and combined with BSDF sampling by multiple importance sampling. Glass casts tinted shadows.
  - **Camera**: thin-lens **depth of field** (f-stop and focus distance, in Render Settings or per camera node) and **motion blur** from the `v` attribute, which RBD, FLIP, POP and Vellum all output.
  - **Output**: **Save Image** and **Render Sequence** write PNG (compressed) or **OpenEXR** (half float, ZIP compressed) with RGBA plus `albedo`, `N` and `Z` passes. **Denoise** (Render Settings) cleans up the finished image with an edge-aware filter guided by those passes.
  - Ground plane, sun and sky, exposure and curve thickness are under **Settings** and are saved with the scene.
- **Keyframes.** Every numeric parameter on every node can be keyframed, including lights, cameras and simulation settings. **Alt+click** a parameter's name to set a key at the current frame; after that, changing the value on another frame sets a key there automatically. Animated fields are blue, and green when a key sits on the current frame. Keys show as marks on the timeline (green for the selected nodes, grey for the rest), **<K** / **K>** jump between them, and **K** keys all animated parameters of the selection. Right-click a parameter to remove a key, choose its curve (smooth, linear or constant) or delete the animation. **Windows → Animation Editor** lists every animated channel with its keys, which you can drag in time. With **Lock** on, moving the view while looking through an animated camera keys the camera.
- **Expressions.** Right-click any parameter and choose **Add Expression** (e.g. `sin($T*2)`, `$F*1.5`). Nodes that depend on time recook during playback; everything else stays cached.
- **Groups.** Group fields take `0-10 15 20-40:2`, an expression such as `@P.y > 0`, and `!` to invert.
- **Viewport.** Smooth-shaded surfaces with wireframe overlay, points (sized by `pscale` for point clouds), normals, point and primitive numbers, a ground grid and an axis gizmo. Perspective plus orthographic Top, Front, Right, Bottom, Back and Left views (keys 1 to 7 over the viewport). Rendering uses 4× MSAA.
- **Shelf.** A row of tool tabs across the top, as in Houdini: **Create**, **Modify**, **Lights and Cameras**, **Particles** and **Pyro FX**. Clicking a tool adds the node, continuing from the selected node when the tool takes an input.
- **Lights and cameras.** Camera, Point, Spot, Area, Distant and Environment lights, plus Sky Light (sun and sky) and Ambient Light on the shelf. They are scene-level nodes, like Houdini objects: every light or camera in the top-level network is part of the scene without being wired in, and bypassing one turns it off. Shelf lights are placed and aimed at whatever is displayed. Lights show as icons in the viewport and light the Render View (not the viewport's own shading); once a scene has any light, the default sun and sky are no longer used. Pick a camera from the Scene View's camera menu to look through it; **Lock** makes view navigation move the camera, and the Render View renders through the active camera at its resolution. **Camera** on the shelf creates one from the current view. Camera roll (Z rotation) is ignored. Geometry, Volume, GI, Caustic and Portal lights and stereo/VR cameras are greyed out.
- **Subnetworks.** Select nodes and press **Shift+C** to collapse them into a single Subnetwork node, wired in their place. Double-click it (or press **I**) to dive in and edit; **U** or the breadcrumb at the top of the Network goes back up. Outside wires arrive through Subnet Input nodes (up to 4) and the Output node is the result. Subnets nest, save with the scene, and can contain simulations.
- **Assets.** Right-click a subnet and choose **Save As Asset** to store it in your asset folder (`~/.hd_assets`). Assets appear in the Tab menu under **Assets** in every scene, and the **Assets** menu has an Asset Manager and an installer for `.hda` files from someone else. Each asset you add is an independent copy: editing it doesn't change the saved asset or other copies, and assets don't expose parameters on the outside yet.
- **Menus.** The menu bar follows Houdini's layout: **File** (recent files, Save and Increment, Revert, Merge, Import, Export), **Edit** (cut, copy, paste, preferences), **Render**, **Assets**, **Windows** (show or hide each pane, reset the layout) and **Help**. Entries for things HD doesn't have yet (Alembic/FBX, render nodes) are greyed out.
- **Display Options.** Press **D** in the viewport. The Grid tab sets the ground reference plane (on/off, XZ/XY/YZ, origin, spacing, size, ruler lines, opacity); other tabs cover markers, shading and background colors. These settings are remembered between sessions.
- **Geometry Spreadsheet.** Shows every point and primitive attribute of the selected node.
- **Timeline.** Play, step, set the frame range and fps.
- **Files and history.** Undo/redo for everything, scenes saved as `.hdg` (readable JSON), OBJ import/export and PLY point export. You can drag `.hdg` and `.obj` files onto the window.
- **`hdc`.** A headless command-line tool, similar to `hbatch`, for cooking scenes and exporting geometry or whole frame sequences.

![A wall fractured and broken by a ball (frames 1, 8, 14, 40)](docs/screenshot-destruction.png)

![FLIP dam break, Vellum cloth over a ball, and the ocean](docs/screenshot-fluids-vellum.png)

![Glass, gold, subsurface wax and a textured, normal-mapped box under an HDRI (examples/materials.hdg)](docs/screenshot-materials.png)

![A die (cube intersected with a sphere, pips subtracted) and a drilled, slotted bracket made with Boolean nodes (examples/boolean.hdg)](docs/screenshot-boolean.png)

![Marble, wood, rusted metal, tiles and lava, each a Material Builder shader network (examples/shaders.hdg)](docs/screenshot-shaders.png)

![IK-driven skinned arm, BVH motion capture, and a composite (rig, mocap and comp examples)](docs/screenshot-rig-comp.png)

![Render View](docs/screenshot-render.png)

![Smoke flowing around a collider](docs/screenshot-smoke.png)

![Particle sparks with trails](docs/screenshot-sparks.png)

![Keyframes: timeline marks and the Animation Editor](docs/screenshot-animation.png)

![Lights, camera view and shelf](docs/screenshot-lights.png)

![Inside a subnet](docs/screenshot-subnet.png)

![Molecule example](docs/screenshot-molecule.png)

## Download

Releases are on the **[Releases page](https://github.com/vfxchris581/VFX-/releases)**:

| Platform | File |
|---|---|
| macOS 11+ (Apple Silicon + Intel) | `HD-macOS.dmg` |
| Windows 10/11 (64-bit) | `HD-Windows-Setup.exe` (installer) or `HD-Windows.zip` (portable) |
| Linux x86_64 (glibc 2.39+, e.g. Ubuntu 24.04) | `HD-Linux.tar.gz` |

`SHA256SUMS.txt` lists checksums. Every push to `main` also builds these files: open **Actions → Build → latest run → Artifacts**. See [CHANGELOG.md](CHANGELOG.md) for what changed in each version.

> **macOS:** drag `HD.app` onto the Applications shortcut in the disk image. The app isn't notarized, so the first time, right-click `HD.app` and choose **Open** (on macOS 15+: **System Settings → Privacy & Security → Open Anyway**). After that, double-clicking a `.hdg` file opens it in HD.
>
> **Windows:** the installer isn't code-signed. If SmartScreen appears, choose **More info → Run anyway**. For scripted installs: `HD-Windows-Setup.exe /S /D=C:\Tools\HD`.
>
> **Linux:** `tar xzf HD-Linux.tar.gz && HD/install.sh` installs to `~/.local` with a menu entry and `.hdg` file type (`HD/install.sh /usr/local` for all users). It prints the uninstall command.

To publish a release: bump `project(HD VERSION ...)` in `CMakeLists.txt`, add a section to `CHANGELOG.md`, then push a matching tag (`git tag v0.7.0 && git push origin v0.7.0`).

## Build from source

You need CMake 3.20+ and a C++17 compiler. GLFW and Dear ImGui are downloaded automatically.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
ctest --test-dir build -C Release          # core engine tests
```

- **macOS:** Xcode command line tools are enough. The app is `build/HD.app`.
- **Windows:** Visual Studio 2022. The app is `build/Release/HD.exe`.
- **Linux:** `sudo apt install xorg-dev libgl1-mesa-dev`, then add `-DGLFW_BUILD_WAYLAND=OFF` if the Wayland development packages aren't installed.

## Controls

| Where | Action | Input |
|---|---|---|
| Network | Add node | **Tab** or right-click (type to search, Enter to add) |
| | Connect | Drag from a node's output (bottom) to an input (top) |
| | Add connected node | Drag a wire into empty space |
| | Re-wire / disconnect | Drag from a connected input |
| | Display / bypass | Click the right (blue) or left (yellow) strip of a node |
| | Pan / zoom | Middle-drag or Alt+drag / mouse wheel |
| | Delete, duplicate, rename | Del, Ctrl+D, F2 or double-click |
| | Frame all nodes | H |
| | Collapse selection into a subnet | Shift+C |
| | Dive into a subnet / go up | I or double-click / U |
| Viewport | Tumble / pan / dolly | Left / middle / right drag; wheel zooms |
| | Frame geometry / home | F / H |
| | Wireframe overlay | W |
| | Display Options (ground plane) | D |
| Global | Previous / next frame | Left / Right arrow |
| | Play / stop | Alt+Up, or the Play button |
| | Undo / redo | Ctrl+Z / Ctrl+Shift+Z |
| | New / open / save | Ctrl+N / Ctrl+O / Ctrl+S |
| | Copy / cut / paste nodes | Ctrl+C / Ctrl+X / Ctrl+V |
| | Set a keyframe | Alt+click a parameter name |
| | Key animated parameters of the selection | K |
| | Previous / next keyframe | Ctrl+Left / Ctrl+Right |

On macOS, use Cmd wherever the table says Ctrl.

## VEX-lite quick reference

```c
// Attribute Wrangle runs once per point (or per primitive)
float d = length(@P);
@P.y += sin(d * 4 - @Time * 3) * 0.15;      // animated ripple
@Cd = hsvtorgb(set(fit(d, 0, 5, 0.55, 0.95), 0.7, 1));
if (@ptnum % 2 == 0) @pscale = rand(@ptnum) * 0.1;   // new float attribute
v@vel = curlnoise(@P * 0.5);                 // new vector attribute
```

- Vector attributes: `P N Cd v up uv rest scale force`. Any other `@name` is a float unless you write `v@name`.
- Read-only values: `@ptnum @numpt @primnum @numprim @Time @Frame @TimeInc`.
- Functions: `sin cos tan asin acos atan atan2 sqrt abs floor ceil frac rint pow exp log min max clamp fit fit01 lerp smooth length normalize distance dot cross set noise curlnoise rand hsvtorgb degrees radians sign mod`.
- Parameter expressions use `$F`, `$T`, `$FPS` and `$PI`, plus all of the functions above.

## Python scripting

HD uses the Python 3 (3.8 or newer) installed on your computer; nothing is bundled and any Python 3.8+ works. It looks for `python3`/`python` on PATH (on macOS also Homebrew and python.org installs); set `HD_PYTHON` to a python executable to pick one. `hdc python --info` shows what was found.

- **Python Shell** (Windows → Python Shell): an interactive prompt on the open scene. Enter runs, Ctrl+Enter adds a line, Ctrl+Up/Down recall commands. Everything a command changes is one undo step.
- **File → Run Python Script...** and `hdc python script.py [scene.hdg] [--save out.hdg]` run a file; `hdc python -c "..."` runs a line.
- **Python SOP** (the `python` node): edits geometry with code. `geo` is its output (a copy of input 1), `inputs` the read-only input geometry, `node` the node itself. Code that calls `hd.frame()` makes the node follow the timeline.

```python
import hd
box = hd.createNode("box")
box.parm("size").set((2, 1, 1))
xf = hd.createNode("xform")
xf.setInput(0, box)
xf.parm("t").setExpression("sin($F * 0.1)", 1)
xf.parm("r").setKeyframe(1, 0, 1)
xf.parm("r").setKeyframe(48, 360, 1)
xf.setDisplayFlag()
geo = xf.geometry()                      # read-only; cooks the node
print(geo.numPoints(), geo.boundingBox())
print(geo.attribNames("prim"), hd.frameRange())
hd.save("scene.hdg")
```

Main calls: `hd.node(name)`, `hd.nodes()`, `hd.createNode(type, name)`, `hd.nodeTypes()`, `hd.setFrame(f)`, `hd.frameRange()`, `hd.displayNode()`, `hd.save/load/clearScene`; `Node`: `parm/parms/setParms/evalParm`, `setInput/inputs/outputs`, `setDisplayFlag`, `cook/errors/warnings`, `geometry`, `setName/destroy`, `createNode/children` (subnets); `Parm`: `eval/set/setExpression/setKeyframe/keyframes`; `Geometry`: `pointPositions/setPointPositions`, `addPoints/addPolygon/addPolyline/prims`, `attribNames/attribValues/setAttribValues/removeAttrib`, `boundingBox`, `deletePoints`, `merge`, `computeNormals`. `help(hd)` in the shell lists everything. Example scripts are in `examples/scripts`.

## Examples

`examples/` contains `terrain`, `ripples` (animated), `city`, `sculpt`, `molecule`, the keyframed `bounce`, the particle scenes `sparks` and `vortex`, the pyro scenes `smoke` and `fire`, `destruction` (a ball breaking a wall), `dambreak` (FLIP), `cloth` (Vellum), `ocean`, and `materials` (glass, gold, wax and a textured box under an HDRI; textures in `examples/assets`), `rig` (a skinned arm following an IK target), `mocap` (a BVH clip) and `comp` (a render graded, glowed and defocused over a background), `forest` (12,000 packed trees), `wreckingball` (RBD constraints) `shaders` (marble, wood, rust, tiles and lava built as shader networks) `boolean` (a die and a machined bracket), `forces` (a dust devil made from Gravity, Vortex, Curl Noise and Drag forces), `modeling` (a revolved vase, a swept and bent pipe and a dodecahedron) and `ocean_strike` (three fireballs hitting the sea at dusk: pyro explosions, spray, shockwave rings and a tracking camera that shakes on each impact). `examples/scripts` has Python scripts. Press Play for the simulations. Open them with **File → Open… → Examples**; the built-in demos are also under **File → Open Example**.

## Command line (`hdc`)

```bash
hdc nodes                                   # list node types
hdc info examples/terrain.hdg               # cook every node and print stats
hdc cook examples/city.hdg city.obj         # export the display node
hdc frames examples/ripples.hdg out_$F.obj 1 48   # export a frame sequence
hdc render examples/smoke.hdg smoke.png --frame 90 --samples 64   # path-trace a frame
hdc render examples/fire.hdg fire.png --frames 1 48          # fire.0001.png ...
hdc render examples/fire.hdg fire.mp4 --frames 1 48          # straight to an H.264 movie (.mp4 or .mov)
hdc movie fire.0001.png fire.mov --quality high --fps 24     # a movie from rendered frames
hdc render scene.hdg shot.png --camera camera1                # through a camera node, using the scene's lights
hdc render examples/materials.hdg shot.exr --denoise          # EXR with albedo, N and Z passes
hdc image examples/comp.hdg comp.$F4.png --frames 1 24        # write a comp sequence
hdc usd examples/rig.hdg rig.usda --frames 1 48               # animated USD export
hdc demo terrain my_scene.hdg               # write a demo scene
hdc bench [--quick]                         # time every major subsystem
hdc python examples/scripts/ring_of_spheres.py --save ring.hdg   # run Python with the hd module
hdc python --info                           # which Python HD uses
hdc --version                               # version, commit and platform
```

## Architecture

```
src/core/     engine (no UI deps): Geometry + attributes, node graph with cook caching
              and time dependence, VEX-lite compiler/interpreter, SOP nodes, particle
              and smoke solvers with per-frame caches, Voronoi fracture + RBD, FLIP + fluid surface + ocean,
              Vellum (XPBD), voxel volumes,
              CPU path tracer (principled BSDF, SSS, HDRI + MIS, DOF, motion blur), denoiser,
              PNG / EXR / HDR image I/O with its own zlib, OBJ/PLY, JSON scene format
src/render/   OpenGL 3.3 core renderer (own loader, MSAA framebuffer, shaders)
src/app/      Dear ImGui UI: network editor, parameters, viewport, spreadsheet, timeline
src/tools/    hdc command-line tool
tests/        core tests + Linux headless render/UI screenshot harnesses (EGL)
packaging/    Windows installer script (NSIS)
```

A node recooks only when its parameters, inputs or bypass state change, or when it depends on time and the frame changes. Everything else is served from cache.

## Roadmap

1. ~~Particles / POP solver~~ — done; force nodes (Phase 14) plug into every solver. Next for particles: collisions against arbitrary meshes, particle-to-particle forces.
2. ~~Smoke and fire~~ — done (dense grids). Next for volumes: sparse grids, volume wrangle, convert volumes to and from meshes.
3. ~~Packed primitives and instancing~~ — done (Phase 9): Pack/Unpack, instanced Copy to Points, two-level BVH in the path tracer, GPU instancing in the viewport. Next: USD point instancers, instance motion blur.
6. ~~Fracturing and rigid bodies~~ and ~~constraints and packed pieces (Phase 10)~~ — done. Next: cone-twist and joint limits, concave collision via convex decomposition, debris particles from breaking pieces.
7. ~~FLIP fluids, ocean and Vellum~~ — done. Whitewater (spray/foam/bubbles) is done too. Next: surface tension, sparse/narrow-band FLIP, Vellum edge-edge collision (point-triangle is done), grains and tetrahedral soft bodies.
8. ~~USD, rigging and animation, compositing~~ — done. Next: USD references/variants and a LOP network, crowds, camera tracking, a dedicated image viewer with channels.
9. ~~Optimization and stability (Phase 7)~~ — done: benchmarks, sanitizer CI, fuzzing, headless app smoke test, FLIP 2.1x and Vellum 1.5x faster. Pyro and the viewport material preview followed. Next: soak tests.
10. ~~Installers and releases (Phase 8)~~ — done: icons, file associations, version info, install-tested packages in CI, tagged GitHub Releases. Next: code signing/notarization (needs the owner's certificates), AppImage, auto-update.
4. ~~Path-traced render view~~ and ~~materials, textures, HDRI, DOF, motion blur, EXR, denoising~~ — done. Next for rendering: node-based shader networks, displacement, Cryptomatte, render layers, GPU rendering.
5. ~~Subnetworks and assets~~ and ~~Python scripting (Phase 11)~~ — done. Next: parameters promoted to the outside of a subnet, linked (locked) assets, Python-defined node types and shelf tools.
