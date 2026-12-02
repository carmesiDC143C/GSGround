# GS Ground for 3ds Max (C++ plugin)

Native 3ds Max 2027 plugin that turns a Gaussian splat capture (`.ply`) into a clean, lightweight
**ground-only** mesh for Forest Pack, tyFlow or Chaos Scatter. Trees, buildings, cars, people and
floaters are removed, holes under them are filled from the surrounding ground.

It replaces the Python tool (`gs_ground_extractor`): same algorithms, but

* it is a real **procedural object** (*Create > Geometry > GS Tools > GS Ground*) with live
  parameters in the Modify panel, undo, and copy/instance like any other object;
* **no Python, numpy or scipy**. Everything is plain C++17 with no third-party libraries;
* it is faster (about 5 s for a 6M-splat capture, 1 s for 800k), and only re-runs the stages
  a parameter change needs;
* the finished mesh is **stored in the .max file**, so scenes open instantly and still work on a
  machine that doesn't have the PLY.

## Build and debug (Windows)

You need:

1. **Visual Studio 2026** (or 2022 17.14+) with the *Desktop development with C++* workload. It
   includes CMake 4.2+, which knows the VS 2026 generator.
2. The **3ds Max 2027 SDK** from Autodesk. Its installer sets `ADSK_3DSMAX_SDK_2027`, which the
   build uses to find it. 3ds Max itself sets `ADSK_3DSMAX_x64_2027`, which F5 uses to start Max.
3. Optional but recommended: Autodesk builds 3ds Max 2027 with **MSVC v14.38**. In the Visual
   Studio Installer, *Individual components*, add *MSVC v143 - VS 2022 C++ x64/x86 build tools
   (v14.38-17.8)* (under *Out of support*) and use the `vs2026-msvc1438` preset. The default
   toolset also works; then keep the *Visual C++ Redistributable (x64)* up to date (see below).

### Day to day, in Visual Studio

1. Clone the repo: `git clone https://github.com/carmesiDC143C/GSGround.git`
2. Run once to generate the solution:
   ```bat
   cmake --preset vs2026
   ```
   then open `build\GSGround.sln`. (Or use *File > Open > Folder* on the repo; VS reads
   `CMakePresets.json` directly.)
3. **Close 3ds Max**, build (Ctrl+Shift+B). Every build copies the plug-in into a per-user
   Autodesk application package, which 3ds Max loads at start-up. No admin rights needed:
   `%APPDATA%\Autodesk\ApplicationPlugins\GSGround.bundle\Contents\GSGround.dlo` (+ `.pdb`).
4. **F5** starts 3ds Max with the debugger attached (GSGround is the start-up project), so
   breakpoints in `plugin/` and `core/` work. Use the *Debug* configuration for stepping;
   it still links the release C runtime, as 3ds Max requires.

Max locks the `.dlo` while it runs, so the post-build copy fails if Max is open.
If you also have a copy of `GSGround.dlo` in Max's `Plugins` folder, delete it: two copies of the
same plug-in clash at start-up.

### Command line

```bat
cmake --preset vs2026
cmake --build --preset release
ctest --preset release
```

The last line runs the core tests (synthetic splat scenes with known ground truth; they should end
with `ALL CHECKS PASSED`). The plugin is `build\plugin\Release\GSGround.dlo`.
On Linux/macOS, `cmake --preset linux-core && cmake --build --preset linux && ctest --preset linux`
builds and tests the core and CLI without 3ds Max.

### Options

| CMake option | Default | |
|---|---|---|
| `MAXSDK` | `%ADSK_3DSMAX_SDK_2027%` | SDK folder, if the variable isn't set: `-DMAXSDK="C:/Program Files/Autodesk/3ds Max 2027 SDK/maxsdk"` |
| `GSG_DEPLOY_PACKAGE` | `ON` | Copy each build into the application package. |
| `GSG_PACKAGE_DIR` | `%APPDATA%/Autodesk/ApplicationPlugins/GSGround.bundle` | Where the package goes. |
| `GSG_MAX_PLUGIN_DIR` | empty | Also copy the `.dlo` here (e.g. Max's `Plugins` folder, needs write access). |
| `GSG_MAX_CXX_STANDARD` | `20` | C++ standard for the plug-in (the core stays C++17). |

If CMake doesn't know the "Visual Studio 18 2026" generator, it's older than 4.2: use the one from
the VS 2026 command prompt (`cmake --version`), not an older CMake on your PATH. If you change the
generator or toolset, delete the `build` folder first.

If 3ds Max refuses to load `GSGround.dlo` with a DLL initialisation error, install the latest
*Microsoft Visual C++ Redistributable (x64)*: a plugin built with a newer compiler needs a C++
runtime at least as new as the compiler.

### Install on another machine

Copy the whole `GSGround.bundle` folder to `%APPDATA%\Autodesk\ApplicationPlugins\` (one user)
or `C:\ProgramData\Autodesk\ApplicationPlugins\` (all users). Or copy `GSGround.dlo` into
`C:\Program Files\Autodesk\3ds Max 2027\Plugins`.

You can remove the Python version's dependencies; the plugin doesn't use them.

### Git workflow

`main` always builds. Make changes on a branch, open a pull request, build and test in Max, then
merge. Build output, VS caches and `.ply` captures are git-ignored.

## Use

1. *Create > Geometry*, pick **GS Tools** in the drop-down, click **GS Ground**, click once in a viewport.
2. In the Modify panel, click **Pick splat object** and click your **Gaussian Splat** object in the scene.
   GS Ground takes everything from it: the PLY file, Up Axis and Units, and its position and
   rotation. If you move the splat later, press *Refresh from splat* (or link GS Ground to it). The scale
   and offset are fitted so the PLY's bounding box lands exactly on the box the splat object
   displays. The mesh builds right away (progress bar at the bottom, Esc cancels).
3. **Refresh from splat** re-reads the splat, e.g. after you change its Up Axis or file.
4. Choose the **Scene type**, then tune the few settings below. If the mesh comes out tilted or vertical, try another **Up axis**.
5. The status line lists how many splats survived each cleaning step (read, opacity, range, voxel, outliers) plus the units and up axis used, which helps when a capture produces no mesh.
5. **Create exclusion splines** makes a SplineShape with the outlines of removed objects that touch
   the ground (trunks, walls, cars; not tree canopies) for the scatter's exclusion list.

### The panel

| Control | What it does |
|---|---|
| Splat / Refresh from splat | The Gaussian Splat object to build from (see above). |
| Up axis | *From splat* (default) uses the splat's own Up Axis. *+Z, -Z, +Y, -Y, +X, -X* override it, for both ground detection and how the mesh is rotated onto the splat. *Auto detect* finds the up direction from the points. |
| Scene type | *General*, *Flat urban*, *Natural terrain*, *Indoor floor*. Sets all the internal settings (cleaning, classification, surface, mesh, exclusion) to suit that kind of scene. Units and up axis are kept. |
| Tolerance (m) | Points closer than this to the ground surface count as ground. Raise for rough or noisy ground. |
| Stiffness | 1 = soft (hills, ridges), 3 = stiff (flat urban, bridges under big buildings). Roofs showing as ground: raise it. Hilltops cut off: lower it. |
| Detail (m) | Heightfield cell size. Smaller keeps more detail, larger is faster and smoother. |
| Fill holes (m) | Holes under cars, trees and buildings are filled from the surrounding ground up to this distance. |
| Smoothing | 0 = raw heights, 1 = strong. Curbs and steps stay sharp. |
| Faces | Approximate number of quads. 0 = one quad per heightfield cell (full resolution). |
| Display | *Ground mesh*, or a classification preview: *Ground / removed* (green / red points) or *Splat colors*. The preview turns on vertex-colour display on the object for you. |
| Auto update / Update | With *Auto update* on, every change rebuilds (only the stages that need it: changing Faces takes well under a second, changing Tolerance re-classifies). Turn it off for very big captures and press *Update* when ready. |

The status text under the buttons shows face count, how many points were kept as ground, and errors.

### What you get

| Output | Use it for |
|---|---|
| GS Ground object | Scatter surface made of **quads only**: an even quad grid, trimmed to the capture with whole quads (a clean staircase edge, no triangles). Smoothing group 1, normals face up. Works directly as a Forest Pack / tyFlow / Chaos Scatter surface; *Convert to Editable Poly* or an Edit Poly modifier gives pure quads. (Like any Max mesh object it is stored as triangle pairs with the diagonal hidden, which is why it shows and converts as quads.) Set `$.quads = false` for the older adaptive triangle mesh. |
| Map channel 1 | Planar UVW (normalised to the mesh bounds). |
| Map channel 0 (vertex colour) | Mean splat colour of the ground under each vertex. |
| Map channel 3 | **Slope mask**: white = flat, black = steep. Use as a scatter density map (Vertex Color map, channel 3). |
| Map channel 4 | **Confidence**: white = densely captured ground, black = hole filled from neighbours. |
| `<name>_Exclusion` | Closed exclusion outlines (from the button). |

### Advanced settings (MAXScript)

Every setting of the Python tool still exists; only the panel was cut down. Select the object and
use the Listener, e.g.:

```maxscript
showProperties $            -- lists everything
$.min_opacity = 0.2         -- drop more floaters
$.voxel_size = 0.08         -- faster on 10M+ splat captures
$.method = 1                -- 0 = cloth (CSF), 1 = morphological (PMF)
$.max_slope_deg = 30
$.color_weight = 0.3        -- use splat colour as a hint (grass / earth / asphalt)
$.exclusion_max_height = 3
-- without a splat object (PLY from disk only):
$.ply_path = @"C:\00\gs\LittleHouse.ply"
$.up_axis = 3               -- 0 +Z, 1 -Z, 2 +Y, 3 -Y, 4 +X, 5 -X, 6 auto
$.ply_units_to_meters = 1
$.axis_fix = 1              -- output rotation: 0 none, 1 +Y up -> Z up, 2 -Y up -> Z up
$.quads = false             -- adaptive triangle mesh instead of quads
$.node_units_per_ply_unit = 1
```

Picking a Scene type overwrites these with that scene's values, so pick the scene type first.
The full list, with defaults and ranges, is `GSG_PARAM_LIST` in `core/include/gsg/params.h`; the
meaning of each is in the Python tool's README (same names).

## Command-line tool

`build\Release\gsg_cli.exe` runs the same core outside Max and writes an OBJ (with vertex colours,
UVs and the exclusion outlines), useful for trying settings on a capture or reporting a problem:

```bat
gsg_cli capture.ply ground.obj --scene "Flat urban" --up -Y --units 0.01
gsg_cli capture.ply ground.obj --params my_settings.json
```

## Project layout

| Path | What |
|---|---|
| `core/` | The algorithms, no 3ds Max dependency: PLY reader, cleaning (voxel, k-d tree outlier filter), up-axis detection (PCA + RANSAC), CSF and PMF ground classification, colour hint, heightfield with concave boundary, multigrid hole fill and bilateral smoothing, grid / adaptive Delaunay meshing, exclusion outline tracing. |
| `plugin/gsground.cpp` | The 3ds Max object: parameter block, panel, mesh and map channels, splines, save/load. |
| `package/` | Application package manifest template (`PackageContents.xml`). |
| `CMakePresets.json` | Configure/build/test presets for VS 2026 and Linux. |
| `plugin/generated/` | Parameter block, resource IDs and panel layout, generated by `tools/gen_plugin_params.py` from the core parameter list (re-run it only if you add parameters). |
| `tests/` | Synthetic capture generator and the end-to-end checks (`ctest`). |
| `tools/gsg_cli.cpp` | Command-line tool. |
| `presets/` | The scene types as JSON (also compiled into the plugin). |

## If the plugin doesn't compile

The core was built and tested on Linux with GCC; the plugin could not be compiled here because the
3ds Max SDK is Windows-only. It uses only long-standing SDK calls (SimpleObject2, ParamBlock2 with
`P_AUTO_UI`, Mesh map channels, SplineShape), written for the 2022+ signatures
(`GetClassName(MSTR&, bool) const`, `GetObjectName(bool) const`, `NonLocalizedClassName()`).
If the 2027 SDK changed something, the compiler error will point at `plugin/gsground.cpp`; send the
first few errors and they are usually a one-line fix. The plug-in builds as C++20 (the 2027 SDK's standard); `-DGSG_MAX_CXX_STANDARD=17` switches back.
