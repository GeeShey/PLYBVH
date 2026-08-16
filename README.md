# Site Raycast

A lightweight C++ command-line tool that loads a triangulated PLY surface, builds a TinyBVH acceleration structure, and returns the closest ray hit as JSON.

## Requirements

- Visual Studio 2022 with **Desktop development with C++**
- CMake 3.24 or newer (the Visual Studio bundled CMake is fine)
- Git, used by CMake to fetch pinned dependencies on the first configure

## Build

Open this folder directly in Visual Studio, select the `vs2022` preset, and build. From a Developer PowerShell:

```powershell
cmake --preset vs2022
cmake --build --preset release
ctest --preset release
```

The executable is written to `out/build/vs2022/Release/site-raycast.exe`.

### Run from Visual Studio

In the green Start-button dropdown, choose **Site Raycast - sample CLI** rather than
`raycast_tests.exe`. The sample prints a hit and waits for Enter, so the terminal stays open.

For the 3D window, choose **Site Raycast - sample viewer**. This launch entry runs
the already-built Debug viewer from `out/build/vs2022-viewer` directly. Rebuild that
preset or its generated solution after changing source code. `raycast_tests.exe` is
silent and exits immediately when its checks pass.

## Use

```powershell
out/build/vs2022/Release/site-raycast.exe `
  --mesh site.ply `
  --origin 0 1.7 0 `
  --direction 0 -0.2 1
```

Example hit response:

```json
{"hit":true,"position":[0,1.2,2.5],"distance":2.54950976,"triangle_id":42,"normal":[0,1,0],"barycentric":[0.2,0.3,0.5]}
```

Exit codes are `0` for a hit, `1` for a miss, and `2` for invalid input or another error. The direction is normalized internally, so `distance` is always in mesh/world units.

For a deterministic model-relative demonstration without supplying coordinates, use
`--demo-ray`. It selects a valid triangle from a fixed seed and constructs a ray toward
that surface. This is intended for debugging, not production camera-ray calculation.

## Optional debug viewer

The default executable has no graphics dependencies. To compile Polyscope visualization:

```powershell
cmake --preset vs2022-viewer
cmake --build --preset viewer-release
```

Then add `--visualize` to a normal query. The minimal viewer shows only the mesh,
ray, origin marker, hit marker, and one compact control panel. The panel edits the
ray origin/direction live and exposes radius/color controls for all three markers.
An XYZ indicator stays in the lower-left corner, and XY, XZ, and YZ buttons reset
the camera to roll-free principal-plane views. The panel also reports mesh vertex
and triangle counts, provides origin/direction sliders, and can switch between a
solid, translucent X-ray, or true edge-only wireframe mesh.
BVH debugging can be switched off, show the box hierarchy with intersected boxes
highlighted, or show only boxes intersected by the current ray. A hierarchy-level
slider limits the displayed depth. Parent levels are included by default, so level
8 displays levels 0 through 8; disable that option to show only the selected
hierarchy cut. In exact-level mode, early leaf boxes remain visible so the cut still
covers the complete mesh.

## Next integration step

Keep the raycaster in reconstruction/world coordinates. Convert a panorama click to a unit camera-space direction, rotate it into world space using the COLMAP image pose, and use the camera center as the ray origin.
