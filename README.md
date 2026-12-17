# VoidRender

VoidRender is a small C11 library that opens a Roblox binary place file (`.rbxl`) and renders it in software into a BGRA buffer. It needs no GPU, uses little memory and builds on Windows, Linux and macOS. It is meant to be called from other languages through a plain C API, for example from C# with P/Invoke.

## Features

- Binary place parser with LZ4 and zstd chunks, interleaved encodings and referents. Reads parts, mesh parts, wedges, corner wedges, trusses, spawn locations, models, folders, Lighting, Sky, Atmosphere and script sources. XML places are rejected with an error.
- Tile based multithreaded rasterizer with a depth buffer, perspective correct shading, exact clipping, backface and frustum culling, SSE2 inner loops with a scalar fallback and a static geometry cache.
- Deferred per pixel lighting in linear space: a sun placed from `ClockTime` and `GeographicLatitude`, Lambert diffuse, Blinn Phong specular and sky reflections per material (plastic, smooth plastic, metal, wood, stone, grass, ice, glass, water, Neon), hemisphere ambient from `Ambient` and `OutdoorAmbient`.
- Cascaded sun shadow maps with PCF soft edges plus a dedicated character shadow map, screen space ambient occlusion at half resolution, vertex contact AO, a procedural sky with a sun disc, distance and atmosphere fog toward the sky color, ACES filmic tone mapping, a vignette, dithering and FXAA. Glass and water blend with fresnel.
- Camera taken from the Workspace part named `CameraPart` (position and look direction, 70 degree FOV). Without one the camera frames the map bounds.
- A Luau subset interpreter that runs the place's scripts as coroutines, advanced by `vr_step`.
- A character: either a loaded OBJ with a PNG texture, or a blocky six part figure. It is placed on a visible walkable surface facing the camera, can be dragged with the pointer, swings while held, then falls, bounces and settles upright when released.

## C API

```c
typedef struct vr_scene vr_scene;

vr_scene* vr_open(const char* path_utf8);
void vr_close(vr_scene* s);
void vr_step(vr_scene* s, double dt_seconds);
int vr_render(vr_scene* s, unsigned int* bgra, int width, int height, int stride_bytes);
int vr_load_avatar_obj(vr_scene* s, const char* obj_path_utf8, const char* texture_png_path_utf8);
int vr_pointer(vr_scene* s, int kind, float x, float y, int width, int height);
int vr_set_quality(vr_scene* s, int level);
int vr_set_time_mode(vr_scene* s, int mode, float speed);
int vr_load_avatar_animation(vr_scene* s, const char* path_utf8);
const char* vr_last_error(void);
```

- `vr_open` returns NULL on failure. The int functions return 1 on success and 0 on failure. Every failure sets `vr_last_error` (per thread).
- `vr_step` advances scripts, tweens and the character with a fixed internal timestep. A single call is capped at 0.25 seconds.
- `vr_render` draws into a 32 bit BGRA buffer. `stride_bytes` must be at least `width * 4`. Sizes are limited to 4096 per side.
- `vr_pointer` kinds: 0 down, 1 move, 2 up. Coordinates are in pixels of a `width` by `height` view. It returns 1 when the pointer is over the character or dragging it, otherwise 0.
- `vr_set_quality` picks 0 (no AO or FXAA, smaller shadow maps), 1 or 2 (default, highest).
- `vr_set_time_mode` picks the day and night clock: `VR_TIME_PLACE` (0) uses the place ClockTime, `VR_TIME_LOCAL` (1, default) follows the local clock, `VR_TIME_CYCLE` (2) runs a cycle at `speed` times real time (60 when 0). Sun, twilight, stars, Milky Way and the moon with its real phase follow the time, and night keeps a readable exposure floor.
- `vr_load_avatar_animation` loads a binary KeyframeSequence (rbxm) and loops it on the loaded avatar. The avatar OBJ groups (Player parts and Handle accessories) are mapped to an R15 or R6 rig by their layout, and keyframes are blended with their easing styles.
- `vr_load_avatar_obj` loads an OBJ (v, vt, vn, f) and an optional non interlaced PNG texture. The model is scaled to character height.

Set the environment variable `VOIDRENDER_LOG=1` to print log lines (script start, disable reasons, `print` output) to stderr.

## Script subset

Supported:

- Locals, globals, numbers, strings, booleans, nil, tables, functions, closures and varargs.
- if, while, repeat, numeric and generic for (pairs, ipairs, next), break, continue, Luau compound assignment, if expressions, and type annotations (parsed and ignored).
- Standard library: print, warn, error, assert, pcall, type, typeof, tostring, tonumber, select, unpack, rawget, rawset, rawequal, rawlen, setmetatable, getmetatable, metatables (`__index`, `__newindex`, `__call`, arithmetic, comparison, `__concat`, `__len`, `__tostring`), math, string (including Lua patterns without `%b` and `%f`), table, os.clock, os.time, tick, time, coroutine, task (wait, spawn, defer, delay, cancel), wait, spawn and delay.
- Roblox API: `game`, `workspace`, `script`, `GetService`, FindFirstChild and the related find functions, WaitForChild, GetChildren, GetDescendants, IsA, Destroy, GetPivot, PivotTo, MoveTo, child access by name, and these properties: Name, Parent, CFrame, Position, Size, Color, BrickColor, Transparency, Anchored, CanCollide, Material, Orientation, Rotation, mesh Scale and Offset, and the Lighting values (ClockTime, TimeOfDay, Ambient, OutdoorAmbient, FogStart, FogEnd, FogColor, Brightness).
- Value types: Vector3, CFrame (new, Angles, fromEulerAnglesXYZ, fromEulerAnglesYXZ, fromOrientation, lookAt, fromAxisAngle, fromMatrix, multiplication, and `*` with a Vector3), Color3 (new, fromRGB, fromHSV, fromHex), BrickColor by number, Random and Enum.
- RunService Heartbeat, Stepped and RenderStepped, signal Connect, Once and Wait, and TweenService:Create with TweenInfo and Play, Pause and Cancel. The easing styles are Linear, Sine, Quad, Cubic, Quart, Quint, Exponential, Circular, Back, Bounce and Elastic, each with In, Out and InOut directions.

Not supported: Instance.new, Clone, require and ModuleScripts, UDim2, Vector2, GUI objects, players and characters, physics, welds, string interpolation, goto, xpcall and getfenv. A script that hits an unsupported feature, raises an error or runs too long without yielding is disabled on its own, and the reason is logged.

## Building

The build needs CMake 3.16 or newer and a C11 compiler (GCC, Clang or MinGW).

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
./build/vrtest place.rbxl out.ppm
```

`build.sh` (Linux and macOS) and `build.ps1` (Windows, MinGW with Ninja) build the library and copy it into `prebuilt/`. Set `BUILD_DIR` to place the build tree elsewhere.

`vrtest` loads a place, steps three seconds, renders 1280x720, writes a PPM image, prints timings, checks that scripts change the image over time, and runs a drag and drop test on the character. Optional third and fourth arguments load an avatar OBJ and PNG.

Prebuilt binaries are in `prebuilt/win-x64/voidrender.dll` and `prebuilt/linux-x64/libvoidrender.so`.

## Credits

- [zstd](https://github.com/facebook/zstd) by Meta Platforms, Inc. and affiliates. The decompressor in `third_party/zstd/zstddeclib.c` is a single file build of zstd 1.5.7, BSD license, see `third_party/zstd/LICENSE`.
- The knowledge of the place file format is based on public community documentation of the Roblox binary model format.
- LZ4 block decoding, PNG and zlib decoding, the OBJ loader, the rasterizer and the script interpreter are original code in this repository.

## License

MIT, see `LICENSE`.
