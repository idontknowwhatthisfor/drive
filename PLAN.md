# drive: an endless procedural driving game on engine_sim

An original, relaxed open-road driving game in C++. The car's engine, clutch, gearbox and sound are
engine_sim's, unchanged: the engine you hear is the engine that moves the car. The road is generated
forever ahead of you; there are no races, no timers, just driving.

The world, art and name are our own. It is a game in the endless-drive genre, not a copy of any
existing one.

## Decisions

| Question | Decision |
|---|---|
| Project shape | A separate app in `tool/drive/` that `#include`s engine_sim's headers from `../engine_simulator`. No copied code: engine changes come through on the next build. |
| Steering | Manual from the start: keyboard (and later a gamepad), with a lateral tyre model. |
| Vehicles | Cars first. Bikes (lean, wheelies, a rider) are a later phase. |
| Renderer | A new OpenGL 3.3 core renderer in `drive/`. engine_sim's GLSL 120 renderer is not used. |
| Name | `drive`. |
| Units | Metric by default (km/h, m, °C); imperial is a setting. |
| Repository | Its own git repo in `tool/drive/`. |

## What engine_sim already gives us

- `engineSim` (`src/physics.hpp`): cylinders, ECU, starter, turbo; `step(PHYS_DT)` at 40 kHz.
- `drivetrain` inside it: clutch, manual/automatic/DCT/sport boxes, and a **1-D longitudinal** car:
  road speed `v`, `grade`, `brake`, `carMass`, `crr`, `cdA`, `wheelRadius`, `wheelForce`.
- `engineAudio` (`src/sound.hpp`): an `sf::SoundStream` fed from the simulation, the exhaust network,
  the leveller, the speaker voicing, and a `spatialMixer` with `setListener(listenerPose)` for stereo.
- The engine registry (`engines.hpp`, `engines/all.hpp`): `findEngineType`, `setupSim`,
  `loadEngine(type.meshFile)`, variants and tuned builds.

What it lacks, and `drive` adds: a 2-D position and heading, steering and grip, a world to drive in,
and a renderer for that world.

## Architecture

```
drive/
  PLAN.md
  Makefile            ENGINE_SIM ?= ../engine_simulator; -I$(ENGINE_SIM); one translation unit
  drive.cpp           main: options, window, the main loop
  src/
    gl.hpp            GL 3.3 core from the platform headers (no loader), shader/buffer helpers
    renderer.hpp      camera, shaders (lit + fog), instanced draws, sky, shadow map (later)
    noise.hpp         seeded value/simplex noise, fbm
    road.hpp          road spline, chunk streaming, road meshes, closest-point queries
    terrain.hpp       heightfield tiles around the car, flattened along the road
    scenery.hpp       trees, rocks, posts: seeded placement, instanced
    car.hpp           chassis model: position, heading, yaw rate, slip; ties to engineSim
    carmesh.hpp       a simple low-poly body and wheels (procedural, no external assets)
    hud.hpp           speed, rpm, gear, engine name (text with the existing SpaceMono font)
    input.hpp         keyboard (and gamepad later) -> steer, throttle, brake, clutch, shifts
```

### The loop

Like engine_sim: a fixed physics step at 40 kHz drives the engine and the sound. `drive` adds a
chassis step at 1 kHz (every 40 engine steps), and renders at the display rate.

```
frame (vsync):
  read input
  accumulate dt; while due:
      engineSim.step(PHYS_DT)              40 kHz, as engine_sim does; feeds engineAudio
      every 40th step: car.step(1 ms)      lateral dynamics, position, heading, ground contact
  update world streaming (road chunks, terrain tiles) around the car
  set the audio listener from the camera
  render world, car, HUD
```

### How the car ties to the engine

engine_sim's drivetrain stays the source of truth for **speed along the car's heading**: it already
integrates clutch, gears, wheel inertia, rolling and air resistance. `car.hpp` adds what is sideways:

- **Kinematic bicycle model at low speed, dynamic bicycle model above ~5 m/s**: front steer angle, yaw
  rate, sideways slip, linear-then-saturating tyre forces (a simple Pacejka-like curve), with the
  grip from the surface (asphalt, gravel shoulder, grass).
- **Grade**: each chassis step samples the ground under the front and rear axles and sets
  `drive.grade` from the pitch along the heading. Hills load the engine; you hear it.
- **Cornering drag and off-road resistance**: a corner's tyre slip and grass cost speed. This needs one
  small hook in engine_sim (see below), an extra resisting force on the drivetrain.
- **Position**: integrate `drive.v` along the heading, plus the sideways slip velocity.
- **No wheelspin or traction limit in phase 3**: `wheelForce` reaches the road in full. A friction circle
  shared between drive and cornering comes in phase 6.

### How drive builds against engine_simulator

- `-I$(ENGINE_SIM)`; engine_sim headers are included with angle brackets (`<src/physics.hpp>`), so a
  drive header of the same name is never picked up instead.
- **GL:** `src/gl.hpp` includes `<OpenGL/gl3.h>` (macOS) or `<GL/gl.h>` + `<GL/glext.h>` with
  `GL_GLEXT_PROTOTYPES` (Linux) before any engine_sim header. engine_sim's `common.hpp` still pulls in
  the legacy `<SFML/OpenGL.hpp>`; it only adds declarations, so no change was needed there.
- **Meshes:** `loadEngine` gets `ENGINE_SIM`'s absolute path (baked in by the Makefile; `--engine-sim`
  or `$DRIVE_ENGINE_SIM` override it) prefixed to `type.meshFile`.
- **Link:** every `engineType` points at its `--phystest`, so drive includes `test_car.hpp` and
  `test_bike.hpp`, and links `sfml-graphics` for `compareImages` (`sf::Image`) in `model.hpp`.
- `make` runs `make -C $(ENGINE_SIM) all` first, so meshes and `engines/all.hpp` are current.
- **Text:** SFML's graphics module needs a compatibility context, so the window is an `sf::Window`
  and the HUD (phase 5) draws its own text: a glyph atlas from SpaceMono with `sf::Font`, or
  stb_truetype.

### Changes needed in engine_simulator (small, separate commits there)

1. **An extra resisting force on `drivetrain`** (phase 3): `double extraResist = 0.0; // N, set by a
   host` added to the road-load sum. Zero by default, so engine_sim is unchanged; `regress.sh` must
   still pass.

## Phases

Each phase ends with something runnable.

### Phase 0: project and build (done)
- Makefile that builds `drive` against `ENGINE_SIM` (SFML from Homebrew, C++20, `-O2`); `.gitignore`.
- `drive --list`, `--engine-type`, `--variant`, `--mute`, `--start`, `--frames n` (smoke tests).
- Keys: Space starter, W throttle, S brake, C clutch, E/Q shifts, T automatic/manual, Z mode,
  I ignition, M mute, K leveller, O speaker voicing, R reset. Status (rpm, gear, km/h, km, physics
  load) in the window title until the HUD exists.
- `drive --engine-type <id>` opens a GL 3.3 core window (SFML `ContextSettings`: 3.3, `Core`
  attribute, which macOS needs) and plays the engine with W for throttle and Space for the starter.
- **Done when:** the window clears to a sky colour and the chosen engine idles and revs with sound.

### Phase 1: renderer basics (done)
- `src/renderer.hpp` (`worldRenderer`; engine_sim already has a `renderer`): one `atmosphere` (sun,
  hemisphere ambient, sky gradient with sun glow, exp2 fog towards the sky colour) shared by the sky,
  ground and mesh shaders; linear colours, sRGB at the end.
- `src/mesh.hpp`: CPU mesh builder (quads, triangles, boxes) and a VAO/VBO/IBO `gpuMesh`.
- `src/camera.hpp`: chase camera that swings after the heading with a lag and widens its field of
  view with speed; the render origin is the car's position snapped to 1 km cells (floats stay small).
- The ground: one quad under the camera; grass noise and 5 m / 50 m grid lines from world position,
  tiling on 1000 m so it stays continuous when the origin jumps.
- `src/carbox.hpp`: a placeholder body and four spinning wheels, driven straight along -z by
  `drive.distance`.
- Scripted runs: `--throttle`, `--frames` (fixed 1/60 s steps), `--screenshot`; the exit line reports
  speed, distance and frame times.
- Measured: LaFerrari at full throttle reaches 356 km/h in 7th and 5.1 km in 60 s; frames at the
  display's 120 Hz, under 2 ms of work on average (physics included).

### Phase 2: the road (done)
- **The land's height is one function in two languages** (`src/noise.hpp`): three octaves of value
  noise (1600 m / 38 m, 480 m / 9 m, 160 m / 2.2 m) on integer-hashed lattices that repeat every
  192 km, in C++ for the road and physics and in GLSL for the ground. They agree to well under a
  millimetre, so the road sits 5 cm above the land with no gaps. (This brings part of phase 4 forward:
  the ground is no longer flat.)
- **The ground** is a 257 x 257 grid around the camera, about 1.5 m apart near it and 90 m at 4 km,
  moved in 32 m steps and displaced on the GPU; normals from the same function.
- **The road** (`src/road.hpp`) is a curvature profile: straights (60-450 m), arcs (radius 140-1400 m,
  log-uniform), clothoid transitions (50-140 m) between them, S-bends 60 % of the time. Sampled every
  metre (Simpson-integrated heading), its height from the land, so grades come from the hills (at most
  ~10 %) and it banks with the land's cross-slope.
- **It never crosses itself:** the heading stays within 80 degrees of the start's, with each curve's
  transitions and the last curve's wind-down budgeted before it is planned.
- **Streaming:** samples 2.2 km ahead and 400 m behind; meshes in 200 m chunks (two 3.5 m lanes,
  edge lines, 4 m / 8 m centre dashes, 1.5 m gravel shoulders), each relative to its own anchor; drawn
  with a depth offset so the coarser ground never shows through.
- **Queries:** `at(s)` (centre line), `closest(x, z, hint)` (s, lateral offset, surface height), for
  phase 3.
- **The car** rides the centre line at `s = offset + drive.distance`, pitched by the grade and banked
  by the land; `drive.grade` is set from the road over the wheelbase every frame. R keeps the car
  where it is.
- `drive --selftest [--seed n]`: 50 km of road: 1 m spacing, heading and curvature continuity, the
  heading budget, grade under 10 %, `closest()` round trips. Passes for 11 seeds.
- `--trace`: one line per simulated second (speed, rpm, gear, grade, radius). At 35 % throttle the
  inline-4 drops from 5th to 4th on a 5 % climb and loses speed; it gains it back downhill.

### Phase 3: steering and the chassis
- `car.hpp` as described above; input: A/D or ←/→ with speed-dependent rate and return-to-centre,
  W/S throttle and brake, C clutch, E/Q shifts, Z automatic/manual (engine_sim's keys where they
  exist, so they feel the same).
- Ground contact from the road where on it (`closest()`), from the land (`terrain::field`) where off it.
- The engine_simulator change (`extraResist`) for cornering drag and off-road rolling resistance.
- Reset key (R): back on the road at the nearest centre line, heading along it, gear kept.
- **Done when:** the car can be driven around curves at speed, runs wide when pushed, slows on grass.

### Phase 4: terrain and scenery
- The ground grid and the land's height exist (phase 2). Add: more detail in the height (smaller
  octaves), a corridor along the road where the land is eased towards the road's own height (cut and
  fill banks), so the road can take its own smoother vertical line instead of every bump.
- Colour by height and slope (grass, rock, sand near low ground), done in the shader.
- Scenery from seeded placement per tile, kept off the road corridor: low-poly trees and rocks drawn
  with instancing; roadside posts every 50 m.
- **Done when:** a long drive shows varied, continuous landscape with no seams or pop-in near the car.

### Phase 5: car, camera, sound, HUD
- A procedural low-poly car body sized from the engine type (sports car or saloon proportions), and
  wheels that turn with `drive.v`, steer, and sit on suspension springs (visual only).
- Cameras: chase (lagged, leans into corners), bonnet, and a free orbit; C cycles them (or V if C
  stays the clutch).
- Audio: the listener follows the camera; the car's exhaust outlets, intake and engine positions
  come from the car's pose, so stereo works as it does in engine_sim (M cycles mono/stereo/mute).
- HUD: speed (km/h by default, mph as a setting), rpm bar, gear, engine name, and the leveller/speaker toggles (K, O).
- **Done when:** it plays like a game: pick an engine on the command line, start it, drive.

### Phase 6: feel and polish
- A friction circle: drive force and cornering share the tyres' grip; wheelspin and power oversteer
  with the strong engines (LaFerrari, Agera R). Tyre squeal from slip, mixed into the audio.
- Wind noise rising with speed; tyres on asphalt vs gravel.
- Time of day: sun angle, sky colour and fog colour on a slow cycle; headlights at night.
- An in-game engine picker (list from the registry, variants and tuned builds) that rebuilds the
  `engineSim` without restarting.
- Shadows from the sun (one cascaded shadow map).
- Settings saved to a small file (units, camera, volume).

### Later
- Bikes: lean from the steering and speed, a rider, wheelies from engine_sim's wheelie control,
  the bike gearbox's keys.
- Gamepad: analogue throttle, brake and steering (SFML's joystick API).
- Biomes (forest, desert, coast, snow) blended along the road.
- Weather (rain lowers grip and fog distance).

## Performance targets

- 60 fps at 1080p on an 8 GB Apple-silicon Mac, with the engine at 40 kHz on its own.
- The physics must never starve the audio: if a frame overruns, the world update and render drop
  detail, the engine steps do not.
- World generation for a new chunk or tile stays under ~2 ms, or moves to a worker thread.

## Testing

- `drive --selftest`: the road generator (exists, phase 2); later also the terrain corridor.
- `drive --bench <seconds>`: headless, drives a scripted throttle/steer along the road and prints
  frame-time and physics-time stats.
- Screenshot mode like engine_sim's (`--screenshot`, `--frames`) for visual checks of the world.
- engine_simulator's `regress.sh` must pass after its small changes.
