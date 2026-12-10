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
| Vehicles | Cars first; bikes (lean, wheelies, a rider) since phase 8. |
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
    renderer.hpp      shaders (lit + fog), sky, ground grid, corridor map, instanced scenery, shadow map (later)
    camera.hpp        chase, bonnet and orbit cameras
    sky.hpp           the time of day: the sun's path, the sky's and light's colours, night
    tyresound.hpp     wind, the tyres on asphalt, gravel and grass, and squeal
    settings.hpp      the settings file
    noise.hpp         the land's height: integer-hashed value noise, in C++ and GLSL
    road.hpp          curvature profile, smoothed height, corridor, chunk streaming, road meshes and
                      posts, closest-point queries
    scenery.hpp       tree and rock meshes; seeded placement per tile (drawn instanced)
    handling.hpp      eng_game's handling: two axles, path and body heading, steering, ESC (phase 7)
    dynamics.hpp      ties the handling to engineSim: its hooks, traction control, what drive.cpp reads
    carmesh.hpp       body styles picked by engine, lofted low-poly bodies, wheels (no external assets)
    hud.hpp           text (a glyph atlas from engine_sim's Space Mono) and panels over the frame
```

### The loop

Like engine_sim: a fixed physics step at 40 kHz drives the engine and the sound. `drive` adds a
chassis step at 1 kHz (every 40 engine steps), and renders at the display rate.

```
frame (vsync):
  read input
  accumulate dt; while due:
      engineSim.step(PHYS_DT)              40 kHz, as engine_sim does; feeds engineAudio
      every 40th step: body.step(1 ms)     lateral dynamics, position, heading, ground contact
  update world streaming (road chunks, terrain tiles) around the car
  set the audio listener from the camera
  render world, car, HUD
```

### How the car ties to the engine

engine_sim's drivetrain stays the source of truth for **the car's speed**: it integrates clutch,
gears, the driven wheels' own speed (they can spin), rolling and air resistance. Since phase 7 that
speed runs along the car's **path**, and `src/handling.hpp` (eng_game's handling) adds the rest:

- **Two axles**: the body's heading and yaw rate, the path's direction, each axle's slip angle and its
  sideways force up to mu times its load, less what it passes along the road (drive, brakes).
- **Grip** from the surface (asphalt, gravel shoulder, grass) times the body's tyres, plus downforce.
- **Grade**: each chassis step samples the ground under the front and rear axles and sets
  `drive.grade` from the pitch along the heading. Hills load the engine; you hear it.
- **Cornering drag, off-road resistance and the stability control's braked wheel**: forces in engine_sim's `drive.extraResist` (see below).
- **Wheelspin**: the driven axles' grip is engine_sim's `tractionPeak` (change 2 below).
- **Position**: integrate `drive.v` along the path.

The text of phases 3 and 6 below describes drive's first chassis (`src/car.hpp`), which phase 7
replaced; it is kept as the record of how drive got here.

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

### Changes in engine_simulator (small, separate commits there)

1. **An extra resisting force on `drivetrain`** (phase 3, made): `double extraResist = 0.0;`, N
   against the motion, added to the road-load sum with the rolling resistance's sign. Zero in
   engine_sim, so it is unchanged (`regress.sh`).
2. **Tyre slip on `drivetrain`** (phase 6, made): `bool tyreSlip = false;` and, when a host turns it
   on, the driven wheels get their own speed (`vWheel`) joined to the car by a magic-formula curve in
   the slip ratio peaking at `tractionPeak` with `tractionStiffness` (both set by the host each step;
   `tyreForce` and `slipRatio()` out). Off, every path computes exactly what it did (`integrate()`
   branches to a separate `integrateSlipping()`; the clutch's driven inertia and `outputOmega()` pick
   the old values).
3. **A host fuel trim on `engineSim`** (phase 6, made): `double hostTrim = 1.0;`, multiplied into
   each combustion's heat beside the wheelie control's `tcTrim`; drive's traction control sets it. 1
   in engine_sim, and a product with exactly 1.0 changes nothing.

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
- `src/carbox.hpp` (replaced by `src/carmesh.hpp` in phase 5): a placeholder body and four spinning wheels, driven straight along -z by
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

### Phase 3: steering and the chassis (done)
- `src/car.hpp` (`chassis`): engine_sim keeps the speed along the heading (`drive.v`); the chassis adds
  the steering, sideslip, yaw rate and position, stepped at 1 kHz inside the 40 kHz engine loop.
- Bicycle model: kinematic below 3 m/s and in reverse, dynamic above 6 m/s, blended between.
  Tyres: a magic-formula curve per axle (cornering stiffness 16 N/rad per N of load, peaking at
  about 11 degrees of slip and falling off past it), grip by surface: asphalt 1.0, gravel shoulder
  0.70, grass 0.55.
- Steering: A/D or the arrows, eased in at 2.5/s and back at 4/s (quicker since, see phase 6); the lock shrinks with speed
  (0.6 rad / (1 + u^2 / 60)), so full lock is about the grip limit at any speed.
- Cornering costs speed: the steered front tyres' drag and the sideslip term (m v r), plus extra
  rolling resistance on gravel (0.02) and grass (0.07), go to engine_sim as `drive.extraResist`.
- Ground contact from the road (its own surface across the lanes and shoulders) and the land beyond:
  height, pitch and bank from the wheels' positions, `drive.grade` along the heading. The body leans
  (nose up accelerating, rolled out in corners) and the front wheels steer.
- Keys: R puts the car back in the right-hand lane at the nearest point, heading along the road, speed
  kept; Backspace restarts the engine; P toggles the autosteer.
- Autosteer (P, `--autosteer`): pure pursuit of a point in the right-hand lane 10-60 m ahead, and a
  curve speed limit (it lifts and brakes for curves within braking distance, at 0.55 g). For scripted
  runs, and a rest at the wheel.
- Scripted runs: `--steer x` holds the input; `--trace-period s`.
- Checked: autosteer drives the RS 3 for 3 minutes (8.3 km, up to 220 km/h) without leaving the
  asphalt (at most 2.98 m from the centre, sideslip under 3 degrees). Without the speed limit it ran
  into a 180 m curve at 141 km/h, held about 0.96 g, slid out onto the grass and spun, as it should.
  Full lock at walking pace: 8-10 m circles at 7-8 m/s^2 on asphalt, about 5 on grass.
- engine_simulator: `drivetrain::extraResist` (N against the motion, 0 there); `regress.sh` checked.

### Phase 4: terrain and scenery (done)
- **Finer land:** two more octaves (48 m / 0.65 m, 16 m / 0.12 m). The GPU fades them out with
  distance (from 250-500 m and 60-120 m), where the ground grid is too coarse for them; nearer, GPU
  and C++ heights still agree exactly.
- **The road's own height:** the land along the centre line, averaged over 200 m either way (triangle
  weights), computed as the road streams (positions are generated 200 m ahead of the heights). It
  rides over the small bumps: grades at most 9 % over 11 seeds (was 10 %), cut and fill up to ~2 m.
- **The corridor:** the ground is the road's level out to 10 m from the centre line (a flat verge past
  the shoulder), then a bank back to the land, 1 in 2.5 at most, 6-48 m wide. The same function in
  C++ (`road::groundHeight`, `road::corridor`) and GLSL; the car, the camera and the road mesh use it.
- **The corridor map:** the GPU cannot search the road, so the road's level and the distance from it
  are drawn from above into a 1536 x 1536 RG32F texture (4 m texels, 6 km across) around the camera,
  the nearer road winning where strips overlap. Redrawn only when the road's meshed stretch changes
  (every 200 m) or the map's 256 m-snapped centre moves. The ground and the scenery read it.
- **Colour** in the ground shader: grass, lusher and then sandy in the low ground, drier and then rocky
  on the high ground (with a slow noise breaking the bands up), bare earth and rock on steep banks, and
  a mown verge along the road.
- **Scenery** (`src/scenery.hpp`): conifers (on the higher ground), broadleaf trees (on the lower),
  rocks. One candidate per 12 m cell (rocks 24 m), kept by a slow "woods" noise (2.5 % in the open, 80 %
  in woods), placed, sized, turned and tinted from a hash of the cell, so it is the same every time.
  Placed on the CPU per 144 m tile and cached (a 128 m camera step costs under 1 ms; the first fill is
  ~11 ms at load); drawn instanced, the vertex shader standing each on the ground and dropping those
  within 14 m of the road. Trees out to 1.3 km (shrinking away over the last 18 %), simpler meshes
  past 250 m; rocks out to 700 m.
  (Placement first ran wholly in the vertex shader, one candidate per instance: 47,000 per tree kind
  missed 120 Hz; the CPU now sends only the trees that exist.)
- **Posts** every 50 m either side, 0.8 m out from the shoulder, white with a dark band and an amber
  reflector, built into the road chunks.
- Checked: `--selftest` adds corridor checks (the verge at the road's level, the land beyond the
  corridor, no steps across it) and passes for 11 seeds. Autosteer drives the RS 3 for 3 minutes
  (9.5 km, up to 272 km/h) without leaving the asphalt. Frames: 1.7-2.4 ms average including the
  engine (scripted runs, unsynced), and 120 Hz on screen.
- Not done: the road is dropped 400 m behind the car and the corridor with it, so the land there
  goes back to its own height; nothing shows it from the chase camera, but a free camera (phase 5)
  needs BEHIND raised. Far away (past ~1 km) the coarse ground grid can still cover the road in places
  where it cuts through a rise; fog hides most of it.

### Phase 5: car, camera, sound, HUD (done)
- **Bodies** (`src/carmesh.hpp`): a style per engine: hatchback (the inline-4), saloon (RS 3), coupe
  (Mustang V6, RB26, LFA), mid-engined supercar (LaFerrari, Agera R), open-wheeler (CA2006); any other
  engine by its drag area. Each is lofted through 7-8 cross-sections (sills, belt line, roof or
  deck), flat-shaded, glass where a section has a cabin and on steep screens, with lamps, bumpers,
  a grille and mirrors; the open-wheeler has wings, a helmet and a roll hoop. Generic proportions,
  not models of the real cars. Wheel size from engine_sim's `wheelRadius`; the chassis takes its
  track and wheelbase from the body.
- **Wheels and suspension (visual):** each wheel stands on the ground under it (four
  `groundAt` queries); the body follows their plane on springs (1.5 Hz, damping 0.45, travel
  limited to 8 cm and 2 degrees), leaning nose up accelerating and outwards in corners. The tyres
  stand a little proud of the body, which has no wheel arches.
- **Cameras** (`src/camera.hpp`, V cycles; C stays the clutch): chase as before; bonnet (fixed to the
  body at the windscreen's foot, pitching and rolling with it); orbit (drag with the mouse to turn,
  wheel to zoom 3-15 m; it turns with the car). `--camera chase|bonnet|orbit`. The road is now kept
  1200 m behind the car (was 400) for the orbit camera's view back.
- **Stereo:** engine_sim's `spatialMixer` with the sources placed in car space: the tailpipes at the
  back (pointing backwards), the intake above the engine, the block, the turbo beside it; the engine
  over the front axle, behind the cabin in the mid-engined cars. The listener is the camera, in car
  space. Calibrated at the chase view at rest, so there stereo is the mono mix, placed. M cycles
  stereo, muted, mono (starts in stereo; `--sound mono`). Checked by level: chase matches mono; from
  either side the ear towards the tailpipe is louder; from the front it is quieter (the pipes point
  away); the bonnet camera hears it a little quieter than the chase view. No change in
  engine_simulator: `engineSound::space` is public.
- **HUD** (`src/hud.hpp`): the glyphs come from sf::Font at three sizes, copied out of its pages
  into one texture of drive's own, drawn as quads with a small shader (sfml-graphics cannot draw into
  the 3.3 core window). Speed and distance (U: km/h and km, or mph and miles; `--units imperial`),
  a segmented rev counter with the red zone from the rev limit, rpm, gear, the gearbox's mode, the
  clutch and ignition, the engine's label, body style, camera, sound, leveller and voicing, fps, the
  autosteer, and "hold Space" while the engine is stopped. H hides it; `--no-hud`.
- Checked: screenshots of six cars in all three cameras; `--selftest` passes; autosteer 3 minutes:
  the RS 3 never leaves the asphalt (272 km/h); the LaFerrari and the CA2006 reach 310-320 km/h and
  touch the gravel shoulder in about 6 % of samples (the 60 m pursuit look-ahead is short at
  88 m/s; a longer one cut the corners and left the road, so that is left for the autosteer later).
  120 Hz on screen.

### Phase 6: feel and polish (done)
- **Wheelspin** (engine_simulator change 2): the driven wheels have their own speed; engine_sim pushes
  the car through a slip-ratio curve (peaking near 10 % slip, about 70 % of the peak spinning freely)
  whose peak and stiffness the chassis sets each millisecond. The wheels drawn on a driven axle spin
  at its speed. Drive layouts: the inline-4 front, the RS 3 all (50/50) and the RB26 all (35/65),
  the rest rear.
- **Grip shared** (`src/car.hpp`): load moves between the axles with the acceleration; the driven
  axles by combined slip (the tyre's one force grows with its total slip, slip ratio and slip angle
  each against its own peak, and points along it), so a spinning wheel loses its cornering grip:
  power oversteer at the back, understeer at the front. Without traction control the LaFerrari on
  half lock at full throttle drifts (sideslip to 32 degrees, the rears at 85 % slip).
- **Brakes as with ABS that minds the cornering**: 70 % at the front, each axle braked with at most
  80 % of the grip its cornering leaves; the car slows by what the tyres pass (engine_sim's
  `brakeDecel` is set to it each step). Braking hard mid-corner therefore stops less hard instead of
  spinning the car.
- **Handling made stable**: cornering stiffness from the static axle loads (a tyre's barely grows
  with load, its grip does; scaling both made a car that oversteers when braking), the rear 25 %
  stiffer for a road car's stable understeer, and the steering's lock at speed includes what the
  understeer asks for. Per body: weight on the front (hatch 61 %, saloon 58 %, coupe 53 %, mid-engined
  42 %), grip (0.95 to 1.15, the open-wheeler's slicks 1.45) and downforce (the open-wheeler about
  twice its weight at 250 km/h, the supercars a little).
- **Relaxed tyres, one model at every speed** (replacing phase 3's kinematic model at walking pace and
  its blend into the dynamic one, which wiped out any slide that dropped under ~22 km/h along the
  nose within a tenth of a second): each axle's slip angle is state the tyre carries, catching up
  with what its motion asks for over 0.5 m of rolling, solved exactly each step, so nothing divides
  by a vanishing speed. Below 3 m/s a damper on each contact's sideways motion (critical for the
  tyre's spring and the axle's mass, within the grip) settles a crawling or parked car. Checked:
  parked 10 s without moving; full lock at a crawl turns tight with the geometric sideslip (~20
  degrees); reversing straight stays straight, at full lock it holds its arc at walking pace and
  spins past ~25 km/h (steered wheels trailing, as in a real car); the Agera R's launch slide (the
  case in the recording) now builds to fully sideways and unwinds over ~1.5 s instead of snapping
  straight; the eight-car autosteer check is unchanged. `--reverse` selects R in a scripted run.
- **A rotating slide keeps its momentum**: the speed along the heading (engine_sim's `drive.v`) now
  takes the sideways dynamics' share directly each chassis step, with either sign: the steered front
  tyres' push along the car, and v r (spun 90 degrees while sliding sideways, the car is moving nose
  or tail first). Before, that term was only a drag scaled by the speed along the nose, so it vanished
  for a car sliding sideways at none: the slide stayed sideways in the car's frame while it rotated,
  and a stopped car (as in the second recording) went on spinning on the spot. A tyre that is not
  rolling lets go of a slide's deflection within about 2 s (relaxation floor 0.25 m/s), so a stopped
  car does not creep round. The HUD's speed is now over the ground (along and across). `--lift s`
  lets go of a scripted throttle; the trace adds the yaw rate and the sideways speed.
- **Steering quick enough to catch a slide**: the input moves towards a key at 5/s (was 2.5), from
  one side to the other at 10/s (full left to full right in 0.2 s), back to centre at 7/s (was 4).
  And countersteering (towards the way the front of the car is sliding) the lock may go past the
  speed's limit by as much as the front's slide angle, up to the full 0.6 rad, so the front wheels
  can be pointed where the car is going. Checked: the LaFerrari's power-on slide, countersteered
  as it starts, stops rotating within 0.4 s and stays on the asphalt (the wheels reach 34 degrees
  in 0.3 s; the speed's limit alone would have allowed about 7); the eight-car autosteer check is
  all on the asphalt (the Agera R no longer brushes the gravel). `--steer-after s x` changes a
  scripted steering hold.
- **Traction control** (X; on by default; `--no-tc`): a fuel trim (engine_simulator change 3), so
  the gearbox still reads your pedal. It holds the slip near 8 %, less while cornering and less again
  once the car slides (stability control's job), proportional and integral, the slip seen over at
  least 3 m/s. HUD: "TC" while it acts, "TC OFF" when off.
- **Sound** (`src/tyresound.hpp`), mixed into the engine's stream: wind (with the speed squared), a
  low roar on asphalt, a crunch of grit on gravel, a swish and thump on grass, and squeal (two
  narrow, slowly wobbling resonances) past ~5 degrees of slip angle or ~8 % slip ratio on asphalt.
  Levels against an engine's ~0.04 rms: wind and roar 0.005 at 130 km/h and 0.014 at 250, gravel
  0.015 at 80, a hard slide 0.025, a burnout 0.03. Volume: - and =.
- **Time of day** (`src/sky.hpp`): the sun rises in the east at 6:00, is 55 degrees up in the south
  at noon, sets at 18:00; sun, sky, ambient and fog colours follow its height through a golden low
  sun, dusk and night (faint blue sky light, stars). A day takes 24 minutes (`--day-minutes`, 0
  stops the clock); `--time hh:mm`; N an hour on (Shift+N back). The HUD shows the time.
- **Lamps**: below about 2 degrees of sun the headlamps come on: two cones lighting everything they
  reach, and the lamps' own colours glow (the tail lamps red). Lamp colours are marked by being past
  1 in every channel.
- **Shadows** (G; `--no-shadows`): one 2048 x 2048 map of the sun's view of a 150 m box ahead of the
  camera, moved in whole texels; the near trees and rocks and the posts cast; everything lit reads it
  with a 4-tap filtered comparison, fading out at the box's edges. Off at night. The car's own shadow
  is a simple flat shape (`drawGroundShape`): the car taken as a box, the outline round its footprint
  and that footprint thrown away from the sun by the roof's height (longer the lower the sun, at
  most 2.5 car lengths), so it always joins the car; each corner on the ground or road under it.
  55 % dark in sunshine; at night just the footprint, 25 %. (First it was the footprint moved by
  half the body's throw, which left a low sun's shadow a car length away from the car.)
- **Engine picker** (Tab): every car engine and its versions; up/down and Enter. The new engine,
  its car and its sound are built where the car stands; the car stops and the engine cranks itself.
  `--then id[:variant]` does it halfway through a scripted run, `--menu` shows the picker.
- **Settings** (`src/settings.hpp`): `~/.config/drive/settings.txt` (or `$XDG_CONFIG_HOME`): engine,
  version, units, camera, sound, HUD, traction control, shadows, volume, time, day length. Read at
  start (the command line wins), written on quitting and on changing engine; scripted runs and
  `--no-settings` leave it alone.
- Checked: autosteer drives 3 minutes with eight cars (RS 3, LaFerrari, inline-4, CA2006, Agera R,
  Mustang V6, LFA, RB26): all on the asphalt throughout, sideslip under 4 degrees, except the Agera R
  touching the gravel shoulder briefly at 322 km/h. The LaFerrari, 0-100 km/h from a standing start:
  about 5 s with traction control (it spins for the first half second, then holds ~8-10 %), 5.3 s
  without. 120 Hz on screen with shadows. engine_simulator: `regress.sh` with both changes: 424 items
  identical (parameters, self-tests, physics tests, every rendered sound's hash); two screenshots
  differ by 4 and 1 pixels (at most 13 levels), the GPU noise seen in every run.
- To improve: launches (0-100 slower than the real cars: the clutch's launch logic and the first
  burst of wheelspin); the autosteer drives with margin (0.45 g corners, 3.5 m/s^2 planned braking).

### Phase 7: eng_game's handling (done)
- drive's chassis (`src/car.hpp`, phases 3 and 6) replaced by the handling from `../eng_game`, copied
  and fitted to drive: see PHYSICS_PLAN.md for the steps and every departure from eng_game. It uses
  engine_sim's hooks as drive did (wheelspin, the fuel trim for traction control, `extraResist`,
  `brakeDecel`, `grade`) and keeps drive's grip (surface times the body's tyres).
- New: assisted steering (full keys ask for the grip that is left; L switches to manual, full lock
  at any speed), stability control (Y). Settings `steering` and `stability-control`; HUD lights ESC
  and MANUAL STEERING. (eng_game's handbrake came too, then went: engine_sim's brake acts on the
  car, not the wheels, so a rear-driven car's rears spun under it.)
- `tests/physics_checks.sh`: 16 scripted runs; summaries in `tests/baseline/` (eng.txt now, old.txt
  the first chassis).
- Checked: eight cars on autosteer for 3 minutes, all on the asphalt (within 3.3 m of the centre,
  sideslip under 4 degrees); parked still; the LaFerrari 0-100 km/h in 5.6 s from key-on (5.4 before).
- The engine's push is turned towards the tail in reverse as towards the nose going forwards
  (eng_game did forwards only), so a car spun round while reversing does not go on being driven
  nose first by the reverse gear.

### Phase 8: bikes (done)
- Every bike engine is in the picker. The riding is eng_game's (`bikeTurn`, `wheelies` in
  `src/handling.hpp`): the keys turn the bike at a rate up to 1.1 g (half with the front up), the nose
  follows the path, the lean is drawn only; the front lifts about the rear patch at the acceleration
  engine_sim's wheelie control holds the bike to (~1.05 g), so with the control on (B, the default;
  `--no-wheelie-control`, setting `wheelie-control`) it stays down, and it watches the pitch too.
  Off, a strong bike wheelies in the low gears and, held flat out past ~95 degrees, loops over: in
  drive that costs most of the speed ("LOOPED IT!") and you ride on, as in eng_game's Free Ride.
- engine_sim's hooks as for the cars: the rear wheel spins for real (its grip mu times all the weight,
  which it carries at the wheelie), drive's traction control (X) on bikes too (eng_game's bikes had
  none, but could not spin: without it a bike spins up from rest and its tyre never pushes enough to
  lift the front). Tyres: eng_game's grip, sport 1.5, the cruiser and the underbone 1.25.
- In manual (T) the rider works the lever at low speed (eng_game's auto clutch): in when stopped or
  rolling off, out once the revs are up, down to 1st when stopped; on the move T keeps the gear that
  suits the speed. C still works it yourself.
- Bodies (`src/carmesh.hpp`): a sport bike (fairing, screen, the rider tucked), the cruiser (the Road
  Glide: batwing fairing, bags, upright), the underbone (the MX King: leg shield, step-through),
  boxes and beams, generic proportions. Drawn leaned and pivoted about the rear tyre in a wheelie;
  the bonnet camera is the rider's eyes. HUD: WHEELIE CONTROL OFF, WHEELIE n deg.
- Checked: the S 1000 RR 0-100 km/h ~2.9 s after pulling away with the control on; off, wheelies
  and loops at full throttle; autosteer keeps the S 1000 RR (to 303 km/h), the Road Glide and the MX
  King on the asphalt; a change of engine between a car and a bike either way.

### Later
- Gamepad: analogue throttle, brake and steering (SFML's joystick API).
- Biomes (forest, desert, coast, snow) blended along the road.
- Weather (rain lowers grip and fog distance).

## Performance targets

- 60 fps at 1080p on an 8 GB Apple-silicon Mac, with the engine at 40 kHz on its own.
- The physics must never starve the audio: if a frame overruns, the world update and render drop
  detail, the engine steps do not.
- World generation for a new chunk or tile stays under ~2 ms, or moves to a worker thread.

## Testing

- `drive --selftest`: the road generator (phase 2) and the terrain corridor (phase 4).
- `drive --bench <seconds>`: headless, drives a scripted throttle/steer along the road and prints
  frame-time and physics-time stats.
- Screenshot mode like engine_sim's (`--screenshot`, `--frames`) for visual checks of the world.
- engine_simulator's `regress.sh` must pass after its small changes.
