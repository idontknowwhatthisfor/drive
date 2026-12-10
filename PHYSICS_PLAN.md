# Swapping drive's chassis physics for eng_game's

Goal: replace `src/car.hpp` (drive's bicycle model, phases 3 and 6) with the handling from
`../eng_game` (`game::handling()` / `carTurn()` / `bikeTurn()` / `wheelies()` in `game/game.hpp`,
`chassisFor()` / `tyreGrip()` in `game/models.hpp`, `game/rigid.hpp`), so the car drives the way it
does in ENG RACER. engine_sim stays the engine, gearbox and sound in both.

## What is actually different

| | drive now (`src/car.hpp`) | eng_game (`handling()`) |
|---|---|---|
| Frame | World x/z, `yaw` 0 = -z, lateral + to the **left** | Road frame: `px` across a straight road, `pz` along it; + to the **right** |
| What `drive.v` means | Speed along the **body's heading**; sideways is `vLat` | Speed along the **path** `psi`; the body `yaw` is separate, `bodySlip() = yaw - psi` |
| Step | 1 kHz inside the 40 kHz engine loop, one step | Once per frame, 8 sub-steps |
| Tyres | Magic formula on relaxed slip angles (0.5 m), stiffness per axle, combined slip on the driven axle | Simple curve to `slipPeak`, cap = mu x axle load less what passes along the road; rear 25 % more grip |
| Low speed | Relaxation + a damper (phase 6 removed the kinematic blend) | Blends to kinematic below ~1.5-4.5 m/s (`lowS`) |
| Wheelspin | engine_sim's `tyreSlip` (change 2): real wheel speed, `tractionPeak` | Wheels cannot spin: drive past grip is knocked off the speed (`SPIN_LOSS`), axle loses side grip |
| Brakes | ABS minding the cornering, `brakeApplied` -> `brakeDecel` | `brakeDecel` x 1.3 capped by the world's grip, bias on the axles |
| Traction control | Fuel trim `hostTrim` (change 3), PI on slip ratio | Cuts the **pedal** (`tcCut`) as a driven axle nears its grip |
| Stability control | none | ESC: yaw moment from single-wheel braking |
| Steering | Lock shrinks with speed + understeer, countersteer allowance | **Assisted**: lock = what the grip left can hold (`keyGrip`, 0.3 s lag); manual = full lock; countersteer allowance; handbrake |
| Cornering cost | `extraResist` + `alongChange` (signed) | Equivalent **uphill grade** (`setCorneringDrag`) + knocks |
| Surfaces | asphalt 1.0, gravel 0.70, grass 0.55, extra rolling resistance | One `mu` per world (Suburb 1.0 ... Snow 0.75) |
| Bikes | none | Arcade turn, lean (drawn), wheelies, lowside past 30 degrees |
| Walls / collisions | none (open land) | Guard rails; `rigid.hpp` box impulses with traffic |

Two collisions to avoid when porting:
- eng_game writes cornering drag into `drive.grade`. drive already uses `grade` for the hills, so
  the drag has to go into `drive.extraResist` instead (same units after x mass x g).
- eng_game's handling is a member of `game` (reads `pv`, `ph`, `mode`, `pmodel`, writes popups and
  sparks). It cannot be `#include`d as is; it has to be lifted out (see the decision below).

## Decided (2026-12-10)

- **Copy**, eng_game untouched: `src/handling.hpp` is eng_game's `carTurn()` and its helpers.
- **engine_sim's hooks as drive uses them**, not eng_game's knocks: wheelspin is engine_sim's
  (`tyreSlip`; `tractionPeak` = the driven axles' grip, eng_game's "drive comes first"; a wheel
  spinning past the curve's peak leaves its axle no cornering grip, fully at twice the peak slip);
  cornering drag, the locked rears, ESC's braked wheel and the push lost to a slide go into
  `extraResist`; hills stay in `grade`; the brakes are `brakeDecel` (eng_game's: 1.3 x engine_sim's,
  capped by the grip).
- **drive's grip**: mu = surface (asphalt 1.0, gravel 0.70, grass 0.55) x the body's grip, the
  body's downforce on the axles, soft ground's rolling resistance.

Departures from eng_game, found while porting (each in `src/handling.hpp`'s comments):
- **Traction control** runs drive's slip controller on `hostTrim`, told eng_game's signals (cornering,
  sideslip, the tail stepping out). eng_game's on/off pedal cut, driving the fuel trim, swung between
  0 and 1 (the fuel acts a combustion late) and launched the LaFerrari in ~6 s to 100 instead of 5.4.
- **Assisted steering's lock** adds the front's extra slip angle over the rear's at the pull asked
  for. eng_game's lock was the path's curve alone, so at drive's speeds full keys gave ~0.3 g: the
  RS 3 ran straight off a 1 km bend at 240 km/h.
- **Standing still** (under 0.3 m/s) the tyres push nothing and the path is the nose's. eng_game always
  rolls; parked with the wheel turned, its path would wind round on the spot.

## Progress

Phase 6 done too (2026-12-10): eng_game's handling is the only model. `src/car.hpp`, `--physics`
and the `physics` setting are gone; the surface grip moved into `src/handling.hpp`. Phase 4's
autosteer retune turned out to need only the path heading and the understeer figure (done with
phase 3); its open items are below. Phase 5 (bikes) is still to do.

Phases 0-3 done (2026-12-10):
- `tests/physics_checks.sh OUT [--physics old|eng]`: 16 scripted runs (eight cars on autosteer for
  3 min, parked, crawl and reverse at full lock, launches with and without TC, power slides, lift-off).
  Summaries in `tests/baseline/old.txt` and `tests/baseline/eng.txt`.
- `src/dynamics.hpp` (`vehicle`) holds both models and all engine_sim hook-up; `--physics old`
  reproduces the pre-swap traces **exactly** (all 16 runs diffed line by line; the one difference
  found on the way was `b` computed as a float product in the old code, kept).
- `src/handling.hpp`: the eng_game model (then behind `--physics eng`; now the only one).
- Phase 3: Left Shift handbrake, Y stability control, L assisted/manual steering; `--manual-steer`,
  `--no-esc`, `--handbrake from to`; settings `physics`, `steering`, `stability-control`; HUD lights
  TC, ESC, MANUAL STEERING, HANDBRAKE; the tyre sound and body roll read the new model.
- eng results: all eight cars on the asphalt for 3 min on autosteer (most within 3.3 m of the
  centre, sideslip under 4 degrees), parked still, LaFerrari 0-100 5.6 s from key-on (old 5.4).

Open, for phase 4:
- Reversing at full lock: after the spin the eng car carried on at up to 46 km/h, 100 m away. Fixed:
  the engine's push is turned towards the tail in reverse as it is towards the nose going forwards
  (eng_game did forwards only); now it stays round within 14 m (old: 13 m).
- Crawl at full lock: not a problem. The circle is 3.7-4.5 m in radius as before; the 12 m was how
  far the circle drifted from the centre line.
- Handbrake on a rear-driven car with throttle: the rears are locked for the grip, but engine_sim's
  driven wheels still spin up (it knows nothing of the handbrake). Locking them needs a new
  engine_sim hook, a brake on the driven wheels: not done (only the existing hooks are used).
- The settings round trip has not been run interactively (scripted runs skip the settings file).

## Decisions to make first (answered above)

1. **Port or share?** (recommended: port into drive, eng_game untouched.) The alternative is to
   first refactor eng_game so the handling is a standalone header both games include; cleaner long
   term, but it means changing and re-testing eng_game (`make test`) before drive gets anything.
2. **Wheelspin source.** "Fully" eng_game means `tyreSlip` off and the `SPIN_LOSS` knock. That
   leaves engine_sim changes 2 and 3 unused by drive (harmless: off, they change nothing). Phase 7
   below is optional: put engine_sim's real wheelspin back under the new model.
3. **Surfaces.** Keep drive's per-surface grip (asphalt / gravel / grass) as a multiplier on
   eng_game's mu, and drive's extra rolling resistance on soft ground. (Recommended: yes; eng_game
   has no off-road to lose.)

## Phases

Each phase ends with something that builds and drives. During the swap the old model stays
selectable (`--physics old|eng`, default `old` until phase 4), so every check can be run on both.

### Phase 0: baseline and harness
- Record what drive does now, to compare against: the eight-car autosteer run (3 min, `--trace`),
  parked 10 s, full lock at a crawl, reversing at full lock, the LaFerrari's power-on slide and
  0-100 km/h, with and without TC. Save the trace lines in `tests/baseline/` (text, small).
- Add `--physics old|eng` and a `vehicleDynamics` interface in drive.cpp that both models sit
  behind: `place(road, s, offset)`, `step(dt, inputs) -> outputs`, and the read-outs drive.cpp
  uses today (`x, z, yaw, s, lateral, ground, steer, slipFront/Rear, latAccel, yawRate`, speed over
  the ground, `groundAt`). Wrap `chassis` in it with no behaviour change.
- **Done when:** `--physics old` matches the baseline exactly (same trace lines for a fixed seed).

### Phase 1: lift eng_game's car model into `src/handling.hpp`
- New class `handling` holding eng_game's state: `psi`, `yaw`, `yawRate`, `steerIn`, `steerAng`,
  `slipF/R`, `aDrive`, `aLong`, `keyGrip`, `sliding`, `drifting`, `wheelspin`, `tcCut`, `escActive`.
- Port `carTurn()`, `tyre()`, `availGrip()`, `steerLock()`, `bodySlip()` line for line, with the
  `game` dependencies replaced by inputs: `live`, `v`, `mu`, the handbrake, the TC/ESC settings,
  and a `knock(keep)` callback that multiplies `sim.drive.v`.
- Parameters: `chassis` from eng_game (`drive`, `frontW`, `cogH`, `slipPeak`, `awdRear`,
  `brakeFront`, `rearGrip`), filled from drive's `carShape` (weight front, drive layout, wheelbase)
  and `chassisFor()`'s per-engine values where eng_game has them (inline4 FWD, rs3/rb26 AWD, ...).
  Grip: `tyreGrip(id) x 1.25 x surface grip`.
- Frames: eng_game's `psi` and `yaw` are relative to a straight road and + to the right. On drive's
  curved road that does not work, so the port makes both **world** headings in drive's convention
  (+ left, 0 = -z), flipping the signs of the lateral terms once, in the port. eng_game only needs
  "across the road" for its guard rails, which drive does not have.
- Unit check (`drive --selftest-handling`, no window): steady circle at fixed steer gives the same
  lateral g, yaw rate and slip angles as eng_game's code fed the same inputs (copy the formulas into
  the test once, compare to 1e-4).
- **Done when:** the class compiles and the selftest agrees with eng_game's numbers.

### Phase 2: wire it into the loop
- Run `handling` at the chassis step (1 kHz, `N = 1` sub-step; eng_game's 8 sub-steps at 60 Hz are
  ~2 ms each, so 1 ms needs none). Keep the 0.05 s / 0.12 s filters on `aDrive` / `aLong` in seconds,
  not frames.
- Position: integrate `drive.v` along `psi` (not along `yaw`); the body is drawn at `yaw`.
  Drop `alongChange` and `vLat` in this path; speed over the ground is `|drive.v|`.
- engine_sim hookup: `tyreSlip = false`, `hostTrim = 1`; cornering drag -> `extraResist`
  (`drag x mass`), plus drive's soft-ground rolling resistance; hills stay in `grade`; brakes
  `brakeDecel = min(1.3 x base, 0.95 x max(mu, 0.8) x g)` (eng_game's `setGrip`); wheelspin and the
  handbrake's lock as knocks on `drive.v`.
- TC as eng_game does it: `pedalTarget *= tcCut`. ESC on by default.
- Ground contact, pitch/bank from the wheels, `groundAt`, the visual suspension: unchanged (they read
  `x, z, yaw`).
- **Done when:** `--physics eng` drives the inline-4 and the LaFerrari by hand on the road, the car
  turns, slides and stops, and nothing in the renderer or the camera had to change.

### Phase 3: controls, settings and HUD
- Assisted / manual steering (`manualSteer`) and the handbrake: keys (e.g. Left Shift handbrake, a
  key or settings entry for manual steering), `--manual-steer`, saved in `settings.txt`.
- ESC on/off beside TC (X today); HUD: "TC" / "ESC" lights as eng_game shows them, "TC OFF".
- Steering rates from eng_game (4/s in, 8/s back) replace drive's 5/7/10; the wheel drawn at
  `steerAng`.
- Tyre sound (`src/tyresound.hpp`): feed it `slipF`, `slipR`, and for the slip ratio a stand-in from
  `wheelspin` / the knocked drive (there is no wheel speed now), so the burnout and squeal still play.
- Body roll from eng_game's `aLat` into drive's roll spring (`rollS`), replacing `latAccel`.
- **Done when:** every key and HUD item works under `--physics eng`, settings round-trip.

### Phase 4: autosteer and the checks; switch the default
- The autosteer (drive.cpp ~600-645) assumes `drive.v` along the nose and drive's lock formula.
  Retune it for the new model: aim the **path** `psi`, keep `|bodySlip()|` under ~3 degrees, ask for at
  most ~0.8 of `availGrip()`, lead the steering by the body's 0.2-0.4 s rotation (eng_game's own
  `autopilot_rework.md` lists the same traps: it is a double integrator).
- Rerun phase 0's checks under `--physics eng` and write the numbers down next to the baseline:
  eight cars 3 min on the asphalt, parked 10 s still, crawl circles, reversing, the power slide caught
  with countersteer, 0-100 with and without TC.
- Known risk: eng_game's kinematic blend below ~4.5 m/s is the kind of thing phase 6 removed from drive
  (it killed slow slides). Check a slide that drops through walking pace; if it snaps straight,
  narrow `lowS` or fall back to a relaxed slip angle there, and write down that it departs from
  eng_game.
- **Done when:** the checks pass, then `--physics eng` becomes the default.

### Phase 5: bikes
- drive's "Later: bikes" comes from eng_game: `bikeTurn()` (arcade turn up to 1.1 g, nose follows
  the path), drawn lean, `wheelies()` (pivot on the rear patch, loop past 95 degrees), wheelie control
  watching the pitch, the lowside past `BIKE_FALL_SLIP`, the bike clutch logic from
  `clutchAndStarter()`.
- Needs from the rest of drive: bike bodies and a rider in `carmesh.hpp`, the bike engines in the
  picker, the bike gearbox keys, a reset after a lowside or a loop (no game over in drive).
- **Done when:** the S 1000 RR and MX King ride the road with autosteer, wheelie with the control off.

### Phase 6: delete the old model
- Remove `src/car.hpp`, `--physics old`, `alongChange`, the slip-ratio TC (PI on `hostTrim`), and
  `tyreSlip` use in drive.cpp. Update PLAN.md: phase 3 and 6's chassis sections now describe the
  eng_game model, with the numbers from phase 4.
- engine_simulator: changes 2 and 3 are no longer used by drive. Leave them (they are inert) or revert
  them in a separate engine_simulator commit with `regress.sh`; decide then.
- **Done when:** `make`, `--selftest`, the eight-car run all pass with one model.

### Phase 7 (optional): what eng_game has that drive could use next
- **Real wheelspin again:** let engine_sim spin the wheels (`tyreSlip`) with eng_game's axle cap as
  `tractionPeak`, instead of the `SPIN_LOSS` knock. Better launches and burnout sound, but it is no
  longer eng_game's model as-is.
- **Collisions with the world:** `rigid.hpp` (and its `tests/rigid_test.cpp`) against the trees, rocks
  and posts scenery already places, so the car hits them instead of passing through.
- **Crash recorder:** eng_game's last-N-frames dump (`recordFrame` / `dumpCrash`) as `--crash-log`, for
  debugging spins.

## Files touched

| Phase | drive | elsewhere |
|---|---|---|
| 0 | drive.cpp (interface, flag), tests/baseline/ | |
| 1 | src/handling.hpp (new), drive.cpp (selftest) | |
| 2 | drive.cpp (loop, engine_sim hookup) | |
| 3 | drive.cpp, src/hud.hpp, src/settings.hpp, src/tyresound.hpp | |
| 4 | drive.cpp (autosteer), PLAN.md | |
| 5 | src/handling.hpp, src/carmesh.hpp, drive.cpp | |
| 6 | remove src/car.hpp, PLAN.md | engine_simulator (optional revert) |
