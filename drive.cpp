// drive: an endless procedural driving game on engine_sim's engine, drivetrain and sound.
// Phase 5: a car with a body to suit its engine is driven along an endless generated road through
// rolling land, woods and fields: engine_sim's drivetrain gives its speed, the chassis (src/car.hpp)
// its heading, sideslip and grip, and the road and land under it load the engine. Three cameras, the
// engine heard in stereo from where the camera is, and a HUD. See PLAN.md.

// GL first: see src/gl.hpp
#include "src/gl.hpp"

// engine_sim, from ENGINE_SIM (the Makefile's -I). Angle brackets so that a drive header of the same
// name (both have a src/hud.hpp, say) can never be picked up instead
#include <src/common.hpp>
#include <src/model.hpp>
#include <src/physics.hpp>
#include <src/engine_type.hpp>
#include <src/engines.hpp>
#include <engines/all.hpp>
#include <src/calibration.hpp>
#include <src/sound.hpp>
// every engineType points at its --phystest, so the registry needs these defined to link
#include <src/test_car.hpp>
#include <src/test_bike.hpp>

#include "src/renderer.hpp"
#include "src/camera.hpp"
#include "src/carmesh.hpp"
#include "src/hud.hpp"
#include "src/road.hpp"
#include "src/car.hpp"

#include <SFML/Window.hpp>

#ifndef ENGINE_SIM_DIR
#define ENGINE_SIM_DIR "../engine_simulator"
#endif

namespace {

struct options {
    std::string engineType = "inline4";
    std::string variant;
    std::string engineSimDir;  // where the engine meshes are; default: $DRIVE_ENGINE_SIM, then ENGINE_SIM_DIR
    bool sound = true;
    int frames = 0;            // > 0: quit after this many frames of 1/60 s each (scripted runs)
    bool start = false;        // crank the engine on the first frames
    double throttle = -1.0;    // >= 0: hold the pedal here instead of reading W (scripted runs)
    std::string screenshot;    // save the last frame (--frames) to this PNG
    bool list = false;
    bool selftest = false;
    bool trace = false;        // print the drive once a simulated second
    double tracePeriod = 1.0;  // s between trace lines
    bool autosteer = false;    // a simple driver keeps to the right lane (scripted runs, or a rest)
    double steer = 2.0;        // |x| <= 1: hold the steering here (scripted runs)
    std::uint32_t seed = 1;    // the road and the land
    bool imperial = false;     // HUD units: km/h and km, or mph and miles
    int camera = 0;            // cameraRig::mode to start in
    int soundMode = 1;         // 0 mono, 1 stereo (from where the camera is), 2 muted
    bool hud = true;
};

const char *SOUND_MODES[] = {"mono", "stereo", "muted"};

void usage(std::FILE *out) {
    std::fprintf(out,
                 "usage: drive [--engine-type id] [--variant name] [--engine-sim dir] [--mute] [--start] [--frames n]\n             [--throttle 0..1] [--screenshot file.png] [--seed n] [--trace] [--trace-period s]\n             [--autosteer] [--steer -1..1] [--camera chase|bonnet|orbit]\n"
                 "             [--units metric|imperial] [--sound mono|stereo] [--no-hud]\n"
                 "       drive --list | --selftest [--seed n]\n"
                 "keys:  W throttle   S brake   A/D steer (or the arrows)   Space starter\n"
                 "       C clutch   E/Q gear up/down   T automatic/manual   Z sport (auto) or NORMAL/DCT (manual)\n"
                 "       P autosteer   R back on the road   Backspace restart the engine   I ignition\n"
                 "       V camera (orbit: drag with the mouse, wheel to zoom)   M sound: stereo, muted, mono\n"
                 "       U km/h or mph   H HUD   K leveller   O speaker voicing   Esc quit\n");
}

options parseArgs(int argc, char **argv) {
    options o;
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(a + " needs a value");
            return argv[++i];
        };
        if (a == "--engine-type") o.engineType = next();
        else if (a == "--variant") o.variant = next();
        else if (a == "--engine-sim") o.engineSimDir = next();
        else if (a == "--mute") o.sound = false;
        else if (a == "--start") o.start = true;
        else if (a == "--frames") o.frames = std::stoi(next());
        else if (a == "--throttle") o.throttle = std::clamp(std::stod(next()), 0.0, 1.0);
        else if (a == "--screenshot") o.screenshot = next();
        else if (a == "--list") o.list = true;
        else if (a == "--selftest") o.selftest = true;
        else if (a == "--trace") o.trace = true;
        else if (a == "--trace-period") {
            o.trace = true;
            o.tracePeriod = std::max(std::stod(next()), 1.0 / 60.0);
        }
        else if (a == "--autosteer") o.autosteer = true;
        else if (a == "--steer") o.steer = std::clamp(std::stod(next()), -1.0, 1.0);
        else if (a == "--seed") o.seed = static_cast<std::uint32_t>(std::stoul(next()));
        else if (a == "--units") {
            std::string u = next();
            if (u != "metric" && u != "imperial") throw std::runtime_error("--units is metric or imperial");
            o.imperial = u == "imperial";
        } else if (a == "--camera") {
            std::string c = next();
            o.camera = c == "chase" ? 0 : c == "bonnet" ? 1 : c == "orbit" ? 2 : -1;
            if (o.camera < 0) throw std::runtime_error("--camera is chase, bonnet or orbit");
        } else if (a == "--sound") {
            std::string m = next();
            if (m != "mono" && m != "stereo") throw std::runtime_error("--sound is mono or stereo");
            o.soundMode = m == "mono" ? 0 : 1;
        } else if (a == "--no-hud") o.hud = false;
        else if (a == "--help" || a == "-h") {
            usage(stdout);
            std::exit(0);
        } else throw std::runtime_error("unknown option " + a);
    }
    if (o.engineSimDir.empty()) {
        const char *env = std::getenv("DRIVE_ENGINE_SIM");
        o.engineSimDir = env && *env ? env : ENGINE_SIM_DIR;
    }
    return o;
}

std::string gearName(const drivetrain &d) {
    if (d.gear < 0) return "R";
    if (d.gear == 0) return "N";
    return std::to_string(d.gear);
}

}  // namespace

int main(int argc, char **argv) {
    options opt;
    try {
        opt = parseArgs(argc, argv);
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        usage(stderr);
        return 1;
    }
    if (opt.selftest) return road::selfTest(opt.seed, 50.0);
    if (opt.list) {
        for (const engineType *t : engineTypes()) {
            std::printf("  %-12s %s\n", t->id, t->summary);
            for (const engineVariant &v : t->variants) std::printf("  %-12s   --variant %s\n", "", v.name);
        }
        return 0;
    }

    // the engine: type, variant, mesh, simulation
    const engineType *typePtr = findEngineType(opt.engineType);
    if (!typePtr) {
        std::fprintf(stderr, "unknown engine type \"%s\" (drive --list)\n", opt.engineType.c_str());
        return 1;
    }
    if (!opt.variant.empty()) {
        const engineType *v = findVariant(*typePtr, opt.variant);
        if (!v) {
            std::fprintf(stderr, "the %s has no version \"%s\" (drive --list)\n", typePtr->name, opt.variant.c_str());
            return 1;
        }
        typePtr = v;
    }
    const engineType &type = *typePtr;
    if (type.bike) {
        std::fprintf(stderr, "%s: bikes come in a later phase; pick a car engine (drive --list)\n", type.name);
        return 1;
    }

    engineModel eng;
    try {
        validateDrivetrain(type.drive());
        eng = loadEngine(opt.engineSimDir + "/" + type.meshFile);
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s: %s\n(build engine_sim's meshes: make -C %s)\n", type.name, ex.what(), opt.engineSimDir.c_str());
        return 1;
    }
    const double THETA0 = eng.cyls[0].theta0;
    engineSim sim;
    setupSim(sim, eng, type, THETA0);
    applyCalibrationEnv(sim.P);
    sim.P.turbo.bov = true;  // engine_sim's default (--bov yes)

    // the car's body, from the engine it carries
    const carShape shape = shapeFor(type, sim.drive.P);

    // sound. In stereo each source sits where it is in the car (car space in mm: x right, y up, z back),
    // heard from the camera: the tailpipes at the back pointing backwards, the intake above the
    // engine, the block, the turbo beside it. From the chase camera at rest every source plays at its
    // mono level, so stereo there sounds like the mono mix, placed
    exhaustLayout soundLayout;
    if (type.exhaust) soundLayout = type.exhaust(eng);
    engineSound snd(1.0 / PHYS_DT, sim, type.exhaust ? &soundLayout : nullptr);
    cameraRig cam;
    {
        auto mm = [](vec3 v) { return v * 1000.f; };
        vec3 e = shape.enginePos(), tail = shape.tailpipe();
        snd.space = spatialMixer();
        snd.space.init(snd.fs);
        snd.space.add(spatialMixer::EXHAUST, mm(tail), {0.f, 0.f, 1.f}, 1.0);
        snd.space.add(spatialMixer::INTAKE, mm(e + vec3{0.f, 0.25f, 0.f}), {}, 1.0);
        snd.space.add(spatialMixer::BLOCK, mm(e), {}, 1.0);
        snd.space.add(spatialMixer::TURBO, mm(e + vec3{0.35f, 0.1f, 0.f}), {}, 1.0);
        listenerPose ref;
        ref.eye = mm(cam.chaseReference());
        ref.right = {1.f, 0.f, 0.f};
        snd.calibrateListener(ref);
        snd.setListener(ref);
    }
    int soundMode = opt.soundMode;
    std::unique_ptr<engineAudio> audio;
    if (opt.sound) {
        audio = std::make_unique<engineAudio>();
        audio->play();
    }

    // the window: OpenGL 3.3 core (macOS gives core profiles only when asked for exactly this)
    sf::ContextSettings ctx;
    ctx.depthBits = 24;
    ctx.stencilBits = 8;
    ctx.antiAliasingLevel = 4;
    ctx.majorVersion = 3;
    ctx.minorVersion = 3;
    ctx.attributeFlags = sf::ContextSettings::Attribute::Core;
    sf::Window window(sf::VideoMode({1280u, 720u}), "drive", sf::Style::Default, sf::State::Windowed, ctx);
    window.setVerticalSyncEnabled(true);
    window.setKeyRepeatEnabled(false);  // a held E or Q is one shift, not a run of them
    if (!window.setActive(true)) {
        std::fprintf(stderr, "cannot make the GL context current\n");
        return 1;
    }
    {
        sf::ContextSettings got = window.getSettings();
        const char *ver = reinterpret_cast<const char *>(glGetString(GL_VERSION));
        std::printf("drive: %s, OpenGL %u.%u %s (%s)\n", type.name, got.majorVersion, got.minorVersion,
                    (got.attributeFlags & sf::ContextSettings::Attribute::Core) ? "core" : "compatibility",
                    ver ? ver : "?");
        if (got.majorVersion * 10 + got.minorVersion < 33) {
            std::fprintf(stderr, "drive needs OpenGL 3.3 core\n");
            return 1;
        }
    }

    // the HUD's glyphs: SFML renders them in a context of its own, so ours is made current again after
    hudLayer hud;
    const bool haveFont = hud.loadFont(opt.engineSimDir + "/SpaceMono-Regular.ttf");
    if (!haveFont) std::fprintf(stderr, "drive: no SpaceMono-Regular.ttf in %s: no HUD\n", opt.engineSimDir.c_str());
    if (!window.setActive(true)) {
        std::fprintf(stderr, "cannot make the GL context current\n");
        return 1;
    }
    bool showHud = opt.hud && haveFont;
    bool imperial = opt.imperial;

    worldRenderer ren;
    carModel car;
    try {
        ren.init();
        car.init(shape);
        if (haveFont) hud.init();
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        return 1;
    }
    // the road, and the car on it: in the right-hand lane, 20 m along
    road rd(opt.seed);
    chassis body;
    body.P.track = shape.track;
    body.P.a = body.P.b = shape.wheelbase * 0.5;
    rd.update(20.0);
    body.placeOnRoad(rd, 20.0, road::LANE * 0.5);
    cam.snap(static_cast<float>(body.yaw));
    cam.current = static_cast<cameraRig::mode>(opt.camera);
    cam.bonnetEye = shape.bonnetEye();
    bool dragging = false;
    sf::Vector2i lastMouse;
    // the body on its springs (visual): heave (m), pitch and roll (rad) and their rates, following the
    // ground under the four wheels and leaning with the acceleration and cornering
    struct spring {
        double x = 0.0, v = 0.0;
        bool set = false;
        void step(double target, double dt, double travel) {
            if (!set) { x = target; v = 0.0; set = true; return; }
            const double w = 2.0 * PI * 1.5, zeta = 0.45;
            const int n = 4;
            for (int k = 0; k < n; k++) {
                double h = dt / n;
                v += (w * w * (target - x) - 2.0 * zeta * w * v) * h;
                x += v * h;
            }
            if (std::fabs(x - target) > travel) {  // the bump stops
                x = target + std::copysign(travel, x - target);
                v = 0.0;
            }
        }
    } heave, pitchS, rollS;
    listenerPose listener;
    listener.eye = cam.chaseReference() * 1000.f;
    bool autosteer = opt.autosteer;
    const int CHASSIS_EVERY = 40;  // engine steps per chassis step: 1 kHz
    int engineSteps = 0;
    double steerInput = 0.0;

    if (audio) audio->muted = soundMode == 2;
    sf::Clock clock, titleClock;
    double physAccum = 0.0;
    double physTime = 0.0;  // s of wall time spent stepping the engine, for the title's load figure
    double frameTime = 0.0;
    int frame = 0;
    // frame times for the exit report (--frames) and the title's fps
    double fpsTime = 0.0, worstFrame = 0.0, totalTime = 0.0;
    int fpsFrames = 0;
    float fps = 0.f;
    using K = sf::Keyboard::Key;
    // keys held down, tracked from press/release events. Not sf::Keyboard::isKeyPressed: on macOS it
    // reads the keyboard directly and reports nothing unless the terminal has Input Monitoring
    // permission (engine_sim tracks them the same way)
    std::array<bool, sf::Keyboard::KeyCount> keys{};
    auto setKey = [&](K code, bool down) {
        auto i = static_cast<unsigned>(code);  // Unknown (-1) wraps past KeyCount
        if (i < sf::Keyboard::KeyCount) keys[i] = down;
    };

    while (window.isOpen()) {
        while (const std::optional e = window.pollEvent()) {
            if (e->is<sf::Event::Closed>()) window.close();
            else if (e->is<sf::Event::FocusLost>()) keys.fill(false);
            else if (const auto *k = e->getIf<sf::Event::KeyReleased>()) setKey(k->code, false);
            else if (const auto *b = e->getIf<sf::Event::MouseButtonPressed>()) {
                if (b->button == sf::Mouse::Button::Left) {
                    dragging = true;
                    lastMouse = b->position;
                }
            } else if (const auto *b = e->getIf<sf::Event::MouseButtonReleased>()) {
                if (b->button == sf::Mouse::Button::Left) dragging = false;
            } else if (const auto *mv = e->getIf<sf::Event::MouseMoved>()) {
                if (dragging && cam.current == cameraRig::ORBIT)
                    cam.drag(static_cast<float>(mv->position.x - lastMouse.x), static_cast<float>(mv->position.y - lastMouse.y));
                lastMouse = mv->position;
            } else if (const auto *w = e->getIf<sf::Event::MouseWheelScrolled>()) {
                if (cam.current == cameraRig::ORBIT) cam.zoom(w->delta);
            }
            else if (const auto *k = e->getIf<sf::Event::KeyPressed>()) {
                setKey(k->code, true);
                switch (k->code) {
                case K::Escape: window.close(); break;
                case K::E: sim.drive.requestShift(+1, sim.time); break;
                case K::Q: sim.drive.requestShift(-1, sim.time); break;
                case K::T: sim.drive.setAutomatic(!sim.drive.automatic, sim.rpm(), sim.time); break;
                case K::Z: sim.drive.toggleMode(sim.time); break;
                case K::I: sim.ignition = !sim.ignition; break;
                case K::R: {  // back on the road: the nearest point of the right-hand lane, heading along it
                    double s = body.s;
                    body.placeOnRoad(rd, s, road::LANE * 0.5);
                    cam.snap(static_cast<float>(body.yaw));
                    break;
                }
                case K::Backspace:  // the engine from cold, the car where it is
                    sim.reset(THETA0);
                    sim.ignition = true;
                    break;
                case K::P: autosteer = !autosteer; break;
                case K::M:  // stereo -> muted -> mono -> stereo
                    soundMode = soundMode == 1 ? 2 : soundMode == 2 ? 0 : 1;
                    if (audio) audio->muted = soundMode == 2;
                    break;
                case K::V: cam.next(); break;
                case K::U: imperial = !imperial; break;
                case K::H: showHud = !showHud && haveFont; break;
                case K::K:
                    if (audio) audio->levelling = !audio->levelling;
                    break;
                case K::O:
                    if (audio) audio->speakerMode = !audio->speakerMode;
                    break;
                default: break;
                }
            }
        }
        if (!window.isOpen()) break;

        double wall = clock.restart().asSeconds();
        // scripted runs (--frames) step a fixed 1/60 s a frame: repeatable, and independent of vsync,
        // which macOS does not apply to a window that is not on screen
        double dt = opt.frames > 0 ? 1.0 / 60.0 : std::min(wall, 1.0 / 30.0);
        frameTime += dt;
        if (frame >= 10) {  // the first frames include the setup and the driver's shader compiles
            worstFrame = std::max(worstFrame, wall);
            totalTime += wall;
        }
        fpsTime += wall;
        fpsFrames++;
        if (fpsTime >= 0.5) {
            fps = static_cast<float>(fpsFrames / fpsTime);
            fpsTime = 0.0;
            fpsFrames = 0;
        }

        // held controls, only while the window has focus
        bool focus = window.hasFocus();
        auto held = [&](K key) {
            auto i = static_cast<unsigned>(key);
            return focus && i < sf::Keyboard::KeyCount && keys[i];
        };
        sim.starter = held(K::Space) || (opt.start && frame < 60);
        sim.pedalTarget = opt.throttle >= 0.0 ? opt.throttle : held(K::W) || held(K::Up) ? 1.0 : 0.0;
        sim.drive.brake = held(K::S) || held(K::Down);
        sim.drive.clutchPedal = held(K::C);

        // steering: the keys, a held value, or the autosteer's pure pursuit of a point in the lane ahead
        if (autosteer) {
            double u = std::max(sim.drive.v, 1.0);
            double look = std::clamp(u * 1.1, 10.0, 60.0);
            roadSample t = rd.at(body.s + look);
            double tx = t.x + road::LANE * 0.5 * std::cos(t.heading), tz = t.z - road::LANE * 0.5 * std::sin(t.heading);
            double dx = tx - body.x, dz = tz - body.z;
            // angle to the target from the heading, > 0 to the left
            double ang = std::remainder(std::atan2(-dx, -dz) - body.yaw, 2.0 * PI);
            double kappa = 2.0 * std::sin(ang) / std::hypot(dx, dz);
            double want = std::atan(kappa * (body.P.a + body.P.b)) * 1.15;  // a touch more for the understeer
            double lock = body.P.steerLock / (1.0 + u * u / body.P.lockSpeed2);
            steerInput = std::clamp(want / lock, -1.0, 1.0);

            // and a speed limit for the curves ahead: at each point within braking distance, the speed
            // its curve allows (CORNER_G of grip) plus what braking at BRAKE_G gains on the way there
            const double CORNER_G = 0.55 * 9.81, BRAKE_G = 5.0;
            double reach = u * u / (2.0 * BRAKE_G) + 40.0, allowed = 1e9;
            for (double d = 0.0; d <= reach; d += 5.0) {
                double k = std::fabs(rd.at(body.s + d).k);
                double vCurve = k > 1e-6 ? std::sqrt(CORNER_G / k) : 1e9;
                allowed = std::min(allowed, std::sqrt(vCurve * vCurve + 2.0 * BRAKE_G * d));
            }
            if (sim.drive.v > allowed) sim.pedalTarget = 0.0;
            if (sim.drive.v > allowed + 1.0) sim.drive.brake = true;
        } else if (std::fabs(opt.steer) <= 1.0) {
            steerInput = opt.steer;
        } else {
            steerInput = (held(K::A) || held(K::Left) ? 1.0 : 0.0) - (held(K::D) || held(K::Right) ? 1.0 : 0.0);
        }

        // the road ahead of the car
        rd.update(body.s);

        // the engine at its fixed 40 kHz step, each step one sound sample; the chassis every 40th
        sf::Clock physClock;
        physAccum += dt;
        if (audio) snd.setListener(listener);
        while (physAccum >= PHYS_DT) {
            if (engineSteps++ % CHASSIS_EVERY == 0) {
                const double cdt = CHASSIS_EVERY * PHYS_DT;
                sim.drive.extraResist = body.step(cdt, sim.drive.v, sim.drive.mass(), steerInput, rd);
                // the grade along the heading, over the wheelbase, loads the engine
                double front = body.groundAt(rd, 0.0, body.P.a), rear = body.groundAt(rd, 0.0, -body.P.b);
                sim.drive.grade = (front - rear) / (body.P.a + body.P.b);
            }
            sim.step(PHYS_DT);
            float smp = snd.sample(sim);
            if (audio) {
                // the stereo mix runs in every mode, so switching to it plays no stale sound
                audioFrame f;
                snd.stereo(f.l, f.r);
                audio->ring.push(soundMode == 1 ? f : audioFrame{smp, smp});
            }
            physAccum -= PHYS_DT;
        }
        physTime += physClock.getElapsedTime().asSeconds();

        // draw
        const sf::Vector2u size = window.getSize();
        glViewport(0, 0, static_cast<GLsizei>(size.x), static_cast<GLsizei>(size.y));
        // the ground under each wheel; the body follows its plane on springs, leaning nose up when
        // accelerating and to the outside in a corner
        const float carYaw = static_cast<float>(body.yaw);
        double wheelGround[4];
        for (int k = 0; k < 4; k++) {
            vec3 m = car.wheelMount(k);
            wheelGround[k] = body.groundAt(rd, m.x, -m.z);
        }
        {
            const double wb = shape.wheelbase, tr = shape.track;
            double mean = 0.25 * (wheelGround[0] + wheelGround[1] + wheelGround[2] + wheelGround[3]);
            double gPitch = std::atan((0.5 * (wheelGround[0] + wheelGround[1]) - 0.5 * (wheelGround[2] + wheelGround[3])) / wb);
            double gBank = std::atan((0.5 * (wheelGround[1] + wheelGround[3]) - 0.5 * (wheelGround[0] + wheelGround[2])) / tr);
            heave.step(mean, dt, 0.08);
            pitchS.step(gPitch + 0.004 * sim.drive.accel, dt, 0.035);
            rollS.step(gBank - 0.006 * body.latAccel, dt, 0.035);
        }
        const dvec3 carPos = {body.x, heave.x, body.z};
        const mat4 bodyTurn = rotateY(carYaw) * rotateX(static_cast<float>(pitchS.x)) * rotateZ(static_cast<float>(rollS.x));
        carPose pose{carPos, carYaw, bodyTurn};
        frameView view = cam.update(pose, sim.drive.v, static_cast<float>(dt),
                                    static_cast<float>(size.x) / static_cast<float>(std::max(size.y, 1u)),
                                    [&](double x, double z) { return rd.groundHeight(x, z, body.s, 40.0); });
        // the listener for the next frame's sound: the camera's eye and right in car space, mm
        {
            dvec3 eye = view.origin + dvec3{view.eye.x, view.eye.y, view.eye.z} - carPos;
            const double c = std::cos(body.yaw), sn = std::sin(body.yaw);
            // car space: right (cos, 0, -sin), back (sin, 0, cos)
            listener.eye = vec3{static_cast<float>(eye.x * c - eye.z * sn), static_cast<float>(eye.y), static_cast<float>(eye.x * sn + eye.z * c)} * 1000.f;
            listener.right = normalize(vec3{static_cast<float>(view.right.x * c - view.right.z * sn), view.right.y,
                                            static_cast<float>(view.right.x * sn + view.right.z * c)});
        }
        ren.begin(view, rd);
        for (const road::chunk &c : rd.meshes()) ren.drawRoad(c.mesh, translate(toFloat(c.anchor - view.origin)));
        const float roll = static_cast<float>(std::fmod(sim.drive.distance / sim.drive.P.wheelRadius, 2.0 * PI));
        {
            vec3 wheelAt[4];
            const double c = std::cos(body.yaw), sn = std::sin(body.yaw);
            for (int k = 0; k < 4; k++) {
                vec3 m = car.wheelMount(k);
                // car space to world: x along (cos, 0, -sin), z along (sin, 0, cos)
                dvec3 w = {body.x + m.x * c + m.z * sn, wheelGround[k] + shape.wheelRadius, body.z - m.x * sn + m.z * c};
                wheelAt[k] = toFloat(w - view.origin);
            }
            const float groundBank = static_cast<float>(std::atan((0.5 * (wheelGround[1] + wheelGround[3]) - 0.5 * (wheelGround[0] + wheelGround[2])) / shape.track));
            car.draw(ren, translate(toFloat(carPos - view.origin)) * bodyTurn, wheelAt, rotateY(carYaw) * rotateZ(groundBank), roll,
                     static_cast<float>(body.steer));
        }
        if (showHud) {
            const float W = static_cast<float>(size.x), H = static_cast<float>(size.y);
            hud.begin(W, H);
            const rgba panel = {0.f, 0.f, 0.f, 0.38f}, white = {0.95f, 0.95f, 0.93f, 1.f}, dim = {0.75f, 0.76f, 0.78f, 1.f};
            const rgba red = {0.95f, 0.22f, 0.15f, 1.f}, amber = {1.f, 0.72f, 0.2f, 1.f};
            char buf[160];
            // top left: what is running, and the toggles
            std::snprintf(buf, sizeof buf, "%s   camera %s   sound %s   leveller %s   voicing %s", shape.styleName, cam.name(),
                          audio ? SOUND_MODES[soundMode] : "off", audio && audio->levelling ? "on" : "off",
                          audio && audio->speakerMode ? "speaker" : "off");
            hud.rect(12.f, 12.f, std::max(hud.width(hudLayer::MEDIUM, type.label), hud.width(hudLayer::SMALL, buf)) + 24.f, 66.f, panel);
            hud.text(24.f, 40.f, hudLayer::MEDIUM, type.label, white);
            hud.text(24.f, 64.f, hudLayer::SMALL, buf, dim);
            std::snprintf(buf, sizeof buf, "%.0f fps", fps);
            hud.text(W - 16.f, 30.f, hudLayer::SMALL, buf, dim, 1.f);
            if (autosteer) hud.text(W - 16.f, 52.f, hudLayer::SMALL, "AUTOSTEER (P)", amber, 1.f);
            if (sim.rpm() < 100.0 && !sim.starter) hud.text(W * 0.5f, H * 0.32f, hudLayer::MEDIUM, "hold Space to start the engine", white, 0.5f);
            // bottom left: speed and distance
            const double speed = std::fabs(sim.drive.v) * (imperial ? 2.236936 : 3.6);
            const double dist = sim.drive.distance / (imperial ? 1609.344 : 1000.0);
            hud.rect(12.f, H - 112.f, 250.f, 100.f, panel);
            std::snprintf(buf, sizeof buf, "%.0f", speed);
            float sw = hud.text(28.f, H - 42.f, hudLayer::LARGE, buf, white);
            hud.text(36.f + sw, H - 42.f, hudLayer::MEDIUM, imperial ? "mph" : "km/h", dim);
            std::snprintf(buf, sizeof buf, "%.2f %s", dist, imperial ? "mi" : "km");
            hud.text(28.f, H - 20.f, hudLayer::SMALL, buf, dim);
            // bottom right: the rev counter, the gear and the gearbox's mode
            const float bw = 330.f, bx = W - bw - 24.f, by = H - 106.f;
            hud.rect(bx - 12.f, H - 124.f, bw + 24.f, 112.f, panel);
            const double scale = sim.P.rpmScale, limit = sim.P.revLimit, rpm = sim.rpm();
            const int SEG = 40;
            for (int k = 0; k < SEG; k++) {
                double r0 = scale * k / SEG;
                bool lit = rpm > r0;
                bool redZone = r0 >= limit - 500.0;
                rgba c = redZone ? red : rgba{0.92f, 0.92f, 0.9f, 1.f};
                if (!lit) c.a = 0.18f;
                float segW = bw / SEG;
                hud.rect(bx + k * segW + 1.f, by, segW - 2.f, 14.f, c);
            }
            std::snprintf(buf, sizeof buf, "%.0f rpm", rpm);
            hud.text(bx, by + 36.f, hudLayer::SMALL, buf, rpm > limit - 300.0 ? red : white);
            std::string gear = gearName(sim.drive);
            hud.text(W - 30.f, H - 22.f, hudLayer::LARGE, gear, white, 1.f);
            const char *box = sim.drive.automatic ? (sim.drive.sport ? "SPORT" : "AUTO") : sim.drive.dctOn() ? "DCT" : "MANUAL";
            hud.text(bx, by + 60.f, hudLayer::SMALL, box, dim);
            if (sim.drive.clutchPedal) hud.text(bx, by + 84.f, hudLayer::SMALL, "CLUTCH", amber);
            if (!sim.ignition) hud.text(bx + 120.f, by + 84.f, hudLayer::SMALL, "IGNITION OFF", red);
            hud.end();
        }
        if (const char *err = gl::error()) std::fprintf(stderr, "frame %d: %s\n", frame, err);
        const bool lastFrame = opt.frames > 0 && frame + 1 >= opt.frames;
        if (lastFrame && !opt.screenshot.empty()) {
            std::vector<std::uint8_t> px(static_cast<std::size_t>(size.x) * size.y * 4);
            glPixelStorei(GL_PACK_ALIGNMENT, 1);
            glReadPixels(0, 0, static_cast<GLsizei>(size.x), static_cast<GLsizei>(size.y), GL_RGBA, GL_UNSIGNED_BYTE, px.data());
            for (std::size_t k = 3; k < px.size(); k += 4) px[k] = 255;
            sf::Image img(size, px.data());
            img.flipVertically();  // GL's rows start at the bottom
            if (img.saveToFile(opt.screenshot)) std::printf("drive: saved %s\n", opt.screenshot.c_str());
            else std::fprintf(stderr, "drive: cannot write %s\n", opt.screenshot.c_str());
        }
        window.display();

        // status in the title until the HUD exists (phase 5): metric
        if (titleClock.getElapsedTime().asSeconds() >= 0.25f) {
            double load = frameTime > 0.0 ? 100.0 * physTime / frameTime : 0.0;
            char title[256];
            std::snprintf(title, sizeof title, "drive - %s - %4.0f rpm - %s%s - %3.0f %s - %.0f fps, physics %2.0f%%",
                          type.name, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.automatic ? " auto" : "",
                          std::fabs(sim.drive.v) * (imperial ? 2.236936 : 3.6), imperial ? "mph" : "km/h", fps, load);
            window.setTitle(title);
            titleClock.restart();
            physTime = frameTime = 0.0;
        }

        if (opt.trace && std::floor(sim.time / opt.tracePeriod) > std::floor((sim.time - dt) / opt.tracePeriod)) {
            const roadSample h = rd.at(body.s);
            const char *ground = body.ground == surface::asphalt ? "asphalt" : body.ground == surface::gravel ? "gravel" : "grass";
            std::printf("t %5.1f s  s %7.0f m  %5.1f km/h  %5.0f rpm  gear %s  grade %+5.1f %%  radius %6s  lat %+6.2f m  "
                        "steer %+5.1f deg  ay %4.1f  slip %+5.1f deg  drag %5.0f N  %s\n",
                        sim.time, body.s, sim.drive.v * 3.6, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.grade * 100.0,
                        std::fabs(h.k) > 1e-6 ? std::to_string(static_cast<int>(1.0 / h.k)).c_str() : "-", body.lateral,
                        body.steer * 180.0 / PI, body.latAccel,
                        std::atan2(body.vLat, std::max(std::fabs(sim.drive.v), 0.1)) * 180.0 / PI, sim.drive.extraResist, ground);
        }

        frame++;
        if (opt.frames > 0 && frame >= opt.frames) {
            std::printf("drive: %d frames, %.1f s simulated, %.0f rpm, %s, %.1f km/h, %.0f m, grade %+.1f %%; frames avg %.1f ms, worst %.1f ms\n",
                        frame, sim.time, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.v * 3.6, sim.drive.distance,
                        sim.drive.grade * 100.0,
                        frame > 10 ? 1000.0 * totalTime / (frame - 10) : 0.0, 1000.0 * worstFrame);
            window.close();
        }
    }
    return 0;
}
