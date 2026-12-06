// drive: an endless procedural driving game on engine_sim's engine, drivetrain and sound.
// Phase 2: the car (a placeholder) follows the centre of an endless generated road over rolling land,
// at the speed engine_sim's drivetrain gives it, the road's grade loading the engine. See PLAN.md.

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
#include "src/carbox.hpp"
#include "src/road.hpp"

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
    std::uint32_t seed = 1;    // the road and the land
};

void usage(std::FILE *out) {
    std::fprintf(out,
                 "usage: drive [--engine-type id] [--variant name] [--engine-sim dir] [--mute] [--start] [--frames n]\n             [--throttle 0..1] [--screenshot file.png] [--seed n] [--trace]\n"
                 "       drive --list | --selftest [--seed n]\n"
                 "keys:  Space starter   W throttle   S brake   C clutch   E/Q gear up/down\n"
                 "       T automatic/manual   Z sport (automatic) or NORMAL/DCT (manual)   I ignition\n"
                 "       M mute   K leveller   O speaker voicing   R reset   Esc quit\n");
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
        else if (a == "--seed") o.seed = static_cast<std::uint32_t>(std::stoul(next()));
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

    // sound: mono for now; stereo from the car's pose comes with the car (phase 5)
    exhaustLayout soundLayout;
    if (type.exhaust) soundLayout = type.exhaust(eng);
    engineSound snd(1.0 / PHYS_DT, sim, type.exhaust ? &soundLayout : nullptr);
    snd.setScene(eng, type.exhaust ? &soundLayout : nullptr);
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

    worldRenderer ren;
    carBox car;
    try {
        ren.init();
        car.init(static_cast<float>(sim.drive.P.wheelRadius));
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        return 1;
    }
    // phase 2: the car rides the road's centre line, at s = sOffset + the drivetrain's distance
    road rd(opt.seed);
    const terrain::field &land = rd.terrainField();
    double sOffset = 20.0;
    auto carS = [&] { return sOffset + sim.drive.distance; };
    rd.update(carS());
    chaseCamera cam;
    cam.snap(static_cast<float>(rd.at(carS()).heading));

    sf::Clock clock, titleClock;
    double physAccum = 0.0;
    double physTime = 0.0;  // s of wall time spent stepping the engine, for the title's load figure
    double frameTime = 0.0;
    int frame = 0;
    bool muted = false;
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
            else if (const auto *k = e->getIf<sf::Event::KeyPressed>()) {
                setKey(k->code, true);
                switch (k->code) {
                case K::Escape: window.close(); break;
                case K::E: sim.drive.requestShift(+1, sim.time); break;
                case K::Q: sim.drive.requestShift(-1, sim.time); break;
                case K::T: sim.drive.setAutomatic(!sim.drive.automatic, sim.rpm(), sim.time); break;
                case K::Z: sim.drive.toggleMode(sim.time); break;
                case K::I: sim.ignition = !sim.ignition; break;
                case K::R: {  // the engine from cold, the car where it is
                    double s = carS();
                    sim.reset(THETA0);
                    sim.ignition = true;
                    sOffset = s - sim.drive.distance;
                    break;
                }
                case K::M:
                    if (audio) audio->muted = muted = !muted;
                    break;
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

        // the road ahead, and its grade under the car (over the wheelbase) loading the engine
        rd.update(carS());
        {
            const double half = car.wheelbase * 0.5;
            sim.drive.grade = (rd.at(carS() + half).y - rd.at(carS() - half).y) / (2.0 * half);
        }

        // the engine at its fixed 40 kHz step, each step one sound sample
        sf::Clock physClock;
        physAccum += dt;
        while (physAccum >= PHYS_DT) {
            sim.step(PHYS_DT);
            float smp = snd.sample(sim);
            if (audio) audio->ring.push(audioFrame{smp, smp});
            physAccum -= PHYS_DT;
        }
        physTime += physClock.getElapsedTime().asSeconds();

        // draw
        const sf::Vector2u size = window.getSize();
        glViewport(0, 0, static_cast<GLsizei>(size.x), static_cast<GLsizei>(size.y));
        const roadSample here = rd.at(carS());
        const dvec3 carPos = {here.x, here.y, here.z};
        const float carYaw = static_cast<float>(here.heading);
        // pitch from the grade, bank from the land across the car (the road follows its cross-slope)
        const float pitch = static_cast<float>(std::atan(sim.drive.grade));
        const double cx = std::cos(here.heading), cz = -std::sin(here.heading), hw = car.track * 0.5;
        const float bank = static_cast<float>(std::atan(
            (land.height(here.x + cx * hw, here.z + cz * hw) - land.height(here.x - cx * hw, here.z - cz * hw)) / car.track));
        frameView view = cam.update(carPos, carYaw, sim.drive.v, static_cast<float>(dt),
                                    static_cast<float>(size.x) / static_cast<float>(std::max(size.y, 1u)), land);
        ren.begin(view, land);
        for (const road::chunk &c : rd.meshes()) ren.drawRoad(c.mesh, translate(toFloat(c.anchor - view.origin)));
        const float roll = static_cast<float>(std::fmod(sim.drive.distance / sim.drive.P.wheelRadius, 2.0 * PI));
        car.draw(ren, toFloat(carPos - view.origin), carYaw, pitch, bank, roll);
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
            std::snprintf(title, sizeof title, "drive - %s - %4.0f rpm - %s%s - %3.0f km/h - %.2f km - %.0f fps, physics %2.0f%%%s",
                          type.name, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.automatic ? " auto" : "",
                          sim.drive.v * 3.6, sim.drive.distance / 1000.0, fps, load, muted ? " - muted" : "");
            window.setTitle(title);
            titleClock.restart();
            physTime = frameTime = 0.0;
        }

        if (opt.trace && std::floor(sim.time) > std::floor(sim.time - dt)) {
            const roadSample h = rd.at(carS());
            std::printf("t %5.1f s  s %7.0f m  %5.1f km/h  %5.0f rpm  gear %s  grade %+5.1f %%  pedal %.2f  radius %s\n",
                        sim.time, carS(), sim.drive.v * 3.6, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.grade * 100.0,
                        sim.pedal, std::fabs(h.k) > 1e-6 ? std::to_string(static_cast<int>(1.0 / h.k)).c_str() : "-");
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
