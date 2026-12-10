// drive: an endless procedural driving game on engine_sim's engine, drivetrain and sound.
// A car with a body to suit its engine is driven along an endless generated road through rolling
// land, woods and fields: engine_sim's drivetrain gives its speed and the driven wheels' (they can
// spin), eng_game's handling (src/handling.hpp) its path, heading, slide and the tyres' grip, and the road and
// land under it load the engine. Three cameras, the engine, tyres and wind heard in stereo from where
// the camera is, a HUD, the time of day with the sun's shadows and the lamps at night, an engine
// picker, and settings kept between runs. See PLAN.md.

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
#include "src/tyresound.hpp"
#include "src/sky.hpp"
#include "src/settings.hpp"
#include "src/road.hpp"
#include "src/dynamics.hpp"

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
    bool tc = true;            // traction control
    double hour = 10.0;        // the time of day to start at
    double dayMinutes = 24.0;  // real minutes for a whole day (0: the clock stands still)
    bool shadows = true;
    double volume = 1.0;       // the master volume, 0 .. 2
    bool noSettings = false;   // neither read nor write the settings file
    std::string then;          // scripted runs: change to this engine (id[:variant]) halfway through
    bool menu = false;         // scripted runs: open the engine picker
    bool reverse = false;      // scripted runs: select reverse at the start
    double lift = -1.0;        // scripted runs: let go of the throttle after this many s (--throttle)
    double steerAfter = -1.0, steerThen = 0.0;  // scripted runs: after this many s, hold the steering here
    bool manualSteer = false;  // eng: full lock at any speed instead of the assisted steering
    bool esc = true;           // eng: stability control
    bool wheelieControl = true;  // bikes: engine_sim's wheelie control (B)
};

const char *SOUND_MODES[] = {"mono", "stereo", "muted"};

void usage(std::FILE *out) {
    std::fputs(std::string(
                 "usage: drive [--engine-type id] [--variant name] [--engine-sim dir] [--mute] [--start] [--frames n]\n             [--throttle 0..1] [--screenshot file.png] [--seed n] [--trace] [--trace-period s]\n             [--autosteer] [--steer -1..1] [--camera chase|bonnet|orbit]\n"
                 "             [--units metric|imperial] [--sound mono|stereo] [--no-hud]\n"
                 "             [--no-tc] [--time hh:mm] [--day-minutes m] [--no-shadows] [--no-settings]\n"
                 "             [--then id[:variant]] [--menu] [--reverse] [--lift s] [--steer-after s x]   (scripted: change engine halfway, show the picker, R)\n"
                 "             [--manual-steer] [--no-esc] [--no-wheelie-control]\n"
                 "       drive --list | --selftest [--seed n]\n"
                 "keys:  W throttle   S brake   A/D steer (or the arrows)   Space starter\n"
                 "       C clutch   E/Q gear up/down   T automatic/manual   Z sport (auto) or NORMAL/DCT (manual)\n"
                 "       P autosteer   R back on the road   Backspace restart the engine   I ignition\n"
                 "       V camera (orbit: drag with the mouse, wheel to zoom)   M sound: stereo, muted, mono\n"
                 "       U km/h or mph   H HUD   K leveller   O speaker voicing   X traction control\n"
                 "       Y stability control   L assisted/manual steering   B wheelie control (bikes)\n"
                 "       N an hour later (Shift+N earlier)   G shadows   - and = volume   Tab engines   Esc quit\n"
                 "settings: kept in " + settings::path() + " (not for --frames runs)\n").c_str(), out);
}

// the settings file's values over the defaults (the command line goes over both)
options fromSettings(const std::map<std::string, std::string> &kv) {
    options o;
    auto get = [&](const char *k, auto apply) {
        auto it = kv.find(k);
        if (it == kv.end()) return;
        try {
            apply(it->second);
        } catch (const std::exception &) {
            std::fprintf(stderr, "drive: ignoring the setting %s = %s\n", k, it->second.c_str());
        }
    };
    get("engine", [&](const std::string &v) { o.engineType = v; });
    get("variant", [&](const std::string &v) { o.variant = v; });
    get("units", [&](const std::string &v) { o.imperial = v == "imperial"; });
    get("camera", [&](const std::string &v) { o.camera = v == "bonnet" ? 1 : v == "orbit" ? 2 : 0; });
    get("sound", [&](const std::string &v) { o.soundMode = v == "mono" ? 0 : v == "muted" ? 2 : 1; });
    get("hud", [&](const std::string &v) { o.hud = v != "off"; });
    get("traction-control", [&](const std::string &v) { o.tc = v != "off"; });
    get("shadows", [&](const std::string &v) { o.shadows = v != "off"; });
    get("volume", [&](const std::string &v) { o.volume = std::clamp(std::stod(v), 0.0, 2.0); });
    get("time", [&](const std::string &v) { o.hour = std::fmod(std::fmod(std::stod(v), 24.0) + 24.0, 24.0); });
    get("day-minutes", [&](const std::string &v) { o.dayMinutes = std::max(0.0, std::stod(v)); });
    get("steering", [&](const std::string &v) { o.manualSteer = v == "manual"; });
    get("stability-control", [&](const std::string &v) { o.esc = v != "off"; });
    get("wheelie-control", [&](const std::string &v) { o.wheelieControl = v != "off"; });
    return o;
}

options parseArgs(int argc, char **argv, options o = {}) {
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
        else if (a == "--no-tc") o.tc = false;
        else if (a == "--time") {
            std::string t = next();
            auto colon = t.find(':');
            o.hour = std::stod(t.substr(0, colon)) + (colon == std::string::npos ? 0.0 : std::stod(t.substr(colon + 1)) / 60.0);
            o.hour = std::fmod(std::fmod(o.hour, 24.0) + 24.0, 24.0);
        } else if (a == "--day-minutes") o.dayMinutes = std::max(0.0, std::stod(next()));
        else if (a == "--no-shadows") o.shadows = false;
        else if (a == "--no-settings") o.noSettings = true;
        else if (a == "--then") o.then = next();
        else if (a == "--menu") o.menu = true;
        else if (a == "--reverse") o.reverse = true;
        else if (a == "--lift") o.lift = std::stod(next());
        else if (a == "--manual-steer") o.manualSteer = true;
        else if (a == "--no-esc") o.esc = false;
        else if (a == "--no-wheelie-control") o.wheelieControl = false;
        else if (a == "--steer-after") {
            o.steerAfter = std::stod(next());
            o.steerThen = std::clamp(std::stod(next()), -1.0, 1.0);
        }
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
    std::setvbuf(stdout, nullptr, _IOLBF, 0);  // lines out as they come, even into a pipe
    options opt;
    try {
        opt = parseArgs(argc, argv);
        // a game run: the settings file under the command line
        if (opt.frames == 0 && !opt.selftest && !opt.list && !opt.noSettings) opt = parseArgs(argc, argv, fromSettings(settings::load(settings::path())));
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        usage(stderr);
        return 1;
    }
    if (opt.selftest) return road::selfTest(opt.seed, 50.0);
    const bool keepSettings = opt.frames == 0 && !opt.noSettings;
    if (opt.list) {
        for (const engineType *t : engineTypes()) {
            std::printf("  %-12s %s\n", t->id, t->summary);
            for (const engineVariant &v : t->variants) std::printf("  %-12s   --variant %s\n", "", v.name);
        }
        return 0;
    }

    // the engine: type, variant, mesh, simulation, its car's body, and its sound placed in the car.
    // setupEngine does it all, at the start and again when the picker (Tab) changes engine
    const engineType *type = nullptr;
    std::string typeId, variantName;  // what is running, as the settings name it
    engineModel eng;
    engineSim sim;
    exhaustLayout soundLayout;
    carShape shape;
    double theta0 = 0.0;
    bool wheelieControl = opt.wheelieControl;  // a bike's (engine_sim's): kept across a change of engine
    double fullBrakeDecel = 8.0;  // the car's brakes on full grip (engine_sim's figure); the chassis gives less in a corner
    std::unique_ptr<engineSound> snd;
    cameraRig cam;
    auto setupEngine = [&](const engineType &t) -> bool {
        engineModel e;
        try {
            validateDrivetrain(t.drive());
            e = loadEngine(opt.engineSimDir + "/" + t.meshFile);
        } catch (const std::exception &ex) {
            std::fprintf(stderr, "%s: %s\n(build engine_sim's meshes: make -C %s)\n", t.name, ex.what(), opt.engineSimDir.c_str());
            return false;
        }
        eng = std::move(e);
        theta0 = eng.cyls[0].theta0;
        sim = engineSim();
        setupSim(sim, eng, t, theta0);
        applyCalibrationEnv(sim.P);
        sim.P.turbo.bov = true;  // engine_sim's default (--bov yes)
        // the driven wheels slip: engine_sim's drivetrain gives them their own speed, the chassis the grip
        sim.drive.tyreSlip = true;
        sim.drive.vWheel = sim.drive.v;
        sim.drive.wheelieControl = wheelieControl;
        fullBrakeDecel = sim.drive.P.brakeDecel;
        shape = shapeFor(t, sim.drive.P);
        // sound. In stereo each source sits where it is in the car (car space in mm: x right, y up, z
        // back), heard from the camera: the tailpipes at the back pointing backwards, the intake above
        // the engine, the block, the turbo beside it. From the chase camera at rest every source plays
        // at its mono level, so stereo there sounds like the mono mix, placed
        soundLayout = t.exhaust ? t.exhaust(eng) : exhaustLayout();
        snd = std::make_unique<engineSound>(1.0 / PHYS_DT, sim, t.exhaust ? &soundLayout : nullptr);
        auto mm = [](vec3 v) { return v * 1000.f; };
        vec3 en = shape.enginePos(), tail = shape.tailpipe();
        snd->space = spatialMixer();
        snd->space.init(snd->fs);
        snd->space.add(spatialMixer::EXHAUST, mm(tail), {0.f, 0.f, 1.f}, 1.0);
        snd->space.add(spatialMixer::INTAKE, mm(en + vec3{0.f, 0.25f, 0.f}), {}, 1.0);
        snd->space.add(spatialMixer::BLOCK, mm(en), {}, 1.0);
        snd->space.add(spatialMixer::TURBO, mm(en + vec3{0.35f, 0.1f, 0.f}), {}, 1.0);
        listenerPose ref;
        ref.eye = mm(cam.chaseReference());
        ref.right = {1.f, 0.f, 0.f};
        snd->calibrateListener(ref);
        snd->setListener(ref);
        type = &t;
        return true;
    };
    {
        const engineType *t = findEngineType(opt.engineType);
        if (!t) {
            std::fprintf(stderr, "unknown engine type \"%s\" (drive --list)\n", opt.engineType.c_str());
            return 1;
        }
        typeId = t->id;
        if (!opt.variant.empty()) {
            const engineType *v = findVariant(*t, opt.variant);
            if (!v) {
                std::fprintf(stderr, "the %s has no version \"%s\" (drive --list)\n", t->name, opt.variant.c_str());
                return 1;
            }
            t = v;
            variantName = opt.variant;
        }
        if (!setupEngine(*t)) return 1;
    }
    // what the picker offers: every engine (cars and bikes) and each of its versions
    struct pick {
        const engineType *t;
        std::string id, variant, label;
    };
    std::vector<pick> picks;
    for (const engineType *t : engineTypes()) {
        picks.push_back({t, t->id, "", t->summary});
        for (const engineVariant &v : t->variants) picks.push_back({&v.type(), t->id, v.name, std::string("  ") + v.name + " version"});
    }
    int soundMode = opt.soundMode;
    std::unique_ptr<engineAudio> audio;
    double volume = opt.volume;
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
        std::printf("drive: %s, OpenGL %u.%u %s (%s)\n", type->name, got.majorVersion, got.minorVersion,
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
        if (haveFont) hud.init();
    } catch (const std::exception &ex) {
        std::fprintf(stderr, "%s\n", ex.what());
        return 1;
    }
    // the road, and the car on it: in the right-hand lane, 20 m along
    road rd(opt.seed);
    vehicle body;
    body.eng.manualSteer = opt.manualSteer;
    body.eng.stabilityControl = opt.esc;
    // the car's body and the chassis's measures, from the shape (again after a change of engine)
    auto fitCar = [&]() {
        car.init(shape);
        carLayout c;
        c.wheelbase = shape.wheelbase;
        c.weightFront = shape.weightFront;
        c.driveFront = shape.driveFront;
        c.grip = shape.grip;
        c.downforce = shape.downforce;
        c.bike = shape.bike;
        c.wheelieLift = sim.drive.P.wheelieAccel;
        engGameChassis(typeId, c);
        body.fit(c);
        cam.bonnetEye = shape.bonnetEye();
    };
    fitCar();
    bool &tractionControl = body.tractionControl;
    tractionControl = opt.tc;
    double hours = opt.hour;  // the time of day
    ren.shadows = opt.shadows;
    tyreSound tyres(1.0 / PHYS_DT);
    double rollFront = 0.0, rollRear = 0.0;  // the wheels' spin angles
    rd.update(20.0);
    body.placeOnRoad(rd, 20.0, road::LANE * 0.5);
    cam.snap(static_cast<float>(body.yaw));
    cam.current = static_cast<cameraRig::mode>(opt.camera);
    bool dragging = false;
    // the engine picker (Tab), and a line of news on the HUD for a moment (volume, toggles)
    bool menuOpen = false;
    int menuSel = 0;
    double autoStartUntil = 0.0;  // after a change of engine it cranks itself until this sim time
    std::string note;
    double noteUntil = 0.0, wallClock = 0.0;
    auto say = [&](const std::string &m) {
        note = m;
        noteUntil = wallClock + 2.0;
    };
    auto saveSettings = [&]() {
        if (!keepSettings) return;
        const char *cams[] = {"chase", "bonnet", "orbit"};
        char vol[32], hr[32], dm[32];
        std::snprintf(vol, sizeof vol, "%.2f", volume);
        std::snprintf(hr, sizeof hr, "%.2f", hours);
        std::snprintf(dm, sizeof dm, "%g", opt.dayMinutes);
        std::map<std::string, std::string> kv = {
            {"engine", typeId}, {"variant", variantName}, {"units", imperial ? "imperial" : "metric"},
            {"camera", cams[cam.current]}, {"sound", SOUND_MODES[soundMode]}, {"hud", showHud ? "on" : "off"},
            {"traction-control", tractionControl ? "on" : "off"}, {"shadows", ren.shadows ? "on" : "off"},
            {"volume", vol}, {"time", hr}, {"day-minutes", dm},
            {"steering", body.eng.manualSteer ? "manual" : "assisted"},
            {"stability-control", body.eng.stabilityControl ? "on" : "off"},
            {"wheelie-control", wheelieControl ? "on" : "off"},
        };
        if (!settings::save(settings::path(), kv)) std::fprintf(stderr, "drive: cannot write %s\n", settings::path().c_str());
    };
    // change engine: the car stays where it is, stopped, and the new engine cranks itself
    auto switchEngine = [&](const pick &p) {
        if (!setupEngine(*p.t)) {
            say(std::string("cannot load ") + p.t->name);
            return;
        }
        typeId = p.id;
        variantName = p.variant;
        fitCar();
        body.stop();
        autoStartUntil = 1.2;
        say(std::string(type->name) + (variantName.empty() ? "" : " (" + variantName + ")"));
        saveSettings();
    };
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
    bool bikeClutchLaunch = false;  // a bike in manual: the auto clutch is letting out to pull away
    const int CHASSIS_EVERY = 40;  // engine steps per chassis step: 1 kHz
    int engineSteps = 0;
    double steerInput = 0.0;

    // speed over the ground: engine_sim's drive.v runs along the car's path
    auto groundSpeed = [&]() { return std::fabs(sim.drive.v); };
    if (audio) audio->muted = soundMode == 2;
    sf::Clock clock, titleClock;
    double physAccum = 0.0;
    double physTime = 0.0;  // s of wall time spent stepping the engine, for the title's load figure
    double frameTime = 0.0;
    double runTime = 0.0;  // s of simulated time since the start (scripted runs)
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
            else if (const auto *k = e->getIf<sf::Event::KeyPressed>(); k && menuOpen) {
                // the picker has the keys while it is open
                const int n = static_cast<int>(picks.size());
                if (k->code == K::Up || k->code == K::W) menuSel = (menuSel + n - 1) % n;
                else if (k->code == K::Down || k->code == K::S) menuSel = (menuSel + 1) % n;
                else if (k->code == K::Enter || k->code == K::Space) {
                    menuOpen = false;
                    switchEngine(picks[static_cast<std::size_t>(menuSel)]);
                } else if (k->code == K::Tab || k->code == K::Escape) menuOpen = false;
            } else if (const auto *k = e->getIf<sf::Event::KeyPressed>()) {
                setKey(k->code, true);
                switch (k->code) {
                case K::Escape: window.close(); break;
                case K::Tab:
                    menuOpen = true;
                    for (std::size_t i = 0; i < picks.size(); i++)
                        if (picks[i].id == typeId && picks[i].variant == variantName) menuSel = static_cast<int>(i);
                    keys.fill(false);
                    break;
                case K::Hyphen:
                case K::Equal: {
                    volume = std::clamp(volume + (k->code == K::Equal ? 0.1 : -0.1), 0.0, 2.0);
                    char b[32];
                    std::snprintf(b, sizeof b, "volume %.0f %%", volume * 100.0);
                    say(b);
                    break;
                }
                case K::E: sim.drive.requestShift(+1, sim.time); break;
                case K::Q: sim.drive.requestShift(-1, sim.time); break;
                case K::T: {
                    const bool toManual = sim.drive.automatic;
                    sim.drive.setAutomatic(!sim.drive.automatic, sim.rpm(), sim.time);
                    // a bike's manual starts in neutral; on the move that leaves it coasting, so it keeps
                    // the gear that suits the road speed (eng_game's)
                    if (toManual && type->bike && std::fabs(sim.drive.v) > 1.0) {
                        sim.drive.gear = sim.drive.targetGear = sim.drive.pickGear();
                        sim.drive.clutch = 1.0;
                    }
                    bikeClutchLaunch = false;
                    break;
                }
                case K::B:
                    if (!type->bike) {
                        say("wheelie control: bikes only");
                        break;
                    }
                    wheelieControl = sim.drive.wheelieControl = !wheelieControl;
                    say(sim.drive.P.wheelieAccel <= 0.0 ? "this bike has no wheelie control"
                        : wheelieControl ? "wheelie control on" : "wheelie control off");
                    break;
                case K::Z: sim.drive.toggleMode(sim.time); break;
                case K::I: sim.ignition = !sim.ignition; break;
                case K::R: {  // back on the road: the nearest point of the right-hand lane, heading along it
                    double s = body.s;
                    body.placeOnRoad(rd, s, road::LANE * 0.5);
                    cam.snap(static_cast<float>(body.yaw));
                    break;
                }
                case K::Backspace:  // the engine from cold, the car where it is
                    sim.reset(theta0);
                    sim.ignition = true;
                    break;
                case K::P: autosteer = !autosteer; break;
                case K::X:
                    tractionControl = !tractionControl;
                    say(tractionControl ? "traction control on" : "traction control off");
                    break;
                case K::N: hours = std::fmod(hours + (k->shift ? 23.0 : 1.0), 24.0); break;
                case K::Y:
                    body.eng.stabilityControl = !body.eng.stabilityControl;
                    say(body.eng.stabilityControl ? "stability control on" : "stability control off");
                    break;
                case K::L:
                    body.eng.manualSteer = !body.eng.manualSteer;
                    say(body.eng.manualSteer ? "manual steering: full lock at any speed" : "assisted steering");
                    break;
                case K::G:
                    ren.shadows = !ren.shadows;
                    say(ren.shadows ? "shadows on" : "shadows off");
                    break;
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
        wallClock += wall;
        // scripted runs (--frames) step a fixed 1/60 s a frame: repeatable, and independent of vsync,
        // which macOS does not apply to a window that is not on screen
        double dt = opt.frames > 0 ? 1.0 / 60.0 : std::min(wall, 1.0 / 30.0);
        frameTime += dt;
        runTime += dt;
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

        // scripted: the picker on screen, a change of engine halfway through
        if (opt.reverse && frame == 5) sim.drive.requestShift(-1, sim.time);  // after the start, standing still
        if (opt.menu && frame == 0) {
            menuOpen = true;
            menuSel = 3;
        }
        if (!opt.then.empty() && opt.frames > 0 && frame == opt.frames / 2) {
            std::string id = opt.then, var;
            if (auto c = id.find(':'); c != std::string::npos) {
                var = id.substr(c + 1);
                id = id.substr(0, c);
            }
            for (const pick &p : picks)
                if (p.id == id && p.variant == var) switchEngine(p);
        }

        // held controls, only while the window has focus
        bool focus = window.hasFocus();
        auto held = [&](K key) {
            auto i = static_cast<unsigned>(key);
            return focus && !menuOpen && i < sf::Keyboard::KeyCount && keys[i];
        };
        sim.starter = held(K::Space) || (opt.start && frame < 60) || sim.time < autoStartUntil;
        sim.pedalTarget = opt.throttle >= 0.0 ? (opt.lift >= 0.0 && runTime >= opt.lift ? 0.0 : opt.throttle)
                                              : held(K::W) || held(K::Up) ? 1.0 : 0.0;
        sim.drive.brake = held(K::S) || held(K::Down);
        sim.drive.clutchPedal = held(K::C);
        if (type->bike) {
            // wheelie control also watches the pitch (as a real one's IMU does): engine_sim's trims the
            // drive to the lift's threshold, which in 1st cannot stop a front already coming up
            if (sim.drive.wheelieOn() && body.wheelie > 0.01) sim.pedalTarget *= std::clamp(1.0 - (body.wheelie - 0.01) * 12.0, 0.0, 1.0);
            // in manual the rider works the lever for you at low speed (eng_game's): in when stopped or
            // rolling off, out once the revs are up, in again before a stall, and down to 1st when stopped
            if (!sim.drive.automatic && sim.drive.gear != 0) {
                const double rpm = sim.rpm(), idle = sim.P.idleRpm;
                bool in;
                if (std::fabs(sim.drive.v) < 3.0) {
                    if (sim.pedalTarget < 0.05) bikeClutchLaunch = false;
                    else if (!bikeClutchLaunch && rpm > idle + 1800.0) bikeClutchLaunch = true;
                    if (bikeClutchLaunch && rpm < idle + 400.0) bikeClutchLaunch = false;
                    in = !bikeClutchLaunch;
                } else {
                    bikeClutchLaunch = false;
                    in = sim.pedalTarget < 0.05 && rpm < idle * 1.15;
                }
                if (in && !sim.drive.clutchPedal && sim.drive.gear > 1 && std::fabs(sim.drive.v) < 0.5 && sim.drive.clutch < 0.1 && sim.drive.qsPhase == 0)
                    sim.drive.gear = sim.drive.targetGear = 1;
                sim.drive.clutchPedal = sim.drive.clutchPedal || in;
            } else {
                bikeClutchLaunch = false;
            }
        }

        // steering: the keys, a held value, or the autosteer's pure pursuit of a point in the lane ahead
        if (autosteer) {
            double u = std::max(sim.drive.v, 1.0);
            double look = std::clamp(u * 1.1, 10.0, 60.0);
            roadSample t = rd.at(body.s + look);
            // the lane's middle, aimed a little past it on the other side of any drift (pursuit alone
            // runs wide at speed)
            double aim = road::LANE * 0.5 - 0.6 * std::clamp(body.lateral - road::LANE * 0.5, -2.0, 2.0);
            double tx = t.x + aim * std::cos(t.heading), tz = t.z - aim * std::sin(t.heading);
            double dx = tx - body.x, dz = tz - body.z;
            // angle to the target from the heading, > 0 to the left
            // (from the path's direction, which the body may be off while it slides)
            double ang = std::remainder(std::atan2(-dx, -dz) - body.pathYaw, 2.0 * PI);
            double kappa = 2.0 * std::sin(ang) / std::hypot(dx, dz);
            // the geometry's angle, plus the understeer's for the cornering this asks for
            double want = std::atan(kappa * body.wheelbase()) * 1.15 + body.understeer() * u * u * kappa / 9.81;
            double lock = body.lockAt(u);
            steerInput = std::clamp(want / lock, -1.0, 1.0);
            // a bike's keys ask for a rate of turn: the curve's, at this speed
            if (body.bike()) steerInput = std::clamp(kappa * u / std::max(body.bikeTurnMax(u), 0.05), -1.0, 1.0);

            // and a speed limit for the curves ahead: at each point within braking distance, the speed
            // its curve allows (CORNER_G of grip) plus what braking at BRAKE_G gains on the way there
            // (planned with margin: braking in a corner gets only the grip the cornering leaves)
            const double CORNER_G = 0.45 * 9.81 * body.gripScale(), BRAKE_G = 3.5;
            double reach = u * u / (2.0 * BRAKE_G) + 40.0, allowed = 1e9;
            for (double d = 0.0; d <= reach; d += 5.0) {
                double k = std::fabs(rd.at(body.s + d).k);
                double vCurve = k > 1e-6 ? std::sqrt(CORNER_G / k) : 1e9;
                allowed = std::min(allowed, std::sqrt(vCurve * vCurve + 2.0 * BRAKE_G * d));
            }
            if (sim.drive.v > allowed) sim.pedalTarget = 0.0;
            // and it eases off a slide rather than steering into the grass
            if (std::fabs(body.slipRear) > 0.12 && sim.drive.v > 8.0) sim.pedalTarget = std::min(sim.pedalTarget, 0.3);
            if (sim.drive.v > allowed + 0.5) sim.drive.brake = true;
        } else if (std::fabs(opt.steer) <= 1.0) {
            steerInput = opt.steerAfter >= 0.0 && runTime >= opt.steerAfter ? opt.steerThen : opt.steer;
        } else {
            steerInput = (held(K::A) || held(K::Left) ? 1.0 : 0.0) - (held(K::D) || held(K::Right) ? 1.0 : 0.0);
        }

        // the road ahead of the car
        rd.update(body.s);

        // the engine at its fixed 40 kHz step, each step one sound sample; the chassis every 40th
        sf::Clock physClock;
        physAccum += dt;
        if (audio) snd->setListener(listener);
        while (physAccum >= PHYS_DT) {
            if (engineSteps++ % CHASSIS_EVERY == 0) {
                const double cdt = CHASSIS_EVERY * PHYS_DT;
                body.step(cdt, sim, steerInput, rd, fullBrakeDecel);
                if (body.loopedOut) {
                    body.loopedOut = false;
                    say("LOOPED IT!");
                }
                double slip = sim.drive.slipRatio();
                tyres.set(sim.drive.v, body.slipFront, body.slipRear, slip, static_cast<int>(body.ground));
            }
            sim.step(PHYS_DT);
            float smp = snd->sample(sim);
            float road = tyres.sample();
            if (audio) {
                // the stereo mix runs in every mode, so switching to it plays no stale sound
                audioFrame f;
                snd->stereo(f.l, f.r);
                if (soundMode != 1) f = audioFrame{smp, smp};
                f.l = (f.l + road) * static_cast<float>(volume);
                f.r = (f.r + road) * static_cast<float>(volume);
                audio->ring.push(f);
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
        // a bike leans into the turn (its own lean, not the car's roll) and wheelies about the rear patch
        const float zRear = shape.rearAxleZ(), wheelieA = static_cast<float>(body.wheelie);
        const mat4 bodyTurn = shape.bike ? rotateY(carYaw) * rotateX(static_cast<float>(pitchS.x)) * rotateZ(static_cast<float>(body.lean)) *
                                               translate({0.f, 0.f, zRear}) * rotateX(wheelieA) * translate({0.f, 0.f, -zRear})
                                         : rotateY(carYaw) * rotateX(static_cast<float>(pitchS.x)) * rotateZ(static_cast<float>(rollS.x));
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
        // the time of day: the clock runs at 24 h per dayMinutes, the sky, light and lamps follow it
        if (opt.dayMinutes > 0.0) hours = std::fmod(hours + dt * 24.0 / (opt.dayMinutes * 60.0), 24.0);
        const timeOfDay tod = skyAt(hours);
        ren.air = tod.air;
        ren.air.night = tod.night;
        const mat4 carModelMat = translate(toFloat(carPos - view.origin)) * bodyTurn;
        if (tod.lampsOn) {
            for (int side = 0; side < 2; side++) ren.air.lampPos[side] = transformPoint(carModelMat, shape.lampPos(side));
            ren.air.lampDir = normalize(transformPoint(bodyTurn, {0.f, -0.07f, -1.f}));
            ren.air.lampPower = 3.2f;
            ren.air.glow = 1.0f + 2.5f * tod.night;
        } else {
            ren.air.lampPower = 0.f;
            ren.air.glow = 0.f;
        }

        // the wheels' spin: a driven axle at the driven wheels' speed, the others at the car's
        const double R = sim.drive.P.wheelRadius;
        rollFront = std::fmod(rollFront + (shape.driveFront > 0.f ? sim.drive.vWheel : sim.drive.v) / R * dt, 2.0 * PI);
        rollRear = std::fmod(rollRear + (shape.driveFront < 1.f ? sim.drive.vWheel : sim.drive.v) / R * dt, 2.0 * PI);
        vec3 wheelAt[4];
        {
            const double c = std::cos(body.yaw), sn = std::sin(body.yaw);
            for (int k = 0; k < 4; k++) {
                vec3 m = car.wheelMount(k);
                // car space to world: x along (cos, 0, -sin), z along (sin, 0, cos)
                dvec3 w = {body.x + m.x * c + m.z * sn, wheelGround[k] + shape.wheelRadius, body.z - m.x * sn + m.z * c};
                wheelAt[k] = toFloat(w - view.origin);
            }
        }
        const float groundBank = static_cast<float>(std::atan((0.5 * (wheelGround[1] + wheelGround[3]) - 0.5 * (wheelGround[0] + wheelGround[2])) / shape.track));
        auto drawCar = [&]() {
            if (shape.bike) {
                car.drawBike(ren, carModelMat, static_cast<float>(rollFront), static_cast<float>(rollRear), static_cast<float>(body.steer));
                return;
            }
            car.draw(ren, carModelMat, wheelAt, rotateY(carYaw) * rotateZ(groundBank), static_cast<float>(rollFront),
                     static_cast<float>(rollRear), static_cast<float>(body.steer));
        };
        // the sun's shadows: the posts (the scenery the renderer draws itself); the car's is a box below
        if (ren.beginShadows(view, rd)) {
            for (const road::chunk &c : rd.meshes()) ren.drawMesh(c.mesh, translate(toFloat(c.anchor - view.origin)));
            ren.endShadows();
        }
        ren.begin(view, rd);
        for (const road::chunk &c : rd.meshes()) ren.drawRoad(c.mesh, translate(toFloat(c.anchor - view.origin)));
        // the car's shadow: a simple flat shape on the ground. The car taken as a box, its shadow
        // reaches from its footprint to that footprint thrown away from the sun by the roof's height
        // (longer the lower the sun, at most 2.5 car lengths): the outline round both. Darker in
        // sunshine; at night (no sun) just the footprint, faint
        {
            const vec3 sun = ren.air.sunDir;
            const float sunUp = std::clamp(std::max({ren.air.sunColour.x, ren.air.sunColour.y, ren.air.sunColour.z}), 0.f, 1.f);
            const float roof = shape.height * 0.9f;
            float throwLen = sun.y > 0.03f ? std::min(roof / sun.y * std::sqrt(1.f - sun.y * sun.y), 2.5f * shape.length) : 0.f;
            vec3 flat = std::hypot(sun.x, sun.z) > 1e-4f ? normalize(vec3{sun.x, 0.f, sun.z}) : vec3{0.f, 0.f, 0.f};
            const double sx = -flat.x * throwLen * sunUp, sz = -flat.z * throwLen * sunUp;
            const double c = std::cos(body.yaw), sn = std::sin(body.yaw);
            const float hw = shape.width * 0.5f + 0.05f, fz = shape.frontZ() - 0.05f, rz = shape.frontZ() + shape.length + 0.05f;
            const vec3 local[4] = {{-hw, 0.f, fz}, {hw, 0.f, fz}, {hw, 0.f, rz}, {-hw, 0.f, rz}};
            // the footprint and its throw in world (x, z): car space x along (cos, 0, -sin), z along (sin, 0, cos)
            std::vector<std::pair<double, double>> pts;
            for (int k = 0; k < 4; k++) {
                double wx = body.x + local[k].x * c + local[k].z * sn, wz = body.z - local[k].x * sn + local[k].z * c;
                pts.push_back({wx, wz});
                pts.push_back({wx + sx, wz + sz});
            }
            // the outline round them (monotone chain convex hull)
            std::sort(pts.begin(), pts.end());
            auto cross2 = [](const auto &o, const auto &a, const auto &b) {
                return (a.first - o.first) * (b.second - o.second) - (a.second - o.second) * (b.first - o.first);
            };
            std::vector<std::pair<double, double>> hull;
            for (int pass = 0; pass < 2; pass++) {
                const std::size_t base = hull.size();
                for (std::size_t i = 0; i < pts.size(); i++) {
                    const auto &p = pass == 0 ? pts[i] : pts[pts.size() - 1 - i];
                    while (hull.size() >= base + 2 && cross2(hull[hull.size() - 2], hull.back(), p) <= 0.0) hull.pop_back();
                    hull.push_back(p);
                }
                hull.pop_back();  // each half's last point starts the other
            }
            std::vector<vec3> outline;
            for (const auto &[wx, wz] : hull) {
                roadPoint rp = rd.closest(wx, wz, body.s, 30.0);
                double wy = rp.y + 0.02;  // the ground (or road) there, just above it
                outline.push_back(toFloat(dvec3{wx, wy, wz} - view.origin));
            }
            ren.drawGroundShape(outline, 0.25f + 0.30f * sunUp);
        }
        drawCar();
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
            hud.rect(12.f, 12.f, std::max(hud.width(hudLayer::MEDIUM, type->label), hud.width(hudLayer::SMALL, buf)) + 24.f, 66.f, panel);
            hud.text(24.f, 40.f, hudLayer::MEDIUM, type->label, white);
            hud.text(24.f, 64.f, hudLayer::SMALL, buf, dim);
            {
                int hh = static_cast<int>(hours), mi = static_cast<int>((hours - hh) * 60.0);
                std::snprintf(buf, sizeof buf, "%02d:%02d   %.0f fps", hh, mi, fps);
            }
            hud.text(W - 16.f, 30.f, hudLayer::SMALL, buf, dim, 1.f);
            float ry = 52.f;
            if (autosteer) {
                hud.text(W - 16.f, ry, hudLayer::SMALL, "AUTOSTEER (P)", amber, 1.f);
                ry += 22.f;
            }
            auto status = [&](const char *t, rgba c) {
                hud.text(W - 16.f, ry, hudLayer::SMALL, t, c, 1.f);
                ry += 22.f;
            };
            if (!tractionControl) status("TC OFF (X)", red);
            else if (body.tcActing()) status("TC", amber);
            if (type->bike) {
                if (sim.drive.P.wheelieAccel > 0.0 && !wheelieControl) status("WHEELIE CONTROL OFF (B)", red);
                if (body.wheelie > 0.05) {
                    char w[48];
                    std::snprintf(w, sizeof w, "WHEELIE %.0f deg", body.wheelie * 180.0 / PI);
                    status(w, amber);
                }
            } else {
                if (!body.eng.stabilityControl) status("ESC OFF (Y)", red);
                else if (body.escActing()) status("ESC", amber);
                if (body.eng.manualSteer) status("MANUAL STEERING (L)", dim);
            }
            if (wallClock < noteUntil) hud.text(W * 0.5f, H * 0.22f, hudLayer::MEDIUM, note, white, 0.5f);
            if (sim.rpm() < 100.0 && !sim.starter && !menuOpen) hud.text(W * 0.5f, H * 0.32f, hudLayer::MEDIUM, "hold Space to start the engine", white, 0.5f);
            // bottom left: speed and distance
            const double speed = groundSpeed() * (imperial ? 2.236936 : 3.6);  // over the ground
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
            // the engine picker
            if (menuOpen) {
                const int rows = std::min(16, static_cast<int>(picks.size()));
                const float rowH = 24.f, mw = std::min(W - 80.f, 760.f), mh = rowH * static_cast<float>(rows) + 70.f;
                const float mx = (W - mw) * 0.5f, my = (H - mh) * 0.5f;
                hud.rect(mx, my, mw, mh, {0.f, 0.f, 0.f, 0.78f});
                hud.text(mx + 20.f, my + 30.f, hudLayer::MEDIUM, "engine", white);
                hud.text(mx + mw - 20.f, my + 30.f, hudLayer::SMALL, "up/down, Enter to drive, Tab to close", dim, 1.f);
                int first = std::clamp(menuSel - rows / 2, 0, static_cast<int>(picks.size()) - rows);
                for (int r = 0; r < rows; r++) {
                    int i = first + r;
                    const pick &p = picks[static_cast<std::size_t>(i)];
                    float y = my + 62.f + rowH * static_cast<float>(r);
                    bool sel = i == menuSel, current = p.id == typeId && p.variant == variantName;
                    if (sel) hud.rect(mx + 10.f, y - 17.f, mw - 20.f, rowH, {1.f, 1.f, 1.f, 0.14f});
                    std::string line = (p.variant.empty() ? std::string(p.id) + "   " : std::string("")) + p.label;
                    while (line.size() > 4 && hud.width(hudLayer::SMALL, line) > mw - 60.f) line = line.substr(0, line.size() - 4) + "...";
                    hud.text(mx + 24.f, y, hudLayer::SMALL, line, current ? amber : sel ? white : dim);
                }
            }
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
                          type->name, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.automatic ? " auto" : "",
                          groundSpeed() * (imperial ? 2.236936 : 3.6), imperial ? "mph" : "km/h", fps, load);
            window.setTitle(title);
            titleClock.restart();
            physTime = frameTime = 0.0;
        }

        if (opt.trace && std::floor(sim.time / opt.tracePeriod) > std::floor((sim.time - dt) / opt.tracePeriod)) {
            const roadSample h = rd.at(body.s);
            const char *ground = body.ground == surface::asphalt ? "asphalt" : body.ground == surface::gravel ? "gravel" : "grass";
            std::printf("t %5.1f s  s %7.0f m  %5.1f km/h  %5.0f rpm  gear %s  grade %+5.1f %%  radius %6s  lat %+6.2f m  "
                        "steer %+5.1f deg  ay %4.1f  slip %+5.1f deg  yaw %+6.1f deg/s  vlat %+5.1f  spin %+5.2f  tc %.2f  drag %5.0f N  %s%s\n",
                        sim.time, body.s, sim.drive.v * 3.6, sim.rpm(), gearName(sim.drive).c_str(), sim.drive.grade * 100.0,
                        std::fabs(h.k) > 1e-6 ? std::to_string(static_cast<int>(1.0 / h.k)).c_str() : "-", body.lateral,
                        body.steer * 180.0 / PI, body.latAccel,
                        body.sideslip * 180.0 / PI,
                        body.yawRate * 180.0 / PI, body.vLat, sim.drive.slipRatio(), body.tcGain,
                        sim.drive.extraResist, ground,
                        type->bike ? ("  wheelie " + std::to_string(static_cast<int>(body.wheelie * 180.0 / PI))).c_str() : "");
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
    saveSettings();
    return 0;
}
