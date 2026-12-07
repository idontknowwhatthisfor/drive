// the sounds that are not the engine's, synthesised at the physics rate and mixed into its stream:
//   - wind: broadband noise, a band around a few hundred Hz rising with the square of the speed;
//   - the tyres on the ground: a low roar on asphalt, a crunch of random grit on gravel, a soft
//     swish and thump on grass, all rising with the speed;
//   - squeal: two narrow resonances (with a slow wobble in pitch) excited by noise, when the tyres
//     slide on asphalt: past ~5 degrees of slip angle or ~8 % of slip ratio, louder the further past.
// Levels are set against the engines' (an RS 3 cruising is ~0.04 rms): the wind and roar stay under
// the engine at speed, a hard slide stands out.
#pragma once
#include <src/sound.hpp>  // engine_sim's biquad
#include <cstdint>

class tyreSound {
public:
    explicit tyreSound(double fs = 40000.0) : fs(fs) {
        windBand = biquad::make(biquad::BANDPASS, fs, 420.0, 0.6);
        windLow = biquad::make(biquad::LOWPASS, fs, 1600.0, 0.7);
        roar = biquad::make(biquad::LOWPASS, fs, 380.0, 0.7);
        roar2 = biquad::make(biquad::LOWPASS, fs, 380.0, 0.7);
        crunch = biquad::make(biquad::BANDPASS, fs, 2600.0, 0.8);
        swish = biquad::make(biquad::BANDPASS, fs, 900.0, 0.7);
        thump = biquad::make(biquad::LOWPASS, fs, 90.0, 0.8);
        tune(900.0, 1750.0);
    }

    // the state, set at the chassis rate: speed (m/s), the axles' slip angles (rad), the driven tyres'
    // slip ratio, and the ground (0 asphalt, 1 gravel, 2 grass)
    void set(double speed, double slipFront, double slipRear, double slipRatio, int ground) {
        v = std::fabs(speed);
        surface = ground;
        double lat = std::max(std::fabs(slipFront), std::fabs(slipRear)) * 180.0 / 3.14159265358979323846;
        double sideways = std::clamp((lat - 5.0) / 6.0, 0.0, 1.0);
        double spin = std::clamp((std::fabs(slipRatio) - 0.08) / 0.25, 0.0, 1.0);
        double moving = std::clamp(std::max(v, std::fabs(slipRatio) * 10.0) / 3.0, 0.0, 1.0);
        squealWant = ground == 0 ? std::max(sideways, spin) * moving : 0.0;
    }

    float sample() {
        // smoothed levels, so nothing clicks
        const double k = 1.0 / (0.04 * fs);
        double windWant = 0.020 * std::min((v / 55.0) * (v / 55.0), 2.5);
        double roarWant = surface == 0 ? 0.010 * std::min(v / 40.0, 1.8) : 0.0;
        double gritWant = surface == 1 ? 0.030 * std::min(v / 25.0, 1.5) : 0.0;
        double grassWant = surface == 2 ? 0.025 * std::min(v / 20.0, 1.5) : 0.0;
        windLevel += (windWant - windLevel) * k;
        roarLevel += (roarWant - roarLevel) * k;
        gritLevel += (gritWant - gritLevel) * k;
        grassLevel += (grassWant - grassLevel) * k;
        squealLevel += (squealWant - squealLevel) * k * 0.5;

        double out = 0.0;
        double n = noise();
        out += windLevel * 3.3 * windLow.run(windBand.run(n));
        out += roarLevel * 6.0 * roar2.run(roar.run(noise()));
        if (gritLevel > 1e-5) {
            // grit: sparse clicks, more of them the faster
            double rate = 40.0 + 30.0 * v;
            double click = uniform() < rate / fs ? (uniform() * 2.0 - 1.0) : 0.0;
            out += gritLevel * (2.6 * crunch.run(click * 8.0) + 0.3 * crunch.run(noise() * 0.3));
        }
        if (grassLevel > 1e-5) out += grassLevel * (2.4 * swish.run(noise()) + 4.8 * thump.run(noise()));
        if (squealLevel > 1e-5) {
            // the pitch wanders a few percent, slowly
            wobblePhase += 2.0 * 3.14159265358979323846 * 3.1 / fs;
            if (++retune >= 64) {
                retune = 0;
                double w = 1.0 + 0.035 * std::sin(wobblePhase) + 0.015 * std::sin(wobblePhase * 2.7);
                tune(880.0 * w, 1720.0 * w);
            }
            double x = noise();
            out += squealLevel * 0.65 * (squeal1.run(x) * 1.0 + squeal2.run(x) * 0.6);
        }
        return static_cast<float>(out);
    }

private:
    double fs;
    biquad windBand, windLow, roar, roar2, crunch, swish, thump, squeal1, squeal2;
    double v = 0.0, squealWant = 0.0;
    int surface = 0;
    double windLevel = 0.0, roarLevel = 0.0, gritLevel = 0.0, grassLevel = 0.0, squealLevel = 0.0;
    double wobblePhase = 0.0;
    int retune = 0;
    std::uint32_t rng = 0x2545f491u;

    void tune(double f1, double f2) {
        // keep the filters' state: only the coefficients move
        biquad a = biquad::make(biquad::BANDPASS, fs, f1, 18.0), b = biquad::make(biquad::BANDPASS, fs, f2, 14.0);
        a.z1 = squeal1.z1, a.z2 = squeal1.z2, b.z1 = squeal2.z1, b.z2 = squeal2.z2;
        squeal1 = a;
        squeal2 = b;
    }
    double uniform() {
        rng ^= rng << 13;
        rng ^= rng >> 17;
        rng ^= rng << 5;
        return static_cast<double>(rng) * (1.0 / 4294967296.0);
    }
    double noise() { return uniform() * 2.0 - 1.0; }
};
