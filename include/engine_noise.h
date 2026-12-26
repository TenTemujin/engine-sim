#ifndef ATG_ENGINE_SIM_ENGINE_NOISE_H
#define ATG_ENGINE_SIM_ENGINE_NOISE_H

#include "constants.h"
#include "utilities.h"

#include <algorithm>
#include <cmath>
#include <random>
#include <string>
#include <vector>

// Two pole band pass with unity gain at its center
class Resonator {
    public:
        void set(double frequency, double q, double dt) {
            const double w = 2 * constants::pi * std::fmin(frequency * dt, 0.4);
            const double alpha = std::sin(w) / (2 * q);
            m_b = alpha / (1 + alpha);
            m_a1 = 2 * std::cos(w) / (1 + alpha);
            m_a2 = (1 - alpha) / (1 + alpha);
        }

        double f(double x) {
            const double y = m_b * (x - m_x2) + m_a1 * m_y1 - m_a2 * m_y2;
            m_x2 = m_x1; m_x1 = x;
            m_y2 = m_y1; m_y1 = y;
            return y;
        }

    protected:
        double m_b = 0, m_a1 = 0, m_a2 = 0;
        double m_x1 = 0, m_x2 = 0, m_y1 = 0, m_y2 = 0;
};

// Broadband noise of moving gas, as pressure at 1 m. The strength follows the
// flow, so the noise comes in bursts with the exhaust pulses.
class FlowNoise {
    public:
        // Noise of the open end of a pipe, sound power in W: the turbulence that
        // leaves the pipe (Lighthill's U^8 law) and the one that hits bends, edges
        // and packing on the way (dipoles, U^6 law), which wins at low speed. The
        // coefficients are typical orders of magnitude.
        static double pipePower(double velocity, double area) {
            constexpr double density = 1.2, c = 343.0, jet = 1E-5, edges = 1E-5;
            const double M = std::fmin(std::abs(velocity) / c, 1.5);
            const double M3 = M * M * M;
            return density * c * c * c * area * M3 * M3 * (edges + jet * M * M);
        }

        // Noise of the jet through a valve that is just opening, in W
        static double valvePower(double massFlow, double velocity) {
            const double M = std::fmin(std::abs(velocity) / 343.0, 1.5);
            return 0.5 * std::abs(massFlow) * velocity * velocity * 8E-6 * M * M * M;
        }

        // Call once per simulation step, dt is the time between calls of f()
        void set(double power, double frequency, double dt) {
            constexpr double q = 0.35, density = 1.2, c = 343.0;
            const double bandwidth = 0.5 * constants::pi * frequency / q;
            m_lastLevel = m_level;
            // Undo what the band pass takes from white noise
            m_level = std::sqrt(power * density * c / (4 * constants::pi))
                / std::sqrt(std::fmin(2 * bandwidth * dt, 1.0));
            m_filter.set(frequency, q, dt);
            // Turbulence loses its strength fast above the peak
            m_alpha = 1 - std::exp(-2 * constants::pi * 2 * frequency * dt);
        }

        // position goes from 0 to 1 over the simulation step
        double f(double position) {
            const double level = m_lastLevel + (m_level - m_lastLevel) * position;
            m_low0 += m_alpha * (m_filter.f(m_distribution(m_generator)) - m_low0);
            m_low1 += m_alpha * (m_low0 - m_low1);
            return level * m_low1;
        }

        void seed(unsigned seed) { m_generator.seed(seed); }

    protected:
        std::minstd_rand m_generator;
        std::uniform_real_distribution<double> m_distribution { -1.7320508, 1.7320508 };
        Resonator m_filter;
        double m_level = 0, m_lastLevel = 0;
        double m_alpha = 1, m_low0 = 0, m_low1 = 0;
};

// Turbulence rides on the exhaust pulses: the flow fluctuates by a share of
// itself, which roughens every pulse and leaves the pauses between them quiet.
class PulseTurbulence {
    public:
        void seed(unsigned seed) { m_generator.seed(seed); }

        // Eddies of the size of the pipe go by at the speed of the gas
        void set(double velocity, double diameter, double dt) {
            const double frequency = clamp(0.3 * std::abs(velocity) / diameter, 80.0, 900.0);
            m_alpha = 1 - std::exp(-2 * constants::pi * frequency * dt);
            constexpr double intensity = 0.35;
            // White noise through two poles keeps about alpha / 4 of its power
            m_gain = intensity / std::sqrt(m_alpha / 4);
        }

        double f(double pulse) {
            m_low0 += m_alpha * (m_distribution(m_generator) - m_low0);
            m_low1 += m_alpha * (m_low0 - m_low1);
            return pulse * (1 + clamp(m_gain * m_low1, -0.9, 0.9));
        }

    protected:
        std::minstd_rand m_generator;
        std::uniform_real_distribution<double> m_distribution { -1.7320508, 1.7320508 };
        double m_alpha = 1, m_gain = 0, m_low0 = 0, m_low1 = 0;
};

// What the filling of a muffler swallows: everything above the frequency at which
// the packing is about a sixteenth of a wave thick
class MufflerAbsorption {
    public:
        void set(double length, double pipeDiameter, double diameter, double absorption, double dt) {
            constexpr double c = 450.0, mostAttenuation = 22.0;     // m/s in warm gas, dB
            const double thickness = std::fmax((diameter - pipeDiameter) / 2, 0.005);
            const double frequency = c / (16 * thickness);
            // Piening's rule for a lined duct
            const double attenuation =
                std::fmin(1.5 * absorption * 4 * length / pipeDiameter, mostAttenuation);
            m_floor = std::pow(10.0, -attenuation / 20);
            m_alpha = 1 - std::exp(-2 * constants::pi * frequency * dt);
        }

        double f(double x) {
            m_low += m_alpha * (x - m_low);
            return m_floor * x + (1 - m_floor) * m_low;
        }

    protected:
        double m_floor = 1, m_alpha = 1, m_low = 0;
};

// Sound that goes through the wall of a pipe or a muffler. The gas pressure rings
// the bending modes of the tube, whose frequencies follow from size and material:
// thin steel headers sing, a cast iron manifold hardly does.
class ShellNoise {
    public:
        void set(double diameter, double length, double thickness, const std::string &material, double dt) {
            struct Material { double stiffness, density, q; };      // Pa, kg/m^3
            const Material m =
                (material == "cast_iron") ? Material{ 110E9, 7200, 8 }
                : (material == "mild_steel") ? Material{ 205E9, 7850, 18 }
                : (material == "titanium") ? Material{ 110E9, 4500, 30 }
                : (material == "inconel") ? Material{ 200E9, 8440, 22 }
                : Material{ 193E9, 7900, 22 };
            const double r = diameter / 2;
            const double bending = thickness / (2 * constants::pi * r * r)
                * std::sqrt(m.stiffness / (12 * m.density * 0.91));
            // Real tubes are not quite round, a part of the pressure bends them
            constexpr double coupling = 0.004, airDensity = 1.2;
            const double area = constants::pi * diameter * length;
            for (int i = 0; i < Modes; ++i) {
                const double n = i + 2;
                const double frequency = bending * n * (n * n - 1) / std::sqrt(n * n + 1);
                m_level[i] = (frequency * dt < 0.4 && frequency > 0)
                    ? coupling * m.q * airDensity * area
                        / (4 * constants::pi * m.density * thickness * (n - 1))
                    : 0.0;
                m_modes[i].set(frequency, m.q, dt);
            }
        }

        double f(double pressure) {
            double sum = 0;
            for (int i = 0; i < Modes; ++i) {
                if (m_level[i] > 0) sum += m_level[i] * m_modes[i].f(pressure);
            }

            return sum;
        }

    protected:
        static constexpr int Modes = 5;
        Resonator m_modes[Modes];
        double m_level[Modes] = {};
};

// Sound of the engine block: forces inside a cylinder ring the structure. The
// events and their strength come from the simulation, the modes and the overall
// level are typical values and not those of a particular engine.
class StructureNoise {
    public:
        struct Loads {
            double gasForce = 0, sideForce = 0;         // N
            double intakeLift = 0, exhaustLift = 0;     // m
            bool injectorOpens = false;
        };

        // Every cylinder sits elsewhere in the block and rings it differently
        void initialize(int cylinder) {
            std::minstd_rand generator(cylinder + 1);
            std::uniform_real_distribution<double> spread(-0.12, 0.12);
            for (double &detune : m_detune) detune = 1 + spread(generator);
        }

        // Call once per simulation step, with the number of calls of f() in it
        void set(const Loads &loads, int samples, double dt) {
            if (!m_started || dt != m_dt) {
                m_dt = dt;
                for (int i = 0; i < Modes; ++i) {
                    m_modes[i].set(Frequencies[i] * m_detune[i], 6.0, dt);
                }
            }

            m_last = m_started ? m_loads : loads;
            m_loads = loads;
            m_started = true;

            // Combustion knocks on the structure as fast as the pressure rises,
            // the skirt lands when the side force changes over
            m_force = loads.gasForce - m_last.gasForce;
            if (loads.sideForce * m_last.sideForce < 0) {
                m_force += 4 * (loads.sideForce - m_last.sideForce);
            }

            m_force /= samples;

            // Valves hit their seat with the speed they still have
            constexpr double valveMass = 0.1, contactTime = 1E-4, seated = 5E-5;
            const auto seating = [&](double lift, double last) {
                return (lift <= seated && last > seated)
                    ? valveMass * (last - lift) / (samples * dt * contactTime)
                    : 0.0;
            };
            m_impact = seating(loads.intakeLift, m_last.intakeLift)
                + seating(loads.exhaustLift, m_last.exhaustLift);
            // The needle of the injector clicks against its stop
            if (loads.injectorOpens) m_impact += 60;
            m_impact *= std::fmin(contactTime / dt, 1.0);
        }

        double f() {
            const double force = m_force + m_impact;
            m_impact = 0;

            double sum = 0;
            for (int i = 0; i < Modes; ++i) sum += Levels[i] * m_modes[i].f(force);

            // The ringing after a knock doesn't depend on the sample rate
            constexpr double pascalPerNewton = 4E-3, referenceStep = 1.0 / 40000;
            return pascalPerNewton * (referenceStep / m_dt) * sum;
        }

    protected:
        static constexpr int Modes = 9;
        static constexpr double Frequencies[Modes] =
            { 420, 680, 950, 1300, 1750, 2400, 3300, 4600, 6500 };
        static constexpr double Levels[Modes] =
            { 0.5, 0.6, 0.8, 0.9, 1.0, 0.9, 0.7, 0.5, 0.35 };

        Resonator m_modes[Modes];
        double m_detune[Modes] = { 1, 1, 1, 1, 1, 1, 1, 1, 1 };
        Loads m_loads, m_last;
        double m_force = 0, m_impact = 0, m_dt = 0;
        bool m_started = false;
};

// Whir of the parts that turn with the engine: teeth of the timing drive, oil
// pump and belts. Every tooth hits a little differently and the crankshaft
// speeds up and slows down in every cycle, both come through.
class RotatingNoise {
    public:
        // speed in rad/s, strokes the piston travel in m. dt between calls of f()
        void set(double speed, double stroke, double dt) {
            m_step = std::abs(speed) * dt / (2 * constants::pi);
            const double pistonSpeed = std::abs(speed) * stroke / constants::pi;
            // Level grows with about the square of the speed, 0.1 Pa at 10 m/s
            m_level = 1E-3 * pistonSpeed * pistonSpeed;
            m_whir.set(2200, 0.5, dt);
            m_housing.set(1250, 2.0, dt);
        }

        double f() {
            constexpr int teeth = 23;
            const double last = m_angle * teeth;
            m_angle += m_step;
            if (std::floor(m_angle * teeth) != std::floor(last)) {
                m_hit = 1 + 0.6 * m_distribution(m_generator);
            }

            if (m_angle > 1) m_angle -= 1;
            const double x = m_hit * 6 + 0.8 * m_distribution(m_generator);
            m_hit *= 0.5;
            return m_level * (m_whir.f(x) + m_housing.f(x));
        }

    protected:
        std::minstd_rand m_generator{ 5 };
        std::uniform_real_distribution<double> m_distribution { -1.0, 1.0 };
        Resonator m_whir, m_housing;
        double m_step = 0, m_angle = 0, m_level = 0, m_hit = 0;
};

#endif /* ATG_ENGINE_SIM_ENGINE_NOISE_H */
