#ifndef ATG_ENGINE_SIM_DYNO_SESSION_H
#define ATG_ENGINE_SIM_DYNO_SESSION_H

#include <deque>
#include <functional>
#include <string>
#include <vector>

class PistonEngineSimulator;

// A dynamometer that drives the car for a test, as the operator of a chassis
// dynamometer does, and works out the curves from it.
class DynoSession {
    public:
        enum class Mode {
            Rollers,        // inertia: full throttle in one gear, the power is what speeds the rollers up
            Steps,          // brake: holds one speed after the other at full throttle
            Hold            // brake: holds one speed for as long as it takes to tune a point
        };

        enum class Standard { None, Iso1585, SaeJ1349, Din70020, JisD1001 };
        static const char *standardName(Standard standard);

        struct Weather {
            double pressure = 101.325;      // kPa
            double temperature = 25;        // degrees Celsius
            double humidity = 0;            // %
        };
        // Factor for the power of an engine with spark ignition
        static double correctionFactor(Standard standard, const Weather &weather);

        struct Settings {
            Mode mode = Mode::Rollers;
            int gear = -1;                  // from 0, -1 = the one closest to direct drive
            double startSpeed = 2000;       // rpm
            double endSpeed = 7000;
            double rollerMass = 1500;       // kg, what the rollers feel like to the wheels
            double stepSize = 500;          // rpm
            double holdSpeed = 3000;        // rpm
            double throttle = 1;            // of Hold
            double smoothing = 0.12;        // s to each side
            Standard standard = Standard::Iso1585;
        };

        struct Point {
            double speed = 0;               // rpm
            double road = 0;                // km/h
            double power = 0;               // W at the wheels, or at the crankshaft on the brake
            double loss = 0;                // W, tires and rollers
            double torque = 0;              // Nm at the crankshaft, from power and loss
            double lambda = 0, boost = 0, advance = 0, knockRetard = 0, fuelPulse = 0;
        };

        struct Run {
            std::string name;
            bool brake = false;
            double factor = 1;              // correction, not applied to the points yet
            Standard standard = Standard::None;
            std::vector<Point> points;
            // Corrected
            double enginePower(const Point &p) const { return factor * (p.power + p.loss); }
            double wheelPower(const Point &p) const { return factor * p.power; }
            double torque(const Point &p) const { return factor * p.torque; }
            bool visible = true;
        };

        // Live values, for gauges
        struct Channels {
            double wheelPower = 0, torque = 0, road = 0, force = 0;    // W, Nm, km/h, N
        };

    public:
        void setSimulator(PistonEngineSimulator *simulator);
        // Once per frame, after the driver's input and before the simulation: while a
        // test runs, throttle, clutch and gears are the operator's.
        void update();
        bool start();
        void stop();
        bool isRunning() const { return m_running; }
        const std::string &status() const { return m_status; }
        double progress() const { return m_progress; }

        Settings settings;
        Weather weather;
        std::vector<Run> runs;
        const Channels &channels() const { return m_channels; }
        bool exportRun(const Run &run, const std::string &filename) const;

    protected:
        struct Sample { double time, road, speed; Point values; };
        // One thing the operator does. Ends after its time or as soon as done() says so.
        struct Action {
            const char *status = "";
            double length = 0;              // s
            double throttle = 0;
            double clutch0 = 1, clutch1 = 1;
            std::function<void()> begin;
            std::function<bool(double dt)> done;    // called every frame
        };

        void add(const char *status, double length, double throttle, double clutch0, double clutch1,
            std::function<void()> begin = nullptr, std::function<bool(double)> done = nullptr);
        void planRollers();
        void planSteps();
        void planHold();
        void finishRollers();
        void finishRun(Run &run);
        void release();
        void updateChannels(double dt);
        Point readValues() const;
        double limit() const;               // rpm
        double rpm() const;

        PistonEngineSimulator *m_simulator = nullptr;
        std::deque<Action> m_actions;
        double m_elapsed = 0;
        bool m_running = false, m_fresh = true;
        std::string m_status = "Pronto";
        double m_progress = 0;
        int m_count = 0;

        // Car as it was
        double m_mass = 0, m_drag = 0, m_rolling = 0;
        bool m_onRollers = false, m_braked = false, m_starterByUs = false;

        std::vector<Sample> m_pull, m_coast;
        double m_time = 0;
        Run m_run;
        double m_lastRoad = 0;
        double m_sum = 0, m_sumTime = 0;
        Point m_mean;
        Channels m_channels;
};

#endif /* ATG_ENGINE_SIM_DYNO_SESSION_H */
