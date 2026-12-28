#ifndef ATG_ENGINE_SIM_ECU_H
#define ATG_ENGINE_SIM_ECU_H

#include "ignition_module.h"

#include <string>
#include <vector>

class Engine;

// Map of a control unit: columns over the engine speed, rows over the manifold
// pressure. A map with one row only depends on the speed.
class EcuTable {
    public:
        struct Weights {
            int column = 0, row = 0;        // lower corner
            double x = 0, y = 0;            // share of the upper one, 0 to 1
        };

        void initialize(const std::vector<double> &columns, const std::vector<double> &rows, double value = 0);
        int columnCount() const { return static_cast<int>(columns.size()); }
        int rowCount() const { return static_cast<int>(rows.size()); }
        double &at(int row, int column) { return values[row * columns.size() + column]; }
        double at(int row, int column) const { return values[row * columns.size() + column]; }

        Weights locate(double column, double row = 0) const;
        // Between the points the map is linear, outside it keeps the value of its edge
        double sample(double column, double row = 0) const;
        // Axes have to rise
        bool isValid() const;

        std::vector<double> columns, rows, values;
};

// Programmable engine control unit. Off, the engine runs on what its script says.
// The base maps start from the same values, so that switching it on changes
// nothing until somebody edits them.
class Ecu {
    public:
        enum class FuelMode {
            Lambda,     // the filling is known from the air flow, the map says which mixture
            Map         // opening time of the injectors straight from the map
        };

        struct Settings {
            bool active = false;

            // ---- Fuel. Comes on top of each other, in %
            FuelMode fuelMode = FuelMode::Lambda;
            EcuTable fuel;                  // ms with the dead time, over speed and manifold pressure
            EcuTable lambda;
            double fuelTrim = 0;
            EcuTable fuelSpeed;             // over the speed
            EcuTable fuelThrottle;          // over the throttle in %
            EcuTable fuelEngineTemperature; // over degrees Celsius
            EcuTable fuelAirTemperature;    // only with the map, otherwise the air is known
            EcuTable fuelCylinder;          // over the number of the cylinder
            EcuTable fuelGear;              // over the gear
            EcuTable injectionAngle;        // degrees after the intake valve has closed, over the speed
            bool idleFuelOn = false;        // closed throttle has its own row, only with the map
            EcuTable idleFuel;              // ms over the speed
            double accelFuel = 15, accelTime = 0.25;        // %, s
            double decayFuel = 0;           // % less when the throttle closes
            double primePulse = 4;          // ms, ignition on with a standing engine
            EcuTable crankFuel;             // over the engine temperature, while the starter turns it
            double postStartFuel = 10, postStartTime = 5;   // %, s
            double shiftFuel = 0, shiftFuelTime = 0.2;      // %, s

            double injectorFlow = 0;        // cc/min each
            EcuTable deadTime;              // ms over the battery voltage
            bool closedLoop = true;
            double closedLoopRange = 15;
            bool selfLearning = false;      // the closed loop writes into the map

            // ---- Ignition in degrees before top dead center, the rest comes on top
            EcuTable ignition;
            double ignitionTrim = 0;
            EcuTable ignitionThrottle, ignitionEngineTemperature, ignitionAirTemperature;
            EcuTable ignitionCylinder, ignitionGear;
            double ignitionLowest = -30, ignitionHighest = 50;
            double crankIgnition = 10;
            double shiftRetard = 0, shiftRetardTime = 0.2;  // degrees, s
            bool knockControl = true;

            // ---- Engine
            double revLimit = 0;            // rpm
            int limiter = 0;                // IgnitionModule::Limiter
            bool revLimitByTemperature = false;
            EcuTable revLimitTemperature;
            double idleSpeed = 0;           // rpm
            EcuTable idleTemperature;       // rpm on top, over the engine temperature
            bool overrunCut = true;
            double overrunSpeed = 1800, overrunDelay = 0.3;     // rpm, s
            double burble = 0;              // share of the cycles
            double shiftLight = 0;          // rpm
            bool shiftLightByGear = false;
            EcuTable shiftLightGear;
            double fan1On = 92, fan1Off = 87, fan2On = 97, fan2Off = 92;    // degrees Celsius
            double fanFuel = 0;             // %
            bool airConditioning = false;
            double airConditioningIdle = 100, airConditioningFuel = 2;      // rpm, %

            // ---- Boost over the outside in bar, cams in degrees of the crankshaft
            EcuTable boost;
            bool boostByGear = false, boostByTime = false;
            EcuTable boostGear, boostTime;
            double boostCut = 0;            // 0 = none
            EcuTable intakeCam, exhaustCam;
            double camSwitchSpeed = 0;      // rpm, of engines with a second cam profile

            // ---- Nitrous oxide
            bool nitrous = false;
            double nitrousPower = 50;       // metric horsepower of the nozzle
            double nitrousFrom = 3000, nitrousTo = 7000;    // rpm
            double nitrousThrottle = 90;    // %
            EcuTable nitrousDuty;           // % over the speed
            double nitrousFuel = 0, nitrousRetard = 4;      // %, degrees

            // ---- Drag race
            bool twoStep = true;
            double launchSpeed = 4000;      // rpm
            bool launchFixed = true;        // timing of its own instead of the map
            double launchIgnition = 0;      // degrees
            double launchFuel = 10;         // %
            double launchBoost = 0;         // bar, 0 = as usual
            double launchBlock = 0;         // rpm, above it the button does nothing. 0 = never
            bool threeStep = false;
            double spoolBoost = 0.5;        // bar, then the two-step takes over
            double spoolSpeed = 4500, spoolIgnition = -10, spoolFuel = 20;
            double burnoutSpeed = 6500;
            bool launchLimitOn = false, launchFuelOn = false, launchRetardOn = false;
            EcuTable launchLimit, launchFuelTime, launchRetardTime;     // over s since the start
            double shiftCut = 0;            // s without spark in a gear change

            // ---- Alerts
            bool alertSpeedOn = false, alertBoostOn = false, alertTemperatureOn = true;
            bool alertDutyOn = true, alertLeanOn = false, alertKnockOn = false;
            double alertSpeed = 0, alertBoost = 1.5, alertTemperature = 110;
            double alertDuty = 95, alertLean = 1.05, alertKnock = 6;    // %, lambda at full load, degrees taken away
            int alertAction = 0;            // AlertAction
            double safeSpeed = 3000;        // rpm
        };

        enum Alert { Overspeed = 1, Overboost = 2, Overheated = 4, DutyLimit = 8, Lean = 16, Knocking = 32 };
        enum AlertAction { WarnOnly, SafeMode, StopEngine };
        enum class Mode { Off, Stopped, Cranking, Idle, Running, FullLoad, Overrun, Limiter, TwoStep, ThreeStep, Burnout };

        // From outside of the control unit
        struct Sensors {
            double engineTemperature = 90, airTemperature = 25;     // degrees Celsius
            int gear = -1;                  // from 0, -1 is neutral
        };

        // What the sensors say, for displays and logs
        struct Channels {
            double speed = 0;               // rpm
            double map = 1;                 // bar, absolute
            double throttle = 0;            // %
            double lambda = 0, lambdaTarget = 1;    // the probe shows 0 before the engine fires
            double advance = 0;             // degrees
            double pulse = 0, duty = 0;     // ms with the dead time, %
            double fuelCorrection = 0;      // %, of the closed loop
            double compensation = 0;        // %, everything on top of the table
            double knockRetard = 0;         // degrees
            double knocks = 0;              // per second
            double boostTarget = 0;         // bar
            double intakeCam = 0, exhaustCam = 0;
            double engineTemperature = 90, airTemperature = 25, battery = 12.5;
            double launchTime = -1;         // s since the two-step was let go, below 0 without a start
            double nitrous = 0;             // %
            int gear = -1;
            int alerts = 0;                 // of Alert, stay until clearAlerts()
            Mode mode = Mode::Stopped;
            bool fuelCut = false, launch = false, fan1 = false, fan2 = false, safeMode = false;
        };

        // Every setting by name, for files and for the interface
        template <class T> struct Item {
            const char *name;
            T Settings::*value;
            double low, high;
        };
        static const std::vector<Item<double>> &numbers();
        static const std::vector<Item<bool>> &flags();
        static const std::vector<Item<EcuTable>> &tables();

    public:
        // The engine has to be complete, pulse is ms for a pressure in bar, a filling and lambda
        void initialize(Engine *engine, double injectorFlow);
        bool isActive() const { return settings.active && m_engine != nullptr; }

        // Every simulation step, before ignition and injection. Writes the settings into
        // the engine, or puts the values of the script back.
        void update(double dt, const Sensors &sensors);
        void onKnock() { ++m_knocks; }
        // An injector has worked out how long it opens, ms, from the air it knows of
        void onPulse(double pulse);
        void setFuelCut(bool cut) { m_channels.fuelCut = cut; }

        // For a cylinder that is about to be filled
        double wantedLambda() const;
        double wantedPulse(double map) const;       // ms without the dead time
        // What the engine needs on top of its mixture: temperatures
        double fuelScale() const { return m_scale; }
        double cylinderFuel(int cylinder) const;    // factor
        double pulseOffset() const;                 // ms, error of the dead time
        double injectionDelay() const;              // s
        double nitrousFlow() const;                 // kg/s for the whole engine
        double takePrime();                         // ms, once after the ignition has been switched on
        bool drivesAirConditioning() const { return isActive() && settings.airConditioning; }
        static double injectorDeadTime(double voltage);     // ms, of the injectors themselves
        static constexpr double ReferenceVoltage = 13.8;

        // Base maps from the script of the engine
        Settings createBase() const;
        // Fills the injection map with what the engine has used so far. Points it has not
        // seen follow from their neighbours. Returns the share it has seen.
        double fillFromLearnt();
        double learntShare() const;
        void forgetLearnt();        // after the points of the map have moved
        bool isLearnt(int row, int column) const;

        bool hasCharger() const;
        bool hasPhasers() const { return m_phasers; }
        bool hasCamSwitch() const { return m_factoryCamSwitch > 0; }
        bool hasInjection() const { return m_factoryInjector > 0; }
        double factoryInjectorFlow() const { return m_factoryInjector; }

        bool save(const std::string &filename) const;
        // Leaves the settings alone when the file is not valid
        bool load(const std::string &filename);

        Settings settings;
        bool launchButton = false, burnoutButton = false;
        void clearAlerts() { m_channels.alerts = 0; m_channels.safeMode = false; }
        double shiftLightSpeed() const;     // rpm
        const Channels &channels() const { return m_channels; }

    protected:
        double estimatedPulse(double map, double lambda) const;
        void updateChannels(double dt, const Sensors &sensors);
        void updateFuel(double dt);
        void updateIgnition(double limit);
        double updateLaunch(double dt);     // returns the limit of the speed in rpm
        void updateAlerts(double dt);
        void updateMode();
        double tableDeadTime() const { return settings.deadTime.sample(ReferenceVoltage); }

        Settings m_factory;
        double m_enrichment = 1, m_scale = 1, m_airScale = 1;   // factors
        double m_lastThrottle = 0, m_accel = 0, m_runTime = 0, m_shiftTime = 100;
        double m_spinTime = 0, m_alertTime = 0, m_prime = 0;
        bool m_armed = false, m_spooled = false, m_wasOn = false;

        Engine *m_engine = nullptr;
        Channels m_channels;
        double m_factoryRevLimit = 0, m_factoryIdle = 0, m_factoryBurble = 0, m_factoryInjector = 0;
        double m_factoryCamSwitch = 0;
        IgnitionModule::Limiter m_factoryLimiter = IgnitionModule::Limiter::SoftFuel;
        std::vector<double> m_factoryBoost;
        bool m_phasers = false, m_wasActive = false;

        double m_trim = 0;                  // closed loop, share
        double m_steadyThrottle = 0;
        double m_steadyTime = 0;            // s with the same throttle
        std::vector<double> m_ratios, m_weights;    // learnt against estimatedPulse()
        int m_knocks = 0;
        double m_probe = 0;
};

#endif /* ATG_ENGINE_SIM_ECU_H */
