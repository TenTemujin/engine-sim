#ifndef ATG_ENGINE_SIM_CHARGER_H
#define ATG_ENGINE_SIM_CHARGER_H

#include "scs.h"

#include "exhaust_network.h"
#include "gas_system.h"
#include "units.h"

#include <random>
#include <string>

class Crankshaft;

// Forced induction: one or more equal turbochargers, or a supercharger driven by
// the crankshaft, with the intercooler and the pipe up to the throttle.
//
// Wheels of turbochargers and centrifugal superchargers follow one map in
// dimensionless flow and head, so that their size alone gives the map, and surge
// comes out of the equations (Moore and Greitzer, 1986).
class Charger : public atg_scs::ForceGenerator, public ExhaustTurbine {
    public:
        enum class Type { None, Turbo, Centrifugal, Displacement };

        // Throws std::invalid_argument for an unknown name
        static Type typeFromName(const std::string &name);

        struct Parameters {
            Type type = Type::None;
            int count = 1;                      // side by side, all the sizes are of one

            // Turbocharger and centrifugal supercharger
            double compressorDiameter = 0.060;  // m, at the outlet of the wheel
            double compressorFlow = 0.35;       // kg/s, choked at the highest speed
            double maxTipSpeed = 520.0;         // m/s
            int blades = 6;

            // Turbocharger
            double turbineDiameter = 0.0;       // m, 0 is 90% of the compressor
            double turbineArea = 6E-4;          // m^2, narrowest effective area
            double turbineEfficiency = 0.72;
            double inertia = 0.0;               // kg m^2, 0 is estimated from the size
            double wastegateArea = 5E-4;        // m^2
            // false: inside the turbine housing, its gas joins the exhaust behind the wheel.
            // true: on the manifold, with an open pipe of its own.
            bool externalWastegate = false;
            double wastegatePipeLength = 0.5, wastegatePipeDiameter = 0.038;    // m

            // Superchargers
            double ratio = 2.0;                 // turns of the wheel or rotor for one of the crankshaft
            double displacement = 0.0;          // m^3 per turn of the rotor
            double efficiency = 0.65;           // isentropic
            double leakage = 0.06;              // share at 14000 rpm and a pressure ratio of 2
            int lobes = 8;                      // pulses for one turn, both rotors

            double boost = 0.7E5;               // Pa above the air outside, held by wastegate or bypass
            double intercoolerEffectiveness = 0.7;
            double intercoolerPressureDrop = 8E3;   // Pa at compressorFlow
            double chargeVolume = 8E-3;         // m^3, intercooler and pipes
            double ductDiameter = 0.055;        // m
            double ductLength = 0.7;            // m
            double airBoxVolume = 8E-3;         // m^3, in front of the inlet, 0 is an open filter
            double blowOffDiameter = 0.030;     // m, 0 is without a valve
            double blowOffSpring = 0.5E5;       // Pa, charge pipe over manifold that lifts the piston
            bool blowOffToAtmosphere = false;
        };

    public:
        Charger();
        virtual ~Charger();

        void initialize(const Parameters &params);
        void setCrankshaft(Crankshaft *crankshaft) { m_crankshaft = crankshaft; }
        // Exhaust systems that share the turbines
        void addExhaust() { ++m_exhaustCount; }

        // Turbine side, called by the pipe networks of the exhaust
        virtual double turbineFlow(
            double p0, double T0, double p1, double dt, double *workPerMass) override;
        virtual double externalWastegateArea() const override;

        // Once in every simulation step. The engine took this mass out of the charge
        // pipe, manifoldPressure is behind the throttle.
        void step(double engineMass, double manifoldPressure, double dt);

        // The torque a supercharger costs
        virtual void apply(atg_scs::SystemState *system) override;

        bool isPresent() const { return m_params.type != Type::None; }
        const Parameters &getParameters() const { return m_params; }

        double getPressure() const { return m_pressure; }           // in front of the throttle
        double getTemperature() const { return m_temperature; }
        double getSpeed() const { return m_speed; }                 // of the wheel or rotor, rad/s
        double getMassFlow() const { return m_flow * m_params.count; }
        double getWastegate() const { return m_wastegate; }
        void setBoost(double boost) { m_params.boost = boost; }     // Pa above the air outside
        double getBlowOff() const { return m_blowOff; }
        double getPower() const { return m_power; }                 // into the air, W
        double getOutletTemperature() const { return m_outletTemperature; }

        // Sources of sound, in Pa at 1 m
        double getInletSound() const { return m_inletSound; }
        double getBlowOffSound() const { return m_blowOffSound; }
        double getBlowOffVelocity() const { return m_blowOffVelocity; }
        double getBlowOffArea() const;
        double getBlowOffFlow() const { return m_blowOffFlow; }     // kg/s
        double getBlowOffGap() const;                               // m, open height of the valve
        double getStall() const { return m_stall; }                 // 0 to 1, noise of stalled blades
        double getAirPower() const { return m_power - m_friction; } // W, without the friction

    protected:
        void stepWheel(double dt);
        void stepDisplacement(double dt);
        void stepAirBox(double inlet, double dt);
        void stepBlowOff(double manifoldPressure, double dt);
        void updateState();
        double getFullBlowOffGap() const { return m_params.blowOffDiameter / 5; }
        double nozzleFlow(double area, double p0, double T0, double p1) const;

        Parameters m_params;
        Crankshaft *m_crankshaft = nullptr;
        int m_exhaustCount = 0;

        double m_mass = 0, m_energy = 0;            // of the charge pipe: kg, J
        double m_pressure = 0, m_temperature = 0, m_outletTemperature = 0;
        double m_speed = 0, m_flow = 0, m_power = 0, m_friction = 0;
        double m_inertia = 0;
        double m_wastegate = 0, m_boostError = 0, m_bypass = 0;
        double m_blowOffSpeed = 0, m_blowOffSignal = 0;     // piston in lifts/s, pressure above it
        double m_stall = 0;
        double m_blowOff = 0, m_blowOffFlow = 0, m_blowOffVelocity = 0;
        double m_turbineWork = 0;                   // J since the last step, all turbines
        double m_phase = 0;
        double m_inletSound = 0, m_blowOffSound = 0;
        double m_lastInlet = 0;
        double m_airBoxFlow = 0, m_airBoxRate = 0;  // through its snorkel: kg/s, kg/s^2
        double m_torque = 0;
};

#endif /* ATG_ENGINE_SIM_CHARGER_H */
