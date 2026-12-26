#ifndef ATG_ENGINE_SIM_INTAKE_H
#define ATG_ENGINE_SIM_INTAKE_H

#include "units.h"
#include "part.h"

#include "gas_system.h"
#include "intake_network.h"
#include "charger.h"

class Intake : public Part {
    public:
        struct Parameters {
            // Plenum volume
            double volume;

            // Plenum dimensions
            double CrossSectionArea;

            // Input flow constant
            double InputFlowK;

            // Idle-circuit flow constant
            double IdleFlowK;

            // Flow rate from plenum to runner
            double RunnerFlowRate;

            // Molecular air fuel ratio (defaults to ideal for octane)
            double MolecularAfr = (25.0 / 2.0);

            // Throttle plate position at idle
            double IdleThrottlePlatePosition = 0.975;

            // Runner volume
            double RunnerLength = units::distance(4.0, units::inch);

            // Velocity decay factor
            double VelocityDecay = 0.5;

            // Duct from the open air to the throttle. Zero length selects the
            // lumped model without waves, zero diameter fits it to the throttle
            double DuctLength = 0.0;
            double DuctDiameter = 0.0;

            // Size of the cells of the runners and the duct
            double PipeCellSize = units::distance(4.0, units::cm);
        };

    public:
        Intake();
        virtual ~Intake();

        void initialize(Parameters &params);
        virtual void destroy();

        void process(double dt);
        GasSystem::Mix mainMix() const;     // of the main circuit

        // 1-D runners and duct
        bool isLumped() const { return m_ductLength <= 0; }
        void attachRunner(GasSystem *port, double length, double area);
        void setPipeCellSize(double size) { m_pipeCellSize = size; }     // before buildNetwork()
        void buildNetwork();
        // Air from a charger instead of the open air, may be null
        void setCharger(Charger *charger) { m_charger = charger; }
        Charger *getCharger() const { return m_charger; }
        void finishNetworkStep();
        IntakeNetwork *getNetwork() { return &m_network; }
        double getSoundSource() const { return m_network.radiatedPressure(); }

        inline double getRunnerFlowRate() const { return m_runnerFlowRate; }
        inline double getThrottlePlatePosition() const { return m_idleThrottlePlatePosition * m_throttle; }
        double getThrottleArea() const { return m_inputFlowK * std::sqrt(units::AirMolecularMass); }
        void setIdleThrottlePlatePosition(double position) { m_idleThrottlePlatePosition = position; }
        inline double getRunnerLength() const { return m_runnerLength; }
        inline double getPlenumCrossSectionArea() const { return m_crossSectionArea; }
        inline double getVelocityDecay() const { return m_velocityDecay; }

        GasSystem m_system;
        double m_throttle;
        bool m_airOnly = false;     // the injectors add the fuel at the ports
        double m_targetLambda = 0.8; // Mixture of the main circuit, 1 is stoichiometric

        double m_flow;
        double m_flowRate;
        double m_totalFuelInjected;

    protected:
        double m_crossSectionArea;
        double m_inputFlowK;
        double m_idleFlowK;
        double m_runnerFlowRate;
        double m_molecularAfr;
        double m_idleThrottlePlatePosition;
        double m_runnerLength;
        double m_velocityDecay;
        double m_ductLength = 0.0;
        double m_ductDiameter = 0.0;
        double m_pipeCellSize = 0.0;

        double outsidePressure() const;
        double outsideTemperature() const;

        Charger *m_charger = nullptr;
        IntakeNetwork m_network;

        GasSystem m_atmosphere;
};

#endif /* ATG_ENGINE_SIM_INTAKE_H */
