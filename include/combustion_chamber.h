#ifndef ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H
#define ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H

#include <random>
#include "scs.h"

#include "piston.h"
#include "gas_system.h"
#include "cylinder_head.h"
#include "units.h"
#include "fuel.h"

class Engine;
class CombustionChamber : public atg_scs::ForceGenerator {
    public:
        struct Parameters {
            Piston *Piston;
            CylinderHead *Head;
            Fuel *Fuel;
            Function *MeanPistonSpeedToTurbulence;

            double StartingPressure;
            double StartingTemperature;
            double CrankcasePressure;
        };

        struct FlameEvent {
            double lit_n = 0;
            double total_n = 0;
            double percentageLit = 0;
            double efficiency = 1.0;
            double entrainedFraction = 0;   // mass share the flame front has passed
            double burnedFraction = 0;      // mass share that has burned
            double turbulence = 0;          // turbulence intensity at the spark
            double lengthScale = 0;         // integral length of the turbulence
            double residualFraction = 0;

            double lastVolume = 0.0;
            double travel_x = 0.0;
            double travel_y = 0.0;
            GasSystem::Mix globalMix;

            // State at ignition, reference for the motored pressure
            double referencePressure = 0.0;
            double referenceVolume = 0.0;
            double referenceTemperature = 0.0;
        };

        struct FrictionModelParams {
            double frictionCoeff = 0.06;
            double breakawayFriction = units::force(50, units::N);
            double breakawayFrictionVelocity = units::distance(0.1, units::m);
            double viscousFrictionCoefficient = 0.0;    // on top of the film friction
        };

    public:
        CombustionChamber();
        virtual ~CombustionChamber();

        void initialize(const Parameters &params);
        void destroy();
        void setEngine(Engine *engine) { m_engine = engine; }
        virtual void apply(atg_scs::SystemState *system);

        CylinderHead *getCylinderHead() const { return m_head; }
        Piston *getPiston() const { return m_piston; }

        double getFrictionForce() const;
        // Follow from the coolant: wall in K, friction of the oil film against the warm engine
        double m_wallTemperature = units::celcius(90.0), m_filmFactor = 1.0;
        // Heat that went into the walls since the last call, J
        double takeWallHeat() { const double heat = m_wallHeat; m_wallHeat = 0; return heat; }
        // The end gas lit itself since the last call
        bool popKnock() {
            const bool knocked = m_knocked;
            m_knocked = false;
            return knocked;
        }
        double getVolume() const;
        double pistonSpeed() const;
        double calculateMeanPistonSpeed() const;
        double calculateHeatTransferCoefficient() const;
        double calculateFiringPressure() const;

        bool isLit() const { return m_lit; }
        bool popLitLastFrame();

        void ignite();
        void update(double dt);
        void flow(double dt);

        double lastEventAfr() const;
        double lastEventLambda() const;

        double getLastIterationExhaustFlow() const { return m_exhaustFlow; }

        void resetLastTimestepExhaustFlow() { m_lastTimestepTotalExhaustFlow = 0; }
        double getLastTimestepExhaustFlow() const { return m_lastTimestepTotalExhaustFlow; }

        void resetLastTimestepIntakeFlow() { m_lastTimestepTotalIntakeFlow = 0; }
        double getLastTimestepIntakeFlow() const { return m_lastTimestepTotalIntakeFlow; }

        Function *m_meanPistonSpeedToTurbulence;
        GasSystem m_system;
        GasSystem m_intakeRunnerAndManifold;
        GasSystem m_exhaustRunnerAndPrimary;
        FlameEvent m_flameEvent;

        // Energy in the modes the gas system doesn't have (it is an ideal gas
        // with a fixed heat capacity): vibration and the vapour of the fuel
        double m_hotGasEnergy = 0;
        std::minstd_rand m_generator;
        double m_flowBias = 0, m_fuelBias = 0, m_burnBias = 0;
        std::uniform_real_distribution<double> m_cycleVariation{ -1.0, 1.0 };
        double m_filmFriction = 0;
        double m_autoignition = 0;      // share of the delay that has gone by
        bool m_knocked = false;
        bool m_lit;

        FrictionModelParams m_frictionModel;

        double m_peakTemperature;
        double m_nBurntFuel;

    protected:
        double calculateFrictionForce(double v) const;
        double calculateFilmFriction() const;
        void balanceHotGasEnergy();
        void updateFlame(double dt);
        void updateCycleStates();

        double m_intakeFlowRate;
        double m_exhaustFlowRate;
        double m_heatTransferCoefficient;
        double m_wallHeat = 0;
        bool m_expanding;

        double m_manifoldToRunnerFlowRate;
        double m_primaryToCollectorFlowRate;
        double m_cylinderCrossSectionSurfaceArea;
        double m_cylinderWidthApproximation;

        double m_lastTimestepTotalExhaustFlow;
        double m_lastTimestepTotalIntakeFlow;
        double m_exhaustFlow;
        int m_exhaustPrimaryIndex;

        double m_crankcasePressure;

        double *m_pressure;
        double *m_pistonSpeed;
        static constexpr int StateSamples = 256;

        bool m_litLastFrame;

        Piston *m_piston;
        CylinderHead *m_head;
        Engine *m_engine;
        Fuel *m_fuel;
};

#endif /* ATG_ENGINE_SIM_COMBUSTION_CHAMBER_H */
