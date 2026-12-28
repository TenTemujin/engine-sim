#ifndef ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H
#define ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H

#include "network_stepper.h"
#include "simulator.h"

#include "engine.h"
#include "transmission.h"
#include "combustion_chamber.h"
#include "vehicle.h"
#include "synthesizer.h"
#include "dynamometer.h"
#include "starter_motor.h"
#include "derivative_filter.h"
#include "vehicle_drag_constraint.h"
#include "delay_filter.h"
#include "engine_noise.h"
#include "fuel_injector.h"
#include "idle_controller.h"
#include "ecu.h"
#include "engine_thermal.h"

#include "scs.h"

#include <algorithm>
#include <chrono>

#include <string>
#include <vector>

class PistonEngineSimulator : public Simulator {
    public:
        // Most threads an engine may add for its cylinders and pipes
        static int s_maxWorkers;

        // Gain applied to the 1-D model's radiated pressure (Pa at 1 m) before
        // it enters the synthesizer; see writeToSynthesizer().
        static constexpr double SoundSourceGain = 1.0e5;

        PistonEngineSimulator();
        virtual ~PistonEngineSimulator() override;

        void loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission);

        virtual double getTotalExhaustFlow() const;
        void endFrame();
        virtual void destroy() override;
        virtual Synthesizer::AudioParameters getInitialAudioParameters() override;

        // How loud every source is where the microphone stands. The default is
        // outside the car next to the tailpipe, the intake breathes through its
        // air box and the engine bay.
        struct Microphone {
            double exhaust = 1.0;
            double intake = 0.35, intakeCutoff = 900.0;     // Hz
            double runners = 0.05;      // intake runners through their walls
            double engine = 1.0;
            float room = 0.3f;
            double wastegate = 0.6;     // open pipe of an external wastegate, under the engine bay
            double charger = 0.7;       // whine, whistle and blow-off
        };
        // "outside", "exhaust", "intake" (open air box) "engine" or "turbo" (0.3 m from it)
        void setMicrophone(const std::string &position);
        EngineThermal &getThermal() { return m_thermal; }
        Ecu *getEcu() { return &m_ecu; }

        void setFluidSimulationSteps(int steps) { m_fluidSimulationSteps = steps; }
        int getFluidSimulationSteps() const { return m_fluidSimulationSteps; }
        int getFluidSimulationFrequency() const { return m_fluidSimulationSteps * getSimulationFrequency(); }

        virtual double getAverageOutputSignal() const override;

        DerivativeFilter m_derivativeFilter;

    protected:
        virtual void simulateStep_() override;

    protected:
        void placeAndInitialize();
        void placeCylinder(int i);
        
    protected:
        virtual void writeToSynthesizer() override;
        // One channel per exhaust, then the intake, then the engine block
        virtual int getSoundChannelCount() const override;
        virtual int getSoundSamplesPerStep() const override { return std::max(m_fluidSimulationSteps, 1); }

    protected:
        DelayFilter *m_delayFilters;
        double *m_exhaustSpeedOfSound;

        atg_scs::FixedPositionConstraint *m_crankConstraints;
        atg_scs::ClutchConstraint *m_crankshaftLinks;
        atg_scs::RotationFrictionConstraint *m_crankshaftFrictionConstraints;
        atg_scs::LineConstraint *m_cylinderWallConstraints;
        atg_scs::LinkConstraint *m_linkConstraints;
        atg_scs::RigidBody m_vehicleMass;
        VehicleDragConstraint m_vehicleDrag;

        std::chrono::steady_clock::time_point m_simulationStart;
        std::chrono::steady_clock::time_point m_simulationEnd;

        Engine *m_engine;
        Transmission *m_transmission;
        Vehicle *m_vehicle;

        double *m_exhaustFlowStagingBuffer;

        std::vector<FlowNoise> m_pipeNoise, m_valveNoise;     // per exhaust, the intakes are last
        std::vector<DelayFilter> m_valveNoiseDelay;
        std::vector<double> m_valvePower, m_lastIntakeLift, m_sound, m_lastSound;
        std::vector<StructureNoise> m_structureNoise;
        RotatingNoise m_rotatingNoise;
        std::vector<PulseTurbulence> m_turbulence;              // per exhaust
        std::vector<MufflerAbsorption> m_absorption;            // per exhaust
        std::vector<ShellNoise> m_manifoldShell, m_mufflerShell;
        std::vector<double> m_manifoldPressure, m_mufflerPressure, m_lastManifoldPressure, m_lastMufflerPressure;
        double m_soundTime = 0;                 // step that the filters above are set for
        std::vector<FuelInjector> m_injectors;  // empty with a carburettor
        double m_overrun = 0;                   // s with a closed throttle above idle
        double m_smoothSpeed = 0;
        double m_lastRunnerPressure = 0, m_meanRunnerPressure = 0, m_runnerSound = 0;
        std::minstd_rand m_burbleGenerator{ 11 };
        std::uniform_real_distribution<double> m_burbleChance{ 0.0, 1.0 };
        bool m_overrunCut = false;
        void injectFuel(double dt);
        void updateBoost(double dt);
        void stepChargers(double dt);
        double m_boost = 0;                     // Pa, filtered
        double m_stiffWallLow0 = 0, m_stiffWallLow1 = 0;    // walls of closed intakes
        std::vector<CompressorNoise> m_compressorNoise;     // per charger
        std::vector<BlowOffNoise> m_blowOffNoise;
        // Open pipes of external wastegates, per exhaust
        std::vector<FlowNoise> m_wastegateNoise, m_wastegateJet;
        std::vector<PulseTurbulence> m_wastegateTurbulence;
        std::vector<double> m_wastegateSound, m_lastWastegateSound;
        Microphone m_microphone;
        double m_airbox = 0;                    // state of the air box filter
        IdleController m_idle;
        Ecu m_ecu;
        EngineThermal m_thermal;
        double m_crankFriction = 0;
        void updateTemperature(double dt);
        void injectNitrous(double dt);

        int m_fluidSimulationSteps;
        StepWorkers m_workers;
        NetworkStepper m_stepper;
        bool m_separateCylinders = false;   // no lumped volume is shared between cylinders
};

#endif /* ATG_ENGINE_SIM_PISTON_ENGINE_SIMULATOR_H */
