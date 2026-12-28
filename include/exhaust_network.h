// Network of 1-D pipes for one exhaust system: N primaries that join in a
// constant-pressure junction, then a collector run (cones and steps allowed)
// that ends open to the atmosphere.
//
// Copyright (c) 2026 Arcindweld. MIT License (see LICENSE).
//
// Coupling to the rest of engine-sim: each primary's inlet is fed from the
// cylinder's exhaust-port GasSystem (the lumped runner volume that the cylinder
// already flows into) through a compressible orifice whose effective area is
// derived from the script's `primary_flow_rate`.  After every fluid sub-step of
// the engine the network solves each port boundary at the primary's inlet face
// (orifice flow matched to the pipe's incoming characteristic) and moves the
// same mass, enthalpy and species between the port volume and the pipe, so what
// leaves a port GasSystem arrives in the pipe exactly. The pipes advance at
// their own CFL step with the face fluxes the ports gave them meanwhile
// (Parameters::holdPipes), or with every sub-step, CFL sub-stepped inside, when
// their CFL step is the shorter one.

#ifndef ATG_ENGINE_SIM_EXHAUST_NETWORK_H
#define ATG_ENGINE_SIM_EXHAUST_NETWORK_H

#include "pipe_1d.h"
#include "gas_system.h"

#include <vector>

// Something in the pipe that takes work out of the gas
class ExhaustTurbine {
    public:
        virtual ~ExhaustTurbine() { /* void */ }
        // Mass flow in kg/s from p0, T0 to p1, and the work taken from every kg
        virtual double turbineFlow(
            double p0, double T0, double p1, double dt, double *workPerMass) = 0;
        // Open area in m^2 of a wastegate with a pipe of its own, for one exhaust system.
        // An internal one is part of turbineFlow().
        virtual double externalWastegateArea() const { return 0.0; }
};

class ExhaustNetwork {
    friend class NetworkStepper;

    public:
        struct Parameters {
            std::vector<Pipe1D::Section> collectorSections;  // from the junction to the open end
            // Sits behind the first section. It has a volute and an outlet of some volume.
            ExhaustTurbine *turbine = nullptr;
            double turbineVolume = 0.6E-3;      // m^3, each of both
            // Pipe of an external wastegate from the volute to the open air, 0 = none
            double wastegatePipeLength = 0.0, wastegatePipeDiameter = 0.038;
            double cellSize = 0.04;
            int maxCellsPerPipe = 200;
            double wallTemperature = 700.0;
            double frictionFactor = 0.005;
            double atmosphericPressure = 101325.0;
            double atmosphericTemperature = 298.15;
            double initialTemperature = 298.15;
            double atmosphericFuel = 0.0, atmosphericOxygen = 0.0;   // mole fractions, outside and at the start
            double waveDamping = 0.0;           // 1/s, see Pipe1D::Parameters
            double chamberDamping = 0.0;        // the same for collector sections wider than the first
            double fuelHeat = 0.0, fuelOxygen = 12.5;       // see Pipe1D::Parameters
            double cfl = 0.9;
            // Multi-rate stepping: while the fluid sub-step is shorter than the pipes' CFL step, the port
            // boundaries are solved every sub-step against the pipes' held state (the incoming characteristic of
            // each primary's first cell held, as the method of characteristics holds it over a step), their face
            // fluxes are accumulated, and the pipes advance once per CFL step (and at the end of every simulation
            // step) with the averaged fluxes. false: the pipes advance with every sub-step (lock-step).
            bool holdPipes = true;
            double molarMass = 0.02897;         // kg/mol of the GasSystem gas
            int degreesOfFreedom = 5;           // GasSystem gas model -> gamma = 1 + 2/dof
        };

        struct PrimarySpec {
            GasSystem *port = nullptr;   // lumped exhaust-port volume of the cylinder
            double length = 0.0;         // m, port exit to the junction
            double diameter = 0.0;       // m
            double orificeArea = 0.0;    // m^2, effective area Cd*A of the port -> pipe entry
        };

        struct Primary {
            PrimarySpec spec;
            Pipe1D pipe;
            double lastMassFlow;     // kg/s into the pipe, last sub-step
            double massIn = 0.0;     // kg into the pipe since build()
            double facePressure;     // last solution at the inlet face, the next solve's start
            double fluxSum[Pipe1D::FluxCount];   // face flux x time taken from the port while the pipes are held
        };

        struct Junction {
            double pressure = 0.0;       // last solution, used as the Newton start
        };

    public:
        ExhaustNetwork();
        virtual ~ExhaustNetwork();
        // owns the collector pipes through raw pointers: not copyable
        ExhaustNetwork(const ExhaustNetwork &) = delete;
        ExhaustNetwork &operator=(const ExhaustNetwork &) = delete;

        int addPrimary(const PrimarySpec &spec);
        void build(const Parameters &params);
        inline bool isBuilt() const { return m_built; }

        // Per fluid sub-step, after the cylinders flowed into their ports: solve the port boundaries (the flow
        // between each port GasSystem and its primary's inlet face, which updates the port volume by the same
        // flux) and advance the pipes by dt, CFL sub-stepped inside; with holdPipes the pipes advance once per
        // CFL step instead, with the fluxes the ports gave them meanwhile (see Parameters::holdPipes).
        void advance(double dt);
        // Once per simulation step: the outlet flow averaged over the step's advances, its derivative (the
        // radiated sound) and the mass account.
        void finishStep();
        // advance(dt) then finishStep(), for a network driven on its own (tests, tools)
        void step(double dt);

        // Outlet (open end) quantities, averaged over the last step
        inline double outletMassFlow() const { return m_outletMassFlow; }                 // kg/s, positive out
        inline double outletMassFlowDerivative() const { return m_outletMassFlowDerivative; } // kg/s^2
        // Far-field monopole pressure at 1 m: rho0/(4 pi r) dQ/dt with Q = mdot/rho0
        // The volume that leaves drives the outside air, so hot gas counts for more than its mass
        inline double radiatedPressure() const { return m_displacedFlowDerivative / (4 * 3.14159265358979323846); }
        // Gas speed at the open end, positive out
        double outletVelocity() const { return m_collector.back()->velocity(m_collector.back()->cellCount() - 1); }
        // Sound pressure inside the collector, before the open end
        double collectorPressure() const { return m_collector.front()->pressure(0) - m_params.atmosphericPressure; }
        double outletArea() const { return m_collector.back()->endFaceArea(+1); }
        // Open end of the wastegate pipe, all zero without one
        bool hasWastegatePipe() const { return m_wastegatePipe != nullptr; }
        double wastegateRadiatedPressure() const { return m_wastegateFlowDerivative / (4 * 3.14159265358979323846); }
        double wastegateMassFlow() const { return m_wastegateMassFlow; }     // kg/s through the valve
        double wastegateOutletVelocity() const {
            return hasWastegatePipe() ? m_wastegatePipe->velocity(m_wastegatePipe->cellCount() - 1) : 0.0;
        }
        double wastegateOutletArea() const { return hasWastegatePipe() ? m_wastegatePipe->endFaceArea(+1) : 0.0; }
        // Time sound takes from the ports to the open end
        double travelTime() const;
        double outletPressure() const;
        double outletTemperature() const;
        GasSystem::Mix outletMix() const;

        // Accounting
        double totalMass() const;
        double totalEnergy() const;
        inline double massIn() const {
            double sum = 0.0;
            for (const Primary &prim : m_primaries) sum += prim.massIn;
            return sum;
        }       // through the ports, net into the pipes
        inline double massOut() const { return m_massOut; }     // through the open end, net out
        inline double initialMass() const { return m_initialMass; }
        inline int lastSubSteps() const { return m_lastSubSteps; }
        // kg/s through port i in the last sub-step, positive into the pipe
        inline double portMassFlow(int i) const { return m_primaries[i].lastMassFlow; }
        int cellCount() const;

        inline int primaryCount() const { return static_cast<int>(m_primaries.size()); }
        inline Pipe1D &primaryPipe(int i) { return m_primaries[i].pipe; }
        inline const Pipe1D &primaryPipe(int i) const { return m_primaries[i].pipe; }
        inline int collectorPipeCount() const { return static_cast<int>(m_collector.size()); }
        inline Pipe1D &collectorPipe(int i) { return *m_collector[i]; }
        inline const Pipe1D &collectorPipe(int i) const { return *m_collector[i]; }
        inline const Parameters &parameters() const { return m_params; }
        inline double junctionPressure() const { return m_junction.pressure; }

        // Compressible orifice mass flow (kg/s) from stagnation (p0, T0) to pd
        double orificeFlow(double CdA, double p0, double T0, double pd) const;

        // Characteristic junctions (exposed for tests)
        // Two pipes meeting end to end: a's right end to b's left end.
        void junction2(Pipe1D &a, Pipe1D &b, Junction &j) const;
        struct JunctionEnd {
            Pipe1D *pipe;
            int side;
        };
        void junctionN(JunctionEnd *ends, int count, Junction &j) const;

        // In front of the turbine
        double getVolutePressure() const { return m_volute.pressure(); }

    protected:
        void portBoundary(Primary &prim, double dts, bool held);
        void portFace(const Primary &prim, const GasSystem *port, double dts, double guess, double *flux,
                      double *facePressure) const;
        void applyPortFlux(GasSystem &port, const double *flux, double dt) const;
        void applyNetworkBoundaries(double dt);
        void fillTurbineVolumes(Pipe1D &before, Pipe1D &behind, double dt);
        void fillFrom(Pipe1D &pipe, int side, GasSystem &volume, double dt);
        void expandThroughTurbine(double dt);
        void expandThroughWastegate(double dt);
        // Moves up to massFlow * dt between two volumes, work is taken from every kg. Returns kg.
        double transfer(GasSystem &from, GasSystem &to, double massFlow, double work, double dt);
        GasSystem m_volute, m_turbineOutlet, m_wastegateOutlet;
        double cflStep() const;
        void syncPipes();
        // Parts of syncPipes(): every boundary between pipes by itself, then every pipe by itself, then the accounts
        virtual void prepareSync();
        virtual int boundaryCount() const;
        void applyBoundary(int i, double dt);
        virtual void finishBoundaries();
        virtual void advancePipe(int i);
        virtual void finishSync();
        // Primaries, collector, wastegate pipe: the order of advancePipe()
        const Pipe1D &pipe(int i) const;
        virtual int pipeCount() const { return primaryCount() + collectorPipeCount() + (hasWastegatePipe() ? 1 : 0); }
        virtual void advanceLockStep(double dt);
        double gammaValue() const { return m_gamma; }

    protected:
        Parameters m_params;
        std::vector<Primary> m_primaries;
        std::vector<Pipe1D *> m_collector;
        Pipe1D *m_wastegatePipe = nullptr;
        std::vector<Junction> m_collectorJunctions;
        Junction m_junction;
        std::vector<JunctionEnd> m_junctionEnds;
        bool m_built;

        double m_gamma, m_R, m_cp;
        // gamma = 1 + 2 / dof: with s = (p / p_ref)^((gamma - 1) / (2 gamma)), p = p_ref s^(dof + 2) and
        // rho = rho_ref s^dof, so the port boundary needs integer powers of s instead of pow()
        int m_dof;
        double m_prc, m_psic;       // critical pressure ratio and choked flow function
        double m_tc;                // (critical pressure ratio)^((gamma - 1) / (2 gamma)) = sqrt(2 / (gamma + 1))
        double m_atmScalars[Pipe1D::ScalarCount];

        double m_outletMassFlow;
        double m_outletMassFlowDerivative;
        double m_massOut, m_initialMass;
        int m_lastSubSteps;
        // accumulated by advance() over the current simulation step
        double m_stepOutflow, m_stepTime;
        // The same as outside air pushed away: volume times outside density
        double m_stepDisplaced = 0.0, m_displacedFlow = 0.0, m_displacedFlowDerivative = 0.0;
        double m_stepWastegate = 0.0, m_wastegateFlow = 0.0, m_wastegateFlowDerivative = 0.0;
        double m_wastegateMassFlow = 0.0;
        double displacedFlow(const Pipe1D &pipe) const;
        int m_stepSubSteps;
        double m_pending;            // time the ports are ahead of the held pipes (holdPipes)
        double m_dxMin;
};

#endif /* ATG_ENGINE_SIM_EXHAUST_NETWORK_H */
