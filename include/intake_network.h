#ifndef ATG_ENGINE_SIM_INTAKE_NETWORK_H
#define ATG_ENGINE_SIM_INTAKE_NETWORK_H

#include "exhaust_network.h"

// 1-D pipes of one intake: a runner from every intake port to the plenum, and
// a duct from the plenum, through the throttle, to the open air. The plenum
// and the ports stay lumped volumes. Reuses the port boundary of the exhaust:
// the ports are the inlets of the runners, the plenum is the inlet of the duct
// and the still gas the runners open into.
class IntakeNetwork : public ExhaustNetwork {
    public:
        // Call after every runner was added with addPrimary()
        void buildIntake(const Parameters &params, GasSystem *plenum, const PrimarySpec &duct);

        void setThrottleArea(double area) { m_primaries.back().spec.orificeArea = area; }
        void setOutsideMix(const GasSystem::Mix &mix);

        void finishIntakeStep();

        // mol/s from the duct into the plenum
        double throttleFlow() const { return -m_primaries.back().lastMassFlow / m_params.molarMass; }

        // Gas at the mouth of the duct
        double ductVelocity() const {
            const Pipe1D &duct = m_primaries.back().pipe;
            return duct.velocity(duct.cellCount() - 1);
        }
        double ductArea() const { return m_primaries.back().pipe.endFaceArea(+1); }

    protected:
        virtual void advanceLockStep(double dt) override;
        virtual void prepareSync() override;
        virtual void advancePipe(int i) override;
        virtual int pipeCount() const override { return primaryCount(); }     // has no collector
        virtual void finishSync() override;

        GasSystem *m_plenum = nullptr;

        // State of the plenum while the pipes advance
        double m_plenumPressure = 0, m_plenumTemperature = 0;
        double m_plenumScalars[Pipe1D::ScalarCount] = {};
};

#endif /* ATG_ENGINE_SIM_INTAKE_NETWORK_H */
