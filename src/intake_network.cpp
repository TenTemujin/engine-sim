#include "../include/intake_network.h"

#include <algorithm>
#include <cmath>

void IntakeNetwork::buildIntake(
    const Parameters &params, GasSystem *plenum, const PrimarySpec &duct)
{
    m_plenum = plenum;
    addPrimary(duct);
    m_primaries.back().spec.port = plenum;
    build(params);
}

void IntakeNetwork::setOutsideMix(const GasSystem::Mix &mix) {
    m_atmScalars[0] = mix.p_fuel;
    m_atmScalars[1] = mix.p_o2;
}

void IntakeNetwork::advanceLockStep(double dt) {
    const int steps = std::max(1, static_cast<int>(std::ceil(dt / cflStep())));
    for (int i = 0; i < steps; ++i) {
        for (Primary &prim : m_primaries) portBoundary(prim, dt / steps, true);
        m_pending += dt / steps;
        syncPipes();
    }
}

void IntakeNetwork::prepareSync() {
    m_plenumPressure = m_plenum->pressure();
    m_plenumTemperature = m_plenum->temperature();
    const GasSystem::Mix mix = m_plenum->mix();
    m_plenumScalars[0] = mix.p_fuel;
    m_plenumScalars[1] = mix.p_o2;
}

void IntakeNetwork::advancePipe(int i) {
    Primary &prim = m_primaries[i];
    double flux[Pipe1D::FluxCount];
    for (int k = 0; k < Pipe1D::FluxCount; ++k) {
        flux[k] = prim.fluxSum[k] / m_pending;
        prim.fluxSum[k] = 0.0;
    }
    prim.pipe.setEndFlux(-1, flux);

    if (i == primaryCount() - 1) {
        prim.pipe.applyOpenEnd(
            +1, m_params.atmosphericPressure, m_params.atmosphericTemperature, m_atmScalars);
        m_stepDisplaced += displacedFlow(prim.pipe) * m_pending;
        m_inflow -= prim.pipe.endMassFlow(+1) * m_pending;
    }
    else prim.pipe.applyOpenEnd(+1, m_plenumPressure, m_plenumTemperature, m_plenumScalars);

    prim.pipe.advance(m_pending);
}

void IntakeNetwork::finishSync() {
    // Out of the runners is into the plenum
    for (int i = 0; i < primaryCount() - 1; ++i) {
        double flux[Pipe1D::FluxCount];
        m_primaries[i].pipe.getEndFlux(+1, flux);
        for (double &f : flux) f = -f;
        applyPortFlux(*m_plenum, flux, m_pending);
    }

    m_pending = 0.0;
}

void IntakeNetwork::finishIntakeStep() {
    if (m_stepTime <= 0) return;
    syncPipes();

    const double displaced = m_stepDisplaced / m_stepTime;
    m_displacedFlowDerivative = (displaced - m_displacedFlow) / m_stepTime;
    m_displacedFlow = displaced;
    m_stepDisplaced = m_stepTime = 0.0;
}
