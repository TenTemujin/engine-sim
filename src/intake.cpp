#include "../include/intake.h"

#include "../include/units.h"

#include <cmath>

Intake::Intake() {
    m_inputFlowK = 0;
    m_idleFlowK = 0;
    m_flow = 0;
    m_throttle = 1.0;
    m_idleThrottlePlatePosition = 0.0;
    m_crossSectionArea = 0.0;
    m_flowRate = 0;
    m_totalFuelInjected = 0;
    m_molecularAfr = 0;
    m_runnerLength = 0;
}

Intake::~Intake() {
    /* void */
}

void Intake::initialize(Parameters &params) {
    const double width = std::sqrt(params.CrossSectionArea);
    m_system.initialize(
        units::pressure(1.0, units::atm),
        params.volume,
        units::celcius(25.0));
    m_system.setGeometry(
        width,
        params.volume / params.CrossSectionArea,
        1.0,
        0.0);

    m_atmosphere.initialize(
        units::pressure(1.0, units::atm),
        units::volume(1000.0, units::m3),
        units::celcius(25.0));
    m_atmosphere.setGeometry(
        units::distance(100.0, units::m),
        units::distance(100.0, units::m),
        1.0,
        0.0);

    m_inputFlowK = params.InputFlowK;
    m_molecularAfr = params.MolecularAfr;
    m_idleFlowK = params.IdleFlowK;
    m_idleThrottlePlatePosition = params.IdleThrottlePlatePosition;
    m_runnerLength = params.RunnerLength;
    m_crossSectionArea = params.CrossSectionArea;
    m_velocityDecay = params.VelocityDecay;
    m_runnerFlowRate = params.RunnerFlowRate;
    m_ductLength = params.DuctLength;
    m_ductDiameter = params.DuctDiameter;
    m_pipeCellSize = params.PipeCellSize;
}

void Intake::destroy() {
    /* void */
}

GasSystem::Mix Intake::mainMix() const {
    if (m_airOnly) return { 0.0, 1 - units::AirOxygenFraction, units::AirOxygenFraction };

    const double ideal_afr = m_targetLambda * m_molecularAfr / units::AirOxygenFraction;
    const double p_air = ideal_afr / (1 + ideal_afr);
    GasSystem::Mix mix;
    mix.p_fuel = 1 - p_air;
    mix.p_inert = p_air * (1 - units::AirOxygenFraction);
    mix.p_o2 = p_air * units::AirOxygenFraction;
    return mix;
}

void Intake::process(double dt) {
    const GasSystem::Mix fuelAirMix = mainMix();

    const double idle_afr = 2.0;
    const double p_idle_air = idle_afr / (1 + idle_afr);
    GasSystem::Mix fuelMix;
    fuelMix.p_fuel = (1.0 - p_idle_air);
    fuelMix.p_inert = p_idle_air * (1 - units::AirOxygenFraction);
    fuelMix.p_o2 = p_idle_air * units::AirOxygenFraction;

    const double throttle = getThrottlePlatePosition();
    const double flowAttenuation = std::cos(throttle * constants::pi / 2);

    GasSystem::FlowParameters flowParams;
    flowParams.crossSectionArea_0 = units::area(10, units::m2);
    flowParams.crossSectionArea_1 = m_crossSectionArea;
    flowParams.direction_x = 0.0;
    flowParams.direction_y = -1.0;
    flowParams.dt = dt;

    if (isLumped()) {
        m_atmosphere.reset(outsidePressure(), outsideTemperature(), fuelAirMix);
        flowParams.system_0 = &m_atmosphere;
        flowParams.system_1 = &m_system;
        flowParams.k_flow = flowAttenuation * m_inputFlowK;
        m_flow = m_system.flow(flowParams);
    }
    else {
        m_network.setOutsideMix(fuelAirMix);
        m_network.setOutside(outsidePressure(), outsideTemperature());
        m_network.setThrottleArea(
            flowAttenuation * m_inputFlowK * std::sqrt(units::AirMolecularMass));
        m_flow = m_network.throttleFlow() * dt;
    }

    m_atmosphere.reset(units::pressure(1.0, units::atm), units::celcius(25.0), fuelMix);
    flowParams.system_0 = &m_atmosphere;
    flowParams.system_1 = &m_system;
    flowParams.k_flow = (m_charger != nullptr) ? 0.0 : m_idleFlowK;     // the charge pipe is closed
    const double idleCircuitFlow = m_system.flow(flowParams);

    m_system.dissipateExcessVelocity();
    m_system.updateVelocity(dt, m_velocityDecay);

    if (m_flow > 0) {
        m_totalFuelInjected += fuelAirMix.p_fuel * m_flow;
    }

    if (idleCircuitFlow > 0) {
        m_totalFuelInjected += fuelMix.p_fuel * idleCircuitFlow;
    }
}

void Intake::attachRunner(GasSystem *port, double length, double area) {
    ExhaustNetwork::PrimarySpec spec;
    spec.port = port;
    spec.length = length;
    spec.diameter = std::sqrt(4 * area / constants::pi);
    // The port losses are part of the flow table of the head. A second
    // restriction here would throttle every intake pulse twice.
    spec.orificeArea = area;
    m_network.addPrimary(spec);
}

void Intake::buildNetwork() {
    if (isLumped()) return;

    ExhaustNetwork::Parameters params;
    params.cellSize = m_pipeCellSize;
    params.wallTemperature = units::celcius(50.0);
    params.atmosphericPressure = units::pressure(1.0, units::atm);
    params.atmosphericTemperature = units::celcius(25.0);
    params.initialTemperature = units::celcius(25.0);
    // Starts ready to fire, as if every port had an injector of its own
    const GasSystem::Mix mix = mainMix();
    params.atmosphericFuel = mix.p_fuel;
    params.atmosphericOxygen = mix.p_o2;
    m_system.reset(
        units::pressure(1.0, units::atm), units::celcius(25.0), mix);
    params.molarMass = units::AirMolecularMass;
    params.degreesOfFreedom = m_system.degreesOfFreedom();

    // The wide open throttle takes up 80% of the duct unless a size is given
    const double throttleArea = m_inputFlowK * std::sqrt(units::AirMolecularMass);
    ExhaustNetwork::PrimarySpec duct;
    duct.length = m_ductLength;
    duct.diameter = (m_ductDiameter > 0)
        ? m_ductDiameter
        : std::sqrt(4 * (throttleArea / 0.8) / constants::pi);
    m_network.buildIntake(params, &m_system, duct);
}

void Intake::finishNetworkStep() {
    if (!isLumped()) m_network.finishIntakeStep();
}

double Intake::outsidePressure() const {
    return (m_charger != nullptr) ? m_charger->getPressure() : units::pressure(1.0, units::atm);
}

double Intake::outsideTemperature() const {
    return (m_charger != nullptr) ? m_charger->getTemperature() : units::celcius(25.0);
}
