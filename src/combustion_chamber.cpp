#include <cstdio>
#include <cstdlib>
#include "../include/combustion_chamber.h"

#include "../include/constants.h"
#include "../include/units.h"
#include "../include/piston.h"
#include "../include/connecting_rod.h"
#include "../include/utilities.h"
#include "../include/exhaust_system.h"
#include "../include/cylinder_bank.h"
#include "../include/engine.h"

#include <cmath>

CombustionChamber::CombustionChamber() {
    m_crankcasePressure = 0.0;
    m_piston = nullptr;
    m_head = nullptr;
    m_engine = nullptr;
    m_pistonSpeed = nullptr;
    m_pressure = nullptr;
    m_lit = false;
    m_litLastFrame = false;
    m_peakTemperature = 0;

    m_meanPistonSpeedToTurbulence = nullptr;
    m_nBurntFuel = 0;

    m_manifoldToRunnerFlowRate = 0;
    m_primaryToCollectorFlowRate = 0;
    m_cylinderWidthApproximation = 0;
    m_cylinderCrossSectionSurfaceArea = 0;

    m_lastTimestepTotalExhaustFlow = 0;
    m_lastTimestepTotalIntakeFlow = 0;
    m_exhaustFlow = 0;
    m_exhaustFlowRate = 0;
    m_intakeFlowRate = 0;
    m_heatTransferCoefficient = 0;
    m_expanding = false;

    m_fuel = nullptr;
    m_exhaustPrimaryIndex = -1;
}

CombustionChamber::~CombustionChamber() {
    assert(m_pistonSpeed == nullptr);
    assert(m_pressure == nullptr);
}

void CombustionChamber::initialize(const Parameters &params) {
    // Every cylinder varies on its own
    m_generator.seed(params.Piston->getCylinderIndex()
        + 16 * params.Head->getCylinderBank()->getIndex() + 1);
    // No two cylinders of a real engine breathe and burn alike: tolerances of
    // valves, injectors and compression, and the way the air is shared out
    m_flowBias = 0.025 * m_cycleVariation(m_generator);
    m_fuelBias = -0.02 * std::abs(m_cycleVariation(m_generator));
    m_burnBias = 0.06 * m_cycleVariation(m_generator);

    m_piston = params.Piston;
    m_head = params.Head;
    m_fuel = params.Fuel;
    m_crankcasePressure = params.CrankcasePressure;
    m_meanPistonSpeedToTurbulence = params.MeanPistonSpeedToTurbulence;

    m_pistonSpeed = new double[StateSamples];
    m_pressure = new double[StateSamples];
    for (int i = 0; i < StateSamples; ++i) {
        m_pistonSpeed[i] = 0;
        m_pressure[i] = 0;
    }

    Intake *intake = m_head->getIntake(m_piston->getCylinderIndex());
    ExhaustSystem *exhaust = m_head->getExhaustSystem(m_piston->getCylinderIndex());

    m_manifoldToRunnerFlowRate = intake->getRunnerFlowRate();
    m_primaryToCollectorFlowRate = exhaust->getPrimaryFlowRate();

    const double bore_r = m_head->getCylinderBank()->getBore() / 2.0;
    m_cylinderCrossSectionSurfaceArea = constants::pi * bore_r * bore_r;
    m_cylinderWidthApproximation = std::sqrt(m_cylinderCrossSectionSurfaceArea);

    const double height = getVolume() / m_cylinderCrossSectionSurfaceArea;
    m_system.setGeometry(
        m_cylinderWidthApproximation,
        height,
        1.0,
        0.0);

    const double intakeRunnerCrossSection = m_head->getIntakeRunnerCrossSectionArea();
    const double intakeRunnerWidth = std::sqrt(intakeRunnerCrossSection);
    const double manifoldRunnerLength = intake->getRunnerLength();
    const double manifoldRunnerVolume = intakeRunnerCrossSection * manifoldRunnerLength;
    double totalIntakeRunnerVolume = m_head->getIntakeRunnerVolume() + manifoldRunnerVolume;
    if (!intake->isLumped()) {
        // The runner is a pipe of its own, only the last bit at the valve stays lumped
        const double portLength = units::distance(2.0, units::cm);
        intake->attachRunner(
            &m_intakeRunnerAndManifold,
            totalIntakeRunnerVolume / intakeRunnerCrossSection - portLength,
            intakeRunnerCrossSection);
        totalIntakeRunnerVolume = portLength * intakeRunnerCrossSection;
    }
    const double overallIntakeRunnerLength = totalIntakeRunnerVolume / intakeRunnerCrossSection;
    m_intakeRunnerAndManifold.initialize(
        units::pressure(1.0, units::atm),
        totalIntakeRunnerVolume,
        units::celcius(25.0));
    m_intakeRunnerAndManifold.setGeometry(
        overallIntakeRunnerLength,
        intakeRunnerWidth,
        1.0,
        0.0);

    const double exhaustRunnerCrossSection = m_head->getExhaustRunnerCrossSectionArea();
    const double exhaustRunnerWidth = std::sqrt(exhaustRunnerCrossSection);
    const double exhaustTubeLength =
        exhaust->getPrimaryTubeLength() + m_head->getHeaderPrimaryLength(m_piston->getCylinderIndex());
    double totalExhaustRunnerVolume;
    if (exhaust->isLegacy()) {
        // Lumped model: the runner volume holds the port and the whole primary tube.
        const double exhaustTubeVolume = exhaustRunnerCrossSection * exhaustTubeLength;
        totalExhaustRunnerVolume = m_head->getExhaustRunnerVolume() + exhaustTubeVolume;
    }
    else {
        // 1-D model: the primary tube is a pipe of its own; the lumped volume
        // is only the head's exhaust port, which feeds the pipe's first cell.
        // Floor at one cell's worth of volume so a zero port volume still works.
        const double minimumPortVolume = exhaustRunnerCrossSection * units::distance(2.0, units::cm);
        totalExhaustRunnerVolume = std::fmax(m_head->getExhaustRunnerVolume(), minimumPortVolume);
        m_exhaustPrimaryIndex = exhaust->attachPrimary(
            &m_exhaustRunnerAndPrimary,
            exhaustTubeLength,
            exhaustRunnerCrossSection,
            exhaust->getPrimaryFlowRate());
    }
    const double overallExhaustRunnerLength = totalExhaustRunnerVolume / exhaustRunnerCrossSection;
    m_exhaustRunnerAndPrimary.initialize(
        units::pressure(1.0, units::atm),
        totalExhaustRunnerVolume,
        units::celcius(25.0));
    m_exhaustRunnerAndPrimary.setGeometry(
        overallExhaustRunnerLength,
        exhaustRunnerWidth,
        1.0,
        0.0);
}

void CombustionChamber::destroy() {
    if (m_pistonSpeed != nullptr) delete[] m_pistonSpeed;
    if (m_pressure != nullptr) delete[] m_pressure;

    m_pistonSpeed = nullptr;
    m_pressure = nullptr;
}

double CombustionChamber::getVolume() const {
    const double combustionPortVolume = m_head->getCombustionChamberVolume();
    const CylinderBank *bank = m_head->getCylinderBank();

    const double area = bank->boreSurfaceArea();
    const double s =
        m_piston->relativeX() * bank->getDx()
        + m_piston->relativeY() * bank->getDy();
    const double sweep =
        area * (bank->getDeckHeight() - s - m_piston->getCompressionHeight());

    return sweep + combustionPortVolume - m_piston->getDisplacement();
}

double CombustionChamber::pistonSpeed() const {
    const CylinderBank *bank = m_head->getCylinderBank();
    return
        m_piston->m_body.v_x * bank->getDx()
        + m_piston->m_body.v_y * bank->getDy();
}

double CombustionChamber::calculateMeanPistonSpeed() const {
    double avg = 0;
    for (int i = 0; i < StateSamples; ++i) {
        avg += m_pistonSpeed[i];
    }

    avg /= StateSamples;
    return avg;
}

double CombustionChamber::calculateFiringPressure() const {
    double firingPressure = 0;
    for (int i = 0; i < StateSamples; ++i) {
        if (m_pressure[i] > firingPressure) {
            firingPressure = m_pressure[i];
        }
    }

    return firingPressure;
}

bool CombustionChamber::popLitLastFrame() {
    const bool lit = m_litLastFrame;
    m_litLastFrame = false;

    return lit;
}

void CombustionChamber::ignite() {
    static const bool sparks = std::getenv("ENGINE_SIM_SPARKS") != nullptr;
    if (sparks) {
        const auto x = m_system.mix();
        const double res = clamp(x.p_inert - x.p_o2 * (1 / units::AirOxygenFraction - 1));
        const double afr = x.p_o2 / (x.p_fuel + 1e-12);
        std::fprintf(stderr, "SPARK %d lit %d lam %.2f res %.2f T %.0f P %.0f sl %.2f last %.2f n %.5f port %.3f\n", m_piston->getCylinderIndex() + 10 * m_head->getCylinderBank()->getIndex(), (int)m_lit,
            afr / m_fuel->getMolecularAfr(), res, m_system.temperature(), m_system.pressure() / 1000, m_fuel->laminarBurningVelocity(afr, m_system.temperature(), m_system.pressure(), res), m_flameEvent.burnedFraction, m_system.n(), m_intakeRunnerAndManifold.mix().p_fuel);
    }
    if (!m_lit) {
        if (m_system.mix().p_fuel == 0) return;

        const double afr = m_system.mix().p_o2 / m_system.mix().p_fuel;
        const double equivalenceRatio = afr / m_fuel->getMolecularAfr();
        if (equivalenceRatio < 0.5) return;
        else if (equivalenceRatio > 1.9) return;

        // Inert gas beyond what came in with the oxygen is left over from the
        // previous cycle
        const double residualFraction = clamp(
            m_system.mix().p_inert
            - m_system.mix().p_o2 * (1 / units::AirOxygenFraction - 1));
        // Too diluted, too lean or too rich to sustain a flame
        if (m_fuel->laminarBurningVelocity(
            afr, m_system.temperature(), m_system.pressure(), residualFraction) <= 0)
        {
            return;
        }

        // The turbulence at the spark plug is different in every cycle, which
        // is what makes the cycles of a real engine differ
        const double variation =
            0.1 * m_fuel->getBurningEfficiencyRandomness()
            * m_cycleVariation(m_generator)
            // Leftover gas is never mixed in evenly, which makes a light load rough
            + (residualFraction * m_cycleVariation(m_generator) + m_burnBias);
        m_flameEvent.turbulence =
            (1 + variation)
            * m_meanPistonSpeedToTurbulence->sampleTriangle(calculateMeanPistonSpeed());
        m_flameEvent.lengthScale =
            0.2 * getVolume() / m_cylinderCrossSectionSurfaceArea;
        m_flameEvent.residualFraction = residualFraction;
        m_flameEvent.entrainedFraction = 0;
        m_flameEvent.burnedFraction = 0;
        m_flameEvent.lastVolume = getVolume();
        m_flameEvent.travel_x = 0;
        m_flameEvent.travel_y = 0;
        m_flameEvent.lit_n = 0;
        m_flameEvent.total_n = m_system.n();
        m_flameEvent.percentageLit = 0;
        m_flameEvent.globalMix = m_system.mix();
        m_flameEvent.referencePressure = m_system.pressure();
        m_flameEvent.referenceVolume = m_system.volume();
        m_flameEvent.referenceTemperature = m_system.temperature();
        m_expanding = true;
        m_lit = true;
        m_litLastFrame = true;
        m_flameEvent.efficiency =
            (1 + m_fuelBias) * m_fuel->getMaxBurningEfficiency();
    }
}

void CombustionChamber::update(double dt) {
    m_system.setVolume(getVolume());

    updateCycleStates();

    m_intakeFlowRate = (1 + m_flowBias) * m_head->intakeFlowRate(m_piston->getCylinderIndex());
    m_exhaustFlowRate = m_head->exhaustFlowRate(m_piston->getCylinderIndex());

    if (m_exhaustFlowRate > 0) m_expanding = false;
    m_heatTransferCoefficient = calculateHeatTransferCoefficient();
    m_filmFriction = calculateFilmFriction();
}

double CombustionChamber::calculateHeatTransferCoefficient() const {
    // Woschni correlation (SAE 670931) in the form given by Heywood
    const Crankshaft *crankshaft = m_engine->getOutputCrankshaft();
    const double stroke = 2 * crankshaft->getThrow();
    const double meanPistonSpeed =
        stroke * std::abs(crankshaft->m_body.v_theta) / constants::pi;
    const double bore = m_head->getCylinderBank()->getBore();
    const double P = m_system.pressure();
    const double T = std::fmax(m_system.temperature(), 1.0);

    const bool gasExchange = m_intakeFlowRate > 0 || m_exhaustFlowRate > 0;
    double gasVelocity = (gasExchange ? 6.18 : 2.28) * meanPistonSpeed;
    if (m_expanding && m_flameEvent.referencePressure > 0) {
        const double motoredPressure =
            m_flameEvent.referencePressure
            * std::pow(m_flameEvent.referenceVolume / m_system.volume(), 1.3);
        const double sweptVolume = m_cylinderCrossSectionSurfaceArea * stroke;

        gasVelocity +=
            3.24E-3
            * (sweptVolume * m_flameEvent.referenceTemperature)
            / (m_flameEvent.referencePressure * m_flameEvent.referenceVolume)
            * std::fmax(P - motoredPressure, 0.0);
    }

    // Correlation expects pressure in kPa
    return 3.26
        * std::pow(bore, -0.2)
        * std::pow(std::fmax(P, 0.0) / 1000, 0.8)
        * std::pow(T, -0.55)
        * std::pow(gasVelocity, 0.8);
}

static double hotGasEnergyPerMol(double T);

void CombustionChamber::flow(double dt) {
    if (m_system.temperature() > m_peakTemperature) {
        m_peakTemperature = m_system.temperature();
    }

    const double volume = getVolume();
    const double cylinderHeight = volume / m_cylinderCrossSectionSurfaceArea;
    const double cylinderSurfaceArea =
        cylinderHeight * constants::pi * m_head->getCylinderBank()->getBore()
        + m_cylinderCrossSectionSurfaceArea * 2;

    const double dT = units::celcius(90.0) - m_system.temperature();

    m_system.changeEnergy(dT * cylinderSurfaceArea * m_heatTransferCoefficient * dt);
    // Gas that comes in brings what it holds at its temperature, gas that
    // leaves takes its share
    const auto moveHotGas = [this](double n0, double inflow, double T) {
        if (inflow > 0) m_hotGasEnergy += inflow * hotGasEnergyPerMol(T);
        else if (n0 > 0) m_hotGasEnergy *= std::fmax(1 + inflow / n0, 0.0);
    };

    double n0 = m_system.n();
    const double blowby =
        m_system.flow(m_piston->getBlowbyK(), dt, m_crankcasePressure, units::celcius(25.0));
    moveHotGas(n0, -blowby, units::celcius(25.0));

    Intake *intake = m_head->getIntake(m_piston->getCylinderIndex());
    ExhaustSystem *exhaust = m_head->getExhaustSystem(m_piston->getCylinderIndex());

    const double start_n = m_system.n();

    GasSystem::FlowParameters flowParams;
    flowParams.dt = dt;

    flowParams.k_flow = m_manifoldToRunnerFlowRate;
    flowParams.crossSectionArea_0 = intake->getPlenumCrossSectionArea();
    flowParams.crossSectionArea_1 = m_head->getIntakeRunnerCrossSectionArea();
    flowParams.direction_x = 1.0;
    flowParams.direction_y = 0.0;
    flowParams.system_0 = &intake->m_system;
    flowParams.system_1 = &m_intakeRunnerAndManifold;
    if (intake->isLumped()) GasSystem::flow(flowParams);

    m_intakeRunnerAndManifold.dissipateExcessVelocity();

    flowParams.k_flow = m_intakeFlowRate;
    flowParams.crossSectionArea_0 = m_head->getIntakeRunnerCrossSectionArea();
    flowParams.crossSectionArea_1 = volume / cylinderHeight;
    flowParams.direction_x = 1.0;
    flowParams.direction_y = 0.0;
    flowParams.system_0 = &m_intakeRunnerAndManifold;
    flowParams.system_1 = &m_system;
    n0 = m_system.n();
    const double T_intake = m_intakeRunnerAndManifold.temperature();
    const double intakeFlow = GasSystem::flow(flowParams);
    moveHotGas(n0, intakeFlow, T_intake);

    m_intakeRunnerAndManifold.dissipateExcessVelocity();
    m_system.dissipateExcessVelocity();

    flowParams.k_flow = m_exhaustFlowRate;
    flowParams.crossSectionArea_0 = volume / cylinderHeight;
    flowParams.crossSectionArea_1 = m_head->getExhaustRunnerCrossSectionArea();
    flowParams.direction_x = 1.0;
    flowParams.direction_y = 0.0;
    flowParams.system_0 = &m_system;
    flowParams.system_1 = &m_exhaustRunnerAndPrimary;
    n0 = m_system.n();
    const double T_exhaust = m_exhaustRunnerAndPrimary.temperature();
    const double exhaustFlow = GasSystem::flow(flowParams);
    moveHotGas(n0, -exhaustFlow, T_exhaust);

    m_system.dissipateExcessVelocity();
    m_exhaustRunnerAndPrimary.dissipateExcessVelocity();

    if (exhaust->isLegacy()) {
        flowParams.k_flow = m_primaryToCollectorFlowRate;
        flowParams.crossSectionArea_0 = m_head->getExhaustRunnerCrossSectionArea();
        flowParams.crossSectionArea_1 = exhaust->getCollectorCrossSectionArea();
        flowParams.direction_x = 1.0;
        flowParams.direction_y = 0.0;
        flowParams.system_0 = &m_exhaustRunnerAndPrimary;
        flowParams.system_1 = exhaust->getSystem();
        GasSystem::flow(flowParams);
    }
    // 1-D model: the port volume exchanges with its primary pipe inside ExhaustSystem::advanceNetwork(), which
    // the simulator calls after every cylinder has flowed (the port boundary is solved with the pipe)

    m_intakeRunnerAndManifold.updateVelocity(dt, intake->getVelocityDecay());
    m_system.updateVelocity(dt, 0.5);
    m_exhaustRunnerAndPrimary.updateVelocity(dt, exhaust->getVelocityDecay());

    if (std::abs(intakeFlow) > 1E-9 && m_lit) {
        m_lit = false;
    }

    m_exhaustFlow = exhaustFlow;
    m_lastTimestepTotalExhaustFlow += exhaustFlow;
    m_lastTimestepTotalIntakeFlow += intakeFlow;

    if (m_lit) {
        updateFlame(dt);
    }

    balanceHotGasEnergy();
}

static double hotGasEnergyPerMol(double T) {
    // Heat capacity above 5/2 R fitted to c_v / R of 3.1 at 600 K and 4.2 at
    // 2500 K, i.e. ratios of heat capacities of 1.32 and 1.24
    return constants::R * (0.25 + 0.285E-3 * T) * T;
}

void CombustionChamber::balanceHotGasEnergy() {
    const double nR = m_system.n() * constants::R;
    if (nR <= 0) return;

    // Solve (5/2 T + 0.25 T + 0.285E-3 T^2) n R = total for T
    const double total = m_system.kineticEnergy() + m_hotGasEnergy;
    const double b = 0.5 * m_system.degreesOfFreedom() + 0.25;
    const double a = 0.285E-3;
    const double T =
        2 * (total / nR) / (b + std::sqrt(b * b + 4 * a * std::fmax(total, 0.0) / nR));

    m_hotGasEnergy = m_system.n() * hotGasEnergyPerMol(T);
    m_system.changeEnergy(total - m_hotGasEnergy - m_system.kineticEnergy());
}

// Volume and front area of a sphere of radius r around a spark plug in the
// middle of the roof of a flat chamber with radius R and height h
static void flameGeometry(double r, double R, double h, double *volume, double *area) {
    const double z1 = std::fmin(r, h);
    const double z0 = (r > R) ? std::fmin(std::sqrt(r * r - R * R), z1) : 0.0;
    *volume =
        constants::pi * (R * R * z0 + r * r * (z1 - z0) - (z1 * z1 * z1 - z0 * z0 * z0) / 3);
    *area = 2 * constants::pi * r * (z1 - z0);
}

void CombustionChamber::updateFlame(double dt) {
    // Turbulent entrainment: the front takes in unburned mixture at the speed
    // of the turbulence plus the laminar flame, and the eddies it took in burn
    // from their surface inwards. After Blizard and Keck (SAE 740191) and
    // Tabaczynski et al. (SAE 770647).
    FlameEvent &flame = m_flameEvent;

    const double V = m_system.volume();
    const double P = m_system.pressure();
    const double R = m_head->getCylinderBank()->getBore() / 2;
    const double h = V / m_cylinderCrossSectionSurfaceArea;

    // The unburned gas ahead of the flame is compressed without heat exchange
    const double compression = std::fmax(P / flame.referencePressure, 1E-3);
    const double T_u = flame.referenceTemperature * std::pow(compression, 0.25);
    const double rho_u =
        P * units::AirMolecularMass / (constants::R * T_u);
    const double rho_ref =
        flame.referencePressure * units::AirMolecularMass
        / (constants::R * flame.referenceTemperature);

    // Burned gas takes up more room than the mixture it was made of, by the
    // temperature rise at constant pressure
    const double fuelToBurn = std::fmin(
        flame.globalMix.p_fuel,
        flame.globalMix.p_o2 / m_fuel->getMolecularAfr());
    const double heatPerMol =
        fuelToBurn * flame.efficiency * m_fuel->getMolecularMass() * m_fuel->getEnergyDensity();
    const double burnedHeatCapacity = 5.0 * constants::R;   // c_p at about 2000 K
    const double expansion = 1 + heatPerMol / (burnedHeatCapacity * T_u);
    const double pending = flame.entrainedFraction - flame.burnedFraction;
    const double hotShare = pending + flame.burnedFraction * expansion;

    const double kernel = units::distance(1.0, units::mm);
    const double kernelVolume = (2.0 / 3) * constants::pi * kernel * kernel * kernel;
    const double flameVolume = clamp(
        V * hotShare / (hotShare + 1 - flame.entrainedFraction), kernelVolume, V);

    double lower = 0, upper = std::sqrt(R * R + h * h);
    double flameV, flameArea;
    for (int i = 0; i < 20; ++i) {
        const double r = 0.5 * (lower + upper);
        flameGeometry(r, R, h, &flameV, &flameArea);
        if (flameV < flameVolume) lower = r;
        else upper = r;
    }
    const double radius = 0.5 * (lower + upper);

    const double afr = flame.globalMix.p_o2 / flame.globalMix.p_fuel;
    const double S_L = m_fuel->laminarBurningVelocity(afr, T_u, P, flame.residualFraction);

    // Eddies are squeezed together with the unburned gas
    const double squeeze = std::cbrt(rho_u / rho_ref);
    // Calibrated once, for every engine: real chambers add squish and tumble to
    // the turbulence of a plain disk
    const double u = 1.4 * flame.turbulence * squeeze;
    const double L = flame.lengthScale / squeeze;
    const double viscosity = 3.3E-7 * std::pow(T_u, 0.7) / rho_u;
    const double microscale = L * std::sqrt(15 * viscosity / std::fmax(u * L, 1E-6));

    // A small kernel is only wrinkled by the eddies smaller than itself
    const double development = 1 - std::exp(-radius / L);
    const double mass = m_system.n() * units::AirMolecularMass;

    const double laminar = rho_u * flameArea * S_L / mass;
    const double entrainment = rho_u * flameArea * (u * development + S_L) / mass;

    const double burned = clamp(
        flame.burnedFraction + dt * (laminar + pending * S_L / microscale));
    flame.entrainedFraction =
        clamp(flame.entrainedFraction + dt * entrainment, burned, 1.0);

    const double n = (burned - flame.burnedFraction) * m_system.n();
    const double fuelBurned = m_system.react(n * flame.efficiency, flame.globalMix);
    const double massFuelBurned = fuelBurned * m_fuel->getMolecularMass();
    m_system.changeEnergy(massFuelBurned * m_fuel->getEnergyDensity());
    m_nBurntFuel += massFuelBurned;

    flame.lit_n += n;
    flame.burnedFraction = flame.percentageLit = burned;
    flame.travel_x = std::fmin(radius, R);
    flame.travel_y = std::fmin(radius, h);
    flame.lastVolume = V;

    if (burned > 0.999) m_lit = false;
}

double CombustionChamber::lastEventAfr() const {
    const double totalFuel = m_flameEvent.globalMix.p_fuel * m_flameEvent.total_n;
    const double totalOxygen = m_flameEvent.globalMix.p_o2 * m_flameEvent.total_n;
    const double totalInert = m_flameEvent.globalMix.p_inert * m_flameEvent.total_n;

    constexpr double octaneMolarMass = units::mass(114.23, units::g);
    constexpr double oxygenMolarMass = units::mass(31.9988, units::g);
    constexpr double nitrogenMolarMass = units::mass(28.014, units::g);

    if (totalFuel == 0) return 0;
    else {
        return
            (oxygenMolarMass * totalOxygen + totalInert * nitrogenMolarMass)
            / (totalFuel * octaneMolarMass);
    }
}

double CombustionChamber::lastEventLambda() const {
    const GasSystem::Mix &mix = m_flameEvent.globalMix;
    return (mix.p_fuel > 0)
        ? mix.p_o2 / (mix.p_fuel * m_fuel->getMolecularAfr())
        : 0;
}

double CombustionChamber::calculateFrictionForce(double v_s) const {
    const double v_st = m_frictionModel.breakawayFrictionVelocity * constants::root_2;
    const double F_brk = m_frictionModel.breakawayFriction;
    const double v = std::abs(v_s);

    // Rings and skirt ride on an oil film, dry friction only shows up around
    // the dead centres
    const double F_1 = (v_st > 0) ? v / v_st : 0.0;
    const double F_breakaway =
        constants::root_2 * constants::e * F_brk * std::exp(-F_1 * F_1) * F_1;

    return
        F_breakaway
        + m_filmFriction
        + m_frictionModel.viscousFrictionCoefficient * v;
}

double CombustionChamber::calculateFilmFriction() const {
    // Friction mean effective pressure after Chen and Flynn (SAE 650733) with
    // the coefficients commonly used for spark ignition engines. It is spread
    // evenly over the four strokes. friction_k scales it, 0.06 is the default.
    const double S_p = calculateMeanPistonSpeed();
    const double fmep =
        units::pressure(0.4, units::bar)
        + 0.005 * calculateFiringPressure()
        + units::pressure(0.09, units::bar) * S_p
        + units::pressure(0.0009, units::bar) * S_p * S_p;

    return (m_frictionModel.frictionCoeff / 0.06)
        * fmep * m_cylinderCrossSectionSurfaceArea / 4;
}

void CombustionChamber::updateCycleStates() {
    double crankAngle = m_engine->getOutputCrankshaft()->getCycleAngle();
    if (std::isnan(crankAngle) || std::isinf(crankAngle)) {
        crankAngle = 0.0;
    }

    const int i = (int)std::round((crankAngle / (4 * constants::pi)) * (StateSamples - 1.0));

    m_pistonSpeed[i] = std::abs(pistonSpeed());
    m_pressure[i] = m_system.pressure();
}

void CombustionChamber::apply(atg_scs::SystemState *system) {
    CylinderBank *bank = m_head->getCylinderBank();
    const double area = (bank->getBore() * bank->getBore() / 4.0) * constants::pi;
    const double v_x = system->v_x[m_piston->m_body.index];
    const double v_y = system->v_y[m_piston->m_body.index];

    const double v_s =
        v_x * bank->getDx() + v_y * bank->getDy();

    const double pressureDifferential = m_system.pressure() - m_crankcasePressure;
    const double force = -area * pressureDifferential;

    if (std::isnan(force) || std::isinf(force)) {
        assert(false);
    }

    constexpr double limit = 1E-3;
    const double abs_v_s = std::fmin(std::abs(v_s), limit);
    const double attenuation = abs_v_s / limit;

    const double F = calculateFrictionForce(v_s) * attenuation;
    const double F_fric = (v_s > 0)
        ? -F
        : F;

    system->applyForce(
        0.0,
        0.0,
        (force + F_fric) * bank->getDx(),
        (force + F_fric) * bank->getDy(),
        m_piston->m_body.index);
}

double CombustionChamber::getFrictionForce() const {
    CylinderBank *bank = m_head->getCylinderBank();
    const double v_x = m_piston->m_body.v_x;
    const double v_y = m_piston->m_body.v_y;

    const double v_s =
        v_x * bank->getDx() + v_y * bank->getDy();

    return calculateFrictionForce(v_s);
}
