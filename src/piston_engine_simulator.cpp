#include "../include/piston_engine_simulator.h"

#include "../include/camshaft.h"
#include "../include/constants.h"
#include "../include/units.h"
#include "../include/utilities.h"

#include <cmath>
#include <assert.h>
#include <chrono>
#include <set>

int PistonEngineSimulator::s_maxWorkers = 64;

PistonEngineSimulator::PistonEngineSimulator() {
    m_engine = nullptr;
    m_transmission = nullptr;
    m_vehicle = nullptr;
    m_delayFilters = nullptr;
    m_exhaustSpeedOfSound = nullptr;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_crankshaftLinks = nullptr;

    m_exhaustFlowStagingBuffer = nullptr;

    m_derivativeFilter.m_dt = 1.0;
    m_fluidSimulationSteps = 8;
}

PistonEngineSimulator::~PistonEngineSimulator() {
    assert(m_crankConstraints == nullptr);
    assert(m_cylinderWallConstraints == nullptr);
    assert(m_linkConstraints == nullptr);
    assert(m_crankshaftFrictionConstraints == nullptr);
    assert(m_exhaustFlowStagingBuffer == nullptr);
    assert(m_delayFilters == nullptr);
    assert(m_exhaustSpeedOfSound == nullptr);
}

void PistonEngineSimulator::loadSimulation(Engine *engine, Vehicle *vehicle, Transmission *transmission) {
    Simulator::loadSimulation(engine, vehicle, transmission);

    m_engine = engine;
    m_vehicle = vehicle;
    m_transmission = transmission;

    const int crankCount = m_engine->getCrankshaftCount();
    const int cylinderCount = m_engine->getCylinderCount();
    const int linkCount = cylinderCount * 2;

    if (crankCount <= 0) return;

    m_crankConstraints = new atg_scs::FixedPositionConstraint[crankCount];
    m_cylinderWallConstraints = new atg_scs::LineConstraint[cylinderCount];
    m_linkConstraints = new atg_scs::LinkConstraint[linkCount];
    m_crankshaftFrictionConstraints = new atg_scs::RotationFrictionConstraint[crankCount];
    m_crankshaftLinks = new atg_scs::ClutchConstraint[crankCount - 1];
    m_delayFilters = new DelayFilter[cylinderCount];
    m_exhaustSpeedOfSound = new double[cylinderCount];

    const double ks = 5000;
    const double kd = 10;

    for (int i = 0; i < crankCount; ++i) {
        Crankshaft *outputShaft = m_engine->getCrankshaft(0);
        Crankshaft *crankshaft = m_engine->getCrankshaft(i);

        m_crankConstraints[i].setBody(&crankshaft->m_body);
        m_crankConstraints[i].setWorldPosition(
            crankshaft->getPosX(),
            crankshaft->getPosY());
        m_crankConstraints[i].setLocalPosition(0.0, 0.0);
        m_crankConstraints[i].m_kd = kd;
        m_crankConstraints[i].m_ks = ks;

        crankshaft->m_body.p_x = crankshaft->getPosX();
        crankshaft->m_body.p_y = crankshaft->getPosY();
        crankshaft->m_body.theta = 0;
        crankshaft->m_body.m =
            crankshaft->getMass() + crankshaft->getFlywheelMass();
        crankshaft->m_body.I = crankshaft->getMomentOfInertia();

        m_crankshaftFrictionConstraints[i].m_minTorque = -crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].m_maxTorque = crankshaft->getFrictionTorque();
        m_crankshaftFrictionConstraints[i].setBody(&m_engine->getCrankshaft(i)->m_body);

        m_system->addRigidBody(&m_engine->getCrankshaft(i)->m_body);
        m_system->addConstraint(&m_crankConstraints[i]);
        m_system->addConstraint(&m_crankshaftFrictionConstraints[i]);

        if (crankshaft != outputShaft) {
            atg_scs::ClutchConstraint *crankLink = &m_crankshaftLinks[i - 1];
            crankLink->setBody1(&outputShaft->m_body);
            crankLink->setBody2(&crankshaft->m_body);

            m_system->addConstraint(crankLink);
        }
    }

    m_transmission->addToSystem(m_system, &m_vehicleMass, m_vehicle, m_engine);
    m_vehicle->addToSystem(m_system, &m_vehicleMass);

    m_vehicleDrag.initialize(&m_vehicleMass, m_vehicle);
    m_system->addConstraint(&m_vehicleDrag);

    m_vehicleMass.reset();
    m_vehicleMass.m = 1.0;
    m_vehicleMass.I = 1.0;
    m_system->addRigidBody(&m_vehicleMass);

    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        ConnectingRod *connectingRod = piston->getRod();

        CylinderBank *bank = piston->getCylinderBank();
        const double dx = std::cos(bank->getAngle() + constants::pi / 2);
        const double dy = std::sin(bank->getAngle() + constants::pi / 2);

        m_cylinderWallConstraints[i].setBody(&piston->m_body);
        m_cylinderWallConstraints[i].m_dx = dx;
        m_cylinderWallConstraints[i].m_dy = dy;
        m_cylinderWallConstraints[i].m_local_x = 0.0;
        m_cylinderWallConstraints[i].m_local_y = piston->getWristPinLocation();
        m_cylinderWallConstraints[i].m_p0_x = bank->getX();
        m_cylinderWallConstraints[i].m_p0_y = bank->getY();
        m_cylinderWallConstraints[i].m_ks = ks;
        m_cylinderWallConstraints[i].m_kd = kd;

        piston->setCylinderConstraint(&m_cylinderWallConstraints[i]);

        m_linkConstraints[i * 2 + 0].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 0].setBody2(&piston->m_body);
        m_linkConstraints[i * 2 + 0]
            .setLocalPosition1(0.0, connectingRod->getLittleEndLocal());
        m_linkConstraints[i * 2 + 0].setLocalPosition2(0.0, piston->getWristPinLocation());
        m_linkConstraints[i * 2 + 0].m_ks = ks;
        m_linkConstraints[i * 2 + 0].m_kd = kd;

        double journal_x = 0.0, journal_y = 0.0;
        if (connectingRod->getMasterRod() == nullptr) {
            Crankshaft *crankshaft = connectingRod->getCrankshaft();
            crankshaft->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&crankshaft->m_body);
        }
        else {
            connectingRod->getMasterRod()->getRodJournalPositionLocal(
                connectingRod->getJournal(),
                &journal_x,
                &journal_y);
            m_linkConstraints[i * 2 + 1].setBody2(&connectingRod->getMasterRod()->m_body);
        }

        m_linkConstraints[i * 2 + 1].setBody1(&connectingRod->m_body);
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition1(0.0, connectingRod->getBigEndLocal());
        m_linkConstraints[i * 2 + 1]
            .setLocalPosition2(journal_x, journal_y);
        m_linkConstraints[i * 2 + 1].m_ks = ks;
        m_linkConstraints[i * 2 + 1].m_kd = kd;

        piston->m_body.m = piston->getMass();
        piston->m_body.I = 1.0;

        connectingRod->m_body.m = connectingRod->getMass();
        connectingRod->m_body.I = connectingRod->getMomentOfInertia();

        m_system->addRigidBody(&piston->m_body);
        m_system->addRigidBody(&connectingRod->m_body);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 0]);
        m_system->addConstraint(&m_linkConstraints[i * 2 + 1]);
        m_system->addConstraint(&m_cylinderWallConstraints[i]);
        m_system->addForceGenerator(m_engine->getChamber(i));
    }

    for (int i = 0; i < m_engine->getChargerCount(); ++i) {
        m_system->addForceGenerator(m_engine->getCharger(i));
    }

    m_dyno.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_system->addConstraint(&m_dyno);

    m_starterMotor.connectCrankshaft(m_engine->getOutputCrankshaft());
    m_starterMotor.m_maxTorque = m_engine->getStarterTorque();
    m_starterMotor.m_rotationSpeed = -m_engine->getStarterSpeed();
    m_system->addConstraint(&m_starterMotor);

    placeAndInitialize();
    initializeSynthesizer();
}

double PistonEngineSimulator::getAverageOutputSignal() const {
    double sum = 0.0;
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        sum += m_engine->getExhaustSystem(i)->getSystem()->pressure();
    }

    return sum / m_engine->getExhaustSystemCount();
}

void PistonEngineSimulator::placeAndInitialize() {
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        ConnectingRod *rod = m_engine->getConnectingRod(i);

        if (rod->getRodJournalCount() != 0) {
            placeCylinder(i);
        }
    }

    for (int i = 0; i < cylinderCount; ++i) {
        placeCylinder(i);
    }

    for (int i = 0; i < cylinderCount; ++i) {
        m_engine->getChamber(i)->m_system.initialize(
            units::pressure(1.0, units::atm),
            m_engine->getChamber(i)->getVolume(),
            units::celcius(25.0)
        );

        // The delay itself is updated every step from the exhaust temperature
        m_exhaustSpeedOfSound[i] =
            m_engine->getChamber(i)->m_exhaustRunnerAndPrimary.c();
        m_delayFilters[i].initialize(0.0, getSimulationFrequency());
    }

    // An engine that stood still is full of air
    const GasSystem::Mix air = { 0.0, 1 - units::AirOxygenFraction, units::AirOxygenFraction };
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        for (GasSystem *gas : { &chamber->m_system, &chamber->m_exhaustRunnerAndPrimary }) {
            gas->reset(units::pressure(1.0, units::atm), units::celcius(25.0), air);
        }
    }

    m_engine->getIgnitionModule()->reset();

    // 1-D exhaust networks: every cylinder has registered its primary by now
    const Fuel *fuel = m_engine->getFuel();
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        m_engine->getExhaustSystem(i)->setFuel(
            fuel->getEnergyDensity() * fuel->getMolecularMass(), fuel->getMolecularAfr());
        m_engine->getExhaustSystem(i)->buildNetwork();
    }

    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        Intake *intake = m_engine->getIntake(i);
        intake->m_airOnly = m_engine->hasFuelInjection() && !intake->isLumped();
        intake->buildNetwork();
    }

    double throttleArea = 0;
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        throttleArea += m_engine->getIntake(i)->getThrottleArea();
    }
    m_idle.initialize(
        m_engine->getDisplacement(), std::fmax(throttleArea, 1E-6), m_engine->getIdleSpeed());

    m_separateCylinders = true;
    std::vector<ExhaustNetwork *> networks;
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        if (exhaust->isLegacy()) m_separateCylinders = false;
        else networks.push_back(exhaust->getNetwork());
    }

    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        Intake *intake = m_engine->getIntake(i);
        if (intake->isLumped()) m_separateCylinders = false;
        else networks.push_back(intake->getNetwork());
    }

    std::vector<NetworkStepper::CylinderPorts> ports;
    for (int i = 0; i < cylinderCount; ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        ports.push_back({ &chamber->m_intakeRunnerAndManifold, &chamber->m_exhaustRunnerAndPrimary });
    }

    m_injectors.clear();
    if (m_engine->hasFuelInjection() && m_separateCylinders) {
        m_injectors.resize(cylinderCount);
        double boost = 0;
        for (int i = 0; i < m_engine->getChargerCount(); ++i) {
            boost = std::fmax(boost, m_engine->getCharger(i)->getParameters().boost);
        }

        for (int i = 0; i < cylinderCount; ++i) {
            m_injectors[i].initialize(
                m_engine->getDisplacement() / cylinderCount, m_engine->getRedline(),
                m_engine->getFuel()->getMolecularAfr(), i % 2 == 0,
                units::pressure(1.0, units::atm) + 1.2 * boost);
        }

        m_engine->getIgnitionModule()->m_limitWithFuel = true;
    }
    else {
        for (int i = 0; i < m_engine->getIntakeCount(); ++i) m_engine->getIntake(i)->m_airOnly = false;
    }
    m_thermal.initialize(m_engine->getDisplacement());
    m_crankFriction = m_crankshaftFrictionConstraints[0].m_maxTorque;
    m_ecu.initialize(m_engine, m_injectors.empty() ? 0.0 : m_injectors[0].getFlow());

    // About one thread per cylinder, a few more for collectors and ducts. Leaves
    // processors to audio and graphics.
    const int processors = static_cast<int>(std::thread::hardware_concurrency());
    const int workerCount = std::min(s_maxWorkers,
        std::max(0, std::min(processors / 2, cylinderCount + 3) - 1));
    m_workers.start(workerCount);
    m_stepper.build(networks, ports, workerCount);

    m_exhaustFlowStagingBuffer = new double[getSoundChannelCount()];
    const int exhaustCount = m_engine->getExhaustSystemCount();
    m_pipeNoise.assign(exhaustCount + 1, FlowNoise());
    m_valveNoise.assign(exhaustCount, FlowNoise());
    m_absorption.assign(exhaustCount, MufflerAbsorption());
    m_turbulence.assign(exhaustCount, PulseTurbulence());
    for (int i = 0; i < exhaustCount; ++i) m_turbulence[i].seed(31 + i);
    m_wastegateNoise.assign(exhaustCount, FlowNoise());
    m_wastegateJet.assign(exhaustCount, FlowNoise());
    m_wastegateTurbulence.assign(exhaustCount, PulseTurbulence());
    for (int i = 0; i < exhaustCount; ++i) {
        m_wastegateNoise[i].seed(201 + 3 * i);
        m_wastegateJet[i].seed(202 + 3 * i);
        m_wastegateTurbulence[i].seed(203 + 3 * i);
    }
    m_wastegateSound.assign(exhaustCount, 0.0);
    m_lastWastegateSound.assign(exhaustCount, 0.0);
    m_manifoldShell.assign(exhaustCount, ShellNoise());
    m_mufflerShell.assign(exhaustCount, ShellNoise());
    m_lastManifoldPressure.assign(exhaustCount, 0.0);
    m_lastMufflerPressure.assign(exhaustCount, 0.0);
    m_soundTime = 0;
    for (int i = 0; i <= exhaustCount; ++i) m_pipeNoise[i].seed(2 * i + 1);
    for (int i = 0; i < exhaustCount; ++i) m_valveNoise[i].seed(2 * i + 2);
    const int chargerCount = m_engine->getChargerCount();
    m_compressorNoise.assign(chargerCount, CompressorNoise());
    m_blowOffNoise.assign(chargerCount, BlowOffNoise());
    for (int i = 0; i < chargerCount; ++i) {
        m_compressorNoise[i].seed(100 + 3 * i);
        m_blowOffNoise[i].seed(102 + 3 * i);
    }
    m_valveNoiseDelay.assign(exhaustCount, DelayFilter());
    for (DelayFilter &delay : m_valveNoiseDelay) delay.initialize(0.0, getSimulationFrequency());
    m_lastSound.assign(getSoundChannelCount(), 0.0);
    m_structureNoise.assign(cylinderCount, StructureNoise());
    m_lastIntakeLift.assign(cylinderCount, 0.0);
    for (int i = 0; i < cylinderCount; ++i) m_structureNoise[i].initialize(i);
}

void PistonEngineSimulator::placeCylinder(int i) {
    ConnectingRod *rod = m_engine->getConnectingRod(i);
    Piston *piston = m_engine->getPiston(i);
    CylinderBank *bank = piston->getCylinderBank();

    double p_x, p_y;
    if (rod->getMasterRod() != nullptr) {
        rod->getMasterRod()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }
    else {
        rod->getCrankshaft()->getRodJournalPositionGlobal(rod->getJournal(), &p_x, &p_y);
    }

    // (bank->m_x + bank->m_dx * s - p_x)^2 + (bank->m_y + bank->m_dy * s - p_y)^2 = (rod->m_length)^2
    const double a = bank->getDx() * bank->getDx() + bank->getDy() * bank->getDy();
    const double b = -2 * bank->getDx() * (p_x - bank->getX()) - 2 * bank->getDy() * (p_y - bank->getY());
    const double c =
        (p_x - bank->getX()) * (p_x - bank->getX())
        + (p_y - bank->getY()) * (p_y - bank->getY())
        - rod->getLength() * rod->getLength();

    const double det = b * b - 4 * a * c;
    if (det < 0) return;

    const double sqrt_det = std::sqrt(det);
    const double s0 = (-b + sqrt_det) / (2 * a);
    const double s1 = (-b - sqrt_det) / (2 * a);

    const double s = std::max(s0, s1);
    if (s < 0) return;

    const double e_x = s * bank->getDx() + bank->getX();
    const double e_y = s * bank->getDy() + bank->getY();

    const double theta = ((e_y - p_y) > 0)
        ? std::acos((e_x - p_x) / rod->getLength())
        : 2 * constants::pi - std::acos((e_x - p_x) / rod->getLength());
    rod->m_body.theta = theta - constants::pi / 2;

    double cl_x, cl_y;
    rod->m_body.localToWorld(0, rod->getBigEndLocal(), &cl_x, &cl_y);
    rod->m_body.p_x += p_x - cl_x;
    rod->m_body.p_y += p_y - cl_y;

    piston->m_body.p_x = e_x;
    piston->m_body.p_y = e_y;
    piston->m_body.theta = bank->getAngle() + constants::pi;
}

#include <immintrin.h>
#include <algorithm>
#include <thread>

void PistonEngineSimulator::simulateStep_() {
    // Traces of fuel that dilute away in the pipes end up as subnormal numbers,
    // which slow the processor down many times over
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);

    const double timestep = getTimestep();
    IgnitionModule *im = m_engine->getIgnitionModule();

    if (m_engine->getIdleSpeed() > 0 && m_engine->getIntakeCount() > 0) {
        m_idle.update(
            std::abs(m_engine->getSpeed()), m_engine->getIdleSpeed(),
            m_engine->getThrottle() > 0.999, m_overrunCut, timestep);
        const double plate = std::acos(m_idle.opening()) / (constants::pi / 2);
        for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
            m_engine->getIntake(i)->setIdleThrottlePlatePosition(plate);
        }
        im->m_idleTrim = m_idle.sparkTrim();
    }

    updateBoost(timestep);
    updateTemperature(timestep);
    Ecu::Sensors sensors;
    sensors.engineTemperature = m_thermal.temperature;
    if (m_engine->getIntakeCount() > 0) {
        sensors.airTemperature = m_engine->getIntake(0)->m_system.temperature() - units::celcius(0.0);
    }
    if (m_transmission != nullptr) sensors.gear = m_transmission->getGear();
    m_ecu.update(timestep, sensors);
    im->update(timestep);

    // Phasers go to their idle position at low speed
    const double idleSpeed = std::fmax(m_engine->getIdleSpeed(), units::rpm(600));
    const double idlePosition =
        1 - clamp((std::abs(m_engine->getSpeed()) / idleSpeed - 1.5) / 1.5);
    for (int i = 0; i < m_engine->getCylinderBankCount(); ++i) {
        CylinderHead *head = m_engine->getHead(i);
        if (m_ecu.isActive() && m_ecu.hasPhasers()) {
            const double speed = m_ecu.channels().speed, degree = units::angle(1.0, units::deg);
            head->getIntakeCamshaft()->movePhase(degree * m_ecu.settings.intakeCam.sample(speed), timestep);
            head->getExhaustCamshaft()->movePhase(degree * m_ecu.settings.exhaustCam.sample(speed), timestep);
            continue;
        }
        head->getIntakeCamshaft()->updatePhase(idlePosition, timestep);
        head->getExhaustCamshaft()->updatePhase(idlePosition, timestep);
    }

    injectFuel(timestep);
    injectNitrous(timestep);

    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        if (im->getIgnitionEvent(i)) {
            m_engine->getChamber(i)->ignite();
        }
    }

    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    const int intakeCount = m_engine->getIntakeCount();
    const double fluidTimestep = timestep / m_fluidSimulationSteps;

    const auto openVolumes = [&] {
        for (int j = 0; j < exhaustSystemCount; ++j) {
            m_engine->getExhaustSystem(j)->process(fluidTimestep);
        }

        for (int j = 0; j < intakeCount; ++j) {
            m_engine->getIntake(j)->process(fluidTimestep);
            m_engine->getIntake(j)->m_flowRate += m_engine->getIntake(j)->m_flow;
        }
    };

    const auto startCylinder = [&](int j) {
        CombustionChamber *chamber = m_engine->getChamber(j);
        chamber->update(timestep);
        chamber->resetLastTimestepExhaustFlow();
        chamber->resetLastTimestepIntakeFlow();
    };
    const auto flow = [&](int j) { m_engine->getChamber(j)->flow(fluidTimestep); };

    openVolumes();
    m_stepper.forCylinders(m_workers, [&](int j) {
        startCylinder(j);
        if (m_separateCylinders) flow(j);
    });

    // The ports and pipes advance after every fluid sub-step, once the
    // cylinders have flowed into their ports. The flow of the next sub-step
    // follows on the same worker when no lumped volume ties cylinders together.
    for (int i = 0; i < m_fluidSimulationSteps; ++i) {
        const bool last = i == m_fluidSimulationSteps - 1;
        if (!m_separateCylinders) {
            for (int j = 0; j < cylinderCount; ++j) flow(j);
        }

        m_stepper.advance(m_workers, fluidTimestep, [&](int j) {
            if (m_separateCylinders && !last) flow(j);
        });

        if (!last) openVolumes();
    }

    m_stepper.sync(m_workers);

    // and once per simulation step: close the step (outlet flow over the step, the sound source; outlet state)
    for (int j = 0; j < exhaustSystemCount; ++j) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(j);
        if (!exhaust->isLegacy()) {
            exhaust->finishNetworkStep(timestep);
        }
    }

    for (int j = 0; j < intakeCount; ++j) {
        m_engine->getIntake(j)->finishNetworkStep();
    }

    stepChargers(timestep);
    im->resetIgnitionEvents();
}

void PistonEngineSimulator::updateBoost(double dt) {
    double pressure = 0;
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        pressure = std::fmax(pressure, m_engine->getIntake(i)->m_system.pressure());
    }

    const double boost = (m_engine->getChargerCount() > 0)
        ? std::fmax(pressure - units::pressure(1.0, units::atm), 0.0) : 0.0;
    m_boost += (boost - m_boost) * dt / (0.02 + dt);
    IgnitionModule *ignition = m_engine->getIgnitionModule();
    ignition->setBoost(m_boost);

    // A knock sensor needs a control unit
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        if (!m_engine->getChamber(i)->popKnock()) continue;
        m_ecu.onKnock();
        const bool controlled = !m_ecu.isActive() || m_ecu.settings.knockControl;
        if (m_engine->hasFuelInjection() && controlled) ignition->knock();
    }
}

void PistonEngineSimulator::stepChargers(double dt) {
    for (int i = 0; i < m_engine->getChargerCount(); ++i) {
        Charger *charger = m_engine->getCharger(i);
        double inflow = 0, manifoldPressure = units::pressure(100.0, units::atm);
        for (int j = 0; j < m_engine->getIntakeCount(); ++j) {
            Intake *intake = m_engine->getIntake(j);
            if (intake->getCharger() != charger) continue;
            inflow += intake->isLumped()
                ? intake->m_flow * m_fluidSimulationSteps * units::AirMolecularMass
                : intake->getNetwork()->takeInflow();
            manifoldPressure = std::fmin(manifoldPressure, intake->m_system.pressure());
        }

        charger->step(inflow, manifoldPressure, dt);
    }
}

double PistonEngineSimulator::getTotalExhaustFlow() const {
    double totalFlow = 0.0;
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        totalFlow += m_engine->getChamber(i)->getLastTimestepExhaustFlow();
    }

    return totalFlow;
}

void PistonEngineSimulator::endFrame() {
    m_workers.rest();
    Simulator::endFrame();

    if (m_engine == nullptr) {
        return;
    }

    const double frameTimestep = simulationSteps() * getTimestep();
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        m_engine->getIntake(i)->m_flowRate /= frameTimestep;
    }
}

void PistonEngineSimulator::destroy() {
    m_workers.stop();
    if (m_system != nullptr) m_system->reset();

    if (m_crankConstraints != nullptr) delete[] m_crankConstraints;
    if (m_cylinderWallConstraints != nullptr) delete[] m_cylinderWallConstraints;
    if (m_linkConstraints != nullptr) delete[] m_linkConstraints;
    if (m_crankshaftFrictionConstraints != nullptr) delete[] m_crankshaftFrictionConstraints;
    if (m_exhaustFlowStagingBuffer != nullptr) delete[] m_exhaustFlowStagingBuffer;
    if (m_system != nullptr) delete m_system;
    if (m_delayFilters != nullptr) delete[] m_delayFilters;
    if (m_exhaustSpeedOfSound != nullptr) delete[] m_exhaustSpeedOfSound;
    if (m_crankshaftLinks != nullptr) delete[] m_crankshaftLinks;

    m_crankConstraints = nullptr;
    m_cylinderWallConstraints = nullptr;
    m_linkConstraints = nullptr;
    m_crankshaftFrictionConstraints = nullptr;
    m_exhaustFlowStagingBuffer = nullptr;
    m_system = nullptr;

    m_vehicle = nullptr;
    m_transmission = nullptr;
    m_engine = nullptr;
    m_delayFilters = nullptr;
    m_exhaustSpeedOfSound = nullptr;
    m_crankshaftLinks = nullptr;
}

int PistonEngineSimulator::getSoundChannelCount() const {
    return m_engine->getExhaustSystemCount() + 2;
}

Synthesizer::AudioParameters PistonEngineSimulator::getInitialAudioParameters() {
    Synthesizer::AudioParameters params = Simulator::getInitialAudioParameters();
    for (int i = 0; i < m_engine->getExhaustSystemCount(); ++i) {
        if (m_engine->getExhaustSystem(i)->isLegacy()) return params;
    }

    // The scripts use these to roughen up the lumped exhaust. The 1-D exhaust
    // brings its own noise, and the derivative would strip the low end.
    params.inputSampleNoise = 0;
    params.airNoise = 0;
    params.dF_F_mix = 0;
    // The muffler is part of the pipes: a recorded response would stamp the same
    // timbre on every engine
    params.convolution = 0;
    params.room = m_microphone.room;
    return params;
}

void PistonEngineSimulator::setMicrophone(const std::string &position) {
    // Levels follow from the distance to each source, 1 is a distance of 1 m
    if (position == "exhaust") m_microphone = { 2.0, 0.08, 900.0, 0.02, 0.2, 0.15f, 0.1, 0.1 };
    else if (position == "intake") m_microphone = { 0.1, 2.0, 7000.0, 2.0, 1.5, 0.15f, 0.3, 1.5 };
    else if (position == "engine") m_microphone = { 0.2, 1.0, 4000.0, 1.0, 3.0, 0.2f, 0.8, 1.5 };
    else if (position == "turbo") m_microphone = { 0.15, 0.6, 4000.0, 0.5, 0.7, 0.15f, 1.2, 3.3 };
    else m_microphone = Microphone();
}

void PistonEngineSimulator::updateTemperature(double dt) {
    double heat = 0;
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) heat += m_engine->getChamber(i)->takeWallHeat();
    const Ecu::Channels &c = m_ecu.channels();
    const double airSpeed = (m_vehicle != nullptr) ? std::abs(m_vehicle->getSpeed()) : 0.0;
    m_thermal.update(heat, airSpeed, 0.6 * c.fan1 + 0.4 * c.fan2, dt);

    const double friction = m_thermal.filmFriction();
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        chamber->m_wallTemperature = units::celcius(m_thermal.temperature);
        chamber->m_filmFactor = friction;
    }

    // The compressor of the air conditioning hangs on the crankshaft
    constexpr double compressor = 12.0;     // Nm
    const double torque = m_crankFriction + (m_ecu.drivesAirConditioning() ? compressor : 0.0);
    m_crankshaftFrictionConstraints[0].m_maxTorque = torque;
    m_crankshaftFrictionConstraints[0].m_minTorque = -torque;
}

void PistonEngineSimulator::injectNitrous(double dt) {
    // A wet system: the nozzle in every runner brings the petrol for its oxygen along
    const double flow = m_ecu.isActive() ? m_ecu.nitrousFlow() : 0.0;
    if (flow <= 0) return;

    constexpr double evaporation = 11.0E3, lambda = 0.85;   // J/mol, estimate for the cold spray
    const double n = flow / 44.013E-3 / m_engine->getCylinderCount() * dt;
    const double fuel = 0.5 * n / (lambda * m_engine->getFuel()->getMolecularAfr());
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        // N2O is one N2 and half an O2
        GasSystem &port = m_engine->getChamber(i)->m_intakeRunnerAndManifold;
        const double total = 1.5 * n + fuel;
        const double energy = 0.5 * port.degreesOfFreedom() * constants::R * units::celcius(15.0);
        port.gainN(total, energy, { fuel / total, n / total, 0.5 * n / total });
        if (port.temperature() > units::celcius(-20.0)) port.changeEnergy(-evaporation * n);
    }
}

void PistonEngineSimulator::injectFuel(double dt) {
    if (m_injectors.empty()) return;
    if (const double prime = m_ecu.takePrime()) {
        for (FuelInjector &injector : m_injectors) injector.prime(1E-3 * prime);
    }

    // Coming down from speed with a closed throttle needs no fuel
    const double speed = std::abs(m_engine->getSpeed()), idle = m_engine->getIdleSpeed();
    IgnitionModule *ignition = m_engine->getIgnitionModule();
    const bool closed = m_engine->getThrottle() > 0.999;
    m_overrun = (closed && idle > 0) ? m_overrun + dt : 0.0;
    const bool tuned = m_ecu.isActive();
    const Ecu::Settings &tune = m_ecu.settings;
    const double cutAbove = std::fmax(tuned ? units::rpm(tune.overrunSpeed) : 2.4 * idle, tuned ? 1.5 * idle : units::rpm(1800));
    const double resumeBelow = tuned ? std::fmax(0.75 * cutAbove, 1.3 * idle) : std::fmax(1.8 * idle, units::rpm(1300));
    if (m_overrun > (tuned ? tune.overrunDelay : 0.3) && speed > cutAbove && (!tuned || tune.overrunCut)) m_overrunCut = true;
    // The fuel takes a few cycles to come back, a free engine that drops fast
    // needs it earlier than a car that rolls out in gear
    constexpr double lookAhead = 0.4;     // s
    const double change = dt / (0.05 + dt) * (speed - m_smoothSpeed);
    m_smoothSpeed += change;
    if (m_overrun == 0 || speed + lookAhead * std::fmin(change / dt, 0.0) < resumeBelow) {
        m_overrunCut = false;
        if (m_overrun > 0) m_overrun = 0;
    }

    const double limit = ignition->getRevLimit();
    const IgnitionModule::Limiter limiter = ignition->getLimiter();
    const bool softLimiter = limiter == IgnitionModule::Limiter::SoftFuel;
    const bool limiterCut = (softLimiter && speed > 1.01 * limit)
        || (limiter == IgnitionModule::Limiter::HardFuel && ignition->isLimiting())
        || (tuned && tune.boostCut > 0 && m_boost > tune.boostCut * units::pressure(1.0, units::bar));
    constexpr double burbleTime = 2.0, burbleRetard = units::angle(38.0, units::deg);
    const bool burble = m_overrunCut && m_overrun < burbleTime && m_engine->getOverrunBurble() > 0;
    ignition->m_overrunTrim = burble ? -burbleRetard : 0.0;
    m_ecu.setFuelCut(m_overrunCut || limiterCut);
    const bool fromMap = tuned && tune.fuelMode == Ecu::FuelMode::Map;
    const double mapPulse = fromMap ? 1E-3 * m_ecu.wantedPulse(m_ecu.channels().map) : -1.0;
    const double tunedLambda = tuned ? m_ecu.wantedLambda() : 0.0;
    const double injectorFlow = tuned ? tune.injectorFlow : m_ecu.factoryInjectorFlow();

    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        const int cylinder = chamber->getPiston()->getCylinderIndex();
        CylinderHead *head = chamber->getCylinderHead();
        Intake *intake = head->getIntake(cylinder);

        FuelInjector::Inputs in;
        in.dt = dt;
        in.valveLift = head->intakeValveLift(cylinder);
        in.airFlow = chamber->getLastTimestepIntakeFlow();
        in.manifoldPressure = intake->m_system.pressure();
        in.throttle = 1 - m_engine->getThrottle();
        // Close to stoichiometric at part load, enriched at full load
        const double load = clamp((m_injectors[i].load() - 0.55) / 0.15);
        in.lambda = std::fmax(intake->m_targetLambda, 0.98) * (1 - load) + intake->m_targetLambda * load;
        const double share = m_ecu.cylinderFuel(i);
        if (tuned) in.lambda = tunedLambda / std::fmax(share, 0.05);
        in.scale = m_ecu.fuelScale();
        in.pulseOffset = 1E-3 * m_ecu.pulseOffset();
        in.delay = m_ecu.injectionDelay();
        in.engineTemperature = m_thermal.temperature;
        // A cold port keeps some of the fuel while the starter turns the engine
        const bool cranking = idle > 0 && speed < 0.5 * idle;
        if (!tuned && cranking) in.lambda = std::fmin(in.lambda, 0.8);
        // More of it against knock and for the turbine under boost
        if (!tuned) in.lambda -= 0.06 * clamp(m_boost / units::pressure(1.0, units::bar), 0.0, 1.5);
        in.mapPulse = fromMap ? share * mapPulse : -1.0;
        // Burble: right after the lift some cylinders still get fuel. With the spark
        // far too late it burns on its way out and cracks in the exhaust.
        in.cut = (m_overrunCut && !(burble && m_burbleChance(m_burbleGenerator) < m_engine->getOverrunBurble()))
            || limiterCut;
        in.cutEverySecond = softLimiter && speed > limit;
        const bool burnt = chamber->m_flameEvent.burnedFraction > 0.95;
        in.measuredLambda = (burnt && !m_overrunCut && !limiterCut) ? chamber->lastEventLambda() : 0.0;

        m_injectors[i].setFlow(injectorFlow);
        const double fuel = m_injectors[i].update(in);
        if (m_injectors[i].opened()) m_ecu.onPulse(1E3 * m_injectors[i].pulse());
        if (m_engine->hasDirectInjection()) {
            // Follows the air into the cylinder once the exhaust valve is shut
            if (!m_injectors[i].fires() || head->exhaustValveLift(cylinder) > 5E-5) continue;
            GasSystem &gas = chamber->m_system;
            const double needed = fromMap
                ? m_injectors[i].dose() * (1 - FuelInjector::lostShare(m_thermal.temperature)) : gas.n_o2() / (in.lambda * m_engine->getFuel()->getMolecularAfr());
            const double wanted = needed - gas.n_fuel();
            if (in.valveLift <= 5E-5 || wanted <= 0) continue;

            // The liquid takes its heat of evaporation from the charge
            constexpr double evaporation = 35.0E3;      // J/mol
            const double liquid = 0.5 * gas.degreesOfFreedom() * constants::R * units::celcius(40.0);
            gas.gainN(wanted, liquid, { 1.0, 0.0, 0.0 });
            gas.changeEnergy(-evaporation * wanted);
            intake->m_totalFuelInjected += wanted;
            continue;
        }

        if (fuel <= 0) continue;

        GasSystem &port = chamber->m_intakeRunnerAndManifold;
        const double energyPerMole = 0.5 * port.degreesOfFreedom() * constants::R * units::celcius(40.0);
        port.gainN(fuel, energyPerMole, { 1.0, 0.0, 0.0 });
        intake->m_totalFuelInjected += fuel;
    }
}

void PistonEngineSimulator::writeToSynthesizer() {
    const int exhaustSystemCount = m_engine->getExhaustSystemCount();
    for (int i = 0; i < getSoundChannelCount(); ++i) {
        m_exhaustFlowStagingBuffer[i] = 0;
    }

    const double attenuation = std::min(std::abs(filteredEngineSpeed()), 40.0) / 40.0;
    const double attenuation_3 = attenuation * attenuation * attenuation;

    // Average over many cycles so that individual pulses don't modulate the pitch
    constexpr double speedOfSoundTimeConstant = 0.25;
    const double timestep = getTimestep();
    const double alpha = timestep / (speedOfSoundTimeConstant + timestep);
    const int cylinderCount = m_engine->getCylinderCount();
    for (int i = 0; i < cylinderCount; ++i) {
        Piston *piston = m_engine->getPiston(i);
        CylinderBank *bank = piston->getCylinderBank();
        CylinderHead *head = m_engine->getHead(bank->getIndex());
        ExhaustSystem *exhaust = head->getExhaustSystem(piston->getCylinderIndex());
        CombustionChamber *chamber = m_engine->getChamber(i);

        if (!exhaust->isLegacy()) {
            // 1-D model: the sound comes from the open end, see below
            continue;
        }

        const double exhaustLength =
            head->getHeaderPrimaryLength(piston->getCylinderIndex())
            + exhaust->getLength();

        double exhaustFlow =
            attenuation_3 * 1600 * (
                1.0 * (chamber->m_exhaustRunnerAndPrimary.pressure() - units::pressure(1.0, units::atm))
                + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(1.0, 0.0)
                + 0.1 * chamber->m_exhaustRunnerAndPrimary.dynamicPressure(-1.0, 0.0));

        m_exhaustSpeedOfSound[i] +=
            alpha * (chamber->m_exhaustRunnerAndPrimary.c() - m_exhaustSpeedOfSound[i]);
        m_delayFilters[i].setDelay(
            exhaustLength / (std::fmax(m_exhaustSpeedOfSound[i], 100.0) * timestep));

        const double delayedExhaustPulse =
            m_delayFilters[i].fast_f(exhaustFlow);

        ExhaustSystem *exhaustSystem = head->getExhaustSystem(piston->getCylinderIndex());
        m_exhaustFlowStagingBuffer[exhaustSystem->getIndex()] +=
            head->getSoundAttenuation(piston->getCylinderIndex())
            * (exhaustSystem->getAudioVolume() * delayedExhaustPulse / cylinderCount)
            * (1 / (exhaustLength * exhaustLength));
    }

    // 1-D model: monopole source at the tailpipe exit.  The far-field
    // pressure of an open pipe end is rho0 / (4 pi r) dQ/dt (Q = volume
    // velocity); ExhaustNetwork::radiatedPressure() evaluates it at r = 1 m.
    // SoundSourceGain brings it to the same order as the legacy per-cylinder
    // signal (1600 Pa^-1 x runner gauge pressure x audio_volume / L^2) so the
    // synthesizer's leveler, impulse responses and audio_volume keep working.
    const int samples = getSoundSamplesPerStep();
    const double sampleTime = timestep / samples;

    // Noise of the gas that rushes through the exhaust valves, in W
    std::vector<double> &valvePower = m_valvePower;
    valvePower.assign(exhaustSystemCount, 0.0);
    for (int i = 0; i < cylinderCount; ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        Piston *piston = chamber->getPiston();
        CylinderHead *head = chamber->getCylinderHead();
        const GasSystem &gas = chamber->m_system;
        const double ratio = clamp(
            chamber->m_exhaustRunnerAndPrimary.pressure() / std::fmax(gas.pressure(), 1.0), 0.0, 1.0);
        const double velocity = std::fmin(
            gas.c() * std::sqrt(5 * (1 - std::pow(ratio, 0.286))), 1.5 * gas.c());
        const double massFlow =
            std::fmax(chamber->getLastTimestepExhaustFlow(), 0.0) * units::AirMolecularMass / timestep;
        valvePower[head->getExhaustSystem(piston->getCylinderIndex())->getIndex()] +=
            FlowNoise::valvePower(massFlow, velocity);
    }

    // Pressure waves that ring the walls of manifolds and mufflers
    m_manifoldPressure.assign(exhaustSystemCount, 0.0);
    m_mufflerPressure.assign(exhaustSystemCount, 0.0);
    for (int i = 0; i < cylinderCount; ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        Piston *piston = chamber->getPiston();
        const int exhaust =
            chamber->getCylinderHead()->getExhaustSystem(piston->getCylinderIndex())->getIndex();
        m_manifoldPressure[exhaust] +=
            chamber->m_exhaustRunnerAndPrimary.pressure() - units::pressure(1.0, units::atm);
    }

    if (m_soundTime != sampleTime) {
        m_soundTime = sampleTime;
        for (int i = 0; i < exhaustSystemCount; ++i) {
            const ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
            if (exhaust->isLegacy()) continue;
            const ExhaustSystem::Parameters &p = exhaust->getParameters();
            const double diameter = exhaust->getCollectorDiameter();
            const double length = exhaust->getMufflerLength();
            m_absorption[i].set(
                length, diameter, exhaust->getMufflerDiameter(), p.mufflerPacking, sampleTime);
            m_manifoldShell[i].set(
                (p.primaryDiameter > 0) ? p.primaryDiameter : 0.7 * diameter,
                std::fmax(p.primaryTubeLength, 0.1), p.manifoldThickness, p.manifoldMaterial, sampleTime);
            m_mufflerShell[i].set(
                (length > 0) ? exhaust->getMufflerDiameter() : diameter,
                (length > 0) ? length : 1.0, p.wallThickness, p.material, sampleTime);
        }
    }

    // Every intake pulse also comes through the wall of its runner, some cylinders
    // are closer to the listener than others
    double runnerPressure = 0;
    for (int i = 0; i < cylinderCount; ++i) {
        const double weight = 1 + 0.35 * std::cos(2.4 * i);
        runnerPressure += weight * (
            m_engine->getChamber(i)->m_intakeRunnerAndManifold.pressure() - units::pressure(1.0, units::atm));
    }

    double averageVolume = 0;
    for (int i = 0; i < exhaustSystemCount; ++i) {
        ExhaustSystem *exhaust = m_engine->getExhaustSystem(i);
        if (exhaust->isLegacy()) {
            m_pipeNoise[i].set(0.0, 1000.0, sampleTime);
            m_valveNoise[i].set(0.0, 1000.0, sampleTime);
            continue;
        }

        const ExhaustNetwork *network = exhaust->getNetwork();
        const double volume = exhaust->getAudioVolume();
        m_mufflerPressure[i] = network->collectorPressure();
        m_exhaustFlowStagingBuffer[i] +=
            attenuation_3 * volume * SoundSourceGain * exhaust->getOutletSoundSource();
        averageVolume += volume / exhaustSystemCount;

        const double area = network->outletArea(), U = network->outletVelocity();
        const double diameter = std::sqrt(4 * area / constants::pi);
        m_turbulence[i].set(U, diameter, sampleTime);
        m_pipeNoise[i].set(
            FlowNoise::pipePower(U, area),
            clamp(0.5 * std::abs(U) / diameter, 300.0, 6000.0),
            sampleTime);

        if (network->hasWastegatePipe()) {
            const double pipeArea = network->wastegateOutletArea(), speed = network->wastegateOutletVelocity();
            const double pipeDiameter = std::sqrt(4 * pipeArea / constants::pi);
            m_wastegateSound[i] = network->wastegateRadiatedPressure();
            m_wastegateTurbulence[i].set(speed, pipeDiameter, sampleTime);
            m_wastegateNoise[i].set(
                FlowNoise::pipePower(speed, pipeArea),
                clamp(0.5 * std::abs(speed) / pipeDiameter, 300.0, 6000.0), sampleTime);
            // The gas is choked in the valve, at about 600 m/s when it is this hot
            m_wastegateJet[i].set(
                FlowNoise::valvePower(network->wastegateMassFlow(), 500.0), 3000.0, sampleTime);
        }

        // Only part of the noise of the valves gets past the bends
        constexpr double transmission = 0.3;
        m_valveNoiseDelay[i].setDelay(network->travelTime() / timestep);
        m_valveNoise[i].set(
            transmission * std::fmax(m_valveNoiseDelay[i].fast_f(valvePower[i]), 0.0),
            4000.0, sampleTime);
    }

    // Intake and block at the same scale as the exhaust, all heard from 1 m
    const double gain = attenuation_3 * averageVolume * SoundSourceGain;
    double intakePower = 0;
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        Intake *intake = m_engine->getIntake(i);
        // Behind a charger nothing of it is heard outside, see below
        if (intake->getCharger() != nullptr) continue;
        m_exhaustFlowStagingBuffer[exhaustSystemCount] += gain * intake->getSoundSource();
        if (!intake->isLumped()) {
            intakePower += FlowNoise::pipePower(
                intake->getNetwork()->ductVelocity(), intake->getNetwork()->ductArea());
        }
    }
    for (int i = 0; i < m_engine->getChargerCount(); ++i) {
        const Charger *charger = m_engine->getCharger(i);
        const Charger::Parameters &p = charger->getParameters();
        m_exhaustFlowStagingBuffer[exhaustSystemCount] +=
            gain * (charger->getInletSound() + charger->getBlowOffSound());
        const double inletArea = p.count * constants::pi * p.compressorDiameter * p.compressorDiameter / 4;
        intakePower += FlowNoise::pipePower(charger->getMassFlow() / (1.18 * inletArea), inletArea);

        CompressorNoise::Source source;
        source.power = charger->getAirPower();
        source.speed = charger->getSpeed();
        source.stall = charger->getStall();
        source.backflow = std::fmax(-charger->getMassFlow(), 0.0);
        source.tipSpeed = charger->getSpeed() * p.compressorDiameter / 2;
        source.inletDiameter = 0.7 * p.compressorDiameter;
        source.count = p.count;
        source.blades = p.blades;
        source.lobes = (p.type == Charger::Type::Displacement) ? p.lobes : 0;
        m_compressorNoise[i].set(source, sampleTime);

        // Back into the inlet pipe it is only heard through the walls and the filter
        const double open = p.blowOffToAtmosphere ? 1.0 : 0.02;
        m_blowOffNoise[i].set(
            open * FlowNoise::jetPower(charger->getBlowOffFlow(), charger->getBlowOffVelocity()),
            charger->getBlowOffVelocity(), charger->getBlowOffGap(), p.blowOffDiameter, sampleTime);
    }
    m_pipeNoise[exhaustSystemCount].set(intakePower, 1500.0, sampleTime);

    for (int i = 0; i < cylinderCount; ++i) {
        CombustionChamber *chamber = m_engine->getChamber(i);
        Piston *piston = chamber->getPiston();
        CylinderHead *head = chamber->getCylinderHead();
        const double bore = head->getCylinderBank()->getBore();
        StructureNoise::Loads loads;
        loads.gasForce = chamber->m_system.pressure() * constants::pi * bore * bore / 4;
        loads.sideForce = m_cylinderWallConstraints[i].F_t[0][0];
        loads.intakeLift = head->intakeValveLift(piston->getCylinderIndex());
        loads.exhaustLift = head->exhaustValveLift(piston->getCylinderIndex());
        loads.injectorOpens = !m_injectors.empty() && m_injectors[i].opened();
        m_structureNoise[i].set(loads, samples, sampleTime);
    }

    m_rotatingNoise.set(
        m_engine->getSpeed(), 2 * m_engine->getOutputCrankshaft()->getThrow(), sampleTime);

    const Microphone &mic = m_microphone;
    const double airboxLevel = mic.intake, airboxCutoff = mic.intakeCutoff;
    const double airboxAlpha = 1 - std::exp(-2 * constants::pi * airboxCutoff * sampleTime);

    // The pressure waves are as fine as the simulation step, the noise fills in
    // the frequencies above
    const int channelCount = getSoundChannelCount();
    std::vector<double> &sound = m_sound;
    sound.resize(channelCount);
    // The wall is heavy: it holds back more the higher the frequency
    constexpr double wallTransmission = 4E-4, wallCutoff = 1200.0;
    const double wallAlpha = 1 - std::exp(-2 * constants::pi * wallCutoff * sampleTime);
    const double stiffAlpha = 1 - std::exp(-2 * constants::pi * 1000.0 * sampleTime);
    const double meanAlpha = 1 - std::exp(-2 * constants::pi * 25.0 * sampleTime);
    for (int k = 1; k <= samples; ++k) {
        const double position = static_cast<double>(k) / samples;
        for (int i = 0; i < channelCount; ++i) {
            sound[i] = m_lastSound[i]
                + (m_exhaustFlowStagingBuffer[i] - m_lastSound[i]) * position;
        }

        const double intake = sound[exhaustSystemCount]
            + gain * m_pipeNoise[exhaustSystemCount].f(position);
        m_airbox += airboxAlpha * (intake - m_airbox);
        const double runners =
            m_lastRunnerPressure + (runnerPressure - m_lastRunnerPressure) * position;
        m_meanRunnerPressure += meanAlpha * (runners - m_meanRunnerPressure);
        m_runnerSound += wallAlpha * (runners - m_meanRunnerPressure - m_runnerSound);
        double throughWall = m_runnerSound;
        if (m_engine->getChargerCount() > 0) {
            // Without a charger the plenum also sounds through the open throttle. Closed
            // pipes only sound through their walls, and stiff walls radiate 12 dB more
            // for every octave, up to their own resonances.
            m_stiffWallLow0 += stiffAlpha * (throughWall - m_stiffWallLow0);
            throughWall -= m_stiffWallLow0;
            m_stiffWallLow1 += stiffAlpha * (throughWall - m_stiffWallLow1);
            throughWall -= m_stiffWallLow1;
        }

        const double manifold = gain * wallTransmission * throughWall;
        sound[exhaustSystemCount] = airboxLevel * m_airbox + mic.runners * manifold;
        for (int i = 0; i < m_engine->getChargerCount(); ++i) {
            sound[exhaustSystemCount] += gain * mic.charger
                * (m_compressorNoise[i].f(position) + m_blowOffNoise[i].f(position));
        }

        for (int i = 0; i < exhaustSystemCount; ++i) {
            const double v = m_engine->getExhaustSystem(i)->getAudioVolume() * SoundSourceGain * attenuation_3;
            const double valve = v * m_valveNoise[i].f(position);
            const double tail = v * m_pipeNoise[i].f(position);
            sound[i] = m_absorption[i].f(m_turbulence[i].f(sound[i]) + valve);
            sound[i] *= mic.exhaust;
            if (m_engine->getExhaustSystem(i)->getNetwork()->hasWastegatePipe()) {
                const double pulse = m_lastWastegateSound[i]
                    + (m_wastegateSound[i] - m_lastWastegateSound[i]) * position;
                sound[exhaustSystemCount] += v * mic.wastegate
                    * (m_wastegateTurbulence[i].f(pulse)
                        + m_wastegateNoise[i].f(position) + m_wastegateJet[i].f(position));
            }
            sound[exhaustSystemCount] += mic.exhaust * tail;
            const auto between = [&](double from, double to) { return from + (to - from) * position; };
            const double man = gain * m_manifoldShell[i].f(between(m_lastManifoldPressure[i], m_manifoldPressure[i]));
            const double muf = gain * m_mufflerShell[i].f(between(m_lastMufflerPressure[i], m_mufflerPressure[i]));
            sound[exhaustSystemCount + 1] += mic.engine * man + mic.exhaust * muf;
        }

        const double whir = gain * m_rotatingNoise.f();
        sound[exhaustSystemCount + 1] += mic.engine * whir;
        for (int i = 0; i < cylinderCount; ++i) {
            const double knock = gain * m_structureNoise[i].f();
            sound[exhaustSystemCount + 1] += mic.engine * knock;
        }

        synthesizer().writeInput(sound.data());
    }

    m_lastRunnerPressure = runnerPressure;
    m_lastWastegateSound = m_wastegateSound;
    m_lastManifoldPressure = m_manifoldPressure;
    m_lastMufflerPressure = m_mufflerPressure;

    std::copy_n(m_exhaustFlowStagingBuffer, channelCount, m_lastSound.begin());
}
