#include "../include/ecu.h"

#include "../include/valvetrain.h"

#include "../include/engine.h"
#include "../include/fuel_injector.h"
#include "../include/units.h"
#include "../include/utilities.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace {
    constexpr double Bar = 1E5;

    double outside() { return units::pressure(1.0, units::atm) / Bar; }

    // What the filling is taken for before the engine has shown it
    constexpr double GuessedFilling = 0.85;
}

void EcuTable::initialize(const std::vector<double> &columns_, const std::vector<double> &rows_, double value) {
    columns = columns_;
    rows = rows_;
    values.assign(columns.size() * rows.size(), value);
}

EcuTable::Weights EcuTable::locate(double column, double row) const {
    const auto find = [](const std::vector<double> &axis, double value, int *index, double *share) {
        const int count = static_cast<int>(axis.size());
        *index = 0;
        *share = 0;
        if (count < 2) return;
        while (*index + 2 < count && value >= axis[*index + 1]) ++*index;
        *share = clamp((value - axis[*index]) / (axis[*index + 1] - axis[*index]));
    };

    Weights w;
    find(columns, column, &w.column, &w.x);
    find(rows, row, &w.row, &w.y);
    return w;
}

double EcuTable::sample(double column, double row) const {
    if (values.empty()) return 0;
    const Weights w = locate(column, row);
    const int right = std::min(w.column + 1, columnCount() - 1), up = std::min(w.row + 1, rowCount() - 1);
    const double low = at(w.row, w.column) * (1 - w.x) + at(w.row, right) * w.x;
    const double high = at(up, w.column) * (1 - w.x) + at(up, right) * w.x;
    return low * (1 - w.y) + high * w.y;
}

bool EcuTable::isValid() const {
    if (columns.empty() || rows.empty() || values.size() != columns.size() * rows.size()) return false;
    for (const std::vector<double> *axis : { &columns, &rows }) {
        for (size_t i = 0; i < axis->size(); ++i) {
            if (!std::isfinite((*axis)[i]) || (i > 0 && (*axis)[i] <= (*axis)[i - 1])) return false;
        }
    }
    return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

void Ecu::initialize(Engine *engine, double injectorFlow) {
    m_engine = engine;
    IgnitionModule *ignition = engine->getIgnitionModule();
    m_factoryRevLimit = ignition->getRevLimit();
    m_factoryLimiter = ignition->getLimiter();
    m_factoryIdle = engine->getIdleSpeed();
    m_factoryBurble = engine->getOverrunBurble();
    m_factoryInjector = injectorFlow;
    m_factoryBoost.clear();
    for (int i = 0; i < engine->getChargerCount(); ++i) {
        m_factoryBoost.push_back(engine->getCharger(i)->getParameters().boost);
    }

    m_phasers = false;
    m_factoryCamSwitch = 0;
    for (int i = 0; i < engine->getCylinderBankCount(); ++i) {
        CylinderHead *head = engine->getHead(i);
        m_phasers = m_phasers || head->getIntakeCamshaft()->getIdleAdvance() != 0
            || head->getExhaustCamshaft()->getIdleAdvance() != 0;
        m_factoryCamSwitch = std::fmax(m_factoryCamSwitch, head->getValvetrain()->getSwitchSpeed());
    }

    settings = m_factory = createBase();
    m_enrichment = m_scale = m_airScale = 1;
    m_accel = m_runTime = m_spinTime = m_alertTime = m_prime = 0;
    m_shiftTime = 100;
    m_armed = m_spooled = m_wasOn = false;
    m_ratios.assign(settings.fuel.values.size(), 1.0);
    m_weights.assign(settings.fuel.values.size(), 0.0);
    m_channels = Channels();
    m_trim = m_probe = 0;
    m_wasActive = false;
}

double Ecu::estimatedPulse(double map, double lambda) const {
    if (m_factoryInjector <= 0) return 0;
    // Petrol of 0.74 kg/l, 14.7 kg of air for 1 kg
    const double cylinder = m_engine->getDisplacement() / m_engine->getCylinderCount();
    const double air = GuessedFilling * map * Bar * cylinder / (287.0 * units::celcius(40.0));
    const double volume = air / (14.7 * lambda) / 0.74E-3;      // cc
    return volume / m_factoryInjector * 60E3;
}

Ecu::Settings Ecu::createBase() const {
    Settings s;
    const double limit = units::toRpm(m_factoryRevLimit);
    s.revLimit = limit;
    s.limiter = static_cast<int>(m_factoryLimiter);
    s.idleSpeed = units::toRpm(m_factoryIdle);
    s.burble = m_factoryBurble;
    s.injectorFlow = m_factoryInjector;
    s.camSwitchSpeed = units::toRpm(m_factoryCamSwitch);
    s.launchSpeed = std::round(0.55 * limit / 100) * 100;

    constexpr int Columns = 16;
    std::vector<double> speeds;
    const double last = std::ceil(1.05 * limit / 250) * 250;
    for (int i = 0; i < Columns; ++i) {
        speeds.push_back(std::round((500 + (last - 500) * i / (Columns - 1)) / 50) * 50);
    }

    std::vector<double> pressures;      // round numbers against the outside, as on a gauge
    for (int i = 8; i >= 0; --i) pressures.push_back(outside() - 0.1 * i);
    double boost = 0;
    for (double pressure : m_factoryBoost) boost = std::fmax(boost, pressure / Bar);
    if (boost > 0) {
        const int more = std::max(3, static_cast<int>(std::ceil((boost + 0.4) / 0.2)));
        for (int i = 1; i <= more; ++i) pressures.push_back(outside() + 0.2 * i);
    }

    s.fuel.initialize(speeds, pressures);
    s.lambda.initialize(speeds, pressures);
    s.ignition.initialize(speeds, pressures);
    const double fullLoad = m_engine->getIntakeCount() > 0 ? m_engine->getIntake(0)->m_targetLambda : 0.9;
    for (int i = 0; i < s.fuel.rowCount(); ++i) {
        const double map = pressures[i], over = std::fmax(map - outside(), 0.0);
        const double load = clamp((GuessedFilling * map - 0.55) / 0.15);
        const double lambda = std::fmax(fullLoad, 0.98) * (1 - load) + fullLoad * load - 0.06 * std::fmin(over, 1.5);
        for (int j = 0; j < Columns; ++j) {
            s.lambda.at(i, j) = std::round(lambda * 100) / 100;
            s.fuel.at(i, j) = injectorDeadTime(ReferenceVoltage) + estimatedPulse(map, lambda);
            s.ignition.at(i, j) = m_engine->getIgnitionModule()->getBaseAdvance(units::rpm(speeds[j]), over * Bar)
                / units::angle(1.0, units::deg);
        }
    }

    s.boost.initialize(speeds, { 0.0 }, boost);
    s.boostCut = (boost > 0) ? std::round((boost + 0.4) * 10) / 10 : 0.0;
    s.intakeCam.initialize(speeds, { 0.0 });
    s.exhaustCam.initialize(speeds, { 0.0 });
    if (m_phasers) {
        const double idle = std::fmax(m_factoryIdle, units::rpm(600));
        CylinderHead *head = m_engine->getHead(0);
        for (int j = 0; j < Columns; ++j) {
            const double share = 1 - clamp((units::rpm(speeds[j]) / idle - 1.5) / 1.5);
            const double degree = units::angle(1.0, units::deg);
            s.intakeCam.at(0, j) = share * head->getIntakeCamshaft()->getIdleAdvance() / degree;
            s.exhaustCam.at(0, j) = share * head->getExhaustCamshaft()->getIdleAdvance() / degree;
        }
    }

    // ---- Compensations: only what a cold or hot engine needs is not zero
    const auto curve = [](const std::vector<double> &axis, auto &&value) {
        EcuTable table;
        table.initialize(axis, { 0.0 });
        for (size_t i = 0; i < axis.size(); ++i) table.values[i] = value(axis[i]);
        return table;
    };
    const auto zero = [](double) { return 0.0; };
    const std::vector<double> throttle = { 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100 };
    const std::vector<double> warmUp = { -20, 0, 20, 40, 60, 80, 90, 100, 110 };
    const std::vector<double> air = { -20, 0, 20, 40, 60, 80, 100, 120 };
    const std::vector<double> time = { 0, 0.5, 1, 1.5, 2, 3, 4, 5, 6, 8 };
    std::vector<double> cylinders, gears;
    for (int i = 1; i <= m_engine->getCylinderCount(); ++i) cylinders.push_back(i);
    for (int i = 1; i <= 8; ++i) gears.push_back(i);
    const auto round = [](double value, double step) { return std::round(value / step) * step; };

    s.fuelSpeed = s.injectionAngle = curve(speeds, zero);
    s.fuelThrottle = s.ignitionThrottle = curve(throttle, zero);
    s.fuelEngineTemperature = curve(warmUp, [&](double t) {
        return round(100 * (1 / (1 - FuelInjector::lostShare(t)) - 1), 0.5) + ((t > 105) ? 4 : 0);
    });
    s.fuelAirTemperature = curve(air, [&](double t) { return round(100 * (units::celcius(40) / units::celcius(t) - 1), 0.1); });
    s.fuelCylinder = s.ignitionCylinder = curve(cylinders, zero);
    s.fuelGear = s.ignitionGear = curve(gears, zero);
    s.idleFuel = curve(speeds, [&](double speed) { return s.fuel.sample(speed, 0.4); });
    s.crankFuel = curve(warmUp, [&](double t) { return round(25 + 25 * clamp((60 - t) / 80), 1); });
    s.deadTime = curve({ 8, 9, 10, 11, 12, 13, 13.8, 15, 16 }, [&](double v) { return round(injectorDeadTime(v), 0.01); });
    s.ignitionEngineTemperature = curve(warmUp, [&](double t) {
        return round(6 * clamp((70 - t) / 90) - 6 * clamp((t - 100) / 10), 0.5);
    });
    s.ignitionAirTemperature = curve(air, [&](double t) { return round(-8 * clamp((t - 60) / 40), 0.5); });
    s.revLimitTemperature = curve(warmUp, [&](double t) { return round(limit * (0.6 + 0.4 * clamp((t - 0) / 60)), 100); });
    s.idleTemperature = curve(warmUp, [&](double t) { return round(500 * clamp((70 - t) / 90), 10); });
    s.overrunSpeed = std::fmax(2.4 * s.idleSpeed, 1800.0);
    s.shiftLight = round(0.96 * limit, 50);
    s.shiftLightGear = curve(gears, [&](double) { return s.shiftLight; });
    s.boostGear = curve(gears, [&](double) { return boost; });
    s.boostTime = curve(time, [&](double) { return boost; });
    s.nitrousDuty = curve(speeds, [](double) { return 100.0; });
    s.nitrousTo = round(0.95 * limit, 100);
    s.spoolSpeed = s.launchSpeed + 300;
    s.spoolBoost = round(0.6 * boost, 0.05);
    s.burnoutSpeed = round(0.9 * limit, 100);
    s.launchLimit = curve(time, [&](double) { return limit; });
    s.launchFuelTime = s.launchRetardTime = curve(time, zero);
    s.alertSpeed = round(1.05 * limit, 100);
    s.alertBoost = s.boostCut;
    return s;
}

double Ecu::injectorDeadTime(double voltage) {
    // Typical for a high impedance injector: a bit under 1 ms with a charging battery
    return 0.95 * std::pow(ReferenceVoltage / std::fmax(voltage, 5.0), 1.6);
}

double Ecu::pulseOffset() const {
    return isActive() ? settings.deadTime.sample(m_channels.battery) - injectorDeadTime(m_channels.battery) : 0.0;
}

double Ecu::injectionDelay() const {
    if (!isActive() || m_channels.speed < 100) return 0;
    return std::fmax(settings.injectionAngle.sample(m_channels.speed), 0.0) / (6 * m_channels.speed);
}

double Ecu::cylinderFuel(int cylinder) const {
    return isActive() ? std::fmax(1 + settings.fuelCylinder.sample(cylinder + 1) / 100, 0.0) : 1.0;
}

double Ecu::nitrousFlow() const {
    // 0.6 g/s for one horsepower: its oxygen burns petrol at an efficiency near 30 %
    return 0.6E-3 * settings.nitrousPower * m_channels.nitrous / 100;
}

double Ecu::takePrime() {
    const double prime = m_prime;
    m_prime = 0;
    return prime;
}

double Ecu::shiftLightSpeed() const {
    return settings.shiftLightByGear ? settings.shiftLightGear.sample(m_channels.gear + 1) : settings.shiftLight;
}

double Ecu::wantedLambda() const {
    const double lambda = settings.lambda.sample(m_channels.speed, m_channels.map);
    return clamp(lambda / m_enrichment, 0.4, 2.0);
}

double Ecu::wantedPulse(double map) const {
    const bool idle = settings.idleFuelOn && m_channels.throttle < 0.5;
    const double table = idle ? settings.idleFuel.sample(m_channels.speed) : settings.fuel.sample(m_channels.speed, map);
    return std::fmax(table - tableDeadTime(), 0.0) * m_enrichment * m_scale * m_airScale * (1 + m_trim);
}

void Ecu::onPulse(double pulse) {
    m_channels.pulse = (pulse > 0) ? pulse + injectorDeadTime(m_channels.battery) : 0.0;
    const double cycle = 120E3 / std::fmax(m_channels.speed, 60.0);     // ms
    m_channels.duty = 100 * m_channels.pulse / cycle;

    // Learns from steady running with the known air flow
    if (settings.active && settings.fuelMode == FuelMode::Map) return;
    if (m_steadyTime < 0.3 || pulse <= 0 || m_channels.fuelCut || m_ratios.size() != settings.fuel.values.size()) return;
    const EcuTable &fuel = settings.fuel;
    const double flowShare = settings.active ? settings.injectorFlow / m_factoryInjector : 1.0;
    const double estimate = estimatedPulse(m_channels.map, wantedLambda());
    if (estimate <= 0) return;
    const double ratio = clamp(pulse * flowShare / (estimate * m_scale * m_airScale), 0.2, 3.0);
    const EcuTable::Weights w = fuel.locate(m_channels.speed, m_channels.map);
    for (int k = 0; k < 4; ++k) {
        const int column = std::min(w.column + (k & 1), fuel.columnCount() - 1);
        const int row = std::min(w.row + (k >> 1), fuel.rowCount() - 1);
        const double weight = ((k & 1) ? w.x : 1 - w.x) * ((k >> 1) ? w.y : 1 - w.y);
        const int index = row * fuel.columnCount() + column;
        m_weights[index] = std::fmin(m_weights[index] + weight, 40.0);
        if (weight > 0) m_ratios[index] += weight / std::fmax(m_weights[index], weight) * (ratio - m_ratios[index]);
    }
}

bool Ecu::isLearnt(int row, int column) const {
    const size_t index = row * settings.fuel.columns.size() + column;
    return index < m_weights.size() && m_weights[index] > 2;
}

double Ecu::learntShare() const {
    if (m_weights.empty()) return 0;
    const auto seen = std::count_if(m_weights.begin(), m_weights.end(), [](double w) { return w > 2; });
    return static_cast<double>(seen) / m_weights.size();
}

void Ecu::forgetLearnt() {
    m_ratios.assign(settings.fuel.values.size(), 1.0);
    m_weights.assign(settings.fuel.values.size(), 0.0);
}

double Ecu::fillFromLearnt() {
    EcuTable &fuel = settings.fuel;
    if (m_weights.size() != fuel.values.size() || settings.injectorFlow <= 0) return 0;
    const double flowShare = m_factoryInjector / settings.injectorFlow;
    for (int i = 0; i < fuel.rowCount(); ++i) {
        for (int j = 0; j < fuel.columnCount(); ++j) {
            double ratio = m_ratios[i * fuel.columnCount() + j];
            if (!isLearnt(i, j)) {
                double sum = 0, weights = 0;
                for (int k = 0; k < fuel.rowCount(); ++k) {
                    for (int l = 0; l < fuel.columnCount(); ++l) {
                        if (!isLearnt(k, l)) continue;
                        const double distance = (k - i) * (k - i) + (l - j) * (l - j);
                        const double weight = 1 / (distance * distance);
                        sum += weight * m_ratios[k * fuel.columnCount() + l];
                        weights += weight;
                    }
                }
                ratio = (weights > 0) ? sum / weights : 1.0;
            }

            fuel.at(i, j) = tableDeadTime() + ratio * flowShare
                * estimatedPulse(fuel.rows[i], settings.lambda.sample(fuel.columns[j], fuel.rows[i]));
        }
    }

    m_trim = 0;
    return learntShare();
}

bool Ecu::hasCharger() const {
    return m_engine != nullptr && m_engine->getChargerCount() > 0;
}

void Ecu::updateChannels(double dt, const Sensors &sensors) {
    Channels &c = m_channels;
    c.engineTemperature = sensors.engineTemperature;
    c.airTemperature += (sensors.airTemperature - c.airTemperature) * dt / (0.5 + dt);
    if (sensors.gear != c.gear) {
        if (sensors.gear >= 0 && c.gear >= 0) m_shiftTime = 0;
        c.gear = sensors.gear;
    }
    m_shiftTime += dt;
    c.speed = units::toRpm(std::abs(m_engine->getSpeed()));
    double pressure = 0;
    for (int i = 0; i < m_engine->getIntakeCount(); ++i) {
        pressure = std::fmax(pressure, m_engine->getIntake(i)->m_system.pressure());
    }
    c.map += (pressure / Bar - c.map) * dt / (0.01 + dt);
    c.throttle = 100 * (1 - m_engine->getThrottle());

    if (std::abs(c.throttle - m_steadyThrottle) > 2) {
        m_steadyThrottle = c.throttle;
        m_steadyTime = 0;
    }
    m_steadyTime += dt;

    // Broad band probe in the exhaust: the mean of the cylinders, a little later
    double sum = 0;
    int burning = 0;
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        const CombustionChamber *chamber = m_engine->getChamber(i);
        const double lambda = chamber->lastEventLambda();
        if (lambda <= 0) continue;
        sum += clamp(lambda, 0.5, 2.0);
        ++burning;
    }
    const double gas = c.fuelCut ? 2.0 : (burning > 0) ? sum / burning : 0.0;
    if (c.fuelCut) c.pulse = c.duty = 0;
    m_probe += (gas - m_probe) * dt / (0.08 + dt);
    c.lambda = m_probe;

    const IgnitionModule *ignition = m_engine->getIgnitionModule();
    const double degree = units::angle(1.0, units::deg);
    c.advance = m_engine->getIgnitionModule()->getTimingAdvance() / degree;
    c.knockRetard = -ignition->getKnockTrim() / degree;
    c.knocks += (m_knocks / dt - c.knocks) * dt / (0.5 + dt);
    m_knocks = 0;
    if (m_engine->getCylinderBankCount() > 0) {
        c.intakeCam = m_engine->getHead(0)->getIntakeCamshaft()->getPhase() / degree;
        c.exhaustCam = m_engine->getHead(0)->getExhaustCamshaft()->getPhase() / degree;
    }
}

void Ecu::updateFuel(double dt) {
    Channels &c = m_channels;
    const Settings &s = isActive() ? settings : m_factory;
    const double idle = std::fmax(s.idleSpeed, 500.0);
    const bool turning = c.speed > 30, cranking = turning && c.speed < 0.5 * idle;

    // Starter, then the alternator
    const double voltage = cranking ? 10.3 : (c.speed > 0.8 * idle) ? ReferenceVoltage : 12.5;
    c.battery += (voltage - c.battery) * dt / (0.15 + dt);
    m_runTime = (turning && !cranking) ? m_runTime + dt : 0.0;

    // The throttle that opens needs more until the wall of the port is wet
    const double rate = (c.throttle - m_lastThrottle) / dt;
    m_lastThrottle = c.throttle;
    const double kick = clamp(std::abs(rate) / 300.0) * ((rate > 50) ? s.accelFuel : (rate < -50) ? -s.decayFuel : 0.0);
    if (std::abs(kick) > std::abs(m_accel)) m_accel = kick;
    m_accel -= m_accel * dt / (std::fmax(s.accelTime, 0.01) + dt);

    m_scale = 1 + s.fuelEngineTemperature.sample(c.engineTemperature) / 100;
    m_airScale = std::fmax(1 + s.fuelAirTemperature.sample(c.airTemperature) / 100, 0.1);
    m_enrichment = 1;
    if (isActive()) {
        const auto add = [&](double percent) { m_enrichment *= std::fmax(1 + percent / 100, 0.0); };
        add(s.fuelTrim);
        add(s.fuelSpeed.sample(c.speed));
        add(s.fuelThrottle.sample(c.throttle));
        add(m_accel);
        if (c.gear >= 0) add(s.fuelGear.sample(c.gear + 1));
        if (cranking) add(s.crankFuel.sample(c.engineTemperature));
        if (m_runTime < s.postStartTime) add(s.postStartFuel * (1 - m_runTime / s.postStartTime));
        if (m_shiftTime < s.shiftFuelTime) add(s.shiftFuel);
        if (c.fan1 || c.fan2) add(s.fanFuel);
        if (s.airConditioning) add(s.airConditioningFuel);
        if (c.mode == Mode::TwoStep) add(s.launchFuel);
        if (c.mode == Mode::ThreeStep) add(s.spoolFuel);
        if (s.launchFuelOn && c.launchTime >= 0) add(s.launchFuelTime.sample(c.launchTime));
        if (c.nitrous > 0) add(s.nitrousFuel);
        m_enrichment = clamp(m_enrichment, 0.2, 4.0);
    }
    c.compensation = 100 * (m_enrichment * m_scale * m_airScale - 1);
}

double Ecu::updateLaunch(double dt) {
    Channels &c = m_channels;
    const Settings &s = settings;
    const double boost = c.map - outside();

    // The button only arms below its limit, afterwards it holds until it is let go
    if (!launchButton) m_armed = m_spooled = false;
    else if (!m_armed) m_armed = s.twoStep && (s.launchBlock <= 0 || c.speed < s.launchBlock);
    if (m_armed && boost >= s.spoolBoost) m_spooled = true;
    const bool spooling = m_armed && s.threeStep && !m_spooled;
    const double speed = spooling ? s.spoolSpeed : s.launchSpeed;
    const bool wasLaunching = c.launch;
    c.launch = m_armed && c.speed > 0.6 * speed;

    if (m_armed) c.launchTime = -1;
    else if (wasLaunching) c.launchTime = 0;
    else if (c.launchTime >= 0) c.launchTime = (c.launchTime < 20) ? c.launchTime + dt : -1;

    double limit = s.revLimitByTemperature ? s.revLimitTemperature.sample(c.engineTemperature) : s.revLimit;
    if (burnoutButton) limit = s.burnoutSpeed;
    if (s.launchLimitOn && c.launchTime >= 0) limit = std::fmin(limit, s.launchLimit.sample(c.launchTime));
    if (m_armed) limit = std::fmin(limit, speed);
    if (c.safeMode && s.alertAction == SafeMode) limit = std::fmin(limit, s.safeSpeed);
    c.mode = c.launch ? (spooling ? Mode::ThreeStep : Mode::TwoStep) : Mode::Running;

    // Nitrous follows the button of the throttle
    const bool armed = s.nitrous && !m_armed && !c.fuelCut && c.throttle >= s.nitrousThrottle
        && c.speed >= s.nitrousFrom && c.speed <= s.nitrousTo && m_shiftTime > s.shiftCut;
    const double duty = armed ? clamp(s.nitrousDuty.sample(c.speed), 0.0, 100.0) : 0.0;
    c.nitrous += (duty - c.nitrous) * dt / (0.03 + dt);
    if (duty == 0 && c.nitrous < 0.1) c.nitrous = 0;
    return std::fmax(limit, 500.0);
}

void Ecu::updateIgnition(double limit) {
    Channels &c = m_channels;
    const Settings &s = settings;
    IgnitionModule *ignition = m_engine->getIgnitionModule();
    ignition->setRevLimit(units::rpm(limit));
    ignition->setLimiter((m_armed || burnoutButton)
        ? IgnitionModule::Limiter::HardSpark : static_cast<IgnitionModule::Limiter>(s.limiter));
    ignition->m_cut = m_shiftTime < s.shiftCut || (c.safeMode && s.alertAction == StopEngine);

    double advance = s.ignition.sample(c.speed, c.map) + s.ignitionTrim
        + s.ignitionThrottle.sample(c.throttle)
        + s.ignitionEngineTemperature.sample(c.engineTemperature)
        + s.ignitionAirTemperature.sample(c.airTemperature);
    if (c.gear >= 0) advance += s.ignitionGear.sample(c.gear + 1);
    if (m_shiftTime < s.shiftRetardTime) advance -= s.shiftRetard;
    if (s.launchRetardOn && c.launchTime >= 0) advance -= s.launchRetardTime.sample(c.launchTime);
    advance -= s.nitrousRetard * c.nitrous / 100;
    advance = std::fmax(std::fmin(advance, s.ignitionHighest), s.ignitionLowest);
    if (c.speed < 0.5 * s.idleSpeed) advance = s.crankIgnition;
    if (c.mode == Mode::TwoStep && s.launchFixed) advance = s.launchIgnition;
    if (c.mode == Mode::ThreeStep) advance = s.spoolIgnition;

    const double degree = units::angle(1.0, units::deg);
    ignition->setAdvance(degree * advance);
    for (int i = 0; i < m_engine->getCylinderCount(); ++i) {
        ignition->setCylinderTrim(i, degree * s.ignitionCylinder.sample(i + 1));
    }
}

void Ecu::updateAlerts(double dt) {
    Channels &c = m_channels;
    const Settings &s = settings;
    int seen = 0;
    if (m_runTime > 3) {
        const bool load = c.throttle > 80 && m_steadyTime > 0.5 && !c.fuelCut && !c.launch;
        if (s.alertSpeedOn && c.speed > s.alertSpeed) seen |= Overspeed;
        if (s.alertBoostOn && c.map - outside() > s.alertBoost) seen |= Overboost;
        if (s.alertTemperatureOn && c.engineTemperature > s.alertTemperature) seen |= Overheated;
        if (s.alertDutyOn && c.duty > s.alertDuty) seen |= DutyLimit;
        if (s.alertLeanOn && load && c.lambda > s.alertLean) seen |= Lean;
        if (s.alertKnockOn && c.knockRetard > s.alertKnock) seen |= Knocking;
    }
    m_alertTime = seen ? m_alertTime + dt : 0.0;
    if (m_alertTime < 0.1) return;
    c.alerts |= seen;
    c.safeMode = c.safeMode || s.alertAction != WarnOnly;
}

void Ecu::updateMode() {
    Channels &c = m_channels;
    const Settings &s = isActive() ? settings : m_factory;
    if (c.launch) return;
    if (!m_engine->getIgnitionModule()->m_enabled) c.mode = Mode::Off;
    else if (c.speed < 30) c.mode = Mode::Stopped;
    else if (c.speed < 0.5 * s.idleSpeed) c.mode = Mode::Cranking;
    else if (c.speed > 0.995 * units::toRpm(m_engine->getIgnitionModule()->getRevLimit())) c.mode = Mode::Limiter;
    else if (isActive() && burnoutButton) c.mode = Mode::Burnout;
    else if (c.fuelCut) c.mode = Mode::Overrun;
    else if (c.throttle < 0.5) c.mode = Mode::Idle;
    else c.mode = (c.throttle > 80) ? Mode::FullLoad : Mode::Running;
}

void Ecu::update(double dt, const Sensors &sensors) {
    if (m_engine == nullptr) return;
    updateChannels(dt, sensors);

    Channels &c = m_channels;
    IgnitionModule *ignition = m_engine->getIgnitionModule();
    const auto thermostat = [&](double on, double off, bool &fan) {
        if (c.engineTemperature > on) fan = true;
        else if (c.engineTemperature < std::fmin(off, on)) fan = false;
    };
    const Settings &fans = isActive() ? settings : m_factory;
    thermostat(fans.fan1On, fans.fan1Off, c.fan1);
    thermostat(fans.fan2On, fans.fan2Off, c.fan2);
    if (isActive() && settings.airConditioning) c.fan1 = true;

    if (ignition->m_enabled && !m_wasOn && isActive() && c.speed < 30) m_prime = settings.primePulse;
    m_wasOn = ignition->m_enabled;

    if (!isActive()) {
        c.launch = false;
        c.launchTime = -1;
        c.nitrous = 0;
        updateMode();
        updateFuel(dt);
        c.lambdaTarget = wantedLambda();
        c.boostTarget = m_factoryBoost.empty() ? 0.0 : m_factoryBoost[0] / Bar;
        // A cold engine idles faster
        m_engine->m_idleSpeed = (m_factoryIdle > 0)
            ? m_factoryIdle + units::rpm(m_factory.idleTemperature.sample(c.engineTemperature)) : 0.0;
        if (!m_wasActive) return;

        // Back to the script
        m_wasActive = false;
        m_trim = c.fuelCorrection = 0;
        clearAlerts();
        ignition->setRevLimit(m_factoryRevLimit);
        ignition->setLimiter(m_factoryLimiter);
        ignition->clearAdvance();
        ignition->m_cut = false;
        for (int i = 0; i < m_engine->getCylinderCount(); ++i) ignition->setCylinderTrim(i, 0);
        m_engine->m_overrunBurble = m_factoryBurble;
        for (int i = 0; i < m_engine->getChargerCount(); ++i) m_engine->getCharger(i)->setBoost(m_factoryBoost[i]);
        for (int i = 0; i < m_engine->getCylinderBankCount(); ++i) {
            m_engine->getHead(i)->getValvetrain()->setSwitchSpeed(m_factoryCamSwitch);
        }
        return;
    }

    m_wasActive = true;
    const double limit = updateLaunch(dt);
    updateMode();
    updateFuel(dt);
    c.lambdaTarget = wantedLambda();
    updateIgnition(limit);
    updateAlerts(dt);
    m_engine->m_idleSpeed = (settings.idleSpeed > 0)
        ? units::rpm(settings.idleSpeed + settings.idleTemperature.sample(c.engineTemperature)
            + (settings.airConditioning ? settings.airConditioningIdle : 0.0)) : 0.0;
    m_engine->m_overrunBurble = settings.burble;

    // ---- Boost and cams
    c.boostTarget = settings.boost.sample(c.speed);
    if (settings.boostByGear && c.gear >= 0) c.boostTarget = settings.boostGear.sample(c.gear + 1);
    if (settings.boostByTime && c.launchTime >= 0) c.boostTarget = settings.boostTime.sample(c.launchTime);
    if (m_armed && settings.launchBoost > 0) c.boostTarget = settings.launchBoost;
    for (int i = 0; i < m_engine->getChargerCount(); ++i) {
        m_engine->getCharger(i)->setBoost(std::fmax(c.boostTarget, 0.0) * Bar);
    }
    for (int i = 0; i < m_engine->getCylinderBankCount(); ++i) {
        CylinderHead *head = m_engine->getHead(i);
        if (m_factoryCamSwitch > 0) head->getValvetrain()->setSwitchSpeed(units::rpm(settings.camSwitchSpeed));
    }

    // ---- Closed loop: slow, and only while the probe sees a steady flame
    const bool probing = settings.closedLoop && settings.fuelMode == FuelMode::Map
        && m_steadyTime > 0.3 && !c.fuelCut && !c.launch && c.lambda > 0.5 && c.lambda < 1.7
        && c.speed > 0.7 * settings.idleSpeed && c.speed < 0.99 * settings.revLimit;
    if (probing) {
        const double range = settings.closedLoopRange / 100;
        m_trim = clamp(m_trim + 1.5 * clamp(c.lambda / c.lambdaTarget - 1, -0.3, 0.3) * dt, -range, range);
        if (settings.selfLearning) {
            EcuTable &fuel = settings.fuel;
            const EcuTable::Weights w = fuel.locate(c.speed, c.map);
            const double moved = m_trim * dt / (0.3 + dt);
            for (int k = 0; k < 4; ++k) {
                const int column = std::min(w.column + (k & 1), fuel.columnCount() - 1);
                const int row = std::min(w.row + (k >> 1), fuel.rowCount() - 1);
                const double weight = ((k & 1) ? w.x : 1 - w.x) * ((k >> 1) ? w.y : 1 - w.y);
                double &cell = fuel.at(row, column);
                cell += weight * moved * std::fmax(cell - tableDeadTime(), 0.0);
            }
            m_trim -= moved;
        }
    }
    else if (!settings.closedLoop) {
        m_trim = 0;
    }
    c.fuelCorrection = 100 * m_trim;
}

// ---- Files: one name and its values on every line

const std::vector<Ecu::Item<double>> &Ecu::numbers() {
    static const std::vector<Item<double>> items = {
        { "fuel_trim", &Settings::fuelTrim, -90.0, 200.0 },
        { "accel_fuel", &Settings::accelFuel, 0.0, 200.0 },
        { "accel_time", &Settings::accelTime, 0.01, 5.0 },
        { "decay_fuel", &Settings::decayFuel, 0.0, 90.0 },
        { "prime_pulse", &Settings::primePulse, 0.0, 50.0 },
        { "post_start_fuel", &Settings::postStartFuel, 0.0, 200.0 },
        { "post_start_time", &Settings::postStartTime, 0.0, 60.0 },
        { "shift_fuel", &Settings::shiftFuel, -50.0, 100.0 },
        { "shift_fuel_time", &Settings::shiftFuelTime, 0.0, 3.0 },
        { "injector_flow", &Settings::injectorFlow, 0.0, 20000.0 },
        { "closed_loop_range", &Settings::closedLoopRange, 0.0, 50.0 },
        { "ignition_trim", &Settings::ignitionTrim, -40.0, 40.0 },
        { "ignition_lowest", &Settings::ignitionLowest, -60.0, 60.0 },
        { "ignition_highest", &Settings::ignitionHighest, -20.0, 70.0 },
        { "crank_ignition", &Settings::crankIgnition, -10.0, 40.0 },
        { "shift_retard", &Settings::shiftRetard, 0.0, 60.0 },
        { "shift_retard_time", &Settings::shiftRetardTime, 0.0, 3.0 },
        { "rev_limit", &Settings::revLimit, 500.0, 30000.0 },
        { "idle_speed", &Settings::idleSpeed, 0.0, 5000.0 },
        { "overrun_speed", &Settings::overrunSpeed, 800.0, 20000.0 },
        { "overrun_delay", &Settings::overrunDelay, 0.0, 5.0 },
        { "burble", &Settings::burble, 0.0, 1.0 },
        { "shift_light", &Settings::shiftLight, 0.0, 30000.0 },
        { "fan_1_on", &Settings::fan1On, 30.0, 130.0 },
        { "fan_1_off", &Settings::fan1Off, 20.0, 130.0 },
        { "fan_2_on", &Settings::fan2On, 30.0, 130.0 },
        { "fan_2_off", &Settings::fan2Off, 20.0, 130.0 },
        { "fan_fuel", &Settings::fanFuel, 0.0, 30.0 },
        { "air_conditioning_idle", &Settings::airConditioningIdle, 0.0, 1000.0 },
        { "air_conditioning_fuel", &Settings::airConditioningFuel, 0.0, 30.0 },
        { "boost_cut", &Settings::boostCut, 0.0, 10.0 },
        { "cam_switch_speed", &Settings::camSwitchSpeed, 0.0, 30000.0 },
        { "nitrous_power", &Settings::nitrousPower, 0.0, 1000.0 },
        { "nitrous_from", &Settings::nitrousFrom, 0.0, 30000.0 },
        { "nitrous_to", &Settings::nitrousTo, 0.0, 30000.0 },
        { "nitrous_throttle", &Settings::nitrousThrottle, 0.0, 100.0 },
        { "nitrous_fuel", &Settings::nitrousFuel, -50.0, 100.0 },
        { "nitrous_retard", &Settings::nitrousRetard, 0.0, 40.0 },
        { "launch_speed", &Settings::launchSpeed, 500.0, 30000.0 },
        { "launch_ignition", &Settings::launchIgnition, -40.0, 50.0 },
        { "launch_fuel", &Settings::launchFuel, 0.0, 100.0 },
        { "launch_boost", &Settings::launchBoost, 0.0, 10.0 },
        { "launch_block", &Settings::launchBlock, 0.0, 30000.0 },
        { "spool_boost", &Settings::spoolBoost, 0.0, 10.0 },
        { "spool_speed", &Settings::spoolSpeed, 500.0, 30000.0 },
        { "spool_ignition", &Settings::spoolIgnition, -40.0, 50.0 },
        { "spool_fuel", &Settings::spoolFuel, 0.0, 100.0 },
        { "burnout_speed", &Settings::burnoutSpeed, 500.0, 30000.0 },
        { "shift_cut", &Settings::shiftCut, 0.0, 1.0 },
        { "alert_speed", &Settings::alertSpeed, 500.0, 30000.0 },
        { "alert_boost", &Settings::alertBoost, 0.0, 10.0 },
        { "alert_temperature", &Settings::alertTemperature, 50.0, 200.0 },
        { "alert_duty", &Settings::alertDuty, 10.0, 200.0 },
        { "alert_lean", &Settings::alertLean, 0.6, 2.0 },
        { "alert_knock", &Settings::alertKnock, 0.5, 15.0 },
        { "safe_speed", &Settings::safeSpeed, 500.0, 30000.0 }
    };
    return items;
}

const std::vector<Ecu::Item<bool>> &Ecu::flags() {
    static const std::vector<Item<bool>> items = {
        { "active", &Settings::active, 0.0, 1.0 },
        { "idle_fuel_on", &Settings::idleFuelOn, 0.0, 1.0 },
        { "closed_loop", &Settings::closedLoop, 0.0, 1.0 },
        { "self_learning", &Settings::selfLearning, 0.0, 1.0 },
        { "knock_control", &Settings::knockControl, 0.0, 1.0 },
        { "rev_limit_by_temperature", &Settings::revLimitByTemperature, 0.0, 1.0 },
        { "overrun_cut", &Settings::overrunCut, 0.0, 1.0 },
        { "shift_light_by_gear", &Settings::shiftLightByGear, 0.0, 1.0 },
        { "air_conditioning", &Settings::airConditioning, 0.0, 1.0 },
        { "boost_by_gear", &Settings::boostByGear, 0.0, 1.0 },
        { "boost_by_time", &Settings::boostByTime, 0.0, 1.0 },
        { "nitrous", &Settings::nitrous, 0.0, 1.0 },
        { "two_step", &Settings::twoStep, 0.0, 1.0 },
        { "launch_fixed", &Settings::launchFixed, 0.0, 1.0 },
        { "three_step", &Settings::threeStep, 0.0, 1.0 },
        { "launch_limit_on", &Settings::launchLimitOn, 0.0, 1.0 },
        { "launch_fuel_on", &Settings::launchFuelOn, 0.0, 1.0 },
        { "launch_retard_on", &Settings::launchRetardOn, 0.0, 1.0 },
        { "alert_speed_on", &Settings::alertSpeedOn, 0.0, 1.0 },
        { "alert_boost_on", &Settings::alertBoostOn, 0.0, 1.0 },
        { "alert_temperature_on", &Settings::alertTemperatureOn, 0.0, 1.0 },
        { "alert_duty_on", &Settings::alertDutyOn, 0.0, 1.0 },
        { "alert_lean_on", &Settings::alertLeanOn, 0.0, 1.0 },
        { "alert_knock_on", &Settings::alertKnockOn, 0.0, 1.0 }
    };
    return items;
}

const std::vector<Ecu::Item<EcuTable>> &Ecu::tables() {
    static const std::vector<Item<EcuTable>> items = {
        { "fuel", &Settings::fuel, 0.0, 100.0 },
        { "lambda", &Settings::lambda, 0.6, 1.4 },
        { "fuel_speed", &Settings::fuelSpeed, -90.0, 200.0 },
        { "fuel_throttle", &Settings::fuelThrottle, -90.0, 200.0 },
        { "fuel_engine_temperature", &Settings::fuelEngineTemperature, -90.0, 200.0 },
        { "fuel_air_temperature", &Settings::fuelAirTemperature, -90.0, 200.0 },
        { "fuel_cylinder", &Settings::fuelCylinder, -90.0, 200.0 },
        { "fuel_gear", &Settings::fuelGear, -90.0, 200.0 },
        { "injection_angle", &Settings::injectionAngle, 0.0, 400.0 },
        { "idle_fuel", &Settings::idleFuel, 0.0, 100.0 },
        { "crank_fuel", &Settings::crankFuel, 0.0, 300.0 },
        { "dead_time", &Settings::deadTime, 0.0, 5.0 },
        { "ignition", &Settings::ignition, -40.0, 60.0 },
        { "ignition_throttle", &Settings::ignitionThrottle, -40.0, 40.0 },
        { "ignition_engine_temperature", &Settings::ignitionEngineTemperature, -40.0, 40.0 },
        { "ignition_air_temperature", &Settings::ignitionAirTemperature, -40.0, 40.0 },
        { "ignition_cylinder", &Settings::ignitionCylinder, -40.0, 40.0 },
        { "ignition_gear", &Settings::ignitionGear, -40.0, 40.0 },
        { "rev_limit_temperature", &Settings::revLimitTemperature, 500.0, 30000.0 },
        { "idle_temperature", &Settings::idleTemperature, 0.0, 2000.0 },
        { "shift_light_gear", &Settings::shiftLightGear, 500.0, 30000.0 },
        { "boost", &Settings::boost, 0.0, 4.0 },
        { "boost_gear", &Settings::boostGear, 0.0, 4.0 },
        { "boost_time", &Settings::boostTime, 0.0, 4.0 },
        { "intake_cam", &Settings::intakeCam, -50.0, 50.0 },
        { "exhaust_cam", &Settings::exhaustCam, -50.0, 50.0 },
        { "nitrous_duty", &Settings::nitrousDuty, 0.0, 100.0 },
        { "launch_limit", &Settings::launchLimit, 500.0, 30000.0 },
        { "launch_fuel_time", &Settings::launchFuelTime, -90.0, 200.0 },
        { "launch_retard_time", &Settings::launchRetardTime, 0.0, 40.0 }
    };
    return items;
}

bool Ecu::save(const std::string &filename) const {
    std::ofstream file(filename);
    if (!file) return false;

    file.precision(8);
    file << "engine_sim_tune 1\n";
    for (const auto &item : flags()) file << item.name << ' ' << settings.*item.value << '\n';
    file << "fuel_map " << (settings.fuelMode == FuelMode::Map) << "\nlimiter " << settings.limiter
        << "\nalert_action " << settings.alertAction << '\n';
    for (const auto &item : numbers()) file << item.name << ' ' << settings.*item.value << '\n';
    for (const auto &item : tables()) {
        const EcuTable &table = settings.*item.value;
        if (table.values.empty()) continue;
        file << "table " << item.name << ' ' << table.columnCount() << ' ' << table.rowCount();
        for (const std::vector<double> *list : { &table.columns, &table.rows, &table.values }) {
            for (double value : *list) file << ' ' << value;
        }
        file << '\n';
    }
    file.close();
    return !file.fail();
}

bool Ecu::load(const std::string &filename) {
    std::ifstream file(filename);
    std::string line, name;
    int version = 0;
    if (!std::getline(file, line)) return false;
    std::istringstream first(line);
    if (!(first >> name >> version) || name != "engine_sim_tune" || version != 1) return false;

    Settings s = settings;
    while (std::getline(file, line)) {
        std::istringstream in(line);
        if (!(in >> name)) continue;
        bool good = true;
        const auto number = [&](double low, double high, double *target) {
            double value;
            good = static_cast<bool>(in >> value) && std::isfinite(value) && value >= low && value <= high;
            if (good) *target = value;
        };

        if (name == "table") {
            std::string table;
            int columns = 0, rows = 0;
            good = static_cast<bool>(in >> table >> columns >> rows)
                && columns > 0 && rows > 0 && columns <= 64 && rows <= 64;
            if (!good) return false;
            EcuTable read;
            read.initialize(std::vector<double>(columns), std::vector<double>(rows));
            for (std::vector<double> *list : { &read.columns, &read.rows, &read.values }) {
                for (double &value : *list) good = good && static_cast<bool>(in >> value);
            }
            if (!good || !read.isValid()) return false;
            for (const auto &item : tables()) {
                if (table != item.name) continue;
                for (double number : read.values) good = good && number >= item.low - 1E-6 && number <= item.high + 1E-6;
                if (!good) return false;
                s.*item.value = read;
            }
            continue;
        }

        double value = 0;
        if (name == "fuel_map") {
            number(0, 1, &value);
            s.fuelMode = (value > 0) ? FuelMode::Map : FuelMode::Lambda;
        }
        else if (name == "limiter") {
            number(0, 4, &value);
            s.limiter = static_cast<int>(value);
        }
        else if (name == "alert_action") {
            number(0, 2, &value);
            s.alertAction = static_cast<int>(value);
        }
        for (const auto &item : flags()) {
            if (name != item.name) continue;
            number(0, 1, &value);
            s.*item.value = value > 0;
        }
        for (const auto &item : numbers()) {
            if (name == item.name) number(item.low, item.high, &(s.*item.value));
        }
        if (!good) return false;
    }

    // What has been learnt belongs to the points of the old map
    if (s.fuel.columns != settings.fuel.columns || s.fuel.rows != settings.fuel.rows) {
        settings = s;
        forgetLearnt();
    }
    settings = s;
    m_trim = 0;
    return true;
}
