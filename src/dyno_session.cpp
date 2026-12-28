#include "../include/dyno_session.h"

#include "../include/constants.h"
#include "../include/piston_engine_simulator.h"
#include "../include/units.h"
#include "../include/utilities.h"

#include <algorithm>
#include <cmath>
#include <fstream>

const char *DynoSession::standardName(Standard standard) {
    switch (standard) {
        case Standard::Iso1585: return "ISO 1585";
        case Standard::SaeJ1349: return "SAE J1349";
        case Standard::Din70020: return "DIN 70020";
        case Standard::JisD1001: return "JIS D1001";
        default: return "Sem correção";
    }
}

double DynoSession::correctionFactor(Standard standard, const Weather &weather) {
    // Only dry air burns fuel. Saturation pressure after Magnus, kPa
    const double T = weather.temperature + 273.15;
    const double vapour = weather.humidity / 100
        * 0.61094 * std::exp(17.625 * weather.temperature / (weather.temperature + 243.04));
    const double dry = weather.pressure - vapour;
    switch (standard) {
        case Standard::Iso1585:
        case Standard::JisD1001:
            return std::pow(99.0 / dry, 1.2) * std::pow(T / 298.0, 0.6);
        case Standard::SaeJ1349:
            return 1.18 * (99.0 / dry) * std::sqrt(T / 298.0) - 0.18;
        case Standard::Din70020:
            return 101.325 / weather.pressure * std::sqrt(T / 293.0);
        default:
            return 1.0;
    }
}

void DynoSession::setSimulator(PistonEngineSimulator *simulator) {
    m_simulator = simulator;
    m_actions.clear();
    m_running = m_onRollers = m_braked = m_starterByUs = false;
    m_status = "Pronto";
    m_progress = 0;
    m_channels = Channels();
    m_fresh = true;
    runs.clear();
    m_count = 0;
    if (simulator == nullptr) return;

    settings.startSpeed = std::round(0.3 * limit() / 100) * 100;
    settings.endSpeed = std::floor(limit() / 100) * 100;
    settings.holdSpeed = std::round(0.5 * limit() / 100) * 100;
    settings.gear = -1;
}

double DynoSession::limit() const {
    return units::toRpm(m_simulator->getEngine()->getIgnitionModule()->getRevLimit());
}

double DynoSession::rpm() const {
    return units::toRpm(std::abs(m_simulator->getEngine()->getSpeed()));
}

DynoSession::Point DynoSession::readValues() const {
    const Ecu::Channels &ecu = m_simulator->getEcu()->channels();
    Point p;
    p.speed = ecu.speed;
    p.road = units::convert(std::abs(m_simulator->getVehicle()->getSpeed()), units::km / units::hour);
    p.lambda = ecu.lambda;
    p.boost = ecu.map - units::pressure(1.0, units::atm) / 1E5;
    p.advance = ecu.advance;
    p.knockRetard = ecu.knockRetard;
    p.fuelPulse = ecu.pulse;
    return p;
}

void DynoSession::add(
    const char *status, double length, double throttle, double clutch0, double clutch1,
    std::function<void()> begin, std::function<bool(double)> done)
{
    m_actions.push_back({ status, length, throttle, clutch0, clutch1, std::move(begin), std::move(done) });
}

bool DynoSession::start() {
    if (m_simulator == nullptr || m_running) return false;

    m_actions.clear();
    m_pull.clear();
    m_coast.clear();
    m_run = Run();
    m_run.factor = correctionFactor(settings.standard, weather);
    m_run.standard = settings.standard;
    m_running = m_fresh = true;
    m_elapsed = m_time = 0;

    Vehicle *vehicle = m_simulator->getVehicle();
    m_mass = vehicle->getMass();
    m_drag = vehicle->getDragCoefficient();
    m_rolling = vehicle->getRollingResistance();

    // Out of gear, and running
    add("Ponto morto", 0.3, 0, 0, 0, [this] {
        m_simulator->getTransmission()->changeGear(-1);
        m_simulator->getEngine()->getIgnitionModule()->m_enabled = true;
    });
    const double idle = std::max(units::toRpm(m_simulator->getEngine()->getIdleSpeed()), 500.0);
    if (rpm() < 0.6 * idle) {
        add("Dando partida", 5, 0.02, 0, 0, [this] { m_starterByUs = true; },
            [this, idle](double) { return rpm() > 0.8 * idle; });
        add("Dando partida", 1.5, 0.02, 0, 0, [this] { m_starterByUs = false; });
    }

    if (settings.mode == Mode::Rollers) planRollers();
    else if (settings.mode == Mode::Steps) planSteps();
    else planHold();
    return true;
}

void DynoSession::planRollers() {
    Engine *engine = m_simulator->getEngine();
    Transmission *gearbox = m_simulator->getTransmission();
    const double top = limit();
    const double idle = std::max(units::toRpm(engine->getIdleSpeed()), 600.0);
    const double end = clamp(settings.endSpeed, 0.4 * top, 0.995 * top);
    const double begin = clamp(settings.startSpeed, 1.3 * idle, 0.8 * end);

    int gear = settings.gear;
    if (gear < 0 || gear >= gearbox->getGearCount()) {
        gear = 0;
        for (int i = 1; i < gearbox->getGearCount(); ++i) {
            if (std::abs(gearbox->getGearRatio(i) - 1) < std::abs(gearbox->getGearRatio(gear) - 1)) gear = i;
        }
    }
    m_run.name = "Puxada " + std::to_string(++m_count) + " - " + std::to_string(gear + 1) + "a marcha";

    // A turbocharger gives boost at part throttle too
    const bool turbo = engine->getChargerCount() > 0
        && engine->getCharger(0)->getParameters().type == Charger::Type::Turbo;
    const double foot = turbo ? 0.35 : 1.0;
    const auto shift = [this, gearbox](int to) { return [this, gearbox, to] { gearbox->changeGear(to); }; };
    const auto above = [this](double speed) { return [this, speed](double) { return rpm() > speed; }; };

    // Pulls away: the foot feeds the clutch in while the engine stays above its launch speed
    const double launch = std::max(2.2 * idle, 0.28 * top);
    add("Saindo", 6, 0.3, 0, 0, [this, gearbox] {
        m_simulator->getVehicle()->setLoad(settings.rollerMass, 0.0, m_rolling);
        m_onRollers = true;
        gearbox->changeGear(0);
    }, [this, launch, foot, gearbox](double dt) {
        Action &a = m_actions.front();
        a.throttle = (rpm() < launch) ? 0.3 : 0.18 * foot;
        a.clutch0 = a.clutch1 = clamp(a.clutch0 + ((rpm() / launch > 0.85) ? 0.4 : -3.0) * dt);
        return a.clutch0 >= 1;
    });
    add("Subindo as marchas", 5, 0.35 * foot, 1, 1, nullptr, above(0.42 * top));
    for (int i = 1; i <= gear; ++i) {
        add("Trocando de marcha", 0.15, 0, 1, 0);
        add("Trocando de marcha", 0.45, 0, 0, 0, shift(-1));
        add("Trocando de marcha", 0.6, 0.12 * foot, 0.05, 0.5, shift(i));
        add("Trocando de marcha", 0.2, 0.2 * foot, 0.5, 1);
        if (i < gear) add("Subindo as marchas", 5, 0.35 * foot, 1, 1, nullptr, above(0.45 * top));
    }

    // To the start speed from below or above, the brake of the rollers helps
    add("Estabilizando", 12, 0.12 * foot, 1, 1, nullptr, [this, begin](double) {
        m_actions.front().throttle = (rpm() < begin) ? 0.25 : 0.0;
        m_simulator->getVehicle()->setLoad(settings.rollerMass, 0.0, (rpm() > 1.05 * begin) ? m_rolling + 2500 : m_rolling);
        return rpm() > 0.95 * begin && rpm() < 1.08 * begin && m_elapsed > 0.5;
    });
    add("PUXANDO", 60, 1, 1, 1, [this] {
        m_simulator->getVehicle()->setLoad(settings.rollerMass, 0.0, m_rolling);
        m_time = 0;
    }, [this, end, begin](double dt) {
        m_time += dt;
        const Point p = readValues();
        m_pull.push_back({ m_time, p.road / 3.6, p.speed, p });
        m_progress = clamp((p.speed - begin) / (end - begin));
        return p.speed >= end;
    });
    // The drag of tires and rollers shows as they run down by themselves
    add("Medindo perdas", 0.25, 0, 1, 0);
    add("Medindo perdas", 0.4, 0, 0, 0, shift(-1));
    add("Medindo perdas", 4, 0, 0, 0, [this] { m_time = 0; }, [this](double dt) {
        m_time += dt;
        const Point p = readValues();
        m_coast.push_back({ m_time, p.road / 3.6, p.speed, p });
        return false;
    });
    add("Freando os rolos", 30, 0, 0, 0, [this] {
        finishRollers();
        m_simulator->getVehicle()->setLoad(settings.rollerMass, 0.0, 9000.0);
    }, [this](double) { return std::abs(m_simulator->getVehicle()->getSpeed()) < 0.5; });
}

void DynoSession::finishRollers() {
    if (m_pull.size() < 20) return;

    // Power is mass, speed and acceleration. Straight lines through a short piece
    // of the speed take the pulses of the engine out of it.
    const auto slope = [](const std::vector<Sample> &samples, size_t first, size_t last, double *mean) {
        double t = 0, v = 0, tt = 0, tv = 0;
        const double n = static_cast<double>(last - first + 1);
        for (size_t i = first; i <= last; ++i) { t += samples[i].time; v += samples[i].road; }
        t /= n; v /= n;
        for (size_t i = first; i <= last; ++i) {
            tt += (samples[i].time - t) * (samples[i].time - t);
            tv += (samples[i].time - t) * (samples[i].road - v);
        }
        *mean = v;
        return (tt > 0) ? tv / tt : 0.0;
    };

    double coastSpeed = 0;
    const double drag = (m_coast.size() > 20)
        ? std::fmax(-settings.rollerMass * slope(m_coast, 0, m_coast.size() - 1, &coastSpeed), 0.0) : 0.0;

    // The clutch is shut: engine and rollers have a fixed ratio
    double ratio = 0;
    for (const Sample &s : m_pull) ratio += s.speed / std::fmax(s.road, 0.1) / m_pull.size();

    double next = 0;
    size_t first = 0, last = 0;
    for (size_t i = 0; i < m_pull.size(); ++i) {
        const double t = m_pull[i].time;
        while (m_pull[first].time < t - settings.smoothing) ++first;
        while (last + 1 < m_pull.size() && m_pull[last + 1].time <= t + settings.smoothing) ++last;
        // Not where the throttle just opened, and not beyond the ends
        if (t < 0.3 + settings.smoothing || t + settings.smoothing > m_pull.back().time) continue;

        double road;
        const double acceleration = slope(m_pull, first, last, &road);
        Point p;
        p.speed = ratio * road;
        if (p.speed < next) continue;
        next = p.speed + 25;
        for (size_t k = first; k <= last; ++k) {
            const Point &v = m_pull[k].values;
            const double n = static_cast<double>(last - first + 1);
            p.lambda += v.lambda / n;
            p.boost += v.boost / n;
            p.advance += v.advance / n;
            p.knockRetard += v.knockRetard / n;
            p.fuelPulse += v.fuelPulse / n;
        }
        p.road = 3.6 * road;
        p.power = settings.rollerMass * acceleration * road;
        p.loss = drag * road;
        p.torque = (p.power + p.loss) / units::rpm(p.speed);
        m_run.points.push_back(p);
    }
    finishRun(m_run);
}

void DynoSession::planSteps() {
    const double top = limit();
    const double end = clamp(settings.endSpeed, 0.3 * top, 0.99 * top);
    const double begin = clamp(settings.startSpeed, 1000.0, end);
    const double size = clamp(settings.stepSize, 50.0, 2000.0);
    m_run.name = "Freio " + std::to_string(++m_count);
    m_run.brake = true;

    const int count = static_cast<int>(std::floor((end - begin) / size + 1E-6)) + 1;
    for (int i = 0; i < count; ++i) {
        const double speed = begin + i * size;
        const auto hold = [this, speed] {
            Dynamometer &brake = m_simulator->m_dyno;
            m_braked = true;
            brake.m_enabled = brake.m_hold = true;
            brake.m_rotationSpeed = units::rpm(speed);
            m_channels.torque = 0;
        };
        add("Estabilizando", (i == 0) ? 2.5 : 1.2, 1, 0, 0, hold);
        add("MEDINDO", 0.6, 1, 0, 0, [this] { m_mean = Point(); m_sum = m_sumTime = 0; },
            [this, speed, i, count](double dt) {
                const Point p = readValues();
                m_sum += m_simulator->getFilteredDynoTorque() * dt;
                m_mean.lambda += p.lambda * dt;
                m_mean.boost += p.boost * dt;
                m_mean.advance += p.advance * dt;
                m_mean.knockRetard += p.knockRetard * dt;
                m_mean.fuelPulse += p.fuelPulse * dt;
                m_sumTime += dt;
                m_progress = (i + m_elapsed / 0.6) / count;
                if (m_elapsed + dt < 0.6) return false;

                Point mean = m_mean;
                for (double *v : { &mean.lambda, &mean.boost, &mean.advance, &mean.knockRetard, &mean.fuelPulse }) {
                    *v /= m_sumTime;
                }
                mean.speed = speed;
                mean.torque = m_sum / m_sumTime;
                mean.power = mean.torque * units::rpm(speed);
                m_run.points.push_back(mean);
                return true;
            });
    }
    add("Soltando o freio", 1.0, 0, 0, 0, [this] { finishRun(m_run); });
}

void DynoSession::planHold() {
    add("Segurando a rotação", 1E9, settings.throttle, 0, 0, [this] {
        m_braked = true;
        m_simulator->m_dyno.m_enabled = m_simulator->m_dyno.m_hold = true;
        m_simulator->m_dyno.m_rotationSpeed = units::rpm(rpm());
    }, [this](double dt) {
        // Follows the sliders gently
        double &speed = m_simulator->m_dyno.m_rotationSpeed;
        const double wanted = units::rpm(clamp(settings.holdSpeed, 600.0, 1.02 * limit()));
        speed += clamp(wanted - speed, -units::rpm(3000) * dt, units::rpm(3000) * dt);
        m_actions.front().throttle = clamp(settings.throttle);
        return false;
    });
}

void DynoSession::finishRun(Run &run) {
    if (run.points.size() < 2) return;
    runs.push_back(run);
}

void DynoSession::release() {
    if (m_simulator == nullptr) return;
    if (m_onRollers) {
        // In neutral the rollers keep their energy when the car gets its own mass back
        m_simulator->getTransmission()->changeGear(-1);
        m_simulator->getVehicle()->setLoad(m_mass, m_drag, m_rolling);
    }
    if (m_braked) m_simulator->m_dyno.m_enabled = m_simulator->m_dyno.m_hold = false;
    m_simulator->m_starterMotor.m_enabled = false;
    m_simulator->getEngine()->setSpeedControl(0);
    m_onRollers = m_braked = m_starterByUs = false;
}

void DynoSession::stop() {
    if (!m_running) return;
    m_actions.clear();
    m_running = false;
    m_status = "Interrompido";
    m_progress = 0;
    release();
}

void DynoSession::updateChannels(double dt) {
    const double road = std::abs(m_simulator->getVehicle()->getSpeed());
    if (m_fresh) m_lastRoad = road;
    m_fresh = false;
    Channels &c = m_channels;
    c.road = 3.6 * road;
    const double blend = dt / (0.15 + dt);
    if (m_braked) {
        c.torque += blend * (m_simulator->getFilteredDynoTorque() - c.torque);
        c.wheelPower = c.torque * std::abs(m_simulator->getEngine()->getSpeed());
        c.force = 0;
    }
    else {
        const double mass = m_simulator->getVehicle()->getMass();
        const double force = (m_simulator->getTransmission()->getGear() >= 0) ? mass * (road - m_lastRoad) / dt : 0.0;
        c.force += blend * (force - c.force);
        c.wheelPower = c.force * road;
        c.torque = c.wheelPower / std::fmax(std::abs(m_simulator->getEngine()->getSpeed()), 50.0);
    }
    m_lastRoad = road;
}

void DynoSession::update() {
    if (m_simulator == nullptr) return;
    // A frame simulates a little more or less than it lasts, for the sound to keep up.
    // Power needs the time that has really gone by for the engine.
    const double dt = m_simulator->getCurrentIteration() * m_simulator->getTimestep();
    if (!(dt > 0)) return;
    updateChannels(dt);
    if (!m_running) return;

    if (m_actions.empty()) {
        m_running = false;
        m_progress = 0;
        m_status = "Aguardando novo teste";
        release();
        return;
    }

    if (m_elapsed == 0) {
        m_status = m_actions.front().status;
        // begin() may look at the action itself, but adds none
        if (m_actions.front().begin) m_actions.front().begin();
    }

    const bool done = m_actions.front().done && m_actions.front().done(dt);
    const Action &action = m_actions.front();
    m_elapsed += dt;
    const double share = clamp(m_elapsed / std::fmax(action.length, dt));
    m_simulator->getTransmission()->setClutchPressure(
        action.clutch0 + (action.clutch1 - action.clutch0) * share);
    m_simulator->getEngine()->setSpeedControl(action.throttle);
    m_simulator->m_starterMotor.m_enabled = m_starterByUs;
    if (!m_braked) m_simulator->m_dyno.m_enabled = false;

    if (done || m_elapsed >= action.length) {
        m_actions.pop_front();
        m_elapsed = 0;
    }
}

bool DynoSession::exportRun(const Run &run, const std::string &filename) const {
    std::ofstream file(filename);
    if (!file) return false;
    file << "rpm,km/h,wheel power W,loss W,engine power W,torque Nm,lambda,boost bar,advance deg,knock retard deg,pulse ms\n";
    for (const Point &p : run.points) {
        file << p.speed << ',' << p.road << ',' << run.wheelPower(p) << ',' << run.factor * p.loss << ','
            << run.enginePower(p) << ',' << run.torque(p) << ',' << p.lambda << ',' << p.boost << ','
            << p.advance << ',' << p.knockRetard << ',' << p.fuelPulse << '\n';
    }
    file.close();
    return !file.fail();
}
