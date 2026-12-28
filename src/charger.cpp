#include "../include/charger.h"

#include "../include/constants.h"
#include "../include/crankshaft.h"
#include "../include/utilities.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
    constexpr double Gamma = 1.4, R = 287.0, Cp = 1005.0, Cv = Cp - R;
    constexpr double AmbientPressure = 101325.0, AmbientTemperature = 298.15;
    constexpr double AmbientDensity = AmbientPressure / (R * AmbientTemperature);

    // Map of a wheel at one tip speed. The limits and the head are fitted to the map
    // Garrett publishes for the GT2860RS (Turbo Tech 103), in shares of the choked
    // flow and of the highest tip speed. Left of the surge line the head follows the
    // cubic of Moore and Greitzer.
    struct SpeedLine {
        double surge, range, top;

        // Flows in shares of the choked flow, speed in shares of the highest one
        explicit SpeedLine(double speed) {
            const double linear = 1.27 * speed;
            surge = 0.41 * speed;
            range = linear / std::pow(1 + std::pow(linear, 6), 1.0 / 6) - surge;
            range = std::fmax(range, 0.2 * speed);
            top = 0.55 - 0.13 * speed * speed;
        }

        // Over 1 the wheel is at the end of its map
        double position(double flow) const { return (flow - surge) / range; }

        // In squares of the tip speed
        double head(double flow) const {
            if (flow >= surge) {
                const double z = position(flow);
                return top - 0.2 * z * z * z;
            }

            // Backwards the cubic is far too steep, the open channels of the wheel let
            // more air through. The share is an estimate.
            constexpr double backwards = 0.25;
            const double y = 2 * flow / surge - 1;
            const double head = 1.5 * y - 0.5 * y * y * y - 1;
            return top + 0.11 * ((flow < 0) ? -2 + backwards * (head + 2) : head);
        }

        // Put into the air, in squares of the tip speed
        double work(double flow) const {
            return clamp(0.75 - 0.26 * position(flow), 0.45, 0.9);
        }
    };
}

Charger::Type Charger::typeFromName(const std::string &name) {
    if (name == "none") return Type::None;
    if (name == "turbo") return Type::Turbo;
    if (name == "centrifugal") return Type::Centrifugal;
    if (name == "displacement") return Type::Displacement;
    throw std::invalid_argument("unknown charger: " + name);
}

Charger::Charger() {
    /* void */
}

Charger::~Charger() {
    /* void */
}

void Charger::initialize(const Parameters &params) {
    m_params = params;
    if (m_params.turbineDiameter <= 0) m_params.turbineDiameter = 0.9 * m_params.compressorDiameter;

    // Both wheels and the shaft. The fifth power of the size, fitted to a
    // turbocharger of 60 mm with about 4.5E-5 kg m^2
    m_inertia = (params.inertia > 0) ? params.inertia : 58.0 * std::pow(params.compressorDiameter, 5);

    m_pressure = AmbientPressure;
    m_temperature = m_outletTemperature = AmbientTemperature;
    m_mass = m_pressure * m_params.chargeVolume / (R * m_temperature);
    m_energy = m_mass * Cv * m_temperature;
    m_speed = 0;
    m_blowOffSignal = AmbientPressure;
}

void Charger::updateState() {
    // The pipe is never empty and stays at a sane temperature
    m_mass = std::fmax(m_mass, 0.1 * AmbientDensity * m_params.chargeVolume);
    m_temperature = clamp(m_energy / (m_mass * Cv), 200.0, 700.0);
    m_energy = m_mass * Cv * m_temperature;
    m_pressure = m_mass * R * m_temperature / m_params.chargeVolume;
}

double Charger::nozzleFlow(double area, double p0, double T0, double p1) const {
    if (p0 <= p1 || area <= 0) return 0;
    const double ratio = std::fmax(p1 / p0, 0.528);
    return area * p0 / std::sqrt(R * T0)
        * std::sqrt(2 * Gamma / (Gamma - 1)
            * (std::pow(ratio, 2 / Gamma) - std::pow(ratio, (Gamma + 1) / Gamma)));
}

double Charger::turbineFlow(double p0, double T0, double p1, double dt, double *workPerMass) {
    *workPerMass = 0;
    if (m_params.type != Type::Turbo) return 0;

    const double share = static_cast<double>(m_params.count) / std::max(1, m_exhaustCount);
    const double turbine = share * m_params.turbineArea;
    const double wastegate = m_params.externalWastegate ? 0.0 : share * m_params.wastegateArea * m_wastegate;
    if (p0 <= p1) return -nozzleFlow(turbine + wastegate, p1, T0, p0);

    const double flow = nozzleFlow(turbine + wastegate, p0, T0, p1);
    const double drop = Cp * T0 * (1 - std::pow(p1 / p0, (Gamma - 1) / Gamma));

    // Best where the wheel turns at 0.65 of the speed of the jet
    const double jet = std::sqrt(2 * std::fmax(drop, 1.0));
    const double speedRatio = m_speed * m_params.turbineDiameter / 2 / jet / 0.65;
    const double efficiency =
        m_params.turbineEfficiency * std::fmax(speedRatio * (2 - speedRatio), -0.3);

    *workPerMass = efficiency * drop * turbine / (turbine + wastegate);
    m_turbineWork += *workPerMass * flow * dt;
    return flow;
}

double Charger::externalWastegateArea() const {
    return m_params.externalWastegate
        ? m_params.wastegateArea * m_wastegate * m_params.count / std::max(1, m_exhaustCount) : 0.0;
}

void Charger::stepWheel(double dt) {
    const double duct = constants::pi * std::pow(m_params.ductDiameter, 2) / 4;
    // The compressor has to be blown through before it turns
    const double tipSpeed = std::fmax(m_speed * m_params.compressorDiameter / 2, 5.0);
    const double drop =
        m_params.intercoolerPressureDrop / (m_params.compressorFlow * m_params.compressorFlow);
    // Losses of a wheel at rest: about the choked flow at a pressure drop of half an atmosphere
    const double loss = 0.5 * AmbientPressure / (m_params.compressorFlow * m_params.compressorFlow);
    const double running = clamp(tipSpeed / (0.25 * m_params.maxTipSpeed));

    const SpeedLine line(tipSpeed / m_params.maxTipSpeed);
    const double lowest = -1.25 * line.surge, highest = line.surge + 1.6 * line.range;

    constexpr int steps = 4;
    const double h = dt / steps;
    double power = 0, stall = 0;
    for (int i = 0; i < steps; ++i) {
        // Far outside the map the losses take over
        const double flow = m_flow / m_params.compressorFlow;
        const double limited = clamp(flow, lowest, highest);
        // The blades start to stall a little before the surge line
        // and are loudest while the air rushes back or forth
        stall += running * clamp((1.15 - flow / line.surge) / 0.3)
            * clamp(std::fabs(flow) / 0.25) / steps;
        const double rise = tipSpeed * tipSpeed * line.head(limited);
        const double base = std::fmax(1 + rise / (Cp * AmbientTemperature), 0.3);
        const double outlet = AmbientPressure * std::pow(base, Gamma / (Gamma - 1));

        const double resistance = drop + (1 - running) * loss + ((flow != limited) ? loss : 0.0);
        const double k = h * duct / m_params.ductLength;
        m_flow = (m_flow + k * (outlet - m_pressure)) / (1 + k * resistance * std::fabs(m_flow));

        const double heating = line.work(limited) * tipSpeed * tipSpeed;
        m_outletTemperature = AmbientTemperature + heating / Cp;
        const double cooled =
            m_outletTemperature
            - m_params.intercoolerEffectiveness * (m_outletTemperature - AmbientTemperature);

        const double mass = m_params.count * m_flow * h;
        m_mass += mass;
        m_energy += mass * Cp * ((mass > 0) ? cooled : m_temperature);
        power += std::fabs(m_flow) * heating / steps;
        updateState();
    }

    m_power = power * m_params.count;
    m_stall = stall;
}

void Charger::stepAirBox(double inlet, double dt) {
    // Box and snorkel swallow the fast changes of the flow, like a Helmholtz resonator.
    // What the walls let through is an estimate.
    const double last = m_airBoxFlow;
    double leak = 1.0;
    if (m_params.airBoxVolume > 0) {
        constexpr double snorkelLength = 0.4, damping = 0.5, walls = 0.05;
        const double area = m_params.count * constants::pi * std::pow(m_params.ductDiameter, 2) / 4;
        const double w = 343.0 * std::sqrt(area / (m_params.airBoxVolume * snorkelLength));
        m_airBoxRate = (m_airBoxRate + w * w * (inlet - m_airBoxFlow) * dt) / (1 + 2 * damping * w * dt);
        m_airBoxFlow += m_airBoxRate * dt;
        leak = walls;
    }
    else {
        m_airBoxFlow = 0;
    }

    m_inletSound =
        ((m_airBoxFlow - last) + leak * (inlet - m_lastInlet)) / dt / (4 * constants::pi);
    m_lastInlet = inlet;
}

void Charger::stepBlowOff(double manifoldPressure, double dt) {
    if (m_params.blowOffDiameter <= 0) return;

    // The hose to the manifold fills and empties the chamber above the piston, about
    // 35 ms for a valve of 50 mm and a hose of 4 mm
    const double delay = std::fmax(0.035 * std::pow(m_params.blowOffDiameter / 0.050, 2), 0.008);
    m_blowOffSignal += (manifoldPressure - m_blowOffSignal) * dt / (delay + dt);

    // Piston, spring and guide. Mass and damping are typical values.
    const double area = constants::pi * std::pow(m_params.blowOffDiameter, 2) / 4;
    const double lift = getFullBlowOffGap();
    const double mass = 0.05 * std::pow(m_params.blowOffDiameter / 0.030, 2);
    constexpr double springRise = 0.2E5;    // Pa from the first gap to fully open
    const double stiffness = springRise * area / (lift * mass);
    const double damping = 2 * 0.4 * std::sqrt(stiffness);
    const double force =
        (m_pressure - m_blowOffSignal - m_params.blowOffSpring) * area / (lift * mass);
    m_blowOffSpeed =
        (m_blowOffSpeed + (force - stiffness * m_blowOff) * dt) / (1 + damping * dt);
    m_blowOff += m_blowOffSpeed * dt;
    if (m_blowOff < 0 || m_blowOff > 1) {
        // Bounces a little on the seat and on the stop
        m_blowOff = clamp(m_blowOff);
        m_blowOffSpeed *= -0.2;
    }
}

void Charger::stepDisplacement(double dt) {
    const double turns = m_speed / (2 * constants::pi);
    const double ratio = std::fmax(m_pressure / AmbientPressure, 0.5);
    constexpr double referenceTurns = 14000.0 / 60;
    const double volumetric = clamp(
        1 - m_params.leakage * (ratio - 1) * referenceTurns / std::fmax(turns, 1.0), 0.0, 1.0);

    // Every lobe hands over its own parcel of air
    m_phase = std::fmod(m_phase + m_params.lobes * m_speed * dt, 2 * constants::pi);
    const double pulse = 1 + 0.04 * std::sin(m_phase) + 0.015 * std::sin(2 * m_phase);   // twisted rotors, estimated
    m_flow = m_params.displacement * turns * AmbientDensity * volumetric * pulse;

    const double heating =
        AmbientTemperature * (std::pow(std::fmax(ratio, 1.0), (Gamma - 1) / Gamma) - 1)
        / m_params.efficiency;
    m_outletTemperature = AmbientTemperature + heating;
    const double cooled = AmbientTemperature + (1 - m_params.intercoolerEffectiveness) * heating;

    const double mass = m_params.count * m_flow * dt;
    m_mass += mass;
    m_energy += mass * Cp * cooled;

    // Gears and bearings on top
    const double friction = 0.03 * m_params.displacement * AmbientPressure * turns;
    m_friction = m_params.count * friction;
    m_power = m_params.count * m_flow / pulse * Cp * heating + m_friction;
    updateState();
}

void Charger::step(double engineMass, double manifoldPressure, double dt) {
    if (!isPresent() || !(dt > 0)) return;

    m_mass -= engineMass;
    m_energy -= engineMass * Cp * m_temperature;
    updateState();

    // ---- Shaft
    if (m_params.type == Type::Turbo) {
        // The shaft floats in oil, that costs about 1 kW at 150000 rpm for a wheel of 60 mm
        const double oil = 4E-6 * std::pow(m_params.compressorDiameter / 0.060, 3);
        const double work = m_turbineWork / m_params.count - (m_power / m_params.count) * dt;
        const double speed = std::fmax(m_speed, 300.0);
        m_speed += (work / speed - oil * m_speed * dt) / m_inertia;
        m_speed = clamp(m_speed, 300.0, 1.25 * 2 * m_params.maxTipSpeed / m_params.compressorDiameter);
        m_turbineWork = 0;
    }
    else {
        m_speed = (m_crankshaft != nullptr) ? m_params.ratio * std::fabs(m_crankshaft->m_body.v_theta) : 0.0;
    }

    if (m_params.type == Type::Displacement) stepDisplacement(dt);
    else stepWheel(dt);

    // ---- Boost control: a diaphragm that opens around the wanted pressure, and an
    // electronic control that removes what is left of the error
    const double target = AmbientPressure + m_params.boost;
    const double tipSpeed = m_speed * m_params.compressorDiameter / 2;
    const double overspeed = (m_params.type == Type::Displacement)
        ? 0.0 : clamp((tipSpeed / m_params.maxTipSpeed - 1) / 0.03);
    const double error = (m_pressure - target) / 1E5;
    m_boostError = clamp(m_boostError + 4.0 * error * dt, 0.0, 1.0);
    if (m_pressure < target - 0.25E5) m_boostError *= 1 - dt / (0.1 + dt);
    const double wanted = std::fmax(clamp(6.0 * error + m_boostError), overspeed);
    m_wastegate += (wanted - m_wastegate) * dt / (0.03 + dt);

    double released = 0;
    if (m_params.type != Type::Turbo) {
        // A supercharger lets the air go around when the throttle does not want it
        const double idle = clamp((0.92 * AmbientPressure - manifoldPressure) / 0.15E5);
        m_bypass += (std::fmax(wanted, idle) - m_bypass) * dt / (0.05 + dt);
        const double area = 0.7 * constants::pi * std::pow(m_params.ductDiameter, 2) / 4;
        released += nozzleFlow(m_bypass * area, m_pressure, m_temperature, AmbientPressure);
    }

    // ---- Blow-off valve, held shut by its spring and by the pressure behind the throttle
    stepBlowOff(manifoldPressure, dt);
    const double blowOffFlow =
        nozzleFlow(getBlowOffArea(), m_pressure, m_temperature, AmbientPressure);
    released += blowOffFlow;
    m_blowOffVelocity = (m_blowOff > 0.01 && m_pressure > AmbientPressure)
        ? std::sqrt(2 * Cp * m_temperature
            * (1 - std::pow(std::fmax(AmbientPressure / m_pressure, 0.528), (Gamma - 1) / Gamma)))
        : 0.0;

    m_mass -= released * dt;
    m_energy -= released * dt * Cp * m_temperature;
    updateState();

    // ---- Sound of an opening: what the volume flow changes by, over 4 pi r. Air that
    // goes back to the inlet does not come from outside.
    const double inlet = getMassFlow() - ((m_params.blowOffToAtmosphere) ? released - blowOffFlow : released);
    stepAirBox(inlet, dt);
    m_blowOffSound = m_params.blowOffToAtmosphere
        ? (blowOffFlow - m_blowOffFlow) / dt / (4 * constants::pi) : 0.0;
    m_blowOffFlow = blowOffFlow;

    m_torque = (m_params.type == Type::Turbo || m_speed < 1.0)
        ? 0.0 : m_power / m_speed * m_params.ratio;
}

void Charger::apply(atg_scs::SystemState *system) {
    if (m_torque == 0 || m_crankshaft == nullptr) return;
    const int index = m_crankshaft->m_body.index;
    // Softly through zero, it only ever brakes
    system->t[index] -= m_torque * std::tanh(system->v_theta[index] / 5.0);
}

double Charger::getBlowOffGap() const {
    return m_blowOff * getFullBlowOffGap();
}

double Charger::getBlowOffArea() const {
    // The ring between seat and piston
    return 0.6 * constants::pi * m_params.blowOffDiameter * getBlowOffGap();
}
