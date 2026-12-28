#include "../include/ignition_module.h"

#include "../include/utilities.h"
#include "../include/constants.h"
#include "../include/units.h"

#include <cmath>
#include <stdexcept>

IgnitionModule::Limiter IgnitionModule::limiterFromName(const std::string &name) {
    if (name == "soft_fuel") return Limiter::SoftFuel;
    if (name == "hard_fuel") return Limiter::HardFuel;
    if (name == "hard_spark") return Limiter::HardSpark;
    if (name == "rolling_spark") return Limiter::RollingSpark;
    if (name == "retard") return Limiter::Retard;
    throw std::invalid_argument("unknown rev limiter: " + name);
}

IgnitionModule::IgnitionModule() {
    m_plugs = nullptr;
    m_crankshaft = nullptr;
    m_timingCurve = nullptr;
    m_cylinderCount = 0;
    m_lastCrankshaftAngle = 0.0;
    m_enabled = false;
    m_revLimitTimer = 0.0;
    m_revLimit = 0;
    m_limiterDuration = 0;
}

IgnitionModule::~IgnitionModule() {
    assert(m_plugs == nullptr);
}

void IgnitionModule::destroy() {
    delete[] m_plugs;

    m_plugs = nullptr;
    m_cylinderCount = 0;
}

void IgnitionModule::initialize(const Parameters &params) {
    m_cylinderCount = params.cylinderCount;
    m_plugs = new SparkPlug[m_cylinderCount];
    m_crankshaft = params.crankshaft;
    m_timingCurve = params.timingCurve;
    m_revLimit = params.revLimit;
    m_limiterDuration = params.limiterDuration;
    m_limiter = params.limiter;
    m_limiterRange = params.limiterRange;
    m_boostRetard = params.boostRetard;
}

void IgnitionModule::setFiringOrder(int cylinderIndex, double angle) {
    assert(cylinderIndex < m_cylinderCount);

    m_plugs[cylinderIndex].angle = angle;
    m_plugs[cylinderIndex].enabled = true;
}

void IgnitionModule::reset() {
    m_lastCrankshaftAngle = m_crankshaft->getCycleAngle();
    resetIgnitionEvents();
}

void IgnitionModule::update(double dt) {
    const double cycleAngle = m_crankshaft->getCycleAngle();

    const double excess = (std::fabs(m_crankshaft->m_body.v_theta) - m_revLimit) / std::fmax(m_limiterRange, 1E-3);
    m_cutShare = progressive() ? clamp(excess) : 0.0;
    // The late spark comes in over the same range just below the limit
    constexpr double lateSpark = units::angle(30.0, units::deg);
    m_limiterTrim = (m_limiter == Limiter::Retard) ? -lateSpark * clamp(excess + 1) : 0.0;

    if (m_enabled) {
        const double fourPi = 4 * constants::pi;
        const double advance = getTimingAdvance();

        for (int i = 0; i < m_cylinderCount; ++i) {
            double adjustedAngle = positiveMod(m_plugs[i].angle - advance - m_plugs[i].trim, fourPi);
            const double r0 = m_lastCrankshaftAngle;
            double r1 = cycleAngle;

            if (m_crankshaft->m_body.v_theta < 0) {
                if (r1 < r0) {
                    r1 += fourPi;
                    adjustedAngle += fourPi;
                }

                if (adjustedAngle >= r0 && adjustedAngle < r1) {
                    m_plugs[i].ignitionEvent = m_plugs[i].enabled && !cutsSpark();
                }
            }
            else {
                if (r1 > r0) {
                    r1 -= fourPi;
                    adjustedAngle -= fourPi;
                }

                if (adjustedAngle >= r1 && adjustedAngle < r0) {
                    m_plugs[i].ignitionEvent = m_plugs[i].enabled;
                }
            }
        }
    }

    m_knockTrim = std::fmin(m_knockTrim + units::angle(1.5, units::deg) * dt, 0.0);
    m_revLimitTimer -= dt;
    if (std::fabs(m_crankshaft->m_body.v_theta) > m_revLimit) {
        m_revLimitTimer = m_limiterDuration;
    }

    if (m_revLimitTimer < 0) {
        m_revLimitTimer = 0;
    }

    m_lastCrankshaftAngle = cycleAngle;
}

bool IgnitionModule::cutsSpark() {
    if (m_cut) return true;
    const bool fuelLimiter = m_limiter == Limiter::SoftFuel || m_limiter == Limiter::HardFuel;
    if (fuelLimiter && m_limitWithFuel) return false;
    if (!progressive()) return m_revLimitTimer > 0;

    // Spread evenly over the firing order, not strictly periodic
    m_cutSum += m_cutShare * std::uniform_real_distribution<double>(0.6, 1.4)(m_generator);
    if (m_cutShare < 1 && m_cutSum < 1) return false;
    m_cutSum = std::fmax(m_cutSum - 1, 0.0);
    return true;
}

bool IgnitionModule::getIgnitionEvent(int index) const {
    return m_plugs[index].ignitionEvent;
}

void IgnitionModule::resetIgnitionEvents() {
    for (int i = 0; i < m_cylinderCount; ++i) {
        m_plugs[i].ignitionEvent = false;
    }
}

double IgnitionModule::getTimingAdvance() {
    const double base = m_hasMap
        ? m_mapAdvance : m_timingCurve->sampleTriangle(-m_crankshaft->m_body.v_theta) + m_boostTrim;
    return base + m_timingTrim + m_idleTrim + m_overrunTrim + m_limiterTrim + m_knockTrim;
}

double IgnitionModule::getBaseAdvance(double speed, double boost) const {
    return m_timingCurve->sampleTriangle(speed) - m_boostRetard * boost / units::pressure(1.0, units::bar);
}

IgnitionModule::SparkPlug *IgnitionModule::getPlug(int i) {
    return &m_plugs[((i % m_cylinderCount) + m_cylinderCount) % m_cylinderCount];
}
