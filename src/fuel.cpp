#include "../include/fuel.h"

#include "../include/units.h"

#include <cmath>

Fuel::Fuel() {
    m_molecularMass = 0.0;
    m_energyDensity = 0.0;
    m_density = 0.0;
    m_turbulenceToFlameSpeedRatio = nullptr;
    m_molecularAfr = 0.0;
    m_maxBurningEfficiency = 0.0;
    m_maxDilutionEffect = 0.0;
    m_maxTurbulenceEffect = 0.0;
    m_burningEfficiencyRandomness = 0.0;
    m_lowEfficiencyAttenuation = 0.0;
}

Fuel::~Fuel() {
    /* void */
}

void Fuel::initialize(const Parameters &params) {
    m_molecularMass = params.molecularMass;
    m_energyDensity = params.energyDensity;
    m_density = params.density;
    m_turbulenceToFlameSpeedRatio = params.turbulenceToFlameSpeedRatio;
    m_molecularAfr = params.molecularAfr;
    m_octane = params.octane;
    m_burningEfficiencyRandomness = params.burningEfficiencyRandomness;
    m_maxBurningEfficiency = params.maxBurningEfficiency;
    m_maxDilutionEffect = params.maxDilutionEffect;
    m_maxTurbulenceEffect = params.maxTurbulenceEffect;
    m_lowEfficiencyAttenuation = params.lowEfficiencyAttenuation;
}

double Fuel::flameSpeed(
    double turbulence,
    double molecularAfr,
    double T,
    double P,
    double firingPressure,
    double motoringPressure,
    double residualFraction) const
{
    const double S_L = laminarBurningVelocity(molecularAfr, T, P, residualFraction);
    if (S_L <= 0) return 0;

    // The ratio tables of the engine scripts are close to linear, which cancels
    // the laminar velocity out of (table(u / S_L) * S_L) and makes the flame
    // ignore mixture and dilution. They were tuned with S_L evaluated at an
    // equivalence ratio of 0.8, so look them up there and apply Damkohler's
    // scaling for intense turbulence, S_T ~ sqrt(S_L), on top.
    const double S_L_ref = laminarBurningVelocity(m_molecularAfr / 0.8, T, P);
    const double S_T_ref =
        m_turbulenceToFlameSpeedRatio->sampleTriangle(turbulence / S_L_ref) * S_L_ref;

    return S_T_ref * std::sqrt(S_L / S_L_ref);
}

double Fuel::laminarBurningVelocity(
    double molecularAfr,
    double T,
    double P,
    double residualFraction) const
{
    // Gasoline correlation and residual gas correction from Heywood, "Internal
    // Combustion Engine Fundamentals". Note that it is a function of the
    // fuel/air equivalence ratio, i.e. rich mixtures are greater than 1.
    constexpr double er_m = 1.21;
    constexpr double B_m = units::distance(30.5, units::cm) / units::sec;
    constexpr double B_er = -units::distance(54.9, units::cm) / units::sec;
    const double er = m_molecularAfr / molecularAfr;
    const double alpha = 2.4 - 0.271 * std::pow(er, 3.51);
    const double beta = -0.357 + 0.14 * std::pow(er, 2.77);

    const double S_L_0 = B_m + B_er * (er - er_m) * (er - er_m);
    const double dilution =
        1 - 2.06 * std::pow(std::fmax(residualFraction, 0.0), 0.77);
    if (S_L_0 <= 0 || dilution <= 0) return 0;

    const double T_ratio = T / units::kelvin(298);
    const double P_ratio = P / units::pressure(1.0, units::atm);

    return S_L_0 * std::pow(T_ratio, alpha) * std::pow(P_ratio, beta) * dilution;
}

double Fuel::autoignitionDelay(double T, double P) const {
    const double pressure = std::fmax(P / units::pressure(1.0, units::atm), 0.1);
    return 0.01768 * std::pow(m_octane / 100, 3.402) * std::pow(pressure, -1.7)
        * std::exp(3800 / std::fmax(T, 250.0));
}
