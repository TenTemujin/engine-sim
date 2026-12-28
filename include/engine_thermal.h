#ifndef ATG_ENGINE_SIM_ENGINE_THERMAL_H
#define ATG_ENGINE_SIM_ENGINE_THERMAL_H

#include "utilities.h"

#include <cmath>

// Coolant and metal of the engine as one mass that takes the heat of the
// cylinder walls and gives it to a radiator behind a thermostat. Temperatures
// are in degrees Celsius. The heat capacity and the size of the radiator follow
// from the displacement, both are estimates for a water cooled car engine.
class EngineThermal {
    public:
        static constexpr double Warm = 90.0, Outside = 25.0;

        void initialize(double displacement) { m_litres = displacement * 1000; }
        // heat in J of this step, airSpeed in m/s, fans from 0 to 1
        void update(double heat, double airSpeed, double fans, double dt) {
            const double capacity = 35E3 * m_litres;        // J/K
            const double thermostat = 0.02 + 0.98 * clamp((temperature - 84.0) / 10.0);
            const double air = 0.015 + 0.985 * clamp(airSpeed / 30.0) + 0.45 * fans;
            const double loss = 1500 * m_litres * thermostat * std::fmin(air, 1.0) * (temperature - Outside);
            temperature += (heat - loss * dt) / capacity;
        }

        // Friction of the oil film against the warm engine. Viscosity of a 10W-40 after
        // Walther (95 cSt at 40 degrees, 14.2 cSt at 100). The exponent is chosen for the two
        // to three times higher friction of a cold engine.
        double filmFriction() const {
            const auto viscosity = [](double celsius) {
                return std::pow(10.0, std::pow(10.0, 7.7537 - 2.9878 * std::log10(celsius + 273.15))) - 0.7;
            };
            return std::pow(viscosity(clamp(temperature, -30.0, 140.0)) / viscosity(Warm), 0.3);
        }

        double temperature = Warm;

    protected:
        double m_litres = 2.0;
};

#endif /* ATG_ENGINE_SIM_ENGINE_THERMAL_H */
