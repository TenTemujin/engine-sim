#ifndef ATG_ENGINE_SIM_IDLE_CONTROLLER_H
#define ATG_ENGINE_SIM_IDLE_CONTROLLER_H

#include "constants.h"
#include "units.h"
#include "utilities.h"

#include <cmath>

// Idle control of an engine management system: the air past the closed throttle
// follows slowly, the ignition timing catches every single dip in speed.
class IdleController {
    public:
        // All speeds in rad/s. Returns how far the throttle is open, from 0 to 1.
        void update(double speed, double target, bool throttleClosed, bool pushed, double dt) {
            m_sparkTrim = 0;
            // Air stays where it was while driving, and gets ready while the
            // engine comes down from a rev
            const double alpha = dt / (0.15 + dt);
            const double change = alpha * (speed - m_speed);
            m_speed += change;
            if (!throttleClosed || !(target > 0)) return;
            if (speed < 0.5 * target) {
                // Cranking: enough air for the first cycles to fire and run up
                m_trimmedAir = 3 * std::fmax(m_air, m_expectedAir);
                return;
            }


            const double error = clamp((target - speed) / target, -0.5, 0.5);
            const bool settled = std::abs(change) < 0.5 * target * dt;
            // Not while the car pushes the engine, that says nothing about the idle
            if ((settled && !pushed) || error > 0) {
                m_air = clamp(m_air * (1 + 0.8 * error * dt), 0.2 * m_expectedAir, 5 * m_expectedAir);
            }

            // Dash pot: some more air catches the engine as it comes down
            if (speed > 1.5 * target) m_dash = 1.0;
            else m_dash -= m_dash * dt / (0.6 + dt);

            // Stall guard: the faster the speed drops towards the idle, the more air
            const double drop = (speed < 2.5 * target && change < 0) ? -change / dt : 0.0;
            const double guard = clamp(0.4 * drop / target - 0.15, 0.0, 1.5);

            m_trimmedAir = m_air * (1 + 0.8 * error + 0.8 * m_dash + guard);
            m_sparkTrim = units::angle(clamp(100 * error, -12.0, 15.0), units::deg);
        }

        double opening() const { return m_trimmedAir; }
        double sparkTrim() const { return m_sparkTrim; }

        // Expected air of an engine of this displacement, throttleArea is the free
        // area of the open throttle. In a choked gap 1 m^2 lets 237 kg/s through.
        void initialize(double displacement, double throttleArea, double target) {
            constexpr double density = 1.18, filling = 0.3;
            const double airFlow =
                filling * density * displacement * target / (4 * constants::pi);
            m_expectedAir = clamp(airFlow / (237 * throttleArea), 1E-4, 0.2);
            m_air = m_trimmedAir = m_expectedAir;
        }

    protected:
        double m_air = 0.01, m_trimmedAir = 0.01, m_sparkTrim = 0;
        double m_expectedAir = 0.01, m_speed = 0, m_dash = 0;
};

#endif /* ATG_ENGINE_SIM_IDLE_CONTROLLER_H */
