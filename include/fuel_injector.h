#ifndef ATG_ENGINE_SIM_FUEL_INJECTOR_H
#define ATG_ENGINE_SIM_FUEL_INJECTOR_H

#include "constants.h"
#include "units.h"
#include "utilities.h"

#include <array>
#include <cmath>

// Sequential port injection of one cylinder. The control unit works out the fuel
// from the manifold pressure and the filling it has learnt, opens the injector
// once per cycle for as long as that takes, and a part of the spray wets the wall
// of the port and evaporates later.
class FuelInjector {
    public:
        struct Inputs {
            double dt;                  // s
            double valveLift;           // m, intake
            double airFlow;             // mol through the intake valve in this step
            double manifoldPressure;    // Pa
            double throttle;            // 0 is closed, 1 open
            double lambda;              // wanted mixture
            double measuredLambda;      // in the cylinder before the last spark, 0 if it is not known
            bool cut;                   // no new injection starts
            bool cutEverySecond;        // softer: only every other cycle
            double mapPulse = -1;       // s, opening time from a map. Below 0: worked out here
            double scale = 1;           // on the fuel that is worked out here
            double pulseOffset = 0;     // s, error of the dead time the control unit counts with
            double delay = 0;           // s from the closing intake valve to the injection
            double engineTemperature = 90;      // degrees Celsius
        };

        // displacement of the cylinder in m^3, redline in rad/s
        void initialize(
            double displacement, double redline, double oxygenPerFuel, bool skipFirst,
            double highestPressure = units::pressure(1.0, units::atm))
        {
            m_skip = skipFirst;
            m_displacement = displacement;
            m_oxygenPerFuel = oxygenPerFuel;
            // Big enough for a full cylinder in 80% of a cycle at the redline
            const double cycle = 4 * constants::pi / std::fmax(redline, 1.0);
            m_flow = fuelFor(1.2 * reference(highestPressure), 0.75) / (0.8 * cycle);
            m_fillings.fill(0.8);
            m_trims.fill(1.0);
            m_pressure = units::pressure(1.0, units::atm);
        }

        // Fuel on the port wall before the engine turns, s of opening time
        void prime(double pulse) { m_film += pulse * m_flow; }
        // Share that a cold engine never evaporates: it ends up in the oil
        static double lostShare(double engineTemperature) { return 0.35 * clamp((60 - engineTemperature) / 80); }

        // Fuel vapour that gets into the port in this step, in mol
        double update(const Inputs &in) {
            m_air += in.airFlow;
            // The filling learnt at idle, with all its residual gas, says nothing about
            // an open throttle: every throttle range has its own value
            m_range = 0;
            while (m_range + 1 < Ranges && in.throttle > s_rangeEnds[m_range]) ++m_range;
            double &filling = m_fillings[m_range];
            constexpr double seated = 5E-5, pressureTime = 0.02;
            m_pressure += (in.manifoldPressure - m_pressure) * in.dt / (pressureTime + in.dt);

            // The cycle of the injector starts as the intake valve closes, so that
            // the spray has the hot port for itself
            m_injecting = false;
            if (in.valveLift <= seated && m_lastLift > seated) {
                const double expected = reference(m_pressure);
                // What flows back and forth through the valve cancels out
                filling += 0.3 * (clamp(m_air / expected, 0.1, 1.5) - filling);
                m_air = 0;
                // Some of the spray leaves through the exhaust valve during the overlap.
                // The map of a real engine is calibrated for what stays. Idle is too
                // rough to learn from.
                if (m_range > 0 && in.measuredLambda > 0) {
                    double &trim = m_trims[m_range];
                    trim = clamp(trim * (1 + 0.1 * clamp(in.measuredLambda / in.lambda - 1, -0.5, 0.5)), 0.9, 1.4);
                }
                m_skip = !m_skip;
                const bool cut = in.cut || (in.cutEverySecond && m_skip);
                const double wanted = (in.mapPulse >= 0)
                    ? in.mapPulse * m_flow : in.scale * m_trims[m_range] * fuelFor(filling * expected, in.lambda);
                const double fuel = cut ? 0.0 : std::fmax(wanted + in.pulseOffset * m_flow, 0.0);
                m_wait = in.delay;
                m_open = fuel / m_flow;
                m_injecting = fuel > 0;
                m_dose = fuel;
            }

            // The throttle may have opened since then. A second, short pulse makes
            // up for the air that comes on top, before and while the valve is open
            if (m_dose > 0 && in.valveLift > seated) {
                const double needed = (in.mapPulse >= 0)
                    ? in.mapPulse * m_flow
                    : in.scale * m_trims[m_range] * fuelFor(filling * reference(in.manifoldPressure), in.lambda);
                if (needed > 1.1 * m_dose) {
                    m_open += (needed - m_dose) / m_flow;
                    m_dose = needed;
                }
            }

            m_lastLift = in.valveLift;

            m_wait -= in.dt;
            const double time = (m_wait > 0) ? 0.0 : std::fmin(m_open, in.dt);
            m_open -= time;
            const double spray = m_flow * time * (1 - lostShare(in.engineTemperature));

            const double cold = clamp((90 - in.engineTemperature) / 110);
            const double wetting = 0.2 + 0.25 * cold, evaporation = 0.12 * (1 + 2 * cold);     // share, s
            m_film += wetting * spray;
            const double vapour = m_film * in.dt / (evaporation + in.dt);
            m_film -= vapour;
            return (1 - wetting) * spray + vapour;
        }

        // Fresh charge against a cylinder full of outside air
        double load() const { return m_fillings[m_range] * m_pressure / units::pressure(1.0, units::atm); }
        bool fires() const { return m_dose > 0; }       // this cycle is not cut
        bool opened() const { return m_injecting; }     // in the last step
        double dose() const { return m_dose; }          // mol, for this cycle
        double pulse() const { return m_dose / m_flow; }    // s
        // Petrol of 114 g/mol and 0.74 kg/l
        double getFlow() const { return m_flow / FlowUnit; }    // cc/min
        void setFlow(double flow) { m_flow = std::fmax(flow, 1.0) * FlowUnit; }

    protected:
        static constexpr double FlowUnit = 0.74E-3 / 0.11423 / 60;
        double reference(double pressure) const {
            return pressure * m_displacement / (constants::R * units::celcius(40.0));
        }

        double fuelFor(double air, double lambda) const {
            return air * units::AirOxygenFraction / (lambda * m_oxygenPerFuel);
        }

        double m_displacement = 0, m_oxygenPerFuel = 12.5, m_flow = 0;
        static constexpr int Ranges = 6;
        static constexpr double s_rangeEnds[Ranges - 1] = { 0.005, 0.05, 0.15, 0.35, 0.65 };
        std::array<double, Ranges> m_fillings {}, m_trims {};
        int m_range = 0;
        double m_pressure = 0, m_air = 0;
        double m_dose = 0;      // mol, for this cycle
        double m_open = 0, m_wait = 0, m_film = 0, m_lastLift = 0;
        bool m_injecting = false, m_skip = false;
};

#endif /* ATG_ENGINE_SIM_FUEL_INJECTOR_H */
