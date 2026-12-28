#ifndef ATG_ENGINE_SIM_IGNITION_MODULE_H
#define ATG_ENGINE_SIM_IGNITION_MODULE_H

#include "part.h"

#include "crankshaft.h"
#include "function.h"
#include "units.h"

#include <cmath>
#include <random>
#include <string>

class IgnitionModule : public Part {
    public:
        // What happens above the rev limit
        enum class Limiter {
            SoftFuel,       // every other cylinder without fuel, all of them only 1 % higher
            HardFuel,       // no fuel at all for the limiter duration
            HardSpark,      // no spark for the limiter duration, the mixture burns in the exhaust
            RollingSpark,   // a share of the sparks, more with speed, going around the cylinders
            Retard          // late spark first, then the same as RollingSpark
        };

        // Throws std::invalid_argument for an unknown name
        static Limiter limiterFromName(const std::string &name);

        struct Parameters {
            int cylinderCount;
            Crankshaft *crankshaft;
            Function *timingCurve;
            double revLimit = units::rpm(6000.0);
            double limiterDuration = 0.5 * units::sec;
            Limiter limiter = Limiter::SoftFuel;
            double boostRetard = units::angle(9.0, units::deg);     // later spark for every bar of boost
            double limiterRange = units::rpm(150.0);    // from the first to the last cut spark
        };

        struct SparkPlug {
            double angle = 0;
            bool ignitionEvent = false;
            bool enabled = false;
            double trim = 0;        // rad, more advance for this cylinder only
        };

    public:
        IgnitionModule();
        virtual ~IgnitionModule();

        virtual void destroy();

        void initialize(const Parameters &params);
        void setFiringOrder(int cylinderIndex, double angle);
        void reset();
        void update(double dt);

        bool getIgnitionEvent(int index) const;
        void resetIgnitionEvents();

        double getTimingAdvance();
        double getRevLimit() const { return m_revLimit; }
        void setRevLimit(double speed) { m_revLimit = speed; }
        // A control unit takes the place of the timing curve and of the boost retard
        void setAdvance(double advance) { m_mapAdvance = advance; m_hasMap = true; }
        void clearAdvance() { m_hasMap = false; }
        void setCylinderTrim(int cylinder, double advance) { m_plugs[cylinder].trim = advance; }
        // What the script says for a speed in rad/s and a boost in Pa
        double getBaseAdvance(double speed, double boost) const;
        Limiter getLimiter() const { return m_limiter; }
        void setLimiter(Limiter limiter) { m_limiter = limiter; }
        bool isLimiting() const { return m_revLimitTimer > 0; }     // of the hard types

        bool m_enabled;
        double m_timingTrim = 0.0; // Added to the timing curve, positive is advance
        // Somebody else cuts the fuel for the limiters that need it. Without that they
        // all cut the spark.
        bool m_limitWithFuel = false;
        bool m_cut = false;            // no spark at all, for a gear change or an emergency
        double m_overrunTrim = 0.0;    // The same, late spark for a burble
        void setBoost(double pressure) { m_boostTrim = -m_boostRetard * pressure / units::pressure(1.0, units::bar); }
        // Knock control: every knock takes some advance away, it comes back slowly
        void knock() { m_knockTrim = std::fmax(m_knockTrim - units::angle(1.0, units::deg), units::angle(-15.0, units::deg)); }
        double getKnockTrim() const { return m_knockTrim; }
        double m_idleTrim = 0.0;   // The same, set by the idle control

    protected:
        SparkPlug *getPlug(int i);
        bool cutsSpark();       // asked once for every spark
        bool progressive() const { return m_limiter == Limiter::RollingSpark || m_limiter == Limiter::Retard; }

        Limiter m_limiter = Limiter::SoftFuel;
        double m_limiterRange = units::rpm(150.0);
        double m_boostRetard = 0.0, m_boostTrim = 0.0, m_knockTrim = 0.0;
        double m_mapAdvance = 0.0;
        bool m_hasMap = false;
        double m_limiterTrim = 0.0, m_cutShare = 0.0, m_cutSum = 0.0;
        std::minstd_rand m_generator;

        Function *m_timingCurve;
        SparkPlug *m_plugs;
        Crankshaft *m_crankshaft;
        int m_cylinderCount;

        double m_lastCrankshaftAngle;
        double m_revLimit;
        double m_revLimitTimer;
        double m_limiterDuration;
};

#endif /* ATG_ENGINE_SIM_IGNITION_MODULE_H */
