#include <gtest/gtest.h>

#include "../include/charger.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
    constexpr double Ambient = 101325.0, Dt = 1E-4;

    // A turbocharger the size of the Garrett GT2860RS
    Charger::Parameters turbo() {
        Charger::Parameters params;
        params.type = Charger::Type::Turbo;
        params.compressorDiameter = 0.060;
        params.compressorFlow = 0.29;
        return params;
    }

    // Runs with hot gas in front of the turbine and an engine that takes engineFlow (kg/s)
    void run(Charger &charger, double seconds, double exhaustPressure, double engineFlow, double manifold) {
        for (int i = 0; i < seconds / Dt; ++i) {
            double work;
            charger.turbineFlow(exhaustPressure, 1150.0, 1.05 * Ambient, Dt, &work);
            charger.step(engineFlow * Dt, manifold, Dt);
        }
    }
}

TEST(ChargerTests, UnknownTypeThrows) {
    EXPECT_THROW(Charger::typeFromName("magic"), std::invalid_argument);
    EXPECT_EQ(Charger::typeFromName("turbo"), Charger::Type::Turbo);
}

TEST(ChargerTests, WastegateHoldsBoost) {
    Charger::Parameters params = turbo();
    params.boost = 0.8E5;
    Charger charger;
    charger.initialize(params);
    charger.addExhaust();

    // The engine sends a fixed amount of gas into a manifold of 1 L
    double pressure = Ambient;
    for (int i = 0; i < 4.0 / Dt; ++i) {
        double work;
        const double out = charger.turbineFlow(pressure, 1150.0, 1.05 * Ambient, Dt, &work);
        pressure += (0.18 - out) * Dt * 287.0 * 1150.0 / 1E-3;
        charger.step(0.17 * Dt, Ambient + params.boost, Dt);
    }

    EXPECT_NEAR(charger.getPressure(), Ambient + params.boost, 0.05E5);
    EXPECT_GT(charger.getWastegate(), 0.01);
    EXPECT_GT(charger.getOutletTemperature(), charger.getTemperature());
}

TEST(ChargerTests, NoBoostWithoutExhaustPressure) {
    Charger charger;
    charger.initialize(turbo());
    charger.addExhaust();
    run(charger, 2.0, 1.05 * Ambient, 0.0, Ambient);

    EXPECT_NEAR(charger.getPressure(), Ambient, 0.02E5);
    EXPECT_LT(charger.getSpeed(), 1000.0);      // rad/s, about 10000 rpm
}

TEST(ChargerTests, TurbineTakesNoMoreThanTheGasHolds) {
    Charger charger;
    charger.initialize(turbo());
    charger.addExhaust();
    run(charger, 2.0, 2.2E5, 0.17, 1.7E5);

    double work = 0;
    const double flow = charger.turbineFlow(2.2E5, 1150.0, 1.05 * Ambient, Dt, &work);
    const double isentropic = 1005.0 * 1150.0 * (1 - std::pow(1.05 * Ambient / 2.2E5, 0.2857));
    EXPECT_GT(flow, 0.0);
    EXPECT_GT(work, 0.0);
    EXPECT_LT(work, isentropic);
}

TEST(ChargerTests, BlowOffPreventsSurge) {
    // The throttle snaps shut at full boost
    const auto lowestFlow = [](double blowOffDiameter) {
        Charger::Parameters params = turbo();
        params.blowOffDiameter = blowOffDiameter;
        Charger charger;
        charger.initialize(params);
        charger.addExhaust();
        run(charger, 3.0, 2.2E5, 0.17, Ambient + params.boost);
        double lowest = 1.0;
        for (int i = 0; i < 100; ++i) {
            run(charger, 0.004, 1.1 * Ambient, 0.0, 0.3 * Ambient);
            lowest = std::min(lowest, charger.getMassFlow());
        }
        return lowest;
    };

    EXPECT_LT(lowestFlow(0.0), 0.0);        // air flows backwards through the wheel
    EXPECT_GT(lowestFlow(0.034), lowestFlow(0.0));
}

TEST(ChargerTests, BlowOffSpringSetsTheOpeningPressure) {
    // Pressure over the manifold at which the piston leaves its seat
    const auto lift = [](double difference) {
        Charger::Parameters params = turbo();
        params.blowOffSpring = 0.6E5;
        Charger charger;
        charger.initialize(params);
        charger.addExhaust();
        // Open throttle: the manifold is at the pressure of the charge pipe
        for (int i = 0; i < 3000; ++i) run(charger, 0.001, 2.2E5, 0.17, charger.getPressure());
        EXPECT_EQ(charger.getBlowOff(), 0.0);
        double highest = 0;
        for (int i = 0; i < 50; ++i) {
            run(charger, 0.001, 2.2E5, 0.17, charger.getPressure() - difference);
            highest = std::max(highest, charger.getBlowOff());
        }
        return highest;
    };

    EXPECT_EQ(lift(0.5E5), 0.0);
    EXPECT_GT(lift(0.7E5), 0.2);
    EXPECT_GT(lift(1.2E5), 0.95);
}
