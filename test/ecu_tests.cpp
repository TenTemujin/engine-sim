#include <gtest/gtest.h>

#include "../include/dyno_session.h"
#include "../include/ecu.h"
#include "../include/engine_thermal.h"
#include "../include/fuel_injector.h"

#include <cstdio>
#include <fstream>

namespace {
    void fill(Ecu &ecu) {
        for (EcuTable *table : { &ecu.settings.fuel, &ecu.settings.lambda, &ecu.settings.ignition }) {
            table->initialize({ 1000, 2000, 4000 }, { 0.5, 1.0 }, 1.0);
        }
        for (EcuTable *table : { &ecu.settings.boost, &ecu.settings.intakeCam, &ecu.settings.exhaustCam }) {
            table->initialize({ 1000, 2000, 4000 }, { 0.0 }, 0.5);
        }
        ecu.settings.revLimit = ecu.settings.alertSpeed = 7000;
    }
}

TEST(EcuTests, TableIsLinearBetweenItsPoints) {
    EcuTable table;
    table.initialize({ 1000, 2000, 4000 }, { 0.5, 1.0 });
    table.values = { 1, 2, 4, 3, 4, 6 };

    EXPECT_DOUBLE_EQ(table.sample(2000, 0.5), 2);
    EXPECT_DOUBLE_EQ(table.sample(3000, 0.5), 3);
    EXPECT_DOUBLE_EQ(table.sample(3000, 0.75), 4);
    // Outside it keeps the edge
    EXPECT_DOUBLE_EQ(table.sample(0, 0), 1);
    EXPECT_DOUBLE_EQ(table.sample(9000, 3), 6);
}

TEST(EcuTests, FilesKeepEverything) {
    Ecu ecu, other;
    fill(ecu);
    ecu.settings.fuel.at(1, 2) = 12.345;
    ecu.settings.fuelMode = Ecu::FuelMode::Map;
    ecu.settings.limiter = 3;
    ecu.settings.knockControl = false;
    ecu.settings.launchSpeed = 4321;
    ASSERT_TRUE(ecu.save("ecu_test.tune"));
    ASSERT_TRUE(other.load("ecu_test.tune"));
    std::remove("ecu_test.tune");

    EXPECT_NEAR(other.settings.fuel.at(1, 2), 12.345, 1E-6);
    EXPECT_EQ(other.settings.fuel.columns, ecu.settings.fuel.columns);
    EXPECT_EQ(other.settings.fuelMode, Ecu::FuelMode::Map);
    EXPECT_EQ(other.settings.limiter, 3);
    EXPECT_FALSE(other.settings.knockControl);
    EXPECT_EQ(other.settings.launchSpeed, 4321);
}

TEST(EcuTests, EverySettingHasItsNameAndRange) {
    Ecu ecu, other;
    fill(ecu);
    for (const auto &item : Ecu::numbers()) ecu.settings.*item.value = 0.75 * item.low + 0.25 * item.high;
    for (const auto &item : Ecu::flags()) ecu.settings.*item.value = !(ecu.settings.*item.value);
    for (const auto &item : Ecu::tables()) (ecu.settings.*item.value).initialize({ 1, 2 }, { 0 }, 0.75 * item.low + 0.25 * item.high);
    ASSERT_TRUE(ecu.save("ecu_names.tune"));
    ASSERT_TRUE(other.load("ecu_names.tune"));
    std::remove("ecu_names.tune");
    for (const auto &item : Ecu::numbers()) {
        EXPECT_NEAR(other.settings.*item.value, ecu.settings.*item.value, 1E-3) << item.name;
    }
    for (const auto &item : Ecu::flags()) EXPECT_EQ(other.settings.*item.value, ecu.settings.*item.value) << item.name;
    for (const auto &item : Ecu::tables()) {
        ASSERT_EQ((other.settings.*item.value).columnCount(), 2) << item.name;
        EXPECT_NEAR((other.settings.*item.value).at(0, 1), (ecu.settings.*item.value).at(0, 1), 1E-3) << item.name;
    }
}

TEST(EcuTests, ColdEngineWarmsUpAndTheThermostatHoldsIt) {
    EngineThermal thermal;
    thermal.initialize(2E-3);
    thermal.temperature = 15;
    EXPECT_GT(thermal.filmFriction(), 1.8);
    EXPECT_LT(thermal.filmFriction(), 4.0);
    for (int i = 0; i < 3600; ++i) thermal.update(12E3, 15, 0, 1.0);
    EXPECT_GT(thermal.temperature, 82);
    EXPECT_LT(thermal.temperature, 98);
    EXPECT_NEAR(thermal.filmFriction(), 1.0, 0.1);
}

TEST(EcuTests, BadFilesChangeNothing) {
    const char *bad[] = {
        "something else",
        "engine_sim_tune 1\nrev_limit -5\n",
        "engine_sim_tune 1\nlimiter 9\n",
        "engine_sim_tune 1\ntable fuel 2 1 2000 1000 1 5 5\n",      // axis falls
        "engine_sim_tune 1\ntable fuel 2 1 1000 2000 1 5\n",        // too short
        "engine_sim_tune 1\ntable fuel 100000 100000 1\n"
    };
    for (const char *text : bad) {
        Ecu ecu;
        fill(ecu);
        std::ofstream("ecu_test.tune") << text;
        EXPECT_FALSE(ecu.load("ecu_test.tune")) << text;
        EXPECT_EQ(ecu.settings.revLimit, 7000);
        EXPECT_EQ(ecu.settings.fuel.columnCount(), 3);
    }
    std::remove("ecu_test.tune");
}

TEST(EcuTests, InjectorOpensForAsLongAsTheMapSays) {
    FuelInjector injector;
    injector.initialize(5E-4, 700, 12.5, false);
    injector.setFlow(400);
    EXPECT_NEAR(injector.getFlow(), 400, 1E-9);

    FuelInjector::Inputs in {};
    in.dt = 1E-4;
    in.manifoldPressure = 1E5;
    in.throttle = 1;
    in.lambda = 1;
    in.mapPulse = 5E-3;
    // The intake valve closes once, which starts the cycle of the injector
    in.valveLift = 5E-3;
    injector.update(in);
    in.valveLift = 0;
    double fuel = 0;
    for (int i = 0; i < 20000; ++i) fuel += injector.update(in);

    // 400 cc/min for 5 ms, petrol of 0.74 kg/l and 114.23 g/mol
    EXPECT_NEAR(fuel, 400.0 / 60 * 5E-3 * 0.74E-3 / 0.11423, 1E-3 * fuel);
    EXPECT_NEAR(injector.pulse(), 5E-3, 1E-9);
}

TEST(DynoSessionTests, CorrectionFactors) {
    using Standard = DynoSession::Standard;
    // Each is one in its own reference air
    EXPECT_NEAR(DynoSession::correctionFactor(Standard::Iso1585, { 99.0, 24.85, 0 }), 1.0, 1E-9);
    EXPECT_NEAR(DynoSession::correctionFactor(Standard::SaeJ1349, { 99.0, 24.85, 0 }), 1.0, 1E-9);
    EXPECT_NEAR(DynoSession::correctionFactor(Standard::Din70020, { 101.325, 19.85, 0 }), 1.0, 1E-9);
    // Thin, warm and damp air makes less power
    for (Standard s : { Standard::Iso1585, Standard::SaeJ1349, Standard::Din70020 }) {
        EXPECT_GT(DynoSession::correctionFactor(s, { 92.0, 30, 60 }), 1.05);
    }
    EXPECT_EQ(DynoSession::correctionFactor(Standard::None, { 80, 40, 90 }), 1.0);
}
