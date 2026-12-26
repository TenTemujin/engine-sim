// Headless dynamometer: loads an engine script and prints its wide open
// throttle torque curve as CSV. Run from the repository root so that the
// script search path (es/) resolves.
//
//   engine-sim-dyno <script.mr> <start rpm> <end rpm> <step rpm>
//       [timing trim deg] [target lambda] [output.wav]
//
// With an output file, a full pull is recorded instead: steady load at the
// start speed, sweep up to the rev limiter, two seconds on it, closed throttle.

#include "../scripting/include/compiler.h"

#include "../include/constants.h"
#include "../include/piston_engine_simulator.h"
#include "../include/simulator.h"
#include "../include/units.h"

#include "../include/delta.h"

#undef min
#undef max

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <vector>

int main(int argc, char *argv[]) {
    if (argc < 5 || argc > 8) {
        std::fprintf(stderr, "usage: %s <script.mr> <start rpm> <end rpm> <step rpm> [timing trim deg] [lambda] [output.wav]\n", argv[0]);
        return 1;
    }

    const double startRpm = std::atof(argv[2]);
    const double endRpm = std::atof(argv[3]);
    const double stepRpm = std::atof(argv[4]);
    if (startRpm <= 0 || stepRpm < 0 || (stepRpm == 0 && argc <= 7)) {
        std::fprintf(stderr, "start and step must be positive\n");
        return 1;
    }

    es_script::Compiler compiler;
    compiler.initialize();
    if (!compiler.compile(argv[1])) {
        std::fprintf(stderr, "script failed to compile, see error_log.log\n");
        compiler.destroy();
        return 1;
    }

    const es_script::Compiler::Output output = compiler.execute();
    compiler.destroy();

    Engine *engine = output.engine;
    if (engine == nullptr || output.vehicle == nullptr || output.transmission == nullptr) {
        std::fprintf(stderr, "script must define an engine, a vehicle and a transmission\n");
        return 1;
    }

    engine->calculateDisplacement();

    if (const char *workers = std::getenv("ENGINE_SIM_WORKERS")) {
        PistonEngineSimulator::s_maxWorkers = std::atoi(workers);
    }

    if (argc > 7) {
        const double cellSize = units::distance(2.0, units::cm);
        for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
            engine->getExhaustSystem(i)->setPipeCellSize(cellSize);
        }
        for (int i = 0; i < engine->getIntakeCount(); ++i) {
            engine->getIntake(i)->setPipeCellSize(cellSize);
        }
    }

    Simulator *simulator = engine->createSimulator(output.vehicle, output.transmission);
    // Recordings don't have to keep up with real time, give them the full band
    simulator->setSimulationFrequency((argc > 7)
        ? std::max(static_cast<int>(engine->getSimulationFrequency()), 20000)
        : static_cast<int>(engine->getSimulationFrequency()));
    if (const char *hz = std::getenv("ENGINE_SIM_FLUID_HZ")) {
        const int steps = static_cast<int>(std::lround(std::atof(hz) / simulator->getSimulationFrequency()));
        static_cast<PistonEngineSimulator *>(simulator)->setFluidSimulationSteps(std::max(steps, 1));
    }
    if (argc > 7) {
        // The pipes need steps of about 10 us, which takes fewer per step here
        static_cast<PistonEngineSimulator *>(simulator)->setFluidSimulationSteps(3);
    }

    engine->getIgnitionModule()->m_enabled = true;
    if (argc > 5) {
        engine->getIgnitionModule()->m_timingTrim = units::angle(std::atof(argv[5]), units::deg);
    }
    if (argc > 6) {
        for (int i = 0; i < engine->getIntakeCount(); ++i) {
            engine->getIntake(i)->m_targetLambda = std::atof(argv[6]);
        }
    }
    engine->setSpeedControl(1.0);
    simulator->m_dyno.m_enabled = true;
    simulator->m_dyno.m_hold = true;

    // Same audio setup as the application
    if (const char *mic = std::getenv("ENGINE_SIM_MIC")) {
        static_cast<PistonEngineSimulator *>(simulator)->setMicrophone(mic);
    }
    Synthesizer::AudioParameters audioParams = simulator->getInitialAudioParameters();
    simulator->synthesizer().setAudioParameters(audioParams);
    for (int i = 0; argc > 7 && i < engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *response = engine->getExhaustSystem(i)->getImpulseResponse();
        ysWindowsAudioWaveFile file;
        if (file.OpenFile(response->getFilename().c_str()) != ysAudioFile::Error::None) {
            std::fprintf(stderr, "can't open %s\n", response->getFilename().c_str());
            return 1;
        }
        file.InitializeInternalBuffer(file.GetSampleCount());
        file.FillBuffer(0);
        file.CloseFile();
        simulator->synthesizer().initializeImpulseResponse(
            reinterpret_cast<const int16_t *>(file.GetBuffer()),
            file.GetSampleCount(), static_cast<float>(response->getVolume()), i);
        file.DestroyInternalBuffer();
    }

    // ENGINE_SIM_AUDIO=convolution,direct,room overrides the mix
    if (const char *mix = std::getenv("ENGINE_SIM_AUDIO")) {
        std::sscanf(mix, "%f,%f,%f",
            &audioParams.convolution, &audioParams.directSound, &audioParams.room);
        simulator->synthesizer().setAudioParameters(audioParams);
    }

    std::vector<float> recording;
    if (argc > 7) simulator->synthesizer().setRecording(&recording);
    std::vector<int16_t> audio(44100);
    simulator->readAudioOutput(static_cast<int>(audio.size()), audio.data());

    constexpr double frame = 1.0 / 60;
    double peakPressure = 0;
    double manifoldPressure = 0, portPressure = 0, portTemperature = 0;
    int steps = 1;
    // Set ENGINE_SIM_TRACE to a file name to get the state of the first cylinder
    // at every step of the measured part
    const char *traceName = std::getenv("ENGINE_SIM_TRACE");
    FILE *trace = (traceName != nullptr) ? std::fopen(traceName, "w") : nullptr;
    bool tracing = false;
    std::vector<double> indicatedWork(engine->getCylinderCount(), 0.0);
    std::vector<double> lastVolume(engine->getCylinderCount(), 0.0);
    double frictionWork = 0;
    double physicsTime = 0;
    const auto runFrame = [&]() {
        const auto frameStart = std::chrono::steady_clock::now();
        simulator->startFrame(frame);
        while (simulator->simulateStep()) {
            ++steps;
            for (int i = 0; i < engine->getCylinderCount(); ++i) {
                const CombustionChamber *c = engine->getChamber(i);
                const double v = c->pistonSpeed();
                indicatedWork[i] += c->m_system.pressure() * (c->m_system.volume() - lastVolume[i]);
                lastVolume[i] = c->m_system.volume();
                frictionWork += c->getFrictionForce() * std::abs(v);
            }
            if (trace != nullptr && tracing) {
                const CombustionChamber *c = engine->getChamber(0);
                const GasSystem &g = c->m_system;
                const GasSystem &in = c->m_intakeRunnerAndManifold;
                const GasSystem &ex = c->m_exhaustRunnerAndPrimary;
                std::fprintf(trace, "%.5g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%.6g,%.6g,%.6g,%.6g,%.6g\n",
                    engine->getOutputCrankshaft()->getCycleAngle(), g.volume(), g.pressure(),
                    g.temperature(), g.n(), g.mix().p_fuel, g.mix().p_o2, g.mix().p_inert, c->isLit(),
                    in.pressure(), in.temperature(), ex.pressure(), ex.temperature(),
                    c->m_nBurntFuel);
            }
            manifoldPressure += engine->getIntake(0)->m_system.pressure();
            portPressure += engine->getChamber(0)->m_intakeRunnerAndManifold.pressure();
            portTemperature += engine->getChamber(0)->m_intakeRunnerAndManifold.temperature();
            for (int i = 0; i < engine->getCylinderCount(); ++i) {
                peakPressure = std::max(
                    peakPressure, engine->getChamber(i)->m_system.pressure());
            }
        }
        simulator->endFrame();
        physicsTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - frameStart).count();

        // Drain the synthesizer so that its latency control stays neutral
        simulator->synthesizer().renderAudio();
        simulator->readAudioOutput(static_cast<int>(audio.size()), audio.data());
    };

    const auto save = [&]() -> int {
        float peak = 1E-6f;
        for (float v : recording) peak = std::max(peak, std::abs(v));
        std::printf("recorded peak %.0f\n", peak);
        // 24 bit, the idle is some 40 dB below the limiter
        std::vector<uint8_t> bytes24;
        for (float v : recording) {
            const int32_t x = static_cast<int32_t>(std::lround(v / peak * 7.4E6));
            for (int k = 0; k < 3; ++k) bytes24.push_back(static_cast<uint8_t>((x >> (8 * k)) & 0xFF));
        }

        const auto write32 = [](FILE *f, uint32_t v) { std::fwrite(&v, 4, 1, f); };
        const auto write16 = [](FILE *f, uint16_t v) { std::fwrite(&v, 2, 1, f); };
        FILE *f = std::fopen(argv[7], "wb");
        if (f == nullptr) return 1;
        const uint32_t bytes = static_cast<uint32_t>(bytes24.size());
        std::fwrite("RIFF", 4, 1, f); write32(f, 36 + bytes); std::fwrite("WAVEfmt ", 8, 1, f);
        write32(f, 16); write16(f, 1); write16(f, 1); write32(f, 44100); write32(f, 132300);
        write16(f, 3); write16(f, 24); std::fwrite("data", 4, 1, f); write32(f, bytes);
        std::fwrite(bytes24.data(), 1, bytes24.size(), f);
        std::fclose(f);

        simulator->releaseSimulation();
        delete simulator;
        return 0;
    };

    if (argc > 7 && stepRpm == 0) {
        // Idle with a few revs, nothing connected to the engine
        engine->setSpeedControl(0.0);
        simulator->m_dyno.m_enabled = false;
        for (int i = 0; i < 330; ++i) {
            // The starter lets go once the engine runs by itself
            simulator->m_starterMotor.m_enabled =
                i < 200 && engine->getRpm() < 0.6 * units::toRpm(engine->getIdleSpeed());
            runFrame();
            if (std::getenv("ENGINE_SIM_IDLE_LOG") && i % 12 == 0) {
                const CombustionChamber *c = engine->getChamber(0);
                std::fprintf(stderr, "%.2f s %.0f rpm map %.0f kPa plate %.4f spark %.0f burnt %.2f residual %.2f lit %d\n",
                    i / 60.0, engine->getRpm(), engine->getIntake(0)->m_system.pressure() / 1000,
                    engine->getIntake(0)->getThrottlePlatePosition(),
                    units::convert(engine->getIgnitionModule()->getTimingAdvance(), units::deg),
                    c->m_flameEvent.burnedFraction, c->m_flameEvent.residualFraction, c->isLit());
            }
        }
        audioParams.levelerMinGain = audioParams.levelerMaxGain =
            static_cast<float>(simulator->synthesizer().getLevelerGain() / 8);
        simulator->synthesizer().setAudioParameters(audioParams);
        if (const char *rollers = std::getenv("ENGINE_SIM_ROLLERS")) {
            // Pull on a chassis dynamometer: up through the gears with little
            // throttle, full throttle in the gear closest to direct drive up to
            // the limiter, then coast down in gear with the rollers
            audioParams.levelerMinGain = audioParams.levelerMaxGain = audioParams.levelerMaxGain / 4;
            simulator->synthesizer().setAudioParameters(audioParams);
            Transmission *gearbox = simulator->getTransmission();
            simulator->getVehicle()->placeOnRollers(std::atof(rollers));
            const double limit = units::toRpm(engine->getIgnitionModule()->getRevLimit());
            const int pullGear = (argc > 5 && std::atoi(argv[5]) > 0) ? std::atoi(argv[5]) - 1 : 3;
            int frames0 = 0;
            const auto run = [&](double seconds, double throttle, double clutch0, double clutch1) {
                const int frames = static_cast<int>(seconds * 60);
                for (int i = 0; i < frames; ++i) {
                    gearbox->setClutchPressure(clutch0 + (clutch1 - clutch0) * (i + 1) / frames);
                    engine->setSpeedControl(throttle);
                    runFrame();
                    if (std::getenv("ENGINE_SIM_IDLE_LOG") && ++frames0 % 6 == 0) {
                        const CombustionChamber *c = engine->getChamber(0);
                        std::fprintf(stderr, "R %.1f rpm %.0f thr %.2f clutch %.2f gear %d map %.0f lit %.2f res %.2f lam %.2f\n", frames0 / 60.0, engine->getRpm(), throttle, gearbox->getClutchPressure(), gearbox->getGear(), engine->getIntake(0)->m_system.pressure() / 1000, c->m_flameEvent.burnedFraction, c->m_flameEvent.residualFraction, c->lastEventLambda());
                    }
                }
            };
            const auto log = [&](const char *phase) {
                std::printf("%.1f s %s %.0f rpm\n", recording.size() / 44100.0, phase, engine->getRpm());
            };
            const auto until = [&](double rpm, double throttle, double seconds) {
                for (int i = 0; i < seconds * 60 && engine->getRpm() < rpm; ++i) run(1.0 / 60, throttle, 1, 1);
            };

            for (int i = 0; i < 10; ++i) runFrame();
            recording.clear();
            run(2.5, 0.0, 0, 0);
            gearbox->changeGear(0);
            log("first gear");
            // The foot feeds the clutch in while the engine stays above its launch speed
            const double launch = std::max(2.2 * units::toRpm(engine->getIdleSpeed()), 0.28 * limit);
            double clutch = 0;
            for (int i = 0; i < 4 * 60 && clutch < 1; ++i) {
                const double spare = engine->getRpm() / launch - 0.85;
                clutch = std::min(1.0, std::max(0.0, clutch + ((spare > 0) ? 0.4 : -3.0) / 60));
                run(1.0 / 60, (engine->getRpm() < launch) ? 0.3 : 0.18, clutch, clutch);
            }
            until(0.42 * limit, 0.35, 5);
            // Shifts as in recordings of real pulls: about 1.2 s each, the engine
            // falls by itself and the clutch comes back in softly
            for (int gear = 1; gear <= pullGear; ++gear) {
                run(0.15, 0.0, 1, 0);
                gearbox->changeGear(-1);
                run(0.45, 0.0, 0, 0);
                gearbox->changeGear(gear);
                log("next gear");
                run(0.6, 0.12, 0.05, 0.5);
                run(0.2, 0.2, 0.5, 1);
                if (gear < pullGear) until(0.45 * limit, 0.35, 5);
            }
            run(1.5, 0.12, 1, 1);
            log("full throttle");
            until(0.998 * limit, 1.0, 25);
            log("limiter");
            run(1.2, 1.0, 1, 1);
            log("lift");
            // Rolls on in gear for a moment, then neutral and a few revs while the
            // rollers are braked
            run(3.0, 0.0, 1, 1);
            run(0.2, 0.0, 1, 0);
            gearbox->changeGear(-1);
            log("neutral");
            run(1.8, 0.0, 0, 0);
            for (const double length : { 0.25, 0.3, 0.5 }) {
                run(length, 0.6, 0, 0);
                run(1.3, 0.0, 0, 0);
            }
            run(3.0, 0.0, 0, 0);
            log("idle");
            return save();
        }

        for (int i = 0; i < 10; ++i) runFrame();
        recording.clear();
        for (int i = 0; i < 1140; ++i) {
            const bool blip = (i >= 600 && i < 618) || (i >= 720 && i < 745) || (i >= 880 && i < 915);
            engine->setSpeedControl(blip ? 0.5 : 0.0);
            runFrame();
            if (i % 60 == 0) std::printf("%.0f ", engine->getRpm());
        }
        std::printf("rpm\n");
        return save();
    }

    // Spin the crankshaft up with the dynamometer before measuring
    simulator->m_dyno.m_rotationSpeed = units::rpm(startRpm);
    // The dynamometer holds whichever direction it finds, clockwise is negative
    engine->getOutputCrankshaft()->m_body.v_theta = -units::rpm(startRpm);
    for (int i = 0; i < 120; ++i) runFrame();

    if (argc > 7) {
        // Hold one gain for the whole recording, with room for the pull to
        // get louder than the start
        audioParams.levelerMinGain = audioParams.levelerMaxGain =
            static_cast<float>(simulator->synthesizer().getLevelerGain() / 8);
        simulator->synthesizer().setAudioParameters(audioParams);
        for (int i = 0; i < 10; ++i) runFrame();
        recording.clear();

        const auto log = [&](const char *phase) {
            std::printf("%.2f s %s at %.0f rpm\n", recording.size() / 44100.0, phase, engine->getRpm());
        };

        // From here on the dynamometer only brakes, it never drives the engine
        const double cut = engine->getIgnitionModule()->getRevLimit();
        log("steady load");
        for (int i = 0; i < 60; ++i) runFrame();
        simulator->m_dyno.m_hold = false;
        log("pull");
        const double start = units::rpm(startRpm);
        for (int i = 0; i < 480; ++i) {
            simulator->m_dyno.m_rotationSpeed = start + (cut - start) * i / 480;
            runFrame();
        }
        log("rev limiter");
        simulator->m_dyno.m_rotationSpeed = 2 * cut;
        for (int i = 0; i < 120; ++i) runFrame();
        log("throttle closed");
        engine->setSpeedControl(0.0);
        for (int i = 0; i < 240 && engine->getSpeed() > start; ++i) runFrame();
        log("end");

        return save();
    }

    std::printf("rpm,torque_nm,power_kw,peak_pressure_bar,advance_deg,lambda,map_kpa,port_kpa,port_k\n");
    for (double rpm = startRpm; rpm <= endRpm; rpm += stepRpm) {
        simulator->m_dyno.m_rotationSpeed = units::rpm(rpm);
        for (int i = 0; i < 60; ++i) runFrame();

        peakPressure = 0;
        manifoldPressure = portPressure = portTemperature = 0;
        steps = 0;
        tracing = true;
        std::fill(indicatedWork.begin(), indicatedWork.end(), 0.0);
        frictionWork = 0;
        steps = 0;
        manifoldPressure = portPressure = portTemperature = 0;
        const auto wall = std::chrono::steady_clock::now();
        physicsTime = 0;
        double torque = 0;
        constexpr int samples = 60;
        for (int i = 0; i < samples; ++i) {
            runFrame();
            torque += simulator->getFilteredDynoTorque() / samples;
        }

        // Mean torque the gas puts on the pistons, cylinder by cylinder, and
        // what the rings take away
        const double wallTime =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - wall).count();
        std::fprintf(stderr, "speed physics %.2f audio %.2f x real time\n",
            samples / 60.0 / physicsTime, samples / 60.0 / (wallTime - physicsTime));
#ifdef ENGINE_SIM_PROFILE
        extern unsigned long long g_prof[8];
        for (int i = 0; i < 4; ++i) std::fprintf(stderr, "prof %d %.1f us/step\n", i, (double)g_prof[i] / g_prof[4] / 2300);
#endif
        const double angle = steps * simulator->getTimestep() * std::abs(engine->getSpeed());
        std::fprintf(stderr, "indicated");
        double indicated = 0;
        for (double work : indicatedWork) {
            std::fprintf(stderr, " %.1f", work / angle);
            indicated += work / angle;
        }
        std::fprintf(stderr, " sum %.1f rings %.1f Nm\n",
            indicated, frictionWork * simulator->getTimestep() / angle);

        std::printf(
            "%.0f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.0f\n",
            engine->getRpm(),
            units::convert(torque, units::Nm),
            units::convert(torque * engine->getSpeed(), units::kW),
            units::convert(peakPressure, units::bar),
            units::convert(engine->getIgnitionModule()->getTimingAdvance(), units::deg),
            engine->getChamber(0)->lastEventLambda(),
            manifoldPressure / steps / 1000,
            portPressure / steps / 1000,
            portTemperature / steps);
        std::fflush(stdout);
    }

    simulator->releaseSimulation();
    delete simulator;

    return 0;
}
