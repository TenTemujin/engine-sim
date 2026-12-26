#include <gtest/gtest.h>

#include "../include/synthesizer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

void setupStandardSynthesizer(Synthesizer &synth) {
    Synthesizer::Parameters params;
    params.audioBufferSize = 512 * 16;
    params.audioSampleRate = 16;
    params.inputBufferSize = 256;
    params.inputChannelCount = 8;
    params.inputSampleRate = 32;

    Synthesizer::AudioParameters audioParams;
    audioParams.airNoise = 0.0;
    audioParams.inputSampleNoise = 0.0;
    audioParams.levelerMaxGain = 1.0;
    audioParams.levelerMinGain = 1.0;
    audioParams.dF_F_mix = 0.0;
    params.initialAudioParameters = audioParams;

    synth.initialize(params);
}

void setupSynchronizedSynthesizer(Synthesizer &synth) {
    Synthesizer::Parameters params;
    params.audioBufferSize = 44100;
    params.audioSampleRate = 44100;
    params.inputBufferSize = 4096;
    params.inputChannelCount = 2;
    params.inputSampleRate = 44100;

    Synthesizer::AudioParameters audioParams;
    audioParams.airNoise = 0.0;
    audioParams.inputSampleNoise = 0.0;
    audioParams.levelerMaxGain = 1.0;
    audioParams.levelerMinGain = 1.0;
    audioParams.dF_F_mix = 0.0;
    audioParams.volume = 1.0;
    params.initialAudioParameters = audioParams;

    synth.initialize(params);
}

constexpr int BlockSize = 512;

void writeTone(Synthesizer &synth, int block, double amplitude) {
    for (int i = 0; i < BlockSize; ++i) {
        const double t = (block * BlockSize + i) / 44100.0;
        const double v = amplitude * std::sin(2 * 3.14159265358979 * 200.0 * t);
        const double data[] = { v, v };
        synth.writeInput(data);
    }

    synth.endInputBlock();
}

// Every block is rendered before the next one is written
std::vector<int16_t> renderTone(double amplitude, int blocks) {
    Synthesizer synth;
    setupSynchronizedSynthesizer(synth);

    std::vector<int16_t> output;
    for (int block = 0; block < blocks; ++block) {
        writeTone(synth, block, amplitude);
        synth.renderAudio();

        std::vector<int16_t> samples(BlockSize);
        const int read = synth.readAudioOutput(BlockSize, samples.data());
        output.insert(output.end(), samples.begin(), samples.begin() + read);
    }

    synth.destroy();
    return output;
}

double level(const std::vector<int16_t> &samples, size_t first) {
    double sum = 0;
    for (size_t i = first; i < samples.size(); ++i) sum += double(samples[i]) * samples[i];
    return std::sqrt(sum / (samples.size() - first));
}

TEST(SynthesizerTests, SynthesizerSanityCheck) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);
    synth.destroy();
}
/*
TEST(SynthesizerTests, SynthesizerConversionTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    EXPECT_NEAR(synth.inputSampleToTimeOffset(0.0), 0.0, 1E-6);
    EXPECT_NEAR(synth.inputSampleToTimeOffset(1.0), 1 / 32.0, 1E-6);

    EXPECT_NEAR(synth.audioSampleToTimeOffset(0), -0.5, 1E-6);

    synth.destroy();
}

TEST(SynthesizerTests, SynthesizerTrimTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    const double timeOffset0 = synth.audioSampleToTimeOffset(0);

    synth.trimInput(0.5, false);

    const double timeOffset1 = synth.audioSampleToTimeOffset(8);

    EXPECT_NEAR(timeOffset1, timeOffset0, 1E-6);

    synth.destroy();
}

TEST(SynthesizerTests, SynthesizerSampleTest) {
    Synthesizer synth;
    setupStandardSynthesizer(synth);

    for (int i = 0; i < 1024; ++i) {
        const double v = (double)i;
        const double data[] = { v, v, v, v, v, v, v, v };
        synth.writeInput(data);
    }

    const double end_t = 1023 / 32.0;

    const double v0 = synth.sampleInput(end_t, 0);
    const double v1 = synth.sampleInput(end_t - 1 / 64.0, 0);

    EXPECT_NEAR(v0, 1023.0, 1E-6);
    EXPECT_NEAR(v1, 1022.5, 1E-6);

    synth.trimInput(0.5);

    const double v0_trim = synth.sampleInput(end_t, 0);
    const double v1_trim = synth.sampleInput(end_t - 1 / 64.0, 0);

    EXPECT_NEAR(v0, v0_trim, 1E-6);
    EXPECT_NEAR(v1, v1_trim, 1E-6);

    synth.destroy();
}
*/

TEST(SynthesizerTests, SynthesizerSystemTestSingleThread) {
    constexpr int blocks = 60;

    const std::vector<int16_t> silence = renderTone(0.0, blocks);
    ASSERT_NEAR(double(silence.size()), blocks * BlockSize, 2);
    for (int16_t v : silence) ASSERT_EQ(v, 0);

    // As long as the input, audible, and in proportion to it
    const std::vector<int16_t> quiet = renderTone(500.0, blocks), loud = renderTone(1000.0, blocks);
    ASSERT_EQ(quiet.size(), silence.size());
    const double quietLevel = level(quiet, quiet.size() / 2), loudLevel = level(loud, loud.size() / 2);
    EXPECT_GT(quietLevel, 100.0);
    EXPECT_NEAR(loudLevel / quietLevel, 2.0, 0.05);
}

TEST(SynthesizerTests, SynthesizerSystemTest) {
    constexpr int blocks = 60;
    const std::vector<int16_t> expected = renderTone(1000.0, blocks);

    Synthesizer synth;
    setupSynchronizedSynthesizer(synth);
    synth.startAudioRenderingThread();

    // The rendering thread has to give the same samples
    std::vector<int16_t> output;
    for (int block = 0; block < blocks; ++block) {
        writeTone(synth, block, 1000.0);
        synth.waitProcessed();

        const auto start = std::chrono::steady_clock::now();
        while (output.size() < size_t(block + 1) * BlockSize - 2
            && std::chrono::steady_clock::now() - start < 2s)
        {
            int16_t sample;
            if (synth.readAudioOutput(1, &sample) == 1) output.push_back(sample);
            else std::this_thread::sleep_for(100us);
        }
    }

    synth.endAudioRenderingThread();
    synth.destroy();

    ASSERT_GE(output.size(), expected.size() - 2);
    for (size_t i = 0; i < std::min(output.size(), expected.size()); ++i) {
        ASSERT_EQ(output[i], expected[i]) << i;
    }
}
