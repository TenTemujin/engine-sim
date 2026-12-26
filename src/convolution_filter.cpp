#include "../include/convolution_filter.h"

#include <assert.h>
#include <string.h>

#ifdef __AVX2__
#include <immintrin.h>
#endif

static float dot(const float *a, const float *b, int n) {
    float result = 0;
    int i = 0;

#ifdef __AVX2__
    __m256 sum[4];
    for (__m256 &s : sum) s = _mm256_setzero_ps();
    for (; i + 32 <= n; i += 32) {
        for (int k = 0; k < 4; ++k) {
            sum[k] = _mm256_fmadd_ps(
                _mm256_loadu_ps(a + i + 8 * k), _mm256_loadu_ps(b + i + 8 * k), sum[k]);
        }
    }

    float lanes[8];
    _mm256_storeu_ps(lanes, _mm256_add_ps(
        _mm256_add_ps(sum[0], sum[1]), _mm256_add_ps(sum[2], sum[3])));
    for (float lane : lanes) result += lane;
#endif

    for (; i < n; ++i) result += a[i] * b[i];
    return result;
}

ConvolutionFilter::ConvolutionFilter() {
    m_shiftRegister = nullptr;
    m_impulseResponse = nullptr;

    m_shiftOffset = 0;
    m_sampleCount = 0;
}

ConvolutionFilter::~ConvolutionFilter() {
    assert(m_shiftRegister == nullptr);
    assert(m_impulseResponse == nullptr);
}

void ConvolutionFilter::initialize(int samples) {
    m_sampleCount = samples;
    m_shiftOffset = 0;
    m_shiftRegister = new float[samples];
    m_impulseResponse = new float[samples];

    memset(m_shiftRegister, 0, sizeof(float) * samples);
    memset(m_impulseResponse, 0, sizeof(float) * samples);
}

void ConvolutionFilter::destroy() {
    delete[] m_shiftRegister;
    delete[] m_impulseResponse;

    m_shiftRegister = nullptr;
    m_impulseResponse = nullptr;
}

float ConvolutionFilter::f(float sample) {
    // No impulse response loaded
    if (m_sampleCount == 0) return sample;

    m_shiftRegister[m_shiftOffset] = sample;

    const int first = m_sampleCount - m_shiftOffset;
    const float result =
        dot(m_impulseResponse, m_shiftRegister + m_shiftOffset, first)
        + dot(m_impulseResponse + first, m_shiftRegister, m_shiftOffset);

    m_shiftOffset = (m_shiftOffset - 1 + m_sampleCount) % m_sampleCount;

    return result;
}
