#ifndef ATG_ENGINE_SIM_DELAY_FILTER_H
#define ATG_ENGINE_SIM_DELAY_FILTER_H

#include "filter.h"

#include <cmath>
#include <vector>

// Delay line with a fractional delay that can change while running
class DelayFilter : public Filter {
public:
    DelayFilter() {
        m_delay = 0;
        m_writeIndex = 0;
    }

    virtual ~DelayFilter() {
        /* void */
    }

    void initialize(double delay, double audioFrequency) {
        m_history.clear();
        m_writeIndex = 0;
        setDelay(delay * audioFrequency);
    }

    void setDelay(double samples) {
        m_delay = std::fmax(samples, 0.0);

        const size_t required = static_cast<size_t>(m_delay) + 2;
        if (required > m_history.size()) {
            // Open a gap of silence at the oldest end of the history
            m_history.insert(
                m_history.begin() + m_writeIndex, 2 * required - m_history.size(), 0.0);
        }
    }

    virtual float f(float sample) override {
        return static_cast<float>(fast_f(static_cast<double>(sample)));
    }

    inline double fast_f(double sample) {
        const size_t capacity = m_history.size();
        const size_t whole = static_cast<size_t>(m_delay);
        const double fraction = m_delay - whole;

        m_history[m_writeIndex] = sample;
        const double v0 = m_history[(m_writeIndex + capacity - whole) % capacity];
        const double v1 = m_history[(m_writeIndex + capacity - whole - 1) % capacity];
        m_writeIndex = (m_writeIndex + 1) % capacity;

        return v0 * (1 - fraction) + v1 * fraction;
    }

protected:
    double m_delay;
    size_t m_writeIndex;
    std::vector<double> m_history;
};

#endif /* ATG_ENGINE_SIM_DELAY_FILTER_H */
