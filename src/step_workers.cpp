#include "../include/step_workers.h"

#include <immintrin.h>

void StepWorkers::start(int workerCount) {
    stop();
    m_quit = false;
    m_stride = workerCount + 1;
    for (int i = 0; i < workerCount; ++i) {
        m_threads.emplace_back(&StepWorkers::work, this, i + 1);
    }
}

void StepWorkers::stop() {
    {
        std::lock_guard<std::mutex> lk(m_lock);
        m_quit = true;
    }

    m_wake.notify_all();
    for (std::thread &thread : m_threads) thread.join();
    m_threads.clear();
}

void StepWorkers::dispatch(int count, Call call, const void *task) {
    m_call = call;
    m_task = task;
    m_count = count;
    m_finished.store(0, std::memory_order_relaxed);
    m_round.fetch_add(1, std::memory_order_release);

    if (!m_awake) {
        {
            std::lock_guard<std::mutex> lk(m_lock);
            m_awake = true;
        }

        m_wake.notify_all();
    }

    for (int i = 0; i < count; i += m_stride) call(task, i);

    // Every worker reports back once per round, so that none can still be
    // looking at this round when the next one is set up
    const int workerCount = static_cast<int>(m_threads.size());
    for (int spins = 0; m_finished.load(std::memory_order_acquire) != workerCount; ++spins) {
        // More threads than free processors: let the late one run
        if (spins > 20000) std::this_thread::yield();
        else _mm_pause();
    }
}

void StepWorkers::work(int worker) {
    _MM_SET_FLUSH_ZERO_MODE(_MM_FLUSH_ZERO_ON);
    _MM_SET_DENORMALS_ZERO_MODE(_MM_DENORMALS_ZERO_ON);

    unsigned round = 0;
    while (true) {
        int spins = 0;
        while (m_round.load(std::memory_order_acquire) == round) {
            if (m_quit) return;
            if (!m_awake) {
                std::unique_lock<std::mutex> lk(m_lock);
                m_wake.wait(lk, [&] { return m_awake || m_quit || m_round != round; });
            }
            else if (++spins > 20000) std::this_thread::yield();
            else _mm_pause();
        }

        ++round;
        for (int i = worker; i < m_count; i += m_stride) m_call(m_task, i);
        m_finished.fetch_add(1, std::memory_order_release);
    }
}
