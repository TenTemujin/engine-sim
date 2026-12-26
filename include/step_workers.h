#ifndef ATG_ENGINE_SIM_STEP_WORKERS_H
#define ATG_ENGINE_SIM_STEP_WORKERS_H

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

// Threads that share the independent parts of a simulation step. A step hands
// out work every few microseconds, too often to put a thread to sleep and wake
// it up again: the workers spin while a frame is being simulated and sleep in
// between.
class StepWorkers {
    public:
        StepWorkers() = default;
        ~StepWorkers() { stop(); }

        StepWorkers(const StepWorkers &) = delete;
        StepWorkers &operator=(const StepWorkers &) = delete;

        void start(int workerCount);
        void stop();

        // Runs task(0) to task(count - 1) and returns when all are done. The tasks
        // may not touch the same data. A task always runs on the same thread:
        // moving its data between processor caches would cost more than the
        // work itself.
        template <class Task> void run(int count, const Task &task) {
            if (m_threads.empty() || count < 2) {
                for (int i = 0; i < count; ++i) task(i);
                return;
            }

            dispatch(count, [](const void *t, int i) { (*static_cast<const Task *>(t))(i); }, &task);
        }

        // Lets the workers sleep until the next run()
        void rest() { m_awake = false; }

    private:
        typedef void (*Call)(const void *, int);

        void dispatch(int count, Call call, const void *task);
        void work(int worker);

        std::vector<std::thread> m_threads;
        std::mutex m_lock;
        std::condition_variable m_wake;
        std::atomic<bool> m_awake{ false };
        std::atomic<bool> m_quit{ false };

        Call m_call = nullptr;
        const void *m_task = nullptr;
        int m_count = 0;
        int m_stride = 1;

        alignas(64) std::atomic<unsigned> m_round{ 0 };
        alignas(64) std::atomic<int> m_finished{ 0 };
};

#endif /* ATG_ENGINE_SIM_STEP_WORKERS_H */
