#ifndef ATG_ENGINE_SIM_NETWORK_STEPPER_H
#define ATG_ENGINE_SIM_NETWORK_STEPPER_H

#include "exhaust_network.h"
#include "step_workers.h"

#include <vector>

// Shares the cylinders and the 1-D pipes of an engine out over the workers. A
// cylinder and the pipes at its ports always stay with the same worker: moving
// their data between processor caches costs more than the work itself.
class NetworkStepper {
    public:
        struct CylinderPorts {
            const GasSystem *intake, *exhaust;
        };

        // The networks have to hold their pipes (ExhaustNetwork::Parameters::holdPipes)
        void build(
            const std::vector<ExhaustNetwork *> &networks,
            const std::vector<CylinderPorts> &cylinders,
            int workerCount);

        // task(cylinder), every cylinder on its own worker
        template <class Task> void forCylinders(StepWorkers &workers, const Task &task) {
            workers.run(shareCount(), [&](int i) {
                for (int cylinder : m_shares[i].cylinders) task(cylinder);
            });
        }

        // Advances ports and pipes by dt, then runs task(cylinder) for every cylinder
        template <class Task> void advance(StepWorkers &workers, double dt, const Task &task) {
            const int steps = subSteps(dt);
            for (int step = 0; step < steps; ++step) {
                prepare(workers, dt / steps);
                workers.run(shareCount(), [&](int i) {
                    advanceShare(m_shares[i], dt / steps);
                    if (step == steps - 1) {
                        for (int cylinder : m_shares[i].cylinders) task(cylinder);
                    }
                });
                finish(dt / steps);
            }
        }

        // Lets pipes that are behind the ports catch up, for finishStep()
        void sync(StepWorkers &workers);

    private:
        struct Part { int network, index; };
        struct Share {
            std::vector<int> cylinders;
            std::vector<Part> pipes, ports;
            int load = 0;
        };

        int shareCount() const { return static_cast<int>(m_shares.size()); }
        int subSteps(double dt) const;
        void prepare(StepWorkers &workers, double dt);
        void advanceShare(const Share &share, double dt);
        void advancePort(const Part &part, double dt);
        void finish(double dt);

        std::vector<ExhaustNetwork *> m_networks;
        std::vector<char> m_behind;     // networks whose pipes advance this time
        std::vector<Share> m_shares;
        std::vector<Part> m_boundaries;     // junctions and open ends, of all networks
        std::vector<Part> m_sharedPorts;    // ports on volumes that belong to no single cylinder
};

#endif /* ATG_ENGINE_SIM_NETWORK_STEPPER_H */
