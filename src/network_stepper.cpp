#include "../include/network_stepper.h"

#include <algorithm>
#include <cmath>

void NetworkStepper::build(
    const std::vector<ExhaustNetwork *> &networks,
    const std::vector<CylinderPorts> &cylinders,
    int workerCount)
{
    // Work of a cylinder and its two ports, counted in pipe cells
    constexpr int CylinderLoad = 80;

    m_networks = networks;
    m_behind.assign(networks.size(), 0);
    m_shares.assign(workerCount + 1, Share());
    m_sharedPorts.clear();
    m_boundaries.clear();

    struct Group { int cylinder, load; std::vector<Part> pipes; };
    std::vector<Group> groups;
    for (int i = 0; i < (int)cylinders.size(); ++i) groups.push_back({ i, CylinderLoad, {} });

    for (int i = 0; i < (int)networks.size(); ++i) {
        const ExhaustNetwork &network = *networks[i];
        for (int k = 0; k < network.boundaryCount(); ++k) m_boundaries.push_back({ i, k });
        for (int k = 0; k < network.pipeCount(); ++k) {
            const bool primary = k < network.primaryCount();
            const Pipe1D &pipe = primary
                ? network.m_primaries[k].pipe
                : *network.m_collector[k - network.primaryCount()];
            const GasSystem *port = primary ? network.m_primaries[k].spec.port : nullptr;

            Group *group = nullptr;
            for (int j = 0; j < (int)cylinders.size() && port != nullptr; ++j) {
                if (cylinders[j].intake == port || cylinders[j].exhaust == port) group = &groups[j];
            }

            if (group == nullptr) {
                groups.push_back({ -1, 0, {} });
                group = &groups.back();
            }

            group->pipes.push_back({ i, k });
            group->load += pipe.cellCount();
        }
    }

    // Largest first, each to the worker with the least to do
    std::stable_sort(groups.begin(), groups.end(),
        [](const Group &a, const Group &b) { return a.load > b.load; });
    for (const Group &group : groups) {
        Share &share = *std::min_element(m_shares.begin(), m_shares.end(),
            [](const Share &a, const Share &b) { return a.load < b.load; });
        share.load += group.load;
        if (group.cylinder >= 0) share.cylinders.push_back(group.cylinder);
        for (const Part &part : group.pipes) {
            share.pipes.push_back(part);
            if (part.index >= networks[part.network]->primaryCount()) continue;
            if (group.cylinder >= 0) share.ports.push_back(part);
            else m_sharedPorts.push_back(part);
        }
    }
}

// Hot fast gas needs shorter steps than the valves
int NetworkStepper::subSteps(double dt) const {
    double cfl = 2 * dt;
    for (const ExhaustNetwork *network : m_networks) cfl = std::min(cfl, network->cflStep());
    if (!(cfl > 0) || dt < cfl) return 1;
    return std::min(static_cast<int>(std::ceil(1.05 * dt / cfl)), 100);
}

void NetworkStepper::prepare(StepWorkers &workers, double dt) {
    bool behind = false;
    for (size_t i = 0; i < m_networks.size(); ++i) {
        ExhaustNetwork &network = *m_networks[i];
        m_behind[i] = network.m_pending > 0
            && (!(dt > 0) || network.m_pending + dt > network.cflStep());
        if (!m_behind[i]) continue;

        network.prepareSync();
        behind = true;
    }

    if (!behind) return;

    workers.run(static_cast<int>(m_boundaries.size()), [&](int i) {
        const Part &part = m_boundaries[i];
        ExhaustNetwork &network = *m_networks[part.network];
        if (m_behind[part.network]) network.applyBoundary(part.index, network.m_pending);
    });

    for (size_t i = 0; i < m_networks.size(); ++i) {
        if (m_behind[i]) m_networks[i]->finishBoundaries();
    }
}

void NetworkStepper::advanceShare(const Share &share, double dt) {
    for (const Part &part : share.pipes) {
        if (m_behind[part.network]) m_networks[part.network]->advancePipe(part.index);
    }

    if (!(dt > 0)) return;

    for (const Part &part : share.ports) advancePort(part, dt);
}

void NetworkStepper::advancePort(const Part &part, double dt) {
    ExhaustNetwork &network = *m_networks[part.network];
    network.portBoundary(network.m_primaries[part.index], dt, true);
}

void NetworkStepper::finish(double dt) {
    for (size_t i = 0; i < m_networks.size(); ++i) {
        ExhaustNetwork &network = *m_networks[i];
        if (m_behind[i]) network.finishSync();
        network.m_pending += dt;
        network.m_stepTime += dt;
    }

    if (!(dt > 0)) return;

    // A plenum takes in what its runners delivered before it feeds the throttle
    for (const Part &part : m_sharedPorts) advancePort(part, dt);
}

void NetworkStepper::sync(StepWorkers &workers) {
    prepare(workers, 0.0);
    workers.run(shareCount(), [&](int i) { advanceShare(m_shares[i], 0.0); });
    finish(0.0);
}
