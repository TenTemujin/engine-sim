#ifndef ATG_ENGINE_SIM_IGNITION_MODULE_NODE_H
#define ATG_ENGINE_SIM_IGNITION_MODULE_NODE_H

#include "object_reference_node.h"

#include "engine_context.h"
#include "function_node.h"

#include "engine_sim.h"

#include <map>
#include <stdexcept>
#include <string>

namespace es_script {

    class IgnitionModuleNode : public ObjectReferenceNode<IgnitionModuleNode> {
    public:
        struct Post {
            IgnitionWireNode *wire;
            double angle;
        };

    public:
        IgnitionModuleNode() { /* void */ }
        virtual ~IgnitionModuleNode() { /* void */ }

        void generate(Engine *engine, EngineContext *context) const {
            IgnitionModule::Parameters params;
            params.crankshaft = engine->getCrankshaft(0);
            params.cylinderCount = engine->getCylinderCount();
            params.revLimit = m_revLimit;
            params.timingCurve = m_timingCurve->generate(context);
            params.cylinderCount = engine->getCylinderCount();
            params.limiterDuration = m_limiterDuration;
            params.limiter = m_parsedLimiter;
            params.limiterRange = m_limiterRange;
            params.boostRetard = m_boostRetard;
            engine->getIgnitionModule()->initialize(params);

            for (const Post &post : m_posts) {
                std::set<IgnitionWireNode::Connection> connections =
                    post.wire->getConnections();
                for (const IgnitionWireNode::Connection &connection : connections) {
                    const int index = context->getCylinderIndex(
                        connection.first,
                        connection.second
                    );

                    engine->getIgnitionModule()->setFiringOrder(index, post.angle);
                }
            }
        }

        void connect(IgnitionWireNode *wire, double angle) {
            m_posts.push_back({ wire, angle });
        }

    protected:
        virtual void registerInputs() {
            addInput("timing_curve", &m_timingCurve);
            addInput("rev_limit", &m_revLimit);
            addInput("limiter_duration", &m_limiterDuration);
            addInput("limiter", &m_limiter);
            addInput("limiter_range", &m_limiterRange);
            addInput("boost_retard", &m_boostRetard);

            ObjectReferenceNode<IgnitionModuleNode>::registerInputs();
        }

        virtual void _evaluate() {
            setOutput(this);

            // Read inputs
            readAllInputs();

            try {
                m_parsedLimiter = IgnitionModule::limiterFromName(m_limiter);
            }
            catch (const std::invalid_argument &e) {
                throwError(e.what());
            }
        }

        double m_revLimit = 0.0;
        FunctionNode *m_timingCurve = nullptr;
        double m_limiterDuration = 0.0;
        std::string m_limiter;
        double m_limiterRange = 0.0;
        double m_boostRetard = 0.0;
        IgnitionModule::Limiter m_parsedLimiter = IgnitionModule::Limiter::SoftFuel;
        std::vector<Post> m_posts;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_IGNITION_MODULE_NODE_H */
