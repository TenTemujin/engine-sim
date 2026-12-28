#ifndef ATG_ENGINE_SIM_CHARGER_NODE_H
#define ATG_ENGINE_SIM_CHARGER_NODE_H

#include "object_reference_node.h"

#include "engine_context.h"

#include "engine_sim.h"

#include <stdexcept>
#include <string>

namespace es_script {

    class ChargerNode : public ObjectReferenceNode<ChargerNode> {
    public:
        ChargerNode() { /* void */ }
        virtual ~ChargerNode() { /* void */ }

        // One charger for every node, however many intakes and exhausts it is
        // connected to. Null for an engine that breathes by itself.
        Charger *generate(EngineContext *context) {
            if (m_parameters.type == Charger::Type::None) return nullptr;

            Charger *charger = context->getCharger(this);
            if (charger == nullptr) {
                charger = context->getEngine()->addCharger(m_parameters);
                context->addCharger(this, charger);
            }

            return charger;
        }

    protected:
        virtual void registerInputs() {
            addInput("type", &m_type);
            addInput("count", &m_count);
            addInput("compressor_diameter", &m_parameters.compressorDiameter);
            addInput("compressor_flow", &m_parameters.compressorFlow);
            addInput("max_tip_speed", &m_parameters.maxTipSpeed);
            addInput("blades", &m_blades);
            addInput("turbine_diameter", &m_parameters.turbineDiameter);
            addInput("turbine_area", &m_parameters.turbineArea);
            addInput("turbine_efficiency", &m_parameters.turbineEfficiency);
            addInput("inertia", &m_parameters.inertia);
            addInput("wastegate_area", &m_parameters.wastegateArea);
            addInput("external_wastegate", &m_parameters.externalWastegate);
            addInput("wastegate_pipe_length", &m_parameters.wastegatePipeLength);
            addInput("wastegate_pipe_diameter", &m_parameters.wastegatePipeDiameter);
            addInput("ratio", &m_parameters.ratio);
            addInput("displacement", &m_parameters.displacement);
            addInput("efficiency", &m_parameters.efficiency);
            addInput("leakage", &m_parameters.leakage);
            addInput("lobes", &m_lobes);
            addInput("boost", &m_parameters.boost);
            addInput("intercooler_effectiveness", &m_parameters.intercoolerEffectiveness);
            addInput("intercooler_pressure_drop", &m_parameters.intercoolerPressureDrop);
            addInput("charge_volume", &m_parameters.chargeVolume);
            addInput("duct_diameter", &m_parameters.ductDiameter);
            addInput("duct_length", &m_parameters.ductLength);
            addInput("air_box_volume", &m_parameters.airBoxVolume);
            addInput("blow_off_diameter", &m_parameters.blowOffDiameter);
            addInput("blow_off_spring", &m_parameters.blowOffSpring);
            addInput("blow_off_to_atmosphere", &m_parameters.blowOffToAtmosphere);

            ObjectReferenceNode<ChargerNode>::registerInputs();
        }

        virtual void _evaluate() {
            setOutput(this);

            // Read inputs
            readAllInputs();

            try {
                m_parameters.type = Charger::typeFromName(m_type);
            }
            catch (const std::invalid_argument &e) {
                throwError(e.what());
            }

            m_parameters.count = static_cast<int>(m_count + 0.5);
            m_parameters.lobes = static_cast<int>(m_lobes + 0.5);
            m_parameters.blades = static_cast<int>(m_blades + 0.5);
            if (m_parameters.count < 1) throwError("A charger needs a count of at least 1");
            if (m_parameters.type == Charger::Type::Displacement && m_parameters.displacement <= 0) {
                throwError("This supercharger needs a displacement");
            }
        }

        std::string m_type;
        double m_count = 1.0, m_lobes = 8.0, m_blades = 6.0;
        Charger::Parameters m_parameters;
    };

} /* namespace es_script */

#endif /* ATG_ENGINE_SIM_CHARGER_NODE_H */
