#ifndef ATG_ENGINE_SIM_CAMSHAFT_H
#define ATG_ENGINE_SIM_CAMSHAFT_H

#include "part.h"

#include "function.h"
#include "units.h"

class Crankshaft;
class Camshaft : public Part {
    public:
        struct Parameters {
            // Number of lobes
            int lobes;

            // Camshaft advance in camshaft degrees
            double advance = 0;

            // Variable timing: how far the phaser moves the camshaft at idle, in
            // crankshaft degrees. Negative is later, 0 is a fixed camshaft.
            double idleAdvance = 0;

            // Corresponding crankshaft
            Crankshaft *crankshaft;

            // Lobe profile
            Function *lobeProfile;

            // Base radius
            double baseRadius = units::distance(600, units::thou);
        };

    public:
        Camshaft();
        virtual ~Camshaft();

        void initialize(const Parameters &params);
        virtual void destroy();

        double valveLift(int lobe) const;
        double sampleLobe(double theta) const;

        void setLobeCenterline(int lobe, double crankAngle) { m_lobeAngles[lobe] = crankAngle / 2; }
        double getLobeCenterline(int lobe) const { return m_lobeAngles[lobe]; }

        double getAngle() const;

        Function *getLobeProfile() const { return m_lobeProfile; }
        double getAdvance() const { return m_advance; }
        // Moves the phaser towards its idle position (1) or the base timing (0)
        void updatePhase(double idlePosition, double dt);
        // The same towards any angle, in radians of the crankshaft
        void movePhase(double phase, double dt);
        double getIdleAdvance() const { return m_idleAdvance; }
        double getPhase() const { return m_phase; }
        double getBaseRadius() const { return m_baseRadius; }

    private:
        Crankshaft *m_crankshaft;
        Function *m_lobeProfile;
        double *m_lobeAngles;
        double m_advance;
        double m_idleAdvance = 0, m_phase = 0;
        double m_baseRadius;
        int m_lobes;
};

#endif /* ATG_ENGINE_SIM_CAMSHAFT_H */
