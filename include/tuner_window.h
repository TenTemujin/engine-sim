#ifndef ATG_ENGINE_SIM_TUNER_WINDOW_H
#define ATG_ENGINE_SIM_TUNER_WINDOW_H

#include "dyno_session.h"

#include <memory>
#include <string>

class PistonEngineSimulator;

// Second window with the laptop of the tuner: maps of the control unit, the
// dynamometer and a data logger.
class TunerWindow {
    public:
        // Hands on the controls while this window has the keyboard
        struct Driver {
            bool ignition = false;
            bool starter = false;
            double throttle = 0;
            int gearChange = 0;     // -1, 0 or 1, in this frame
        };

    public:
        TunerWindow();
        ~TunerWindow();

        // Works without a window too: then nothing is drawn, but tests run on
        bool create();
        void destroy();
        void toggle();
        bool isOpen() const;
        bool hasFocus() const;

        // nullptr before the old one is deleted
        void setSimulator(PistonEngineSimulator *simulator, const std::string &engineName);
        // Once per frame before the simulation. The driver is what is applied while this
        // window has the focus.
        void update(double dt);
        // After the simulation
        void render();
        Driver takeDriver();

        DynoSession &session() { return m_session; }
        void showTab(int tab);              // 0 maps, 1 dynamometer, 2 logger
        void showPage(const std::string &name);     // of the maps
        bool saveScreenshot(const std::string &filename);

    protected:
        struct State;
        std::unique_ptr<State> m_state;
        DynoSession m_session;
};

#endif /* ATG_ENGINE_SIM_TUNER_WINDOW_H */
