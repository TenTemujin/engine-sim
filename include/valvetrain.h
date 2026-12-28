#ifndef ATG_ENGINE_SIM_VALVETRAIN_H
#define ATG_ENGINE_SIM_VALVETRAIN_H

class Camshaft;
class Valvetrain {
public:
    Valvetrain();
    virtual ~Valvetrain();

    virtual double intakeValveLift(int cylinder) = 0;
    virtual double exhaustValveLift(int cylinder) = 0;

    virtual Camshaft *getActiveIntakeCamshaft() = 0;
    virtual Camshaft *getActiveExhaustCamshaft() = 0;

    // Engine speed in rad/s that brings in a second cam profile, 0 = there is none
    virtual double getSwitchSpeed() const { return 0; }
    virtual void setSwitchSpeed(double speed) { (void)speed; }
};

#endif /* ATG_ENGINE_SIM_VALVETRAIN_H */
