#ifndef PIDCLASS_h
#define PIDCLASS_h

class PID
{
public:
    PID();
    PID(double xKp, double xKi, double xKd, double xint_time);
    double getCmd(double ref, double act, double maxcmd);
    void PIDinit(double ref, double act);
    void setPara(double xKp, double xKi, double xKd);

private:
    double preError;
    double intError;
    double Kp;
    double Ki;
    double Kd;
    double int_time;
    
    bool init_done;
    
};

#endif
