#include "PIDclass.h"


PID::PID()
{
    Kp = 3.0;
    Ki = 0.0;
    Kd = 0.0;
    int_time = 0.1;

    preError = 0.0; // 1個前のエラーの値
    intError = 0.0; // 積分値の初期化

    init_done = false;
}

// コンストラクタPIDパラメータを引数を用いて初期化する
PID::PID(double xKp, double xKi, double xKd, double xint_time)
{
    Kp = xKp;
    Ki = xKi;
    Kd = xKd;
    int_time = xint_time;

    preError = 0.0; // 1個前のエラーの値
    intError = 0.0; // 積分値の初期化

    init_done = false;
}

void PID::PIDinit(double ref, double act)
{
    preError = ref - act;
    intError = 0.0; // 積分値の初期化

    init_done = true;
}

// PID制御の実体部
double PID::getCmd(double ref, double act, double maxcmd)
{
    double cmd = 0.0;
    double Error, dError;
//    cmd = 0.0;//速度制御用にこの処理をコメントアウトしている（位置制御の時にはコメントアウトを解除したほうがいい）

    if(init_done) {
        Error = ref - act;
        cmd += Error * Kp;

        dError = (Error - preError);// / int_time; int_timeが0.01のときdErrorの値が大きくなりすぎてしまうのでコメントアウト
        cmd += dError * Kd;

        intError += (Error + preError) / 2 * int_time;
        cmd += intError * Ki;

        preError = Error;

        if(cmd > maxcmd) cmd = maxcmd;
        if(cmd < -maxcmd) cmd = -maxcmd;
    }
    return cmd;
}

void PID::setPara(double xKp, double xKi, double xKd)
{
    Kp = xKp;
    Ki = xKi;
    Kd = xKd;
}
