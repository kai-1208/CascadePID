#include "mbed.h"
#include "pid.hpp"
#include "amt212c_v.hpp"

BufferedSerial pc(USBTX, USBRX, 115200);

// CAN can(PA_11, PA_12);

// マスターpid
const double MASTER_KP = 1.0;
const double MASTER_KI = 1.0;
const double MASTER_KD = 1.0;

// スレーブpid
const double SLAVE_KP = 1.0;
const double SLAVE_KI = 1.0;
const double SLAVE_KD = 1.0;

PID master_pid(MASTER_KP, MASTER_KI, MASTER_KD, PID::Mode::POSITIONAL);
PID slave_pid(SLAVE_KP, SLAVE_KI, SLAVE_KD, PID::Mode::VELOCITY);

double previous_angle = 0.0;
double current_angle;
double current_velocity;

double motor_power;

int main () {
    Amt212CV encoder(PB_6, PA_10, D6, 0x54);
    encoder.set_mode(Amt212CV::Mode::Wrapped); // Continuousモードで∞範囲に追従、Wrappedモードで0~2π範囲に追従
    printf("hello, this is cascadepid\n");
    Timer control_timer;
    control_timer.start();

    master_pid.set_output_limits(-360.0, 360.0);
    slave_pid.set_output_limits(-30000, 30000);
    master_pid.set_goal(180.0); // 初期角度設定

    while (1) {
        double dt = control_timer.read();
        control_timer.reset();
        if (dt==0) continue;
        master_pid.set_dt(dt);
        slave_pid.set_dt(dt);

        if (encoder.update()) {
            current_angle = encoder.get_angle().deg();
            current_velocity = (current_angle - previous_angle) / dt;

            double target_velocity = master_pid.do_pid(current_angle);

            slave_pid.set_goal(target_velocity);

            motor_power = slave_pid.do_pid(current_velocity);
            printf("motor_power : %lf\n", motor_power);

            previous_angle = current_angle;
        } else {
            printf("failed to read encoder\n");

            motor_power = 0; // 安全のために出力は0にする
        }
        ThisThread::sleep_for(10ms);
    }
}
