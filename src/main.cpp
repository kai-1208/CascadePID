#include "mbed.h"
#include "pid.hpp"
#include "amt212c_v.hpp"

BufferedSerial pc(USBTX, USBRX, 115200);

CAN can(PA_11, PA_12, (int)1e6);

// マスターpid
const double MASTER_KP = 1.0;
const double MASTER_KI = 1.0;
const double MASTER_KD = 1.0;

// スレーブpid
const double SLAVE_KP = 1.0;
const double SLAVE_KI = 1.0;
const double SLAVE_KD = 1.0;

const int16_t C610_MAX_OUTPUT = 16384;
const int MOTOR_ID = 1;

PID master_pid(MASTER_KP, MASTER_KI, MASTER_KD, PID::Mode::POSITIONAL);
PID slave_pid(SLAVE_KP, SLAVE_KI, SLAVE_KD, PID::Mode::VELOCITY);

double previous_angle = 0.0;
double current_angle;
double current_velocity;
double motor_power;

void canSend(int16_t id1, int16_t id2, int16_t id3, int16_t id4) {
    uint8_t data[8];
    data[0] = id1 >> 8;
    data[1] = id1 & 0xFF;
    data[2] = id2 >> 8;
    data[3] = id2 & 0xFF;
    data[4] = id3 >> 8;
    data[5] = id3 & 0xFF;
    data[6] = id4 >> 8;
    data[7] = id4 & 0xFF;

    CANMessage msg(0x200, data, 8);
    can.write(msg);
}

int main () {
    Amt212CV encoder(PB_6, PA_10, D6, 0x54);
    encoder.set_mode(Amt212CV::Mode::Wrapped); // Continuousモードで∞範囲に追従、Wrappedモードで0~2π範囲に追従
    printf("hello, this is cascadepid\n");

    master_pid.set_output_limits(-360.0, 360.0);
    slave_pid.set_output_limits(-C610_MAX_OUTPUT, C610_MAX_OUTPUT);
    master_pid.set_goal(180.0); // 初期角度設定

    Timer control_timer;
    if (encoder.update()) {
        previous_angle = encoder.get_angle().deg();
    }
    control_timer.start();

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

        int16_t output = static_cast<int16_t>(motor_power);
        if (MOTOR_ID == 1)      canSend(output, 0, 0, 0);
        else if (MOTOR_ID == 2) canSend(0, output, 0, 0);
        else if (MOTOR_ID == 3) canSend(0, 0, output, 0);
        else if (MOTOR_ID == 4) canSend(0, 0, 0, output);
        else                    canSend(0, 0, 0, 0);

        ThisThread::sleep_for(10ms);
    }
}
