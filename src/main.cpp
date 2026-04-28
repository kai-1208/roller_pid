#include "mbed.h"
#include "c610.hpp"
#include "pid.hpp"

// CAN can1(PA_11, PA_12, (int)1e6); // CAN1 RX, CAN1 TX

CAN can1(PB_12, PB_13, (int)1e6); // CAN1 RX, CAN1 TX
C610 DJI(can1);
DigitalIn sw1(BUTTON1);
BufferedSerial pc(USBTX, USBRX, 115200);

// pid
const float Kp = 0.7;
const float Ki = 0.0;
const float Kd = 0.0;

PID wheel_pid[3] = {
    PID(Kp, Ki, Kd, PID::Mode::VELOCITY),
    PID(Kp, Ki, Kd, PID::Mode::VELOCITY),
    PID(Kp, Ki, Kd, PID::Mode::VELOCITY)
};

void pid_control() {
    int wheel_min_driver_power = 100;
    int wheel_output_limits = 16000;
    for (int i = 0; i < 3; ++i) {
        wheel_pid[i].set_min_drive_power(wheel_min_driver_power);
        wheel_pid[i].set_output_limits(-wheel_output_limits, wheel_output_limits);
        wheel_pid[i].enable_anti_windup(true);
    }

    auto pre_time = HighResClock::now();
    while (true) {
        auto now_time = HighResClock::now();
        float dt = std::chrono::duration_cast<std::chrono::microseconds>(now_time - pre_time).count() / 1000000.0f;
        for (int i = 0; i < 3; ++i) {
            wheel_pid[i].set_dt(dt);
        }
        pre_time = now_time;

        ThisThread::sleep_for(10ms);
    }
}

void c610_send() {
    while (true) {
        DJI.set_power(1, wheel_pid[0].do_pid(DJI.get_rpm(1)));
        DJI.set_power(2, wheel_pid[1].do_pid(DJI.get_rpm(2)));
        DJI.set_power(3, wheel_pid[2].do_pid(DJI.get_rpm(3)));

        if (DJI.send_message()) {
            printf("ID1: %d, ID2: %d, ID3: %d\n", DJI.get_rpm(1), DJI.get_rpm(2), DJI.get_rpm(3));
        } else {
            printf("cannot send\n");
        }

        ThisThread::sleep_for(30ms);
    }
}

void button_read() {
    while (true) {
        if (sw1 == 0) {
            wheel_pid[0].set_goal(-9500);
            wheel_pid[1].set_goal(-9500);
            wheel_pid[2].set_goal(10000);
            // 0: 14000, 1: 10000, 2: 10000
        } else {
            wheel_pid[0].set_goal(0);
            wheel_pid[1].set_goal(0);
            wheel_pid[2].set_goal(0);
        }
        ThisThread::sleep_for(10ms);
    }
}

int main()
{
    sw1.mode(PullUp);

    Thread pid_thread;
    pid_thread.start(pid_control);
    Thread c610_thread;
    c610_thread.start(c610_send);
    Thread button_thread;
    button_thread.start(button_read);

    while (1)
    {
        // if (sw1 == 0)
        // {
        //     DJI.set_power(1,-6000);
        //     DJI.set_power(2,10000);
        //     DJI.set_power(3,10000);
        // }
        // else
        // {
        //     DJI.set_power(1,0);
        //     DJI.set_power(2,0);
        //     DJI.set_power(3,0);
        // }
        // DJI.send_message();
        // ThisThread::sleep_for(30ms);
    }
}