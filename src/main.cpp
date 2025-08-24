#include <mbed.h>
#include <array>
#include "PID_new.hpp"
#include "C620.hpp"

int main(){
    dji::C620 c620(PA_11, PA_12);
    int output_power = 6000;

    BufferedSerial serial(USBTX, USBRX, 115200); //シリアル初期化
    DigitalIn button(BUTTON1,PullUp);
    int16_t rpm = 0;
    int16_t rpm2 = 0;
    // int16_t rpm3 = 0;
    // int16_t rpm4 = 0;
    // int16_t rpm5 = 0;
    // int16_t rpm6 = 0;
    // int16_t rpm7 = 0;
    // int16_t rpm8 = 0;

    int16_t ampere = 0;
    int rpm_goal = 0;
    int rpm_goal2 = 0;
    // int rpm_goal3 = 0;
    // int rpm_goal4 = 0;
    // int rpm_goal5 = 0;
    // int rpm_goal6 = 0;
    // int rpm_goal7 = 0;
    // int rpm_goal8 = 0;
    PidGain gain = {1.0, 0.02, 0.0};
    Pid pid({gain, -10000, 10000});

    while(1)
    {
        auto time = HighResClock::now();
        static auto pre = time;

        if (button == 0)
        {
            rpm_goal = output_power;
            rpm_goal2 = -1 * output_power;
            // rpm_goal3 = output_power;
            // rpm_goal4 = -1 * output_power;
            // rpm_goal5 = output_power;
            // rpm_goal6 = -1 * output_power;
            // rpm_goal7 = output_power;
            // rpm_goal8 = -1 * output_power;
        }
        else
        {
            rpm_goal = 0;
            rpm_goal2 = 0;
            // rpm_goal3 = 0;
            // rpm_goal4 = 0;
            // rpm_goal5 = 0;
            // rpm_goal6 = 0;
            // rpm_goal7 = 0;
            // rpm_goal8 = 0;
        }
        c620.read_data();
        rpm = c620.get_rpm(1);
        rpm2 = c620.get_rpm(2);
        // rpm3 = c620.get_rpm(3);
        // rpm4 = c620.get_rpm(4);
        // rpm5 = c620.get_rpm(5);
        // rpm6 = c620.get_rpm(6);
        // rpm7 = c620.get_rpm(7);
        // rpm8 = c620.get_rpm(8);
        ampere = c620.get_ampere(1);
        
        if (time - pre > 10ms)
        {
            float rmp_to_rad = 2 * M_PI / 60;
            c620.set_output(pid.calc(rpm_goal, rpm, 0.01), 1);
            c620.set_output(pid.calc(rpm_goal2, rpm2, 0.01), 2);
            // c620.set_output(pid.calc(rpm_goal3, rpm3, 0.01), 3);
            // c620.set_output(pid.calc(rpm_goal4, rpm4, 0.01), 4);
            // c620.set_output(pid.calc(rpm_goal5, rpm5, 0.01), 5);
            // c620.set_output(pid.calc(rpm_goal6, rpm6, 0.01), 6);
            // c620.set_output(pid.calc(rpm_goal7, rpm7, 0.01), 7);
            // c620.set_output(pid.calc(rpm_goal8, rpm8, 0.01), 8);
            c620.write();
            printf("rpm: %d, ampere: %d, output: %d, dps: %f\n", rpm, ampere, c620.get_current(1), rpm * rmp_to_rad);
            pre = time;
        }
    }
}