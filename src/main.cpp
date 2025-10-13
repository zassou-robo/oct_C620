#include <mbed.h>
#include <array>
#include "PID_new.hpp"
#include "C620.hpp"

int main(){

    constexpr int NUM_MOTORS = 8;


    dji::C620 c620(PB_12, PB_13);
    int output_power = 8000;

    BufferedSerial serial(USBTX, USBRX, 115200); //シリアル初期化
    DigitalIn button(BUTTON1,PullUp);
    int16_t rpm[NUM_MOTORS] = {0};

    int16_t ampere = 0;
    int rpm_goal[NUM_MOTORS] = {0};

    PidGain gain = {1.0, 0.02, 0.0};
    Pid pid({gain, -10000, 10000});

    while(1)
    {
        auto time = HighResClock::now();
        static auto pre = time;

        if (button == 0)
        {
            for(int i = 0; i < NUM_MOTORS; i++)
            {
                rpm_goal[i] = output_power;
            }
        }
        else
        {
            for(int i = 0; i < NUM_MOTORS; i++)
            {
                rpm_goal[i] = 0;
            }
        }
        c620.read_data();
        for(int i = 0; i < NUM_MOTORS; i++)
        {
            rpm[i] = c620.get_rpm(i + 1);
        }
        ampere = c620.get_ampere(1);
        
        if (time - pre > 10ms)
        {
            float rmp_to_rad = 2 * M_PI / 60;
            for(int i = 0; i < NUM_MOTORS; i++)
            {
                c620.set_output(pid.calc(rpm_goal[i], rpm[i], 0.01), i + 1);
            printf("rpm: %d, ampere: %d, output: %d, dps: %f\n", rpm[i], ampere, c620.get_current(i + 1), rpm[i] * rmp_to_rad);
            }
            c620.write();
            pre = time;
        }
    }
}


//commit test 
//second commit test