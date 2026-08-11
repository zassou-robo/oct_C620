#include <mbed.h>
#include <array>
// #include "pid/pid.hpp"
// #include "dji/robomas.hpp"
// #include "can/can_mbed.hpp"
#include "C620.hpp"
#include "PID_new.hpp"

// using namespace omuraisu;
    constexpr int NUM_MOTORS = 8;
    // void Roller_Callback(const CANMessage msg, int16_t* enc_rpm, int16_t* enc_raw_pre);

    // can::MbedCanBus bus(PA_11, PA_12, 1e6);
    // BufferedSerial serial(USBTX,USBRX,115200);
    // dji::Robomas c620(bus);
    dji::C620 c620(PA_11,PA_12);
    CAN can1(PB_12,PB_13,(int)1e6);
    int output_power_two = -8000;
    int output_power_one = -3000;
    constexpr int roller_up = 6500;//ここだよ
    constexpr int roller_dw = 12000;
    constexpr int roller_pw = 3000;
    // bool pushed = false;

    BufferedSerial serial(USBTX, USBRX, 115200); //シリアル初期化
    DigitalIn button(BUTTON1,PullUp);
    DigitalIn to_dw(D7,PullUp);
    DigitalIn limit1(A1,PullUp);//上端
    DigitalIn limit2(D8,PullUp);//下端
    DigitalIn to_up(D6,PullUp);
    DigitalIn center_dw(A3,PullUp);
    int16_t rpm[NUM_MOTORS] = {0};
    int16_t dc_out[4] = {0};
    int16_t dc_out2[4] = {0};
    uint8_t encorder_value[8] = {0};
    int16_t show_value[4] = {0};
    // CANMessage read_msg;
    int16_t pre_value[4] = {0};
    int16_t diff_value[4] = {0};

    int rpm_goal[NUM_MOTORS] = {0};

    // 収束を速め、定常誤差を減らすために Kp と Ki を上げ、積分上限を広げる
    PidGain gain = {1.0f, 0.25f, 0.15f};
    std::array<Pid, NUM_MOTORS> pids = {{
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000}),
        Pid({gain, -16000, 16000, 5000})
    }};
    int16_t pwm[4] = {0};
int main(){

int i = 0;
    while(1)
    {
        // printf("%d\n",button);
        auto time = HighResClock::now();
        // auto time2 = HighResClock::now();
        static auto pre = time;
        // static auto pre2 = time2;
        c620.read_data();

        // static bool pre_center = 0;
        // if(pre_center && center_dw == 0){
        //     pushed = true;
        // }
        // pre_center = center_dw;
        // printf("%d\n",pushed);
        if (button == 0)
        {
            // for (int i = 0; i < NUM_MOTORS; i++)
            // {
                // const int motor_id = i + 1;
                // rpm_goal[i] = (motor_id % 2 == 1) ? output_power_one : output_power_two;
                rpm_goal[4] = output_power_one;
                rpm_goal[5] = output_power_two;
                rpm_goal[0] = roller_pw;
                rpm_goal[1] = -roller_pw;
                // if(i % 2 == 0){
                //     dc_out[i / 2] = 7000;
                //     dc_out2[i / 2] = 7000;
                // }
                dc_out2[0] = -roller_up;
                // dc_out[0] = roller_pw;
                // dc_out[1] = -roller_pw;
            // }
            if(limit1 == 0){
                dc_out2[0] += roller_up;
            }
        }else if(to_dw == 0){
            dc_out2[0] = roller_dw;

            if(limit2 == 0){
                dc_out2[0] -= roller_dw;
            }
        }else if(to_up == 0){
            dc_out2[0] = -roller_up;
            if(limit1 == 0){
                dc_out2[0] += roller_up;
            }
        }
        else
        {
            for(int i = 0; i < NUM_MOTORS; i++)
            {
                rpm_goal[i] = 0;
                if(i % 2 == 0){
                    dc_out[i / 2] = 0;
                    dc_out2[i / 2] = 0;
                }
            }
            // pwm[0] = 0;
            // pwm[1] = 0;
            // rpm_goal[0] = 0;
        }
        // if(can1.read(read_msg) && read_msg.id == 10){
        //     for(int i = 0;i < 4;i++){
        //         encorder_value[2 * i] = read_msg.data[2 * i];
        //         encorder_value[2 * i + 1] = read_msg.data[2 * i + 1];
        //         show_value[i] = encorder_value[2*i] << 8|encorder_value[2*i+1];
        //     }
        // }
        for(int i = 0; i < NUM_MOTORS; i++)
        {
            rpm[i] = c620.get_rpm(i + 1);
        }
        if (time - pre > 10ms)
        {
            // Roller_Callback(read_msg, enc_rpm, enc_raw_pre);
            for(int i = 0; i < 2; i++)
            {
                c620.set_output(static_cast<int16_t>(pids[i].calc(rpm_goal[i], rpm[i], 0.01)), i + 1);
            }
            // printf("rpm_goal%d\n",static_cast<int16_t>(pids[4].calc(rpm_goal[4], rpm[4], 0.01)));
            // c620.set_output(static_cast<int16_t>(pids[4].calc(rpm_goal[4], rpm[4], 0.01)), 5);
            // c620.set_output(static_cast<int16_t>(pids[5].calc(rpm_goal[5], rpm[5], 0.01)), 6);
            printf("actual:%d\n,",rpm[0]);
            // CANMessage msg(2,(const uint8_t*)dc_out,8);
            CANMessage msg2(4,(const uint8_t*)dc_out2,8);
            can1.write(msg2);
            // can1.write(msg);
            c620.write();
            pre = time;
        }
    }
}

// void Roller_Callback(const CANMessage msg, int16_t* enc_rpm, int16_t* enc_raw_pre)
// {
//   for (int i = 0; i < 2; ++i) {
//     int16_t enc_raw = (int16_t)((msg.data[i * 2] << 8) | msg.data[i * 2 + 1]);
//     int16_t delta = enc_raw - enc_raw_pre[i];
//     if (delta > 32767) {
//       delta -= 65536; // オーバーフロー補正
//     } else if (delta < -32768) {
//       delta += 65536; // アンダーフロー補正
//     }
//     enc_rpm[i] += delta; // エンコーダの回転数を計算
//     enc_raw_pre[i] = enc_raw; // 前回の値を更新
//   }
// }