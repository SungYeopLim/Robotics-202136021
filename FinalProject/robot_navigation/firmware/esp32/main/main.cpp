#include <cmath>
#include <cstdint>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/ledc.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <nav_msgs/msg/odometry.h>

#include <rmw_microros/rmw_microros.h>


namespace
{

// =====================================================================
// GPIO (수업가이드 G. PCB-ESP32 GPIO 구성)
// =====================================================================

// Motor
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

// Encoder (좌우 뒷바퀴 2개만 사용)
#define RR_ENC_A 33
#define RR_ENC_B 32
#define RL_ENC_A 18
#define RL_ENC_B 13

// LiDAR
#define LIDAR_RX 16


constexpr char TAG[] = "robot_mcu";
constexpr size_t ROS_DOMAIN_ID = 11;


// =====================================================================
// 로봇 치수 (수업가이드 H. PCB 로봇 Dimensions)
// =====================================================================

constexpr float WHEEL_RADIUS = 0.0325f;      // R = 3.25 cm
constexpr float WHEEL_SEPARATION = 0.145f;   // L = 14.5 cm (좌우 바퀴 사이 거리)

// Encoder 1회전당 pulse 수, 4x Quadrature Decoding
constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;

// count 1개당 바퀴가 굴러간 거리 (m) = 바퀴 둘레 / 1회전 count
constexpr float METER_PER_COUNT = 2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS / COUNT_PER_REV;

// 로봇이 앞으로 갈 때 count가 늘어나도록 맞추는 부호 (강의실에서 확인)
constexpr int LEFT_ENCODER_SIGN = 1;
constexpr int RIGHT_ENCODER_SIGN = -1;


// =====================================================================
// Task 주기와 우선순위
// =====================================================================

constexpr int ODOM_PERIOD_MS = 20;           // odom_task: 50 Hz로 위치 계산
constexpr int ODOM_PUBLISH_PERIOD_MS = 50;   // /odom publish: 20 Hz

constexpr UBaseType_t ODOM_TASK_PRIO = 6;    // 주기가 가장 중요하므로 가장 높게
constexpr UBaseType_t LIDAR_TASK_PRIO = 5;


// =====================================================================
// Motor 설정 (모터 Teleop 실습과 동일)
// =====================================================================

// teleop 실행 시 사용할 최대값과 맞춘다
constexpr float MAX_LINEAR = 0.30f;
constexpr float MAX_ANGULAR = 1.00f;

// PWM 0 ~ 255
constexpr int MOTOR_MAX_PWM = 180;

// 명령이 끊기면 자동 정지
constexpr int64_t CMD_TIMEOUT_US = 1000000;

constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 5000;

constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;


// =====================================================================
// LiDAR 설정 (LiDAR 확인 실습과 동일)
// =====================================================================

constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;

constexpr int SCAN_SIZE = 360;               // 1도 간격 360개


// =====================================================================
// ROS 객체
// =====================================================================

rcl_publisher_t scan_publisher;
rcl_publisher_t odom_publisher;
rcl_subscription_t cmd_vel_subscriber;

sensor_msgs__msg__LaserScan scan_message;
nav_msgs__msg__Odometry odom_message;
geometry_msgs__msg__Twist cmd_vel_message;

// scan_message.ranges가 가리킬 메모리
float scan_message_ranges[SCAN_SIZE];


// =====================================================================
// Task 사이에서 공유하는 데이터
// =====================================================================

// [ISR -> odom_task] encoder count
struct Encoder {
    int pin_a;
    int pin_b;
    volatile int32_t count;
    volatile uint8_t previous_state;
};

Encoder left_encoder = {RL_ENC_A, RL_ENC_B, 0, 0};
Encoder right_encoder = {RR_ENC_A, RR_ENC_B, 0, 0};

portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;


// [odom_task -> micro_ros_task] 계산된 위치와 속도
struct Odom {
    float x;
    float y;
    float theta;
    float linear;
    float angular;
};

Odom shared_odom = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

portMUX_TYPE odom_mux = portMUX_INITIALIZER_UNLOCKED;


// [lidar_task -> micro_ros_task] 한 바퀴 거리값 (m, ROS 각도 순서)
float shared_scan[SCAN_SIZE];
bool scan_ready = false;

portMUX_TYPE scan_mux = portMUX_INITIALIZER_UNLOCKED;


// [cmd_vel_callback -> micro_ros_task] 명령 timeout 확인용
int64_t last_cmd_time_us = 0;
bool command_active = false;


// lidar_task 내부에서만 쓰는 값
uint8_t packet[47];
uint16_t distances[SCAN_SIZE] = {0};
float previous_angle = -1.0f;


// 이전 A/B 상태와 현재 A/B 상태를 이용해 정방향이면 +1, 역방향이면 -1을 결정한다
const int8_t transition_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


#define RCCHECK(fn)                           \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        if (rc != RCL_RET_OK) {               \
            vTaskDelete(nullptr);             \
        }                                     \
    } while (0)


#define RCSOFTCHECK(fn)                       \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        (void)rc;                             \
    } while (0)


// =====================================================================
// Motor (모터 Teleop 실습 코드)
// =====================================================================

void set_pwm(ledc_channel_t channel, uint32_t duty) {
    if (duty > 255) {
        duty = 255;
    }

    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}


void set_motor(ledc_channel_t in1, ledc_channel_t in2, int speed) {
    set_pwm(in1, 0);
    set_pwm(in2, 0);

    if (speed > 0) {
        set_pwm(in1, static_cast<uint32_t>(speed));
    }
    else if (speed < 0) {
        set_pwm(in2, static_cast<uint32_t>(-speed));
    }
}


void drive(int left_speed, int right_speed) {
    set_motor(FL_IN1_CH, FL_IN2_CH, left_speed);
    set_motor(RL_IN1_CH, RL_IN2_CH, left_speed);
    set_motor(FR_IN1_CH, FR_IN2_CH, right_speed);
    set_motor(RR_IN1_CH, RR_IN2_CH, right_speed);
}


void stop_motors() {
    drive(0, 0);
}


void motor_init() {
    ledc_timer_config_t timer_config = {};

    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_config.freq_hz = MOTOR_PWM_FREQUENCY;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    struct MotorChannel {
        int gpio;
        ledc_channel_t channel;
    };

    const MotorChannel motor_channels[] = {
        {FR_IN1, FR_IN1_CH},
        {FR_IN2, FR_IN2_CH},
        {FL_IN1, FL_IN1_CH},
        {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH},
        {RR_IN2, RR_IN2_CH},
        {RL_IN1, RL_IN1_CH},
        {RL_IN2, RL_IN2_CH}
    };

    for (const auto &motor : motor_channels) {
        ledc_channel_config_t config = {};

        config.gpio_num = motor.gpio;
        config.speed_mode = MOTOR_LEDC_MODE;
        config.channel = motor.channel;
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = MOTOR_LEDC_TIMER;
        config.duty = 0;
        config.hpoint = 0;

        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }
}


float clamp_unit(float value) {
    if (value > 1.0f) {
        return 1.0f;
    }

    if (value < -1.0f) {
        return -1.0f;
    }

    return value;
}


/**
 * @brief /cmd_vel을 받아 좌우 모터 PWM으로 바꾼다. (micro_ros_task의 executor가 호출)
 */
void cmd_vel_callback(const void *msg_in) {
    if (msg_in == nullptr) {
        return;
    }

    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);

    float linear = clamp_unit(static_cast<float>(msg->linear.x) / MAX_LINEAR);
    float angular = clamp_unit(static_cast<float>(msg->angular.z) / MAX_ANGULAR);

    // differential drive
    float left = linear - angular;
    float right = linear + angular;
    float max_value = std::fmax(1.0f, std::fmax(std::fabs(left), std::fabs(right)));

    left /= max_value;
    right /= max_value;

    int left_pwm = static_cast<int>(left * MOTOR_MAX_PWM);
    int right_pwm = static_cast<int>(right * MOTOR_MAX_PWM);

    drive(left_pwm, right_pwm);

    last_cmd_time_us = esp_timer_get_time();
    command_active = std::fabs(linear) > 0.001f || std::fabs(angular) > 0.001f;
}


// =====================================================================
// Encoder (Encoder 확인 실습 코드를 바퀴 2개로 확장)
// =====================================================================

/**
 * @brief A/B상이 바뀔 때마다 실행되는 interrupt 함수.
 *
 * 왼쪽, 오른쪽 encoder가 같은 함수를 쓰고,
 * 어느 바퀴인지는 argument로 넘어온 Encoder 포인터로 구분한다.
 */
void IRAM_ATTR encoder_isr(void *argument)
{
    Encoder *encoder = static_cast<Encoder *>(argument);

    // A를 상위 bit, B를 하위 bit로 사용하여 현재 상태를 2bit 값으로 만든다
    uint8_t current_state =
        (gpio_get_level(static_cast<gpio_num_t>(encoder->pin_a)) << 1) |
        gpio_get_level(static_cast<gpio_num_t>(encoder->pin_b));

    // 이전 상태 2bit + 현재 상태 2bit를 합쳐 transition table index 생성
    uint8_t transition =
        static_cast<uint8_t>((encoder->previous_state << 2) | current_state);

    portENTER_CRITICAL_ISR(&encoder_mux);

    encoder->count += transition_table[transition];
    encoder->previous_state = current_state;

    portEXIT_CRITICAL_ISR(&encoder_mux);
}


void encoder_init()
{
    gpio_config_t config = {};

    config.pin_bit_mask =
        (1ULL << RL_ENC_A) | (1ULL << RL_ENC_B) |
        (1ULL << RR_ENC_A) | (1ULL << RR_ENC_B);

    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;

    // LOW -> HIGH, HIGH -> LOW 변화를 모두 감지
    config.intr_type = GPIO_INTR_ANYEDGE;

    ESP_ERROR_CHECK(gpio_config(&config));


    // 시작 시점의 A/B 상태 저장
    Encoder *encoders[] = {&left_encoder, &right_encoder};

    for (Encoder *encoder : encoders) {
        encoder->previous_state = static_cast<uint8_t>(
            (gpio_get_level(static_cast<gpio_num_t>(encoder->pin_a)) << 1) |
            gpio_get_level(static_cast<gpio_num_t>(encoder->pin_b)));
    }


    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    // A상, B상 변화 시 encoder_isr 실행. argument로 어느 바퀴인지 넘긴다
    for (Encoder *encoder : encoders) {
        ESP_ERROR_CHECK(
            gpio_isr_handler_add(
                static_cast<gpio_num_t>(encoder->pin_a), encoder_isr, encoder));

        ESP_ERROR_CHECK(
            gpio_isr_handler_add(
                static_cast<gpio_num_t>(encoder->pin_b), encoder_isr, encoder));
    }
}


// =====================================================================
// LiDAR (LiDAR 확인 실습 코드)
// =====================================================================

uint16_t read_uint16(uint8_t low, uint8_t high) {
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}


void lidar_uart_init() {
    uart_config_t config = {};

    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(
        uart_set_pin(
            LIDAR_UART,
            UART_PIN_NO_CHANGE,
            LIDAR_RX,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE));
}


bool read_exact(uint8_t *buffer, size_t length) {
    size_t received = 0;

    while (received < length) {
        int count = uart_read_bytes(
            LIDAR_UART,
            buffer + received,
            length - received,
            pdMS_TO_TICKS(20));

        if (count <= 0) {
            return false;
        }

        received += static_cast<size_t>(count);
    }

    return true;
}


bool read_lidar_packet() {
    uint8_t value;

    while (true) {
        int count = uart_read_bytes(LIDAR_UART, &value, 1, pdMS_TO_TICKS(20));

        if (count != 1) {
            return false;
        }

        // packet의 첫 byte는 항상 0x54
        if (value != 0x54) {
            continue;
        }

        uint8_t second;

        if (!read_exact(&second, 1)) {
            return false;
        }

        // 두 번째 byte는 0x2C
        if (second != 0x2C) {
            continue;
        }

        packet[0] = 0x54;
        packet[1] = 0x2C;

        return read_exact(&packet[2], 45);
    }
}


bool process_packet() {
    uint16_t start_raw = read_uint16(packet[4], packet[5]);
    uint16_t end_raw = read_uint16(packet[42], packet[43]);

    float start_angle = start_raw / 100.0f;
    float end_angle = end_raw / 100.0f;

    if (end_angle < start_angle) {
        end_angle += 360.0f;
    }

    float angle_step = (end_angle - start_angle) / 11.0f;

    bool scan_complete = false;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;

        uint16_t distance = read_uint16(packet[index], packet[index + 1]);

        float angle = start_angle + angle_step * i;

        if (angle >= 360.0f) {
            angle -= 360.0f;
        }

        // 360도에서 0도로 넘어오면 한 바퀴 완료
        if (previous_angle > 300.0f && angle < 60.0f) {
            scan_complete = true;
        }

        int degree = static_cast<int>(angle + 0.5f);

        if (degree >= 360) {
            degree = 0;
        }

        if (distance > 0) {
            distances[degree] = distance;
        }

        previous_angle = angle;
    }

    return scan_complete;
}


// =====================================================================
// Task 1. lidar_task: LiDAR UART를 계속 읽어 한 바퀴씩 거리값을 만든다
// =====================================================================

void lidar_task(void *argument) {
    (void)argument;

    while (true) {

        // UART에서 packet 하나를 기다린다 (최대 20ms씩 block -> 다른 Task 실행)
        if (!read_lidar_packet()) {
            continue;
        }

        if (!process_packet()) {
            continue;
        }

        // 한 바퀴 완료: LiDAR 각도를 ROS 각도로 바꿔 shared_scan에 저장
        // LiDAR는 뒤쪽이 0도이고 시계 방향(Front=180, Right=270, Left=90)이라
        // ROS 각도 i(앞쪽 0도, 반시계 방향)는 LiDAR 각도 (180 - i)에 해당한다
        portENTER_CRITICAL(&scan_mux);

        for (int i = 0; i < SCAN_SIZE; i++) {
            int lidar_degree = (540 - i) % 360;
            shared_scan[i] = distances[lidar_degree] / 1000.0f;   // mm -> m
        }

        scan_ready = true;

        portEXIT_CRITICAL(&scan_mux);

        // 다음 바퀴는 새로 측정한 값만 쓰도록 비운다 (0 = 측정 실패)
        for (int i = 0; i < SCAN_SIZE; i++) {
            distances[i] = 0;
        }
    }
}


// =====================================================================
// Task 2. odom_task: 20ms마다 encoder count로 로봇 위치(x, y, theta)를 계산한다
// =====================================================================

void odom_task(void *argument) {
    (void)argument;

    int32_t previous_left = 0;
    int32_t previous_right = 0;

    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;

    const float dt = ODOM_PERIOD_MS / 1000.0f;

    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {

        // 정확히 20ms 주기로 깨어난다
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(ODOM_PERIOD_MS));


        // ISR이 바꾸는 count를 안전하게 읽는다
        portENTER_CRITICAL(&encoder_mux);
        int32_t left_count = left_encoder.count;
        int32_t right_count = right_encoder.count;
        portEXIT_CRITICAL(&encoder_mux);


        // 20ms 동안 각 바퀴가 굴러간 거리 (m)
        float left_distance =
            LEFT_ENCODER_SIGN * (left_count - previous_left) * METER_PER_COUNT;
        float right_distance =
            RIGHT_ENCODER_SIGN * (right_count - previous_right) * METER_PER_COUNT;

        previous_left = left_count;
        previous_right = right_count;


        // 차동 구동: 로봇 이동 거리와 회전 각도
        float distance = (left_distance + right_distance) / 2.0f;
        float delta_theta = (right_distance - left_distance) / WHEEL_SEPARATION;


        // 이동하는 동안의 평균 방향(theta + delta_theta / 2)으로 위치 누적
        x += distance * std::cos(theta + delta_theta / 2.0f);
        y += distance * std::sin(theta + delta_theta / 2.0f);
        theta += delta_theta;

        // theta를 -pi ~ pi로 유지
        theta = std::atan2(std::sin(theta), std::cos(theta));


        // micro_ros_task가 읽을 수 있도록 저장
        portENTER_CRITICAL(&odom_mux);
        shared_odom.x = x;
        shared_odom.y = y;
        shared_odom.theta = theta;
        shared_odom.linear = distance / dt;
        shared_odom.angular = delta_theta / dt;
        portEXIT_CRITICAL(&odom_mux);
    }
}


// =====================================================================
// Task 3. micro_ros_task: ROS 통신 (/scan, /odom publish, /cmd_vel subscribe)
// =====================================================================

/**
 * @brief Agent(PC)와 맞춘 현재 시각을 stamp에 넣는다.
 *
 * ESP32 시계는 부팅 시점부터 세기 때문에 PC 시각과 다르다.
 * rmw_uros_sync_session()으로 PC 시각과 맞춘 뒤 그 시각을 써야
 * PC의 TF, SLAM, Nav2가 /scan과 /odom을 같은 시간축에서 사용할 수 있다.
 */
void set_stamp(builtin_interfaces__msg__Time *stamp) {
    int64_t now = rmw_uros_epoch_nanos();

    stamp->sec = static_cast<int32_t>(now / 1000000000);
    stamp->nanosec = static_cast<uint32_t>(now % 1000000000);
}


void set_string(rosidl_runtime_c__String *string, const char *text) {
    string->data = const_cast<char *>(text);
    string->size = strlen(text);
    string->capacity = string->size + 1;
}


void scan_message_init() {
    set_string(&scan_message.header.frame_id, "base_scan");

    scan_message.angle_min = 0.0f;
    scan_message.angle_increment = 2.0f * static_cast<float>(M_PI) / SCAN_SIZE;
    scan_message.angle_max = scan_message.angle_increment * (SCAN_SIZE - 1);
    scan_message.time_increment = 0.0f;
    scan_message.scan_time = 0.1f;
    scan_message.range_min = 0.02f;
    scan_message.range_max = 12.0f;

    scan_message.ranges.data = scan_message_ranges;
    scan_message.ranges.size = SCAN_SIZE;
    scan_message.ranges.capacity = SCAN_SIZE;

    scan_message.intensities.data = nullptr;
    scan_message.intensities.size = 0;
    scan_message.intensities.capacity = 0;
}


void odom_message_init() {
    set_string(&odom_message.header.frame_id, "odom");
    set_string(&odom_message.child_frame_id, "base_footprint");
}


void publish_scan() {
    // lidar_task가 쓰는 도중이 아닐 때 복사한다
    portENTER_CRITICAL(&scan_mux);
    bool ready = scan_ready;

    if (ready) {
        memcpy(scan_message_ranges, shared_scan, sizeof(shared_scan));
        scan_ready = false;
    }

    portEXIT_CRITICAL(&scan_mux);

    if (!ready) {
        return;
    }

    set_stamp(&scan_message.header.stamp);

    RCSOFTCHECK(rcl_publish(&scan_publisher, &scan_message, nullptr));
}


/**
 * @brief 50ms마다 odom_task가 계산한 위치와 속도를 /odom으로 publish한다.
 */
void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    (void)last_call_time;

    if (timer == nullptr) {
        return;
    }

    portENTER_CRITICAL(&odom_mux);
    Odom odom = shared_odom;
    portEXIT_CRITICAL(&odom_mux);

    set_stamp(&odom_message.header.stamp);

    odom_message.pose.pose.position.x = odom.x;
    odom_message.pose.pose.position.y = odom.y;

    // yaw(theta)만 있는 회전을 quaternion으로 변환
    odom_message.pose.pose.orientation.z = std::sin(odom.theta / 2.0f);
    odom_message.pose.pose.orientation.w = std::cos(odom.theta / 2.0f);

    odom_message.twist.twist.linear.x = odom.linear;
    odom_message.twist.twist.angular.z = odom.angular;

    RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_message, nullptr));
}


void micro_ros_task(void *argument) {
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();

    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));


#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);

    RCCHECK(
        rmw_uros_options_set_udp_address(
            CONFIG_MICRO_ROS_AGENT_IP,
            CONFIG_MICRO_ROS_AGENT_PORT,
            rmw_options));

#endif


    rclc_support_t support;

    RCCHECK(
        rclc_support_init_with_options(
            &support,
            0,
            nullptr,
            &init_options,
            &allocator));


    // Agent(PC) 시각과 ESP32 시각 맞추기 (최대 1초 대기)
    RCSOFTCHECK(rmw_uros_sync_session(1000));


    rcl_node_t node;

    RCCHECK(rclc_node_init_default(&node, "robot_mcu", "", &support));


    // LiDAR 한 바퀴 -> /scan
    RCCHECK(
        rclc_publisher_init_default(
            &scan_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
            "scan"));

    // Encoder로 계산한 위치 -> /odom
    RCCHECK(
        rclc_publisher_init_default(
            &odom_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
            "odom"));

    // Nav2 속도 명령 <- /cmd_vel
    RCCHECK(
        rclc_subscription_init_default(
            &cmd_vel_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "cmd_vel"));


    rcl_timer_t odom_timer;

    RCCHECK(
        rclc_timer_init_default(
            &odom_timer,
            &support,
            RCL_MS_TO_NS(ODOM_PUBLISH_PERIOD_MS),
            odom_timer_callback));


    // executor가 관리할 handle: subscription 1개 + timer 1개
    rclc_executor_t executor;

    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));

    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &cmd_vel_subscriber,
            &cmd_vel_message,
            cmd_vel_callback,
            ON_NEW_DATA));

    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));


    scan_message_init();
    odom_message_init();

    stop_motors();

    ESP_LOGI(TAG, "Robot MCU Initialized");
    ESP_LOGI(TAG, "Publishing: /scan, /odom");
    ESP_LOGI(TAG, "Subscribing: /cmd_vel");


    while (true) {

        // /cmd_vel 수신, /odom timer 처리
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

        // LiDAR 한 바퀴가 준비됐으면 /scan publish
        publish_scan();

        // 명령이 1초 이상 끊기면 정지
        if (command_active) {
            int64_t now = esp_timer_get_time();

            if (now - last_cmd_time_us > CMD_TIMEOUT_US) {
                stop_motors();
                command_active = false;

                ESP_LOGW(TAG, "cmd_vel timeout -> STOP");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

} // namespace


extern "C" void app_main(void)
{
    // 하드웨어 초기화
    motor_init();
    stop_motors();
    encoder_init();
    lidar_uart_init();

    // Wi-Fi 네트워크 인터페이스를 초기화하고 연결
    ESP_ERROR_CHECK(uros_network_interface_initialize());


    // Task 2. 위치 계산 (50 Hz, 가장 높은 우선순위)
    xTaskCreate(
        odom_task,
        "odom_task",
        4096,
        nullptr,
        ODOM_TASK_PRIO,
        nullptr);

    // Task 1. LiDAR 수신 (UART 대기 중에는 block)
    xTaskCreate(
        lidar_task,
        "lidar_task",
        4096,
        nullptr,
        LIDAR_TASK_PRIO,
        nullptr);

    // Task 3. micro-ROS 통신
    xTaskCreate(
        micro_ros_task,
        "micro_ros_task",
        CONFIG_MICRO_ROS_APP_STACK,
        nullptr,
        CONFIG_MICRO_ROS_APP_TASK_PRIO,
        nullptr);
}
