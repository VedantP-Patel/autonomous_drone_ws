/*
 * ESP32 micro-ROS Peripheral Coprocessor for autonomous_drone_ws
 * Hardware: ESP32 <-> Raspberry Pi 4B over USB/UART serial
 * Functions:
 *   - Subscribes to /mission_state (RGB/status LED + watchdog alert if RPi silent > 2.0s)
 *   - Subscribes to /esp32/payload_cmd (PWM servo angle 0..180 deg)
 *   - Publishes /esp32/heartbeat (std_msgs/Bool)
 * Note: Zero LiDAR / Zero rangefinder configuration.
 */
#include <micro_ros_arduino.h>
#include <ESP32Servo.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/string.h>

constexpr int LED_RED_PIN = 25;
constexpr int LED_GREEN_PIN = 26;
constexpr int LED_BLUE_PIN = 27;
constexpr int BUZZER_PIN = 14;
constexpr int SERVO_PIN = 13;
constexpr unsigned long WATCHDOG_TIMEOUT_MS = 2000;

Servo payload_servo;
rcl_subscription_t state_sub;
rcl_subscription_t payload_sub;
rcl_publisher_t hb_pub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

std_msgs__msg__String state_msg;
std_msgs__msg__Int32 payload_msg;
std_msgs__msg__Bool hb_msg;
char state_buf[64];
unsigned long last_rpi_msg_ms = 0;

void set_rgb(bool r, bool g, bool b) {
  digitalWrite(LED_RED_PIN, r ? HIGH : LOW);
  digitalWrite(LED_GREEN_PIN, g ? HIGH : LOW);
  digitalWrite(LED_BLUE_PIN, b ? HIGH : LOW);
}

void state_callback(const void * msgin) {
  const auto * msg = static_cast<const std_msgs__msg__String *>(msgin);
  last_rpi_msg_ms = millis();
  if (strstr(msg->data.data, "LAND") || strstr(msg->data.data, "FAILSAFE")) {
    set_rgb(true, false, false);  // Red
  } else if (strstr(msg->data.data, "AVOID") || strstr(msg->data.data, "RETURN_HOME")) {
    set_rgb(true, true, false);   // Yellow
  } else if (strstr(msg->data.data, "FLY") || strstr(msg->data.data, "HOVER")) {
    set_rgb(false, true, false);  // Green
  } else {
    set_rgb(false, false, true);  // Blue (TAKEOFF / IDLE)
  }
}

void payload_callback(const void * msgin) {
  const auto * msg = static_cast<const std_msgs__msg__Int32 *>(msgin);
  int angle = constrain(msg->data, 0, 180);
  payload_servo.write(angle);
}

void timer_callback(rcl_timer_t *, int64_t) {
  hb_msg.data = true;
  rcl_publish(&hb_pub, &hb_msg, NULL);
  const bool stale = (millis() - last_rpi_msg_ms) > WATCHDOG_TIMEOUT_MS;
  digitalWrite(BUZZER_PIN, stale ? HIGH : LOW);
}

void setup() {
  set_microros_transports();
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  payload_servo.attach(SERVO_PIN);
  payload_servo.write(0);
  set_rgb(false, false, true);

  state_msg.data.data = state_buf;
  state_msg.data.size = 0;
  state_msg.data.capacity = sizeof(state_buf);

  delay(1500);
  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_coprocessor", "", &support);

  rclc_subscription_init_default(
    &state_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/mission_state_str");
  rclc_subscription_init_default(
    &payload_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "/esp32/payload_cmd");
  rclc_publisher_init_default(
    &hb_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/esp32/heartbeat");
  rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(500), timer_callback);

  rclc_executor_init(&executor, &support.context, 3, &allocator);
  rclc_executor_add_subscription(&executor, &state_sub, &state_msg, &state_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &payload_sub, &payload_msg, &payload_callback, ON_NEW_DATA);
  rclc_executor_add_timer(&executor, &timer);
  last_rpi_msg_ms = millis();
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
}
