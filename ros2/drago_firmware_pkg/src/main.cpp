#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <U8g2lib.h>

// Micro-ROS
#include <micro_ros_platformio.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <micro_ros_utilities/type_utilities.h>

// Custom bitmap graphics
#include "imagens.h"

#ifdef MICROROS_WIFI
#include <WiFi.h>
#include "wifi_config.h"
#endif

// ─────────────────────────────────────────────────────────────────────────────
// Macros & Constants
// ─────────────────────────────────────────────────────────────────────────────
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ return false; }}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

#define SERVO_FREQ   50 // Standard analog servo update frequency (50 Hz)
#define NUM_JOINTS   7  // 6 Arm joints (0..5) + 1 Gripper servo (6)
#define BUILTIN_LED_PIN 2

// ─────────────────────────────────────────────────────────────────────────────
// Joint Calibration & Kinematic Limits
// Units:
//   - Joints 0 to 5 (Arm): Radians
//   - Joint 6 (Gripper): Meters displacement (0.0 = closed, 0.009 = open)
// The calibrated pulse counts absorb all original offsets and inversions.
// ─────────────────────────────────────────────────────────────────────────────
struct JointCalib {
    const char *name;      // Joint name matching ROS 2 URDF / ros2_control
    float min_pos;         // Minimum limit (rad or m)
    float max_pos;         // Maximum limit (rad or m)
    int16_t pulse_at_min;  // PCA9685 pulse count at min_pos
    int16_t pulse_at_max;  // PCA9685 pulse count at max_pos
};

static const JointCalib JOINTS_CALIB[NUM_JOINTS] = {
    // Joint 0: Waist_joint [-1.5708, 1.5708] rad -> [126, 633]
    { "Waist_joint",       -1.5708f,  1.5708f, 126, 633 },

    // Joint 1: Shoulder_joint [-1.3100, 2.5000] rad -> Inverted [573, 66]
    { "Shoulder_joint",    -1.3100f,  2.5000f, 573,  66 },

    // Joint 2: Elbow_joint [-4.0000, 0.1500] rad -> [81, 588]
    { "Elbow_joint",       -4.0000f,  0.1500f,  81, 588 },

    // Joint 3: Wrist_1_joint [-1.5708, 1.5708] rad -> Inverted [598, 152]
    { "Wrist_1_joint",     -1.5708f,  1.5708f, 598, 152 },

    // Joint 4: Wrist_2_joint [-1.5708, 1.3963] rad -> Inverted [578, 71]
    { "Wrist_2_joint",     -1.5708f,  1.3963f, 578,  71 },

    // Joint 5: Effector_joint [-1.5708, 1.5708] rad -> [120, 544]
    { "Effector_joint",    -1.5708f,  1.5708f, 120, 544 },

    // Joint 6: Right_Claw_joint [0.0 m (closed), 0.009 m (open)] -> [501, 372]
    { "Right_Claw_joint",   0.0000f,  0.0090f, 501, 372 }
};

// Current joint command positions (0..5: rad, 6: m) - STANDBY POSITION on boot
float current_positions[NUM_JOINTS] = {-0.382f, -0.074f, 0.120f, 0.0f, 0.0f, 0.0f, 0.0f};

#ifdef MICROROS_WIFI
static char wifi_ssid[] = WIFI_SSID;
static char wifi_pass[] = WIFI_PASSWORD;
static IPAddress agent_ip(AGENT_IP_ADDR);
static bool wifi_was_connected = false;
static uint32_t rx_joint_state_count = 0;
static unsigned long last_rx_log_time = 0;
#endif

// ─────────────────────────────────────────────────────────────────────────────
// Hardware Peripherals
// ─────────────────────────────────────────────────────────────────────────────
Adafruit_PWMServoDriver Driver = Adafruit_PWMServoDriver();
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, /* reset=*/ U8X8_PIN_NONE);

// ─────────────────────────────────────────────────────────────────────────────
// Clean Linear Interpolation (Angle / Position to PWM Pulse)
// ─────────────────────────────────────────────────────────────────────────────
int16_t angleToPulse(float position, uint8_t joint) 
{
    if (joint >= NUM_JOINTS) return 0;

    const JointCalib &j = JOINTS_CALIB[joint];

    // Normalized progress (0.0 to 1.0), clamped safely between limits
    float t = (position - j.min_pos) / (j.max_pos - j.min_pos);
    t = constrain(t, 0.0f, 1.0f);

    // Continuous floating-point interpolation rounded to nearest PWM count
    return (int16_t)roundf(j.pulse_at_min + t * (j.pulse_at_max - j.pulse_at_min));
}

// ─────────────────────────────────────────────────────────────────────────────
// Micro-ROS Structures & Agent State
// ─────────────────────────────────────────────────────────────────────────────
enum AgentState {
    WAITING_AGENT,
    CONNECTED_AGENT,
    DISCONNECTED_AGENT
};

AgentState agentState = WAITING_AGENT;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_subscription_t subscriber;
sensor_msgs__msg__JointState joint_state_msg;
rclc_executor_t executor;

// ─────────────────────────────────────────────────────────────────────────────
// Dynamic Memory Pre-allocation for sensor_msgs/msg/JointState
// ─────────────────────────────────────────────────────────────────────────────
bool initJointStateMemory() 
{
    micro_ros_utilities_memory_conf_t conf = micro_ros_utilities_memory_conf_default;
    conf.max_string_capacity              = 32; // Longest joint name string
    conf.max_basic_type_sequence_capacity = 10; // Supports up to 10 joints

    return micro_ros_utilities_create_message_memory(
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        &joint_state_msg,
        conf
    );
}

// ─────────────────────────────────────────────────────────────────────────────
// Joint State Subscriber Callback
// ─────────────────────────────────────────────────────────────────────────────
void joint_state_callback(const void *msgin) 
{
    const sensor_msgs__msg__JointState *msg = (const sensor_msgs__msg__JointState *)msgin;
    if (!msg) return;

    // 1. Match by joint name (robust against any publisher joint re-ordering)
    for (size_t i = 0; i < msg->name.size; ++i) {
        if (i >= msg->position.size) break;

        const char *name = msg->name.data[i].data;
        double pos = msg->position.data[i];

        for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
            if (strcmp(name, JOINTS_CALIB[j].name) == 0) {
                current_positions[j] = (float)pos;
                break;
            }
        }
    }

    // 2. Fallback: anonymous sequential order if names are omitted
    if (msg->name.size == 0 && msg->position.size >= 6) {
        size_t count = (msg->position.size < NUM_JOINTS) ? msg->position.size : NUM_JOINTS;
        for (size_t j = 0; j < count; ++j) {
            current_positions[j] = (float)msg->position.data[j];
        }
    }

    // 3. Command the PWM driver immediately for all 7 channels
    for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
        Driver.setPWM(j, 0, angleToPulse(current_positions[j], j));
    }

#ifdef MICROROS_WIFI
    rx_joint_state_count++;
    unsigned long now_cb = millis();
    if (rx_joint_state_count <= 5 || (now_cb - last_rx_log_time >= 1000)) {
        last_rx_log_time = now_cb;
        Serial.printf(
            "[uROS] RX /joint_states #%lu: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.4f]\n",
            (unsigned long)rx_joint_state_count,
            current_positions[0], current_positions[1], current_positions[2],
            current_positions[3], current_positions[4], current_positions[5],
            current_positions[6]
        );
    }
#endif
}

// ─────────────────────────────────────────────────────────────────────────────
// Micro-ROS Entity Lifecycle
// ─────────────────────────────────────────────────────────────────────────────
bool createEntities() 
{
    allocator = rcl_get_default_allocator();

    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    RCCHECK(rclc_node_init_default(&node, "drago_firmware_node", "", &support));

    RCCHECK(rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
        "joint_states"
    ));

    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor,
        &subscriber,
        &joint_state_msg,
        &joint_state_callback,
        ON_NEW_DATA
    ));

    return true;
}

void destroyEntities() 
{
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    RCSOFTCHECK(rcl_subscription_fini(&subscriber, &node));
    RCSOFTCHECK(rclc_executor_fini(&executor));
    RCSOFTCHECK(rcl_node_fini(&node));
    RCSOFTCHECK(rclc_support_fini(&support));
}

// ─────────────────────────────────────────────────────────────────────────────
// OLED Display UI
// ─────────────────────────────────────────────────────────────────────────────
void drawJointAnglesWindow() 
{
    display.drawLine(50, 9, 50, 64);

    display.setFont(u8g2_font_04b_03_tr);
    display.setCursor(48, 8); display.print("0");
    display.setCursor(85, 8); display.print("MAX");
    display.setCursor(2, 8);  display.print("MIN");

    for (uint8_t i = 0; i < 6; i++) {
        // Compute normalized bar progress (0 to 100)
        float t = (current_positions[i] - JOINTS_CALIB[i].min_pos) / 
                  (JOINTS_CALIB[i].max_pos - JOINTS_CALIB[i].min_pos);
        int bar_width = (int)roundf(constrain(t, 0.0f, 1.0f) * 100.0f);

        display.drawFrame(1, 10 + i * 9, 100, 7);
        display.drawBox(1, 10 + i * 9, bar_width, 7);

        // Print joint angle in degrees
        display.setCursor(105, 16 + i * 9);
        display.print(current_positions[i] * (180.0f / PI), 1);
    }
}

void drawWaitingWindow() 
{
    display.setFont(u8g2_font_6x10_tr);
    display.drawStr(16, 25, "DRAGO ROBOT");
    display.setFont(u8g2_font_04b_03_tr);
#ifdef MICROROS_WIFI
    if (WiFi.status() != WL_CONNECTED) {
        display.drawStr(18, 40, "WAITING WIFI...");
    } else {
        display.drawStr(12, 38, "WAITING UDP AGENT...");
        display.setCursor(18, 48);
        display.print(WiFi.localIP());
    }
#else
    display.drawStr(12, 45, "WAITING MICRO-ROS AGENT...");
#endif
    
    // Animated progress indicator
    int dot_count = (millis() / 300) % 4;
    for (int i = 0; i < dot_count; i++) {
        display.drawDisc(55 + i * 8, 57, 2);
    }
}

void updateDisplay() 
{
    display.clearBuffer();
    if (agentState == CONNECTED_AGENT) {
        drawJointAnglesWindow();
    } else {
        drawWaitingWindow();
    }
    display.sendBuffer();
}

// ─────────────────────────────────────────────────────────────────────────────
// Setup
// ─────────────────────────────────────────────────────────────────────────────
void setup() 
{
    // Built-in LED: blinking while waiting for the micro-ROS agent,
    // steady on once connected.
    pinMode(BUILTIN_LED_PIN, OUTPUT);
    digitalWrite(BUILTIN_LED_PIN, LOW);

#ifdef MICROROS_WIFI
    // Diagnostic Serial output at 115200 baud (micro-ROS uses Wi-Fi UDPv4)
    Serial.begin(115200);
    delay(200);
    Serial.println();
    Serial.println("[BOOT] DRAGO ESP32 firmware (micro-ROS Wi-Fi UDPv4)");
    Serial.printf("[WIFI] Connecting to SSID '%s' (target agent %s:%u)...\n",
                  wifi_ssid, agent_ip.toString().c_str(), (unsigned)AGENT_PORT);
    Serial.flush();

    // Bring up Wi-Fi BEFORE OLED/PCA9685 inrush and at reduced CPU clock + TX power
    // to minimize 5V/3.3V peak current draw during ESP32 RF PHY calibration.
    setCpuFrequencyMhz(80);
    Serial.println("[WIFI] Step 1: WiFi.mode(WIFI_STA) @ 80 MHz");
    Serial.flush();
    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.setSleep(false);

    Serial.println("[WIFI] Step 2: set_microros_wifi_transports()");
    Serial.flush();
    set_microros_wifi_transports(wifi_ssid, wifi_pass, agent_ip, AGENT_PORT);

    // Re-assert low-brownout TX power and no-sleep after WiFi.begin()
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    WiFi.setSleep(false);
    setCpuFrequencyMhz(240);
    wifi_was_connected = (WiFi.status() == WL_CONNECTED);

    Serial.printf("[WIFI] Connected! IP=%s GW=%s RSSI=%d dBm\n",
                  WiFi.localIP().toString().c_str(),
                  WiFi.gatewayIP().toString().c_str(),
                  WiFi.RSSI());
    Serial.printf("[uROS] UDPv4 transport ready -> agent %s:%u\n",
                  agent_ip.toString().c_str(), (unsigned)AGENT_PORT);
#else
    // Micro-ROS Serial Transport at 921600 baud
    Serial.begin(921600);
    set_microros_serial_transports(Serial);
#endif

    // I2C Peripherals: PCA9685 Driver & OLED Display
    Wire.begin();
    Driver.begin();
    Driver.setPWMFreq(SERVO_FREQ);

    display.begin();
    display.setI2CAddress(0x3C * 2);

    // Initial Splash Screen
    display.clearBuffer();
    display.drawXBMP(0, 0, 112, 64, epd_bitmap_drago);
    display.setFont(u8g2_font_04b_03_tr);
    display.drawStr(50, 80, "...DRAGO!");
    display.sendBuffer();

    // Allocate dynamic memory for sensor_msgs/msg/JointState
    initJointStateMemory();

    // Move servos to initial STANDBY positions
    for (uint8_t j = 0; j < NUM_JOINTS; ++j) {
        Driver.setPWM(j, 0, angleToPulse(current_positions[j], j));
    }
}

// ─────────────────────────────────────────────────────────────────────────────
// Loop
// ─────────────────────────────────────────────────────────────────────────────
void loop() 
{
    static unsigned long last_ping_time = 0;
    static unsigned long last_display_time = 0;
#ifdef MICROROS_WIFI
    static unsigned long last_wifi_retry_time = 0;
    static unsigned long last_wait_log_time = 0;
#endif
    unsigned long now = millis();

    // Indicate micro-ROS connection status without blocking the control loop.
    if (agentState == CONNECTED_AGENT) {
        // Acende o LED built-in quando conectado ao agente micro-ROS
        digitalWrite(BUILTIN_LED_PIN, HIGH);
    } else if (agentState == WAITING_AGENT) {
        // Pisca o LED built-in enquanto aguarda o agente micro-ROS
        digitalWrite(BUILTIN_LED_PIN, (now / 250) % 2 ? HIGH : LOW);
    } else {
        digitalWrite(BUILTIN_LED_PIN, LOW);
    }

    // 1. Refresh OLED display at ~15 Hz (non-blocking)
    if (now - last_display_time >= 66) {
        last_display_time = now;
        updateDisplay();
    }

#ifdef MICROROS_WIFI
    // Monitor Wi-Fi link and reconnect cleanly if dropped
    if (WiFi.status() != WL_CONNECTED) {
        if (wifi_was_connected) {
            wifi_was_connected = false;
            Serial.println("[WIFI] Connection lost!");
            if (agentState == CONNECTED_AGENT) {
                agentState = DISCONNECTED_AGENT;
            }
        }
        if (now - last_wifi_retry_time >= 5000) {
            last_wifi_retry_time = now;
            Serial.printf("[WIFI] Reconnecting to '%s'...\n", wifi_ssid);
            WiFi.disconnect(false);
            WiFi.begin(wifi_ssid, wifi_pass);
        }
    } else if (!wifi_was_connected) {
        wifi_was_connected = true;
        WiFi.setSleep(false);
        Serial.printf("[WIFI] Reconnected! IP=%s RSSI=%d dBm\n",
                      WiFi.localIP().toString().c_str(), WiFi.RSSI());
    }
#endif

    // 2. Micro-ROS Agent State Machine
    switch (agentState) {
        case WAITING_AGENT:
#ifdef MICROROS_WIFI
            if (WiFi.status() != WL_CONNECTED) {
                break;
            }
#endif
            // Check for ROS 2 agent presence every 500 ms
            if (now - last_ping_time >= 500) {
                last_ping_time = now;
#ifdef MICROROS_WIFI
                if (now - last_wait_log_time >= 2000) {
                    last_wait_log_time = now;
                    Serial.printf("[uROS] Waiting for agent %s:%u (WiFi IP=%s RSSI=%d dBm)...\n",
                                  agent_ip.toString().c_str(), (unsigned)AGENT_PORT,
                                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
                }
                if (RMW_RET_OK == rmw_uros_ping_agent(200, 1)) {
                    Serial.println("[uROS] Agent ping OK -> creating entities...");
                    if (createEntities()) {
                        agentState = CONNECTED_AGENT;
                        Serial.printf("[uROS] Connected to agent! Subscribed to /joint_states (rx=%lu)\n",
                                      (unsigned long)rx_joint_state_count);
                    } else {
                        Serial.println("[uROS] createEntities() failed, cleaning up...");
                        destroyEntities();
                    }
                }
#else
                if (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) {
                    if (createEntities()) {
                        agentState = CONNECTED_AGENT;
                    } else {
                        destroyEntities();
                    }
                }
#endif
            }
            break;

        case CONNECTED_AGENT:
            // Spin executor to process incoming JointState messages
            RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

            // Monitor agent connection health
#ifdef MICROROS_WIFI
            if (now - last_ping_time >= 1000) {
                last_ping_time = now;
                if (RMW_RET_OK != rmw_uros_ping_agent(200, 3)) {
                    Serial.println("[uROS] Agent ping timeout -> disconnecting");
                    agentState = DISCONNECTED_AGENT;
                }
            }
#else
            if (now - last_ping_time >= 500) {
                last_ping_time = now;
                if (RMW_RET_OK != rmw_uros_ping_agent(100, 1)) {
                    agentState = DISCONNECTED_AGENT;
                }
            }
#endif
            break;

        case DISCONNECTED_AGENT:
#ifdef MICROROS_WIFI
            Serial.println("[uROS] Disconnected -> destroying entities and returning to WAITING_AGENT");
#endif
            destroyEntities();
            agentState = WAITING_AGENT;
            break;
    }
}
