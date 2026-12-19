#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <HardwareSerial.h>
#include <Preferences.h>
#include <math.h>
#include <freertos/semphr.h>

// ============================================================================
// --- تنظیمات شبکه ---
// ============================================================================
static const char* const WIFI_SSID = "ESP32_Smart_Drone";
static const char* const WIFI_PASS = "12345678";

static const IPAddress AP_IP(192, 168, 4, 1);
static const IPAddress GATEWAY(192, 168, 4, 1);
static const IPAddress SUBNET(255, 255, 255, 0);

WebServer server(80);
WiFiUDP udp_server;
Preferences prefs;

// ============================================================================
// --- پین‌بندی موتورها ---
// ============================================================================
static const uint8_t MOTOR_PIN_M0 = 26;
static const uint8_t MOTOR_PIN_M1 = 4;
static const uint8_t MOTOR_PIN_M2 = 17;
static const uint8_t MOTOR_PIN_M3 = 13;
static const uint8_t MOTOR_PINS[4] = {MOTOR_PIN_M0, MOTOR_PIN_M1, MOTOR_PIN_M2, MOTOR_PIN_M3};

static const uint32_t PWM_FREQUENCY = 25000;
static const uint8_t PWM_RESOLUTION = 8;

// ============================================================================
// --- MPU6050 و سنسورها ---
// ============================================================================
static const uint8_t MPU_I2C_ADDR = 0x68;
static int16_t raw_ax = 0, raw_ay = 0, raw_az = 0;
static int16_t raw_gx = 0, raw_gy = 0, raw_gz = 0;
static bool imu_ok = false;

static float gyro_bias_roll = 0.0f;
static float gyro_bias_pitch = 0.0f;
static float estimated_roll = 0.0f;
static float estimated_pitch = 0.0f;
static float roll_rate = 0.0f, pitch_rate = 0.0f;
static uint32_t last_loop_time = 0;

// ============================================================================
// --- دسته‌بندی وضعیت‌های پروازی (Flight States) ---
// ============================================================================
enum FlightState {
    STATE_HOVER = 0,
    STATE_PITCH_FORWARD,
    STATE_PITCH_BACKWARD,
    STATE_ROLL_LEFT,
    STATE_ROLL_RIGHT,
    STATE_THROTTLE_UP,
    STATE_THROTTLE_DOWN
};

struct PatternExperience {
    int flight_state;        // دسته‌بندی وضعیت پروازی شناسایی شده
    float state_features[5]; // Roll, Pitch, RollRate, PitchRate, Throttle
    float motor_action[4];   // M0, M1, M2, M3
};

#define PATTERN_BUFFER_SIZE 200
static PatternExperience pattern_buffer[PATTERN_BUFFER_SIZE];
static int pattern_count = 0;
static bool model_is_trained = false;
static bool new_data_acquired = false;

// ============================================================================
// --- کنترل‌ها ---
// ============================================================================
static volatile int manual_m0 = 0;
static volatile int manual_m1 = 0;
static volatile int manual_m2 = 0;
static volatile int manual_m3 = 0;

static volatile int joystick_throttle = 128; 
static volatile int joystick_pitch    = 128; 
static volatile int joystick_roll     = 128; 

static volatile bool is_armed = true;
static volatile bool is_auto_pilot_ai = false;
static volatile bool is_training_active = false;

// ============================================================================
// --- توابع تشخیص وضعیت پروازی با ژیروسکوپ ---
// ============================================================================
int classify_flight_state(float r_val, float p_val, float thr) {
    if (p_val > 4.0f)  return STATE_PITCH_FORWARD;
    if (p_val < -4.0f) return STATE_PITCH_BACKWARD;
    if (r_val > 4.0f)  return STATE_ROLL_RIGHT;
    if (r_val < -4.0f) return STATE_ROLL_LEFT;
    if (thr > 160)       return STATE_THROTTLE_UP;
    if (thr < 100 && thr > 30) return STATE_THROTTLE_DOWN;
    return STATE_HOVER;
}

// ============================================================================
// --- توابع حافظه فلش (مدیریت هر ۲ دقیقه یک‌بار و هنگام Disarm) ---
// ============================================================================
void save_patterns_to_flash() {
    prefs.begin("drone_ai", false);
    prefs.putInt("p_count", pattern_count);
    if (pattern_count > 0) {
        prefs.putBytes("patterns", pattern_buffer, pattern_count * sizeof(PatternExperience));
    }
    prefs.putBool("trained", model_is_trained);
    prefs.end();
    new_data_acquired = false;
}

void load_patterns_from_flash() {
    prefs.begin("drone_ai", true);
    if (prefs.isKey("p_count")) {
        pattern_count = prefs.getInt("p_count", 0);
        if (pattern_count > 0 && pattern_count <= PATTERN_BUFFER_SIZE) {
            prefs.getBytes("patterns", pattern_buffer, pattern_count * sizeof(PatternExperience));
        }
        model_is_trained = prefs.getBool("trained", false);
    } else {
        pattern_count = 0;
        model_is_trained = false;
    }
    prefs.end();
}

void record_pattern_data(float r_angle, float p_angle, float r_rate, float p_rate, float thr, int m0, int m1, int m2, int m3) {
    if (pattern_count >= PATTERN_BUFFER_SIZE) {
        for (int i = 0; i < PATTERN_BUFFER_SIZE - 1; i++) {
            pattern_buffer[i] = pattern_buffer[i + 1];
        }
        pattern_count = PATTERN_BUFFER_SIZE - 1;
    }

    int detected_state = classify_flight_state(r_angle, p_angle, thr);

    pattern_buffer[pattern_count].flight_state = detected_state;
    pattern_buffer[pattern_count].state_features[0] = r_angle / 30.0f;
    pattern_buffer[pattern_count].state_features[1] = p_angle / 30.0f;
    pattern_buffer[pattern_count].state_features[2] = r_rate / 250.0f;
    pattern_buffer[pattern_count].state_features[3] = p_rate / 250.0f;
    pattern_buffer[pattern_count].state_features[4] = thr / 255.0f;

    pattern_buffer[pattern_count].motor_action[0] = m0 / 255.0f;
    pattern_buffer[pattern_count].motor_action[1] = m1 / 255.0f;
    pattern_buffer[pattern_count].motor_action[2] = m2 / 255.0f;
    pattern_buffer[pattern_count].motor_action[3] = m3 / 255.0f;

    pattern_count++;
    new_data_acquired = true;
    if (pattern_count >= 30) {
        model_is_trained = true;
    }
}

// استنباط هوشمند بر اساس تطبیق وضعیت و فرامین اصلاح‌شده جوی‌استیک
void ai_inference(float cur_r, float cur_p, float joy_p, float joy_r, float cur_thr, int &m0, int &m1, int &m2, int &m3) {
    if (pattern_count == 0) {
        m0 = m1 = m2 = m3 = cur_thr;
        return;
    }

    float best_match_score = 99999.0f;
    int best_idx = 0;

    // اعمال اصلاح مقیاس جوی‌استیک به زاویه (نکته اصلاحی مهندسی)
    float target_roll_scale  = (joy_r - 128) * 0.1f;
    float target_pitch_scale = (joy_p - 128) * 0.1f;
    int target_state = classify_flight_state(target_roll_scale, target_pitch_scale, cur_thr);

    for (int i = 0; i < pattern_count; i++) {
        float state_penalty = (pattern_buffer[i].flight_state == target_state) ? 0.0f : 5.0f;
        float dr = pattern_buffer[i].state_features[0] - (cur_r / 30.0f);
        float dp = pattern_buffer[i].state_features[1] - (cur_p / 30.0f);
        float dt = pattern_buffer[i].state_features[4] - (cur_thr / 255.0f);
        
        float score = (dr * dr) + (dp * dp) + (dt * dt) + state_penalty;
        if (score < best_match_score) {
            best_match_score = score;
            best_idx = i;
        }
    }

    m0 = (int)(pattern_buffer[best_idx].motor_action[0] * 255.0f);
    m1 = (int)(pattern_buffer[best_idx].motor_action[1] * 255.0f);
    m2 = (int)(pattern_buffer[best_idx].motor_action[2] * 255.0f);
    m3 = (int)(pattern_buffer[best_idx].motor_action[3] * 255.0f);
}

// ============================================================================
// --- صفحه وب ---
// ============================================================================
const char WEB_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="fa" dir="rtl">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>ESP32 Adaptive Pattern AI</title>
    <style>
        body { font-family: Tahoma, sans-serif; background: #121212; color: #e0e0e0; text-align: center; margin: 0; padding: 10px; }
        h2 { color: #00e676; margin-bottom: 5px; }
        .container { display: flex; flex-wrap: wrap; justify-content: center; gap: 15px; }
        .panel { background: #1e1e1e; padding: 12px; border-radius: 8px; border: 1px solid #333; width: 330px; text-align: right; }
        .slider-group { margin: 8px 0; font-size: 12px; }
        input[type=range] { width: 100%; }
        button { background: #ff5252; color: white; border: none; padding: 8px 15px; font-size: 13px; font-weight: bold; border-radius: 5px; cursor: pointer; width: 100%; margin-top: 5px; }
        button.arm { background: #00e676; color: #121212; }
        button.ai { background: #29b6f6; color: #121212; }
        button.train { background: #ff9800; color: #121212; }
        button.train.active { background: #4caf50; color: white; }
        button.clear { background: #e91e63; color: white; margin-top: 8px; }
        button:disabled { background: #555 !important; cursor: not-allowed; color: #888; }
        .section-title { color: #ffeb3b; font-size: 13px; margin-top: 10px; border-bottom: 1px solid #444; padding-bottom: 3px; }
    </style>
</head>
<body>
    <h2>کنترل هوشمند تطبیقی (Pattern AI)</h2>
    <div class="container">
        <div class="panel">
            <h3>وضعیت حافظه و آموزش</h3>
            <p id="arm-status" style="color: #00e676;">موتورها: آرم ✅</p>
            <button id="arm_btn" class="arm" onclick="toggleArm()">غیرفعال‌سازی (Disarm)</button>
            <button id="train_btn" class="train" onclick="toggleTraining()">شروع ضبط آموزش (Record OFF)</button>
            <button id="ai_btn" class="ai" onclick="toggleAI()" disabled>حالت پرواز خودکار (AI OFF)</button>
            <p id="buffer-status" style="font-size: 12px; color: #ffeb3b; margin-top: 10px;">الگوهای یادگرفته شده: 0</p>
            <button class="clear" onclick="clearModel()">پاک کردن حافظه (Reset AI)</button>
        </div>

        <div class="panel">
            <h3>پنل کنترل</h3>
            <div id="manual-panel">
                <div class="section-title">حالت دستی: تنظیم مستقل موتورها</div>
                <div class="slider-group"><label>موتور M0: <span id="m0_v">0</span></label><input type="range" id="m0_s" min="0" max="255" value="0" oninput="updateManual()"></div>
                <div class="slider-group"><label>موتور M1: <span id="m1_v">0</span></label><input type="range" id="m1_s" min="0" max="255" value="0" oninput="updateManual()"></div>
                <div class="slider-group"><label>موتور M2: <span id="m2_v">0</span></label><input type="range" id="m2_s" min="0" max="255" value="0" oninput="updateManual()"></div>
                <div class="slider-group"><label>موتور M3: <span id="m3_v">0</span></label><input type="range" id="m3_s" min="0" max="255" value="0" oninput="updateManual()"></div>
            </div>

            <div id="ai-panel" style="display:none;">
                <div class="section-title">حالت پرواز AI: جوی‌استیک‌ها</div>
                <div class="slider-group"><label>گاز / ارتفاع: <span id="jst_v">128</span></label><input type="range" id="jst_s" min="0" max="255" value="128" oninput="updateJoystick()"></div>
                <div class="slider-group"><label>پیچ (جلو/عقب): <span id="jsp_v">128</span></label><input type="range" id="jsp_s" min="0" max="255" value="128" oninput="updateJoystick()"></div>
                <div class="slider-group"><label>رول (چپ/راست): <span id="jsr_v">128</span></label><input type="range" id="jsr_s" min="0" max="255" value="128" oninput="updateJoystick()"></div>
            </div>
            <button onclick="emergencyStop()" style="margin-top: 15px;">توقف اضطراری</button>
        </div>
    </div>

    <script>
        function toggleArm() {
            fetch('/arm').then(res => res.text()).then(val => {
                let btn = document.getElementById('arm_btn');
                if(val.includes("ARMED")) { btn.style.background = "#ff5252"; btn.innerText = "Disarm"; }
                else { btn.style.background = "#00e676"; btn.innerText = "Arm"; }
            });
        }
        function toggleTraining() {
            fetch('/toggle_train').then(res => res.text()).then(val => {
                let btn = document.getElementById('train_btn');
                if(val.includes("ACTIVE")) {
                    btn.classList.add('active');
                    btn.innerText = "توقف ضبط آموزش (Record ON)";
                } else {
                    btn.classList.remove('active');
                    btn.innerText = "شروع ضبط آموزش (Record OFF)";
                }
            });
        }
        function toggleAI() {
            fetch('/toggle_ai').then(res => res.text()).then(val => {
                let btn = document.getElementById('ai_btn');
                let man = document.getElementById('manual-panel');
                let ai = document.getElementById('ai-panel');
                if(val.includes("AUTO")) {
                    btn.style.background = "#ab47bc"; btn.innerText = "حالت پرواز خودکار (AI ON)";
                    man.style.display = "none"; ai.style.display = "block";
                } else {
                    btn.style.background = "#29b6f6"; btn.innerText = "حالت پرواز خودکار (AI OFF)";
                    man.style.display = "block"; ai.style.display = "none";
                }
            });
        }
        function updateManual() {
            let m0 = document.getElementById('m0_s').value, m1 = document.getElementById('m1_s').value;
            let m2 = document.getElementById('m2_s').value, m3 = document.getElementById('m3_s').value;
            document.getElementById('m0_v').innerText = m0; document.getElementById('m1_v').innerText = m1;
            document.getElementById('m2_v').innerText = m2; document.getElementById('m3_v').innerText = m3;
            fetch(`/set_manual?m0=${m0}&m1=${m1}&m2=${m2}&m3=${m3}`);
        }
        function updateJoystick() {
            let t = document.getElementById('jst_s').value, p = document.getElementById('jsp_s').value, r = document.getElementById('jsr_s').value;
            document.getElementById('jst_v').innerText = t; document.getElementById('jsp_v').innerText = p; document.getElementById('jsr_v').innerText = r;
            fetch(`/joystick?t=${t}&p=${p}&r=${r}`);
        }
        function emergencyStop() { fetch('/emergency_stop'); }
        function clearModel() { if(confirm("حافظه پاک شود؟")) fetch('/clear').then(()=>location.reload()); }

        setInterval(() => {
            fetch('/status').then(res => res.json()).then(data => {
                document.getElementById('buffer-status').innerText = `الگوهای یادگرفته شده: ${data.cnt}`;
                let btn = document.getElementById('ai_btn');
                if (data.trained) btn.removeAttribute('disabled');
            });
        }, 1000);
    </script>
</body>
</html>
)rawliteral";

// ============================================================================
// --- هندلرهای وب‌سرور ---
// ============================================================================
void handleRoot() { server.send_P(200, "text/html", WEB_PAGE); }
void handleArm() { 
    is_armed = !is_armed; 
    if (!is_armed && new_data_acquired) {
        save_patterns_to_flash();
    }
    server.send(200, "text/plain", is_armed ? "ARMED" : "DISARMED"); 
}
void handleToggleTraining() {
    is_training_active = !is_training_active;
    server.send(200, "text/plain", is_training_active ? "ACTIVE" : "INACTIVE");
}
void handleToggleAI() {
    if (model_is_trained) {
        is_auto_pilot_ai = !is_auto_pilot_ai;
        server.send(200, "text/plain", is_auto_pilot_ai ? "AUTO" : "MANUAL");
    } else {
        server.send(200, "text/plain", "LOCKED");
    }
}
void handleSetManual() {
    if (!is_auto_pilot_ai) {
        if (server.hasArg("m0")) manual_m0 = server.arg("m0").toInt();
        if (server.hasArg("m1")) manual_m1 = server.arg("m1").toInt();
        if (server.hasArg("m2")) manual_m2 = server.arg("m2").toInt();
        if (server.hasArg("m3")) manual_m3 = server.arg("m3").toInt();
    }
    server.send(200, "text/plain", "OK");
}
void handleJoystick() {
    if (server.hasArg("t")) joystick_throttle = server.arg("t").toInt();
    if (server.hasArg("p")) joystick_pitch    = server.arg("p").toInt();
    if (server.hasArg("r")) joystick_roll     = server.arg("r").toInt();
    server.send(200, "text/plain", "OK");
}
void handleStatus() {
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"cnt\":%d,\"trained\":%d}", pattern_count, model_is_trained ? 1 : 0);
    server.send(200, "application/json", buf);
}
void handleEmergencyStop() {
    manual_m0 = manual_m1 = manual_m2 = manual_m3 = 0;
    joystick_throttle = 128; joystick_pitch = 128; joystick_roll = 128;
    is_armed = false;
    is_training_active = false;
    if (new_data_acquired) save_patterns_to_flash();
    server.send(200, "text/plain", "STOP");
}
void handleClear() {
    prefs.begin("drone_ai", false);
    prefs.clear();
    prefs.end();
    pattern_count = 0;
    model_is_trained = false;
    is_auto_pilot_ai = false;
    is_training_active = false;
    server.send(200, "text/plain", "CLEARED");
}

// ============================================================================
// --- راه‌اندازی سخت‌افزار ---
// ============================================================================
bool initialize_hardware() {
    Wire.begin(21, 22);
    Wire.setClock(400000);
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(0x6B); Wire.write(0x00);
    if (Wire.endTransmission(true) != 0) return false;

    for (uint8_t i = 0; i < 4; i++) {
        if (!ledcAttach(MOTOR_PINS[i], PWM_FREQUENCY, PWM_RESOLUTION)) return false;
        ledcWrite(MOTOR_PINS[i], 0);
    }
    return true;
}

void calibrate_gyro() {
    float sum_gx = 0, sum_gy = 0;
    int samples = 300;
    for (int i = 0; i < samples; i++) {
        Wire.beginTransmission(MPU_I2C_ADDR);
        Wire.write(0x43);
        Wire.endTransmission(false);
        Wire.requestFrom((uint8_t)MPU_I2C_ADDR, (size_t)6, (bool)true);
        if (Wire.available() >= 6) {
            sum_gx += (int16_t)((Wire.read() << 8) | Wire.read());
            sum_gy += (int16_t)((Wire.read() << 8) | Wire.read());
        }
        delay(3);
    }
    gyro_bias_roll = (sum_gx / samples) / 131.0f;
    gyro_bias_pitch = (sum_gy / samples) / 131.0f;
}

void setup() {
    Serial.begin(115200);
    delay(500);

    load_patterns_from_flash();
    if (!initialize_hardware()) Serial.println("Hardware Error!");
    calibrate_gyro();

    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(AP_IP, GATEWAY, SUBNET);
    WiFi.softAP(WIFI_SSID, WIFI_PASS);

    server.on("/", handleRoot);
    server.on("/arm", handleArm);
    server.on("/toggle_train", handleToggleTraining);
    server.on("/toggle_ai", handleToggleAI);
    server.on("/set_manual", handleSetManual);
    server.on("/joystick", handleJoystick);
    server.on("/status", handleStatus);
    server.on("/emergency_stop", handleEmergencyStop);
    server.on("/clear", handleClear);
    server.begin();

    last_loop_time = micros();
}

// ============================================================================
// --- حلقه اصلی (Main Loop) ---
// ============================================================================
void loop() {
    server.handleClient();

    uint32_t current_time = micros();
    float dt = (current_time - last_loop_time) / 1000000.0f;
    if (dt <= 0.0f) dt = 0.005f;
    if (dt > 0.02f) dt = 0.02f;
    last_loop_time = current_time;

    // خواندن IMU با ایمنی کامل
    Wire.beginTransmission(MPU_I2C_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)MPU_I2C_ADDR, (size_t)12, (bool)true) == 12) {
        raw_ax = (Wire.read() << 8) | Wire.read();
        raw_ay = (Wire.read() << 8) | Wire.read();
        raw_az = (Wire.read() << 8) | Wire.read();
        Wire.read(); Wire.read(); // skip temp
        raw_gx = (Wire.read() << 8) | Wire.read();
        raw_gy = (Wire.read() << 8) | Wire.read();

        roll_rate = ((float)raw_gx / 131.0f) - gyro_bias_roll;
        pitch_rate = ((float)raw_gy / 131.0f) - gyro_bias_pitch;
        imu_ok = true;
    } else {
        imu_ok = false;
        roll_rate = pitch_rate = 0;
    }

    float accel_roll = imu_ok ? atan2((float)raw_ay, (float)raw_az) * 57.2958f : 0.0f;
    float accel_pitch = imu_ok ? atan2(-(float)raw_ax, sqrt((float)raw_ay * raw_ay + (float)raw_az * raw_az)) * 57.2958f : 0.0f;

    estimated_roll = 0.98f * (estimated_roll + roll_rate * dt) + 0.02f * accel_roll;
    estimated_pitch = 0.98f * (estimated_pitch + pitch_rate * dt) + 0.02f * accel_pitch;

    int m0 = 0, m1 = 0, m2 = 0, m3 = 0;

    if (is_armed) {
        if (!is_auto_pilot_ai) {
            // --- فاز کنترل و آموزش دستی ---
            m0 = manual_m0;
            m1 = manual_m1;
            m2 = manual_m2;
            m3 = manual_m3;

            // ثبت داده‌ها تنها در صورت فعال بودن دکمه‌ی ضبط آموزش
            if (is_training_active && (m0 > 30 || m1 > 30 || m2 > 30 || m3 > 30)) {
                float avg_thr = (m0 + m1 + m2 + m3) / 4.0f;
                static uint32_t last_rec = 0;
                static uint32_t last_flash_save = 0;
                
                if (millis() - last_rec > 200) {
                    record_pattern_data(estimated_roll, estimated_pitch, roll_rate, pitch_rate, avg_thr, m0, m1, m2, m3);
                    
                    // آپدیت حافظه فلش هر ۲ دقیقه یک‌بار (۱۲۰,۰۰۰ میلی‌ثانیه) در صورت وجود داده جدید
                    if (new_data_acquired && (millis() - last_flash_save > 120000)) {
                        save_patterns_to_flash();
                        last_flash_save = millis();
                    }
                    last_rec = millis();
                }
            }
        } else {
            // --- فاز هوش مصنوعی (AI Autopilot Mode) ---
            ai_inference(estimated_roll, estimated_pitch, joystick_pitch, joystick_roll, joystick_throttle, m0, m1, m2, m3);
        }
    } else {
        m0 = m1 = m2 = m3 = 0;
    }

    // اعمال خروجی به پین‌های PWM موتورها
    ledcWrite(MOTOR_PIN_M0, constrain(m0, 0, 255));
    ledcWrite(MOTOR_PIN_M1, constrain(m1, 0, 255));
    ledcWrite(MOTOR_PIN_M2, constrain(m2, 0, 255));
    ledcWrite(MOTOR_PIN_M3, constrain(m3, 0, 255));
}