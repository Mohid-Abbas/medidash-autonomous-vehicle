#ifndef ARDUINO_ARCH_ESP32
  #error "Please select an ESP32 board (Tools → Board)."
#endif

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include "driver/ledc.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <PubSubClient.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// --------- WiFi ---------
const char* WIFI_SSID = "hotspot";
const char* WIFI_PASS = "3590B0C0";

// --------- MQTT ---------
const char* MQTT_HOST = "10.175.187.43";  // 
const uint16_t MQTT_PORT = 1883;
const char* MQTT_CLIENT_ID = "medidash-esp32";

WiFiClient espClient;
PubSubClient mqttClient(espClient);

unsigned long lastMqttTeleMs = 0;
const unsigned long MQTT_TELE_INTERVAL = 200; // ms

// ---- OLED config ----
#define I2C_SDA        32
#define I2C_SCL        33
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64
#define OLED_RESET     -1

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
unsigned long lastOledMs = 0;
const unsigned long oledIntervalMs = 120; // update ~8 times/sec

// --------- TSOP IR receivers ---------
#define IR_CENTER_PIN 34
#define IR_LEFT_PIN   4
#define IR_RIGHT_PIN  0

bool irCenterDetected = false;
bool irLeftDetected   = false;
bool irRightDetected  = false;
bool irBeaconDetected = false;  // "center cluster" = any of the three

// IR presence timing window
unsigned long irCenterLastLowMs = 0;
unsigned long irLeftLastLowMs   = 0;
unsigned long irRightLastLowMs  = 0;
const unsigned long IR_PRESENCE_WINDOW_MS = 800; // ms window to treat "present"

// --------- MPU6050 ---------
Adafruit_MPU6050 mpu;
bool mpuOk = false;
float lastPitch = 0.0f;
float lastRoll  = 0.0f;
unsigned long lastImuMs = 0;
const unsigned long IMU_INTERVAL = 50; // ms

// --------- Pin Map ---------
#define TB_STBY         22

// Rear driver
#define REAR_PWM        25
#define REAR_AIN1       26
#define REAR_AIN2       27
#define REAR_BIN1       14
#define REAR_BIN2       18

// Front driver
#define FRONT_PWM       23
#define FRONT_AIN1      19
#define FRONT_AIN2      21
#define FRONT_BIN1      13
#define FRONT_BIN2      17

// Optional invert flags
#define INV_REAR_LEFT   true
#define INV_REAR_RIGHT  false
#define INV_FRONT_LEFT  true
#define INV_FRONT_RIGHT true

const bool TURN_INVERT = true;  // true

// Ultrasonic (HC-SR04 type)
#define US_TRIG         16
#define US_ECHO         35  // INPUT-ONLY
#define US_TIMEOUT_US   25000UL  // ~4.3m max

// --------- LEDC (native) ---------
static const uint32_t PWM_HZ  = 18000;   // quiet on ESP32
static const uint8_t  PWM_RES = 8;       // 0..255 duty

// Use LOW speed mode
static const ledc_mode_t   LEDC_MODE_REAR  = LEDC_LOW_SPEED_MODE;
static const ledc_mode_t   LEDC_MODE_FRONT = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t  LEDC_TIMER_REAR = LEDC_TIMER_0;
static const ledc_timer_t  LEDC_TIMER_FRONT= LEDC_TIMER_1;
static const ledc_channel_t LEDC_CH_REAR   = LEDC_CHANNEL_0;
static const ledc_channel_t LEDC_CH_FRONT  = LEDC_CHANNEL_1;

// --------- Servo (door / gripper) ---------
#define SERVO_PIN 2

static const ledc_mode_t   LEDC_MODE_SERVO  = LEDC_LOW_SPEED_MODE;
static const ledc_timer_t  LEDC_TIMER_SERVO = LEDC_TIMER_2;
static const ledc_channel_t LEDC_CH_SERVO   = LEDC_CHANNEL_2;

static const uint8_t  SERVO_PWM_RES = 16;   // 16-bit for fine control
static const uint32_t SERVO_PWM_HZ  = 50;   // standard servo 50 Hz

const int SERVO_MIN_US = 500;   // ~0°
const int SERVO_MAX_US = 2500;  // ~180°

const int SERVO_MIN_ANGLE = 20;  // degrees (OPEN)
const int SERVO_MAX_ANGLE = 90;  // degrees (CLOSED)

const int SERVO_OPEN_ANGLE   = SERVO_MIN_ANGLE; // 20°
const int SERVO_CLOSED_ANGLE = SERVO_MAX_ANGLE; // 90°

void servoWriteAngle(int angle) {
  // Clamp to our allowed range
  if (angle < SERVO_MIN_ANGLE) angle = SERVO_MIN_ANGLE;
  if (angle > SERVO_MAX_ANGLE) angle = SERVO_MAX_ANGLE;

  int pulse = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * angle / 180;
  const int period = 1000000 / SERVO_PWM_HZ; // 20,000 us for 50 Hz

  uint32_t duty = (uint32_t)(( (uint64_t)pulse * ((1UL << SERVO_PWM_RES) - 1) ) / period);

  ledc_set_duty(LEDC_MODE_SERVO, LEDC_CH_SERVO, duty);
  ledc_update_duty(LEDC_MODE_SERVO, LEDC_CH_SERVO);
}

void servoInit() {
  ledc_timer_config_t timerServo = {};
  timerServo.speed_mode       = LEDC_MODE_SERVO;
  timerServo.duty_resolution  = (ledc_timer_bit_t)SERVO_PWM_RES;
  timerServo.timer_num        = LEDC_TIMER_SERVO;
  timerServo.freq_hz          = SERVO_PWM_HZ;
  timerServo.clk_cfg          = LEDC_AUTO_CLK;
  ledc_timer_config(&timerServo);

  ledc_channel_config_t chServo = {};
  chServo.channel    = LEDC_CH_SERVO;
  chServo.gpio_num   = SERVO_PIN;
  chServo.speed_mode = LEDC_MODE_SERVO;
  chServo.intr_type  = LEDC_INTR_DISABLE;
  chServo.timer_sel  = LEDC_TIMER_SERVO;
  chServo.duty       = 0;
  chServo.hpoint     = 0;
  ledc_channel_config(&chServo);
}

// --------- Speed / Web server ---------
const uint8_t MAX_DRIVE_DUTY = 100;  // hard cap for all drive speed

uint8_t speedDuty  = 100;   // user-set (0..100 now)
uint8_t driveDuty  = 100;   // currently applied

WebServer server(80);

// --------- Auto / Obstacle + Nav logic ---------
bool autopilotOn = false;

// Avoidance phases
enum AvoidPhase { AP_IDLE, AP_PAUSE, AP_BACKING, AP_TURNING };
AvoidPhase avoidPhase = AP_IDLE;
bool turnLeftNext = true;     // used for avoidance turn direction
unsigned long phaseUntilMs = 0;

// Distances
const float STOP_DIST_CM    = 10.0f;  // obstacle if ≤ 10 cm
const float CAUTION_DIST_CM = 40.0f;  // (currently unused)

// Speeds
const uint8_t DUTY_SLOW        = 80;   // avoid/back speed
const uint8_t DUTY_IR_STEP     = 90;   // forward step after IR detection
const uint8_t DUTY_SPIN_SEARCH = 80;   // spin speed during search
const uint8_t DUTY_APPROACH    = 100;  // forward approach speed (will be capped at 100)

// Durations
const uint16_t BACK_MS      = 400;     // back up duration
const uint16_t TURN_MS      = 450;     // spin duration
const unsigned long DECISION_PAUSE_MS        = 1000;  // 1s "thinking" pause
const unsigned long SEARCH_SPIN_PERIOD_MS    = 10000; // 10s per spin direction
const unsigned long LAUNCH_FWD_MS            = 1200;  // forward out of home
const unsigned long IR_STEP_FORWARD_MS       = 1000;  // 1s forward after IR detection

// IR-guided navigation state machine
enum NavState {
  NAV_IDLE,       // no autonomous motion
  NAV_LAUNCH,     // initial straight move out of home base
  NAV_SEARCHING,  // rotate / wander until IR beacon seen
  NAV_IR_STEP,    // 2s forward after IR hit during search
  NAV_ALIGN,      // legacy (bridge)
  NAV_APPROACH,   // drive toward beacon
  NAV_AVOID,      // avoid obstacle, then resume search
  NAV_DOCKING,    // slow final approach to station
  NAV_DOCKED      // arrived; servo open
};

NavState navState = NAV_IDLE;
unsigned long navStateChangeMs = 0;   // when state last changed
unsigned long navStateUntilMs  = 0;   // for timed subphases (search/launch/pauses)

// Deterministic search spin direction (no random)
bool searchSpinLeft = true;  // start spinning left first

unsigned long lastAutoTickMs = 0;
unsigned long autoTickEvery  = 60;   // ms

// Docking thresholds
const float DOCK_DIST_CM       = 18.0f; // start docking if IR + this close
const float DOCK_FINAL_DIST_CM = 12.0f; // stop + open compartment

// High-level robot state (for OLED + logic)
enum RobotState {
  STATE_IDLE,
  STATE_MANUAL,
  STATE_AUTO_CRUISE,
  STATE_AUTO_AVOID
};

RobotState robotState = STATE_IDLE;

// --------- Telemetry ---------
float lastDistanceCM = NAN;
unsigned long lastTelemetryMs = 0;

// --------- HTML UI ---------
const char* INDEX_HTML = R"HTML(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MediDash RC</title>
<style>
body{font-family:system-ui,-apple-system,Segoe UI,Roboto,Arial;margin:0;background:#0f1115;color:#eaeaea;display:flex;flex-direction:column;align-items:center;gap:18px}
h1{font-size:22px;margin:18px 0 0}
.grid{display:grid;grid-template-columns:repeat(3,110px);grid-template-rows:repeat(3,80px);gap:10px;margin-top:8px}
button{font-size:18px;border:1px solid #3a3f4b;background:#1a1f2b;color:#eaeaea;border-radius:10px}
button:active{transform:scale(0.98)}
.wide{grid-column:1/4;height:64px}
.row{display:flex;gap:10px;align-items:center}
input[type="range"]{width:240px}
.pill{padding:6px 10px;border:1px solid #3a3f4b;border-radius:999px;background:#151923}
.switch{display:inline-flex;align-items:center;gap:8px;padding:6px 10px;border:1px solid #3a3f4b;border-radius:999px;background:#151923;cursor:pointer}
#dist{font-weight:600}
</style></head>
<body>
<h1>MediDash RC Test</h1>

<div class="row">
  <span class="pill">Speed: <span id="spdVal">100</span></span>
  <input id="spd" type="range" min="0" max="100" value="100">
  <label class="switch"><input id="auto" type="checkbox"> Auto</label>
  <span class="pill">Distance: <span id="dist">--.-</span> cm</span>
</div>

<div class="grid">
  <div></div><button onclick="send('forward')">↑ Forward</button><div></div>
  <button onclick="send('left')">← Left</button><button onclick="send('stop')">■ Stop</button><button onclick="send('right')">Right →</button>
  <div></div><button onclick="send('back')">↓ Back</button><div></div>
</div>
<button class="wide" onclick="send('brake')">Brake</button>
<button class="wide" onclick="send('servo_test')">Servo Test</button>
<button class="wide" onclick="send('start_delivery')">Start Delivery</button>

<script>
const spd=document.getElementById('spd'), spdVal=document.getElementById('spdVal');
const auto=document.getElementById('auto'), dist=document.getElementById('dist');

function send(cmd){ fetch('/cmd?do='+cmd).catch(()=>{}); }

spd.addEventListener('input', ()=>{ spdVal.textContent=spd.value; fetch('/cmd?do=speed&v='+spd.value).catch(()=>{}); });
auto.addEventListener('change', ()=>{
  fetch('/cmd?do='+(auto.checked?'auto_on':'auto_off')).catch(()=>{});
});

setInterval(()=>{
  fetch('/telemetry').then(r=>r.json()).then(j=>{
    dist.textContent = (j.cm!==null)? j.cm.toFixed(1) : '--.-';
    if(typeof j.auto === 'boolean') auto.checked = j.auto;
  }).catch(()=>{});
}, 300);
</script>
</body></html>
)HTML";

// --------- Motor helpers ---------
inline void standbyEnable(bool en){ digitalWrite(TB_STBY, en ? HIGH : LOW); }

inline void pairDrive(int in1, int in2, int dir, bool invert){
  int d = invert ? -dir : dir;
  if (d > 0){       // forward
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW);
  }else if (d < 0){ // reverse
    digitalWrite(in1, LOW);  digitalWrite(in2, HIGH);
  }else{            // coast
    digitalWrite(in1, LOW);  digitalWrite(in2, LOW);
  }
}

void allCoast(){
  pairDrive(REAR_AIN1,  REAR_AIN2,  0, INV_REAR_LEFT);
  pairDrive(REAR_BIN1,  REAR_BIN2,  0, INV_REAR_RIGHT);
  pairDrive(FRONT_AIN1, FRONT_AIN2, 0, INV_FRONT_LEFT);
  pairDrive(FRONT_BIN1, FRONT_BIN2, 0, INV_FRONT_RIGHT);
}

void allBrake(){
  digitalWrite(REAR_AIN1, HIGH);  digitalWrite(REAR_AIN2, HIGH);
  digitalWrite(REAR_BIN1, HIGH);  digitalWrite(REAR_BIN2, HIGH);
  digitalWrite(FRONT_AIN1, HIGH); digitalWrite(FRONT_AIN2, HIGH);
  digitalWrite(FRONT_BIN1, HIGH); digitalWrite(FRONT_BIN2, HIGH);
}

void goForward(){
  pairDrive(REAR_AIN1,  REAR_AIN2,  +1, INV_REAR_LEFT);
  pairDrive(REAR_BIN1,  REAR_BIN2,  +1, INV_REAR_RIGHT);
  pairDrive(FRONT_AIN1, FRONT_AIN2, -1, INV_FRONT_LEFT);
  pairDrive(FRONT_BIN1, FRONT_BIN2, -1, INV_FRONT_RIGHT);
}

void goBack(){
  pairDrive(REAR_AIN1,  REAR_AIN2,  -1, INV_REAR_LEFT);
  pairDrive(REAR_BIN1,  REAR_BIN2,  -1, INV_REAR_RIGHT);
  pairDrive(FRONT_AIN1, FRONT_AIN2, +1, INV_FRONT_LEFT);
  pairDrive(FRONT_BIN1, FRONT_BIN2, +1, INV_FRONT_RIGHT);
}

// true tank turn: one side back, the other forward
void tankTurn(bool turnLeft) {
  int leftDir  = turnLeft ? -1 : +1;
  int rightDir = turnLeft ? +1 : -1;

  // Left side (front + rear)
  pairDrive(REAR_AIN1,  REAR_AIN2,  leftDir,  INV_REAR_LEFT);
  pairDrive(FRONT_AIN1, FRONT_AIN2, leftDir,  INV_FRONT_LEFT);

  // Right side (front + rear)
  pairDrive(REAR_BIN1,  REAR_BIN2,  rightDir, INV_REAR_RIGHT);
  pairDrive(FRONT_BIN1, FRONT_BIN2, rightDir, INV_FRONT_RIGHT);
}

void spinLeft()  { tankTurn(true);  }
void spinRight() { tankTurn(false); }
void pivotLeft() { tankTurn(true);  }
void pivotRight(){ tankTurn(false); }

// --------- LEDC native setup / write ---------
void pwmInit(){
  // Timers
  ledc_timer_config_t timerRear = {};
  timerRear.speed_mode       = LEDC_MODE_REAR;
  timerRear.duty_resolution  = (ledc_timer_bit_t)PWM_RES;
  timerRear.timer_num        = LEDC_TIMER_REAR;
  timerRear.freq_hz          = PWM_HZ;
  timerRear.clk_cfg          = LEDC_AUTO_CLK;
  ledc_timer_config(&timerRear);

  ledc_timer_config_t timerFront = {};
  timerFront.speed_mode       = LEDC_MODE_FRONT;
  timerFront.duty_resolution  = (ledc_timer_bit_t)PWM_RES;
  timerFront.timer_num        = LEDC_TIMER_FRONT;
  timerFront.freq_hz          = PWM_HZ;
  timerFront.clk_cfg          = LEDC_AUTO_CLK;
  ledc_timer_config(&timerFront);

  // Channels
  ledc_channel_config_t chRear = {};
  chRear.channel    = LEDC_CH_REAR;
  chRear.gpio_num   = REAR_PWM;
  chRear.speed_mode = LEDC_MODE_REAR;
  chRear.intr_type  = LEDC_INTR_DISABLE;
  chRear.timer_sel  = LEDC_TIMER_REAR;
  chRear.duty       = driveDuty;   // initial
  chRear.hpoint     = 0;
  ledc_channel_config(&chRear);

  ledc_channel_config_t chFront = {};
  chFront.channel    = LEDC_CH_FRONT;
  chFront.gpio_num   = FRONT_PWM;
  chFront.speed_mode = LEDC_MODE_FRONT;
  chFront.intr_type  = LEDC_INTR_DISABLE;
  chFront.timer_sel  = LEDC_TIMER_FRONT;
  chFront.duty       = driveDuty;  // initial
  chFront.hpoint     = 0;
  ledc_channel_config(&chFront);
}

inline void pwmApply(){
  ledc_set_duty(LEDC_MODE_REAR,  LEDC_CH_REAR,  driveDuty);
  ledc_update_duty(LEDC_MODE_REAR,  LEDC_CH_REAR);
  ledc_set_duty(LEDC_MODE_FRONT, LEDC_CH_FRONT, driveDuty);
  ledc_update_duty(LEDC_MODE_FRONT, LEDC_CH_FRONT);
}

// --------- Ultrasonic helpers ---------
static inline float usToCM(unsigned long us){
  if(us == 0) return NAN;
  return (float)us / 58.0f;
}

// Median of up to 5 samples (simple insertion sort)
float medianDistance5(uint8_t samples = 5){
  float buf[5]; uint8_t n = 0;
  for(uint8_t i=0;i<samples;i++){
    // Trigger 10us pulse
    digitalWrite(US_TRIG, LOW); delayMicroseconds(2);
    digitalWrite(US_TRIG, HIGH); delayMicroseconds(10);
    digitalWrite(US_TRIG, LOW);

    unsigned long dur = pulseIn(US_ECHO, HIGH, US_TIMEOUT_US);
    float cm = usToCM(dur);
    if(!isnan(cm)){
      // insert sort
      uint8_t j = n;
      while(j>0 && buf[j-1] > cm){ buf[j] = buf[j-1]; j--; }
      buf[j] = cm;
      n++;
    }
    delayMicroseconds(200);
  }
  if(n == 0) return NAN;
  return buf[n/2];
}

float readDistanceCM(){
  float m = medianDistance5(5);
  lastDistanceCM = m;
  return m;
}

// --------- Drive helpers ---------
inline void setDriveDuty(uint8_t duty){
  if (duty > MAX_DRIVE_DUTY) duty = MAX_DRIVE_DUTY;
  driveDuty = duty;
  pwmApply();
}

// --------- IR helpers ---------
void updateIR() {
  int vCenter = digitalRead(IR_CENTER_PIN);
  int vLeft   = digitalRead(IR_LEFT_PIN);
  int vRight  = digitalRead(IR_RIGHT_PIN);

  // TSOP: HIGH = idle, LOW = IR burst detected
  bool newCenter = (vCenter == LOW);
  bool newLeft   = (vLeft   == LOW);
  bool newRight  = (vRight  == LOW);

  static bool lastCenter = false;
  static bool lastLeft   = false;
  static bool lastRight  = false;

  if (newCenter != lastCenter) {
    lastCenter = newCenter;
    Serial.print("[IR] CENTER: ");
    Serial.println(newCenter ? "DETECTED" : "lost");
  }
  if (newLeft != lastLeft) {
    lastLeft = newLeft;
    Serial.print("[IR] LEFT: ");
    Serial.println(newLeft ? "DETECTED" : "lost");
  }
  if (newRight != lastRight) {
    lastRight = newRight;
    Serial.print("[IR] RIGHT: ");
    Serial.println(newRight ? "DETECTED" : "lost");
  }

  irCenterDetected = newCenter;
  irLeftDetected   = newLeft;
  irRightDetected  = newRight;

  bool combined = newCenter || newLeft || newRight;
  if (combined != irBeaconDetected) {
    irBeaconDetected = combined;
    Serial.print("[IR] Any beacon detected = ");
    Serial.println(irBeaconDetected ? "YES" : "NO");
  }
}

// --------- IMU helpers ---------
void updateIMU(){
  if(!mpuOk) return;
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  float ax = a.acceleration.x;
  float ay = a.acceleration.y;
  float az = a.acceleration.z;

  // Simple tilt estimation from accel only
  lastPitch = atan2(ax, sqrt(ay*ay + az*az)) * 180.0f / PI;
  lastRoll  = atan2(ay, sqrt(ax*ax + az*az)) * 180.0f / PI;
}

// --------- OLED drawing ---------
void drawEyesAndStatus() {
  display.clearDisplay();

  // ---- Eyes region ----
  int eyeRadius = 14;
  int leftCx  = 32;
  int rightCx = 96;
  int cy      = 20;

  // Outer eye circles
  display.drawCircle(leftCx,  cy, eyeRadius, SH110X_WHITE);
  display.drawCircle(rightCx, cy, eyeRadius, SH110X_WHITE);

  // Pupils
  int pupR = 5;
  int pupOffsetX = 0;
  int pupOffsetY = 0;

  // Eyebrows
  bool drawBrows = false;
  int browYOffset = -10;

  // Simple "emotion" per state
  switch (robotState) {
    case STATE_IDLE:
      pupOffsetY = 4;
      break;

    case STATE_MANUAL:
      pupOffsetY = 2;
      if (speedDuty > 80)      pupOffsetX = 2;
      else if (speedDuty < 40) pupOffsetX = -1;
      break;

    case STATE_AUTO_CRUISE:
      pupOffsetY = 0;
      drawBrows = true;
      break;

    case STATE_AUTO_AVOID:
      pupOffsetY = -3;
      drawBrows = true;
      break;
  }

  // If obstacle very close, override with "oh no"
  if (!isnan(lastDistanceCM) && lastDistanceCM < STOP_DIST_CM) {
    pupOffsetY = -3;
    drawBrows = true;
  }

  // Pupils
  display.fillCircle(leftCx  + pupOffsetX, cy + pupOffsetY, pupR, SH110X_WHITE);
  display.fillCircle(rightCx + pupOffsetX, cy + pupOffsetY, pupR, SH110X_WHITE);

  // Eyebrows
  if (drawBrows) {
    display.drawLine(leftCx  - 10, cy + browYOffset, leftCx  + 10, cy + browYOffset, SH110X_WHITE);
    display.drawLine(rightCx - 10, cy + browYOffset, rightCx + 10, cy + browYOffset, SH110X_WHITE);
  }

  // ---- Status text ----
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);

  // Line 1: STATE
  display.setCursor(0, 40);
  display.print("S:");
  switch (robotState) {
    case STATE_IDLE:        display.print("IDLE");   break;
    case STATE_MANUAL:      display.print("REMOTE"); break;
    case STATE_AUTO_CRUISE: display.print("AUTO");   break;
    case STATE_AUTO_AVOID:  display.print("AVOID");  break;
  }

  // Line 2: Distance + IR + Pitch/Roll
  display.setCursor(0, 52);
  display.print("D:");
  if (isnan(lastDistanceCM)) {
    display.print("--.-");
  } else {
    display.print(lastDistanceCM, 1);
  }
  display.print("cm ");

  display.print("I:");
  display.print(irBeaconDetected ? "Y" : "N");
  display.print(" ");

  display.print("P:");
  display.print(lastPitch, 0);
  display.print(" R:");
  display.print(lastRoll, 0);

  display.display();
}

void updateOled() {
  unsigned long now = millis();
  if (now - lastOledMs < oledIntervalMs) return;
  lastOledMs = now;
  drawEyesAndStatus();
}

// --------- Nav state → string (for MQTT debug) ---------
const char* navStateToString() {
  switch (navState) {
    case NAV_IDLE:      return "IDLE";
    case NAV_LAUNCH:    return "LAUNCH";
    case NAV_SEARCHING: return "SEARCH";
    case NAV_IR_STEP:   return "IR_STEP";
    case NAV_ALIGN:     return "ALIGN";
    case NAV_APPROACH:  return "APPROACH";
    case NAV_AVOID:     return "AVOID";
    case NAV_DOCKING:   return "DOCKING";
    case NAV_DOCKED:    return "DOCKED";
  }
  return "UNK";
}

// Helper: cleanly enter SEARCH state
void enterNavSearching(unsigned long now, const char* reason, bool resetSpinDir = false) {
  navState = NAV_SEARCHING;
  navStateChangeMs = now;
  navStateUntilMs = now + SEARCH_SPIN_PERIOD_MS; // 10s before first direction switch
  if (resetSpinDir) {
    searchSpinLeft = true;
  }
  Serial.print("[AUTO] Enter SEARCH (");
  Serial.print(reason);
  Serial.println(")");
}

// --------- Auto logic (IR + Ultrasonic) ---------
void autoTick(){
  unsigned long now = millis();
  if(now - lastAutoTickMs < autoTickEvery) return;
  lastAutoTickMs = now;

  float d = readDistanceCM();
  bool haveIR = irBeaconDetected;

  bool obstacleClose = (!isnan(d) && d <= STOP_DIST_CM);
  bool dockingRange  = (!isnan(d) && haveIR && d <= DOCK_DIST_CM);

  // Docked: stay stopped, door open
  if (navState == NAV_DOCKED) {
    robotState = STATE_IDLE;
    standbyEnable(true);
    allBrake();
    servoWriteAngle(SERVO_OPEN_ANGLE);
    return;
  }

  // If in docking range with IR and not already docking/docked, prefer docking
  if (dockingRange && navState != NAV_DOCKING && navState != NAV_DOCKED) {
    navState = NAV_DOCKING;
    navStateChangeMs = now;
    navStateUntilMs  = now + DECISION_PAUSE_MS;
    standbyEnable(true);
    allBrake();
    Serial.println("[AUTO] Enter DOCKING (close & IR present)");
  }

  // Obstacle detection (≤ 10 cm) always active except during docking/docked/avoid
  if (obstacleClose &&
      navState != NAV_AVOID &&
      navState != NAV_DOCKING &&
      navState != NAV_DOCKED) {
    navState = NAV_AVOID;
    navStateChangeMs = now;
    avoidPhase = AP_PAUSE;
    phaseUntilMs = now + DECISION_PAUSE_MS;
    standbyEnable(true);
    allBrake();
    Serial.println("[AUTO] Obstacle detected, pause then AVOID");
  }

  switch(navState) {

    case NAV_IDLE:
      standbyEnable(false);
      allCoast();
      robotState = STATE_IDLE;
      break;

    case NAV_LAUNCH: {
      robotState = STATE_AUTO_CRUISE;
      standbyEnable(true);

      if (now < navStateUntilMs) {
        goForward();
        setDriveDuty(DUTY_APPROACH);
      } else {
        allBrake();
        enterNavSearching(now, "launch done", true); // start with left spin
      }
    } break;

    case NAV_SEARCHING: {
      robotState = STATE_AUTO_CRUISE;
      standbyEnable(true);

      // If IR appears while spinning, immediately go into 2s forward step at 90
      if (haveIR) {
        navState = NAV_IR_STEP;
        navStateChangeMs = now;
        navStateUntilMs  = now + IR_STEP_FORWARD_MS;
        goForward();
        setDriveDuty(DUTY_IR_STEP);
        Serial.println("[AUTO] IR found during SEARCH -> forward 2s at 90");
        break;
      }

      // Ensure we have a timeout set
      if (navStateUntilMs == 0) {
        navStateUntilMs = now + SEARCH_SPIN_PERIOD_MS;
      }

      // After each 10s window, flip spin direction (left/right), no randomness
      if (now >= navStateUntilMs) {
        searchSpinLeft = !searchSpinLeft;
        navStateUntilMs = now + SEARCH_SPIN_PERIOD_MS;
        Serial.print("[AUTO] SEARCH: switch spin dir to ");
        Serial.println(searchSpinLeft ? "LEFT" : "RIGHT");
      }

      // Spin in current direction at fixed speed 80
      if (searchSpinLeft) {
        pivotLeft();
      } else {
        pivotRight();
      }
      setDriveDuty(DUTY_SPIN_SEARCH);
    } break;

    case NAV_IR_STEP: {
      robotState = STATE_AUTO_CRUISE;
      standbyEnable(true);

      // Keep moving forward for full 2 seconds, even if IR disappears,
      // but still respect very close obstacles.
      if (now < navStateUntilMs) {
        goForward();
        setDriveDuty(DUTY_IR_STEP);

        // Safety: if obstacle extremely close, break out to AVOID
        if (!isnan(d) && d <= STOP_DIST_CM) {
          navState = NAV_AVOID;
          navStateChangeMs = now;
          avoidPhase = AP_PAUSE;
          phaseUntilMs = now + DECISION_PAUSE_MS;
          allBrake();
          Serial.println("[AUTO] IR step aborted by obstacle -> AVOID");
        }
      } else {
        // 2 seconds done: stop and re-check IR + distance
        allBrake();

        bool irNow   = irBeaconDetected;
        float dNow   = lastDistanceCM;

        if (irNow) {
          if (!isnan(dNow) && dNow <= DOCK_DIST_CM) {
            navState = NAV_DOCKING;
            navStateChangeMs = now;
            navStateUntilMs  = now + DECISION_PAUSE_MS;
            Serial.println("[AUTO] IR step done -> DOCKING");
          } else {
            navState = NAV_APPROACH;
            navStateChangeMs = now;
            navStateUntilMs  = now + DECISION_PAUSE_MS;
            Serial.println("[AUTO] IR step done -> APPROACH");
          }
        } else {
          // IR lost after forward step, go back to deterministic search
          enterNavSearching(now, "IR step lost IR", false);
        }
      }
    } break;

    case NAV_ALIGN: {
      // Legacy bridge between SEARCH and APPROACH if ever used
      robotState = STATE_AUTO_CRUISE;
      if (!haveIR) {
        enterNavSearching(now, "align lost IR", false);
      } else {
        navState = NAV_APPROACH;
        navStateChangeMs = now;
        navStateUntilMs  = now + DECISION_PAUSE_MS;
        standbyEnable(true);
        allBrake();
        Serial.println("[AUTO] NAV_ALIGN: IR present, pause then APPROACH");
      }
    } break;

    case NAV_APPROACH: {
      robotState = STATE_AUTO_CRUISE;

      // Optional short pause when entering APPROACH
      if (now < navStateUntilMs) {
        standbyEnable(true);
        allBrake();
        break;
      }

      if (!haveIR) {
        enterNavSearching(now, "approach lost IR", false);
        break;
      }

      // Forward toward beacon
      standbyEnable(true);
      goForward();
      setDriveDuty(DUTY_APPROACH);
    } break;

    case NAV_AVOID: {
      robotState = STATE_AUTO_AVOID;
      standbyEnable(true);

      if (avoidPhase == AP_PAUSE) {
        allBrake();
        if (now >= phaseUntilMs) {
          avoidPhase = AP_BACKING;
          phaseUntilMs = now + BACK_MS;
        }
      } else if (avoidPhase == AP_BACKING) {
        if (now < phaseUntilMs) {
          goBack();
          setDriveDuty(DUTY_SLOW);
        } else {
          avoidPhase = AP_TURNING;
          phaseUntilMs = now + TURN_MS;
        }
      } else if (avoidPhase == AP_TURNING) {
        if (now < phaseUntilMs) {
          if (turnLeftNext) pivotLeft(); else pivotRight();
          setDriveDuty(DUTY_SLOW);
        } else {
          avoidPhase = AP_IDLE;
          turnLeftNext = !turnLeftNext; // alternate avoid turn direction
          enterNavSearching(now, "avoid done", false);
        }
      } else {
        enterNavSearching(now, "avoid idle", false);
      }
    } break;

    case NAV_DOCKING: {
      // Initial pause before final docking movement
      if (now < navStateUntilMs) {
        standbyEnable(true);
        allBrake();
        robotState = STATE_AUTO_CRUISE;
        return;
      }

      if (!haveIR) {
        enterNavSearching(now, "dock IR lost", false);
        return;
      }

      if (!isnan(d) && d <= DOCK_FINAL_DIST_CM) {
        standbyEnable(true);
        allBrake();
        servoWriteAngle(SERVO_OPEN_ANGLE);   // open compartment
        autopilotOn = false;                 // mission done
        navState = NAV_DOCKED;
        robotState = STATE_IDLE;
        Serial.println("[AUTO] DOCKED - servo opened, autopilot off");
        return;
      }

      // Slow final approach
      standbyEnable(true);
      goForward();
      uint8_t duty = (DUTY_SLOW < DUTY_APPROACH ? DUTY_SLOW : DUTY_APPROACH);
      setDriveDuty(duty);
      robotState = STATE_AUTO_CRUISE;
    } break;

    case NAV_DOCKED:
      robotState = STATE_IDLE;
      standbyEnable(true);
      allBrake();
      servoWriteAngle(SERVO_OPEN_ANGLE);
      break;

    default:
      enterNavSearching(now, "fallback", false);
      break;
  }
}

// --------- HTTP handlers ---------
void handleRoot(){ server.send(200, "text/html", INDEX_HTML); }

void handleTelemetry(){
  unsigned long now = millis();
  if(now - lastTelemetryMs > 200){
    lastTelemetryMs = now;
    readDistanceCM();
  }
  String json = "{\"cm\":";
  if(isnan(lastDistanceCM)) json += "null"; else json += String(lastDistanceCM, 1);
  json += ",\"auto\":";
  json += (autopilotOn ? "true" : "false");
  json += "}";
  server.send(200, "application/json", json);
}

// --------- Command helper (HTTP + MQTT both use this) ---------
void applyCommandString(const String& action, const String& value = "") {
  if(action == "speed"){
    int v = value.toInt();
    if(v < 0) v = 0;
    if(v > MAX_DRIVE_DUTY) v = MAX_DRIVE_DUTY;
    speedDuty = (uint8_t)v;
    if(!autopilotOn){ setDriveDuty(speedDuty); }
    Serial.printf("[CMD] speed=%d\n", speedDuty);

  }else if(action == "forward"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_MANUAL;
    standbyEnable(true); goForward(); setDriveDuty(speedDuty); Serial.println("[CMD] forward");

  }else if(action == "back"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_MANUAL;
    standbyEnable(true); goBack(); setDriveDuty(speedDuty); Serial.println("[CMD] back");

  }else if(action == "left"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_MANUAL;
    standbyEnable(true);
    if (TURN_INVERT) spinRight(); else spinLeft();
    setDriveDuty(speedDuty);
    Serial.println("[CMD] left");

  }else if(action == "right"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_MANUAL;
    standbyEnable(true);
    if (TURN_INVERT) spinLeft(); else spinRight();
    setDriveDuty(speedDuty);
    Serial.println("[CMD] right");

  }else if(action == "stop"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_IDLE;
    allCoast(); Serial.println("[CMD] stop (coast)");

  }else if(action == "brake"){
    autopilotOn = false; navState = NAV_IDLE; avoidPhase = AP_IDLE;
    robotState = STATE_IDLE;
    allBrake(); Serial.println("[CMD] brake");

  }else if(action == "auto_on"){
    autopilotOn = true;
    unsigned long now = millis();
    enterNavSearching(now, "auto_on", true);  // start search left
    avoidPhase = AP_IDLE;
    robotState = STATE_AUTO_CRUISE;
    standbyEnable(true);
    Serial.println("[CMD] auto ON (NAV_SEARCHING)");

  }else if(action == "auto_off"){
    autopilotOn = false;
    navState = NAV_IDLE;
    navStateChangeMs = millis();
    navStateUntilMs  = 0;
    avoidPhase = AP_IDLE;
    robotState = STATE_IDLE;
    allCoast();
    servoWriteAngle(SERVO_CLOSED_ANGLE); // close compartment
    Serial.println("[CMD] auto OFF");

  }else if(action == "start_delivery"){
    // Close door, then launch straight out, then SEARCH (left first)
    servoWriteAngle(SERVO_CLOSED_ANGLE);
    autopilotOn = true;
    unsigned long now = millis();
    navState = NAV_LAUNCH;
    navStateChangeMs = now;
    navStateUntilMs  = now + LAUNCH_FWD_MS;
    avoidPhase = AP_IDLE;
    searchSpinLeft = true;  // first spin left per requirement
    robotState = STATE_AUTO_CRUISE;
    standbyEnable(true);
    Serial.println("[CMD] START DELIVERY (LAUNCH then SEARCH)");

  }else if(action == "servo_test"){
    static bool servoState = false;
    servoState = !servoState;
    int angle = servoState ? SERVO_CLOSED_ANGLE : SERVO_OPEN_ANGLE;
    servoWriteAngle(angle);
    Serial.printf("[CMD] servo_test -> %d deg\n", angle);

  }else if(action == "servo_angle"){
    int a = value.toInt();
    if (a < SERVO_MIN_ANGLE) a = SERVO_MIN_ANGLE;
    if (a > SERVO_MAX_ANGLE) a = SERVO_MAX_ANGLE;
    servoWriteAngle(a);
    Serial.printf("[CMD] servo_angle=%d\n", a);
  }
}

void handleCmd(){
  String action = server.hasArg("do") ? server.arg("do") : "";

  if(action == "speed"){
    String v = server.hasArg("v") ? server.arg("v") : "0";
    applyCommandString("speed", v);

  }else if(action == "forward"){
    applyCommandString("forward");

  }else if(action == "back"){
    applyCommandString("back");

  }else if(action == "left"){
    applyCommandString("left");

  }else if(action == "right"){
    applyCommandString("right");

  }else if(action == "stop"){
    applyCommandString("stop");

  }else if(action == "brake"){
    applyCommandString("brake");

  }else if(action == "auto_on"){
    applyCommandString("auto_on");

  }else if(action == "auto_off"){
    applyCommandString("auto_off");

  }else if(action == "servo_test"){
    applyCommandString("servo_test");

  }else if(action == "start_delivery"){
    applyCommandString("start_delivery");

  }else if(action == "ping"){
    float d = readDistanceCM();
    String s = "cm="; s += (isnan(d) ? String("nan") : String(d,1));
    server.send(200, "text/plain", s);
    return;

  }else{
    server.send(400, "text/plain", "unknown"); return;
  }

  server.send(200, "text/plain", "ok");
}

// --------- MQTT handlers ---------
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String t = String(topic);
  String msg;

  for (unsigned int i = 0; i < length; i++) {
    msg += (char)payload[i];
  }

  msg.trim();
  Serial.print("[MQTT] Topic: "); Serial.print(t);
  Serial.print(" | Msg: "); Serial.println(msg);

  if (t == "medidash/cmd/move") {
    applyCommandString(msg);

  } else if (t == "medidash/cmd/auto") {
    if (msg == "on")  applyCommandString("auto_on");
    if (msg == "off") applyCommandString("auto_off");

  } else if (t == "medidash/cmd/speed") {
    applyCommandString("speed", msg);

  } else if (t == "medidash/cmd/servo") {
    if (msg == "test") {
      applyCommandString("servo_test");
    } else {
      applyCommandString("servo_angle", msg);
    }

  } else if (t == "medidash/cmd/delivery") {
    if (msg == "start") {
      applyCommandString("start_delivery");
    } else if (msg == "cancel") {
      applyCommandString("auto_off");
    }
  }
}

void mqttReconnect() {
  while (!mqttClient.connected()) {
    Serial.print("[MQTT] Attempting connection...");
    if (mqttClient.connect(MQTT_CLIENT_ID)) {
      Serial.println("connected");

      mqttClient.subscribe("medidash/cmd/move");
      mqttClient.subscribe("medidash/cmd/auto");
      mqttClient.subscribe("medidash/cmd/speed");
      mqttClient.subscribe("medidash/cmd/servo");
      mqttClient.subscribe("medidash/cmd/delivery");

    } else {
      Serial.print("failed, rc=");
      Serial.print(mqttClient.state());
      Serial.println(" try again in 2 seconds");
      delay(2000);
    }
  }
}

void publishTelemetryMQTT() {
  if (!mqttClient.connected()) return;

  String payload = "{";

  payload += "\"state\":\"";
  switch (robotState) {
    case STATE_IDLE:        payload += "IDLE";   break;
    case STATE_MANUAL:      payload += "REMOTE"; break;
    case STATE_AUTO_CRUISE: payload += "AUTO";   break;
    case STATE_AUTO_AVOID:  payload += "AVOID";  break;
  }
  payload += "\",";

  payload += "\"distance_cm\":";
  if (isnan(lastDistanceCM)) {
    payload += "null";
  } else {
    payload += String(lastDistanceCM, 1);
  }
  payload += ",";

  payload += "\"speed\":";
  payload += String(speedDuty);
  payload += ",";

  payload += "\"ir_beacon\":";
  payload += (irBeaconDetected ? "true" : "false");
  payload += ",";

  payload += "\"pitch\":";
  payload += String(lastPitch, 1);
  payload += ",";

  payload += "\"roll\":";
  payload += String(lastRoll, 1);
  payload += ",";

  payload += "\"ir_center\":";
  payload += (irCenterDetected ? "true" : "false");
  payload += ",";

  payload += "\"ir_left\":";
  payload += (irLeftDetected ? "true" : "false");
  payload += ",";

  payload += "\"ir_right\":";
  payload += (irRightDetected ? "true" : "false");
  payload += ",";

  payload += "\"nav\":\"";
  payload += navStateToString();
  payload += "\"";

  payload += "}";

  mqttClient.publish("medidash/telemetry", payload.c_str());
}

// --------- Setup / loop ---------
void setup(){
  Serial.begin(115200);
  delay(200);

  // I2C
  Wire.begin(I2C_SDA, I2C_SCL);

  // MPU6050
  if(!mpu.begin()){
    Serial.println("MPU6050 init failed");
    mpuOk = false;
  } else {
    mpuOk = true;
    Serial.println("MPU6050 OK");
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(100);
  }

  // OLED
  if (!display.begin(0x3C, true)) {
    Serial.println("SH1106 init failed");
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(0, 0);
    display.println("MediDash OLED OK");
    display.display();
    delay(700);
  }

  // IR pins
  pinMode(IR_CENTER_PIN, INPUT);
  pinMode(IR_LEFT_PIN,   INPUT);
  pinMode(IR_RIGHT_PIN,  INPUT);

  // Direction pins
  pinMode(TB_STBY, OUTPUT); digitalWrite(TB_STBY, LOW);

  pinMode(REAR_AIN1, OUTPUT);  pinMode(REAR_AIN2, OUTPUT);
  pinMode(REAR_BIN1, OUTPUT);  pinMode(REAR_BIN2, OUTPUT);
  pinMode(FRONT_AIN1, OUTPUT); pinMode(FRONT_AIN2, OUTPUT);
  pinMode(FRONT_BIN1, OUTPUT); pinMode(FRONT_BIN2, OUTPUT);
  allCoast();

  // Ultrasonic pins
  pinMode(US_TRIG, OUTPUT); digitalWrite(US_TRIG, LOW);
  pinMode(US_ECHO, INPUT);

  // PWM init via native LEDC
  driveDuty = speedDuty;
  pwmInit();
  pwmApply();

  // Servo PWM
  servoInit();
  servoWriteAngle(SERVO_CLOSED_ANGLE);  // start closed

  // Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("Connecting to WiFi '%s'", WIFI_SSID);
  while (WiFi.status() != WL_CONNECTED){ delay(400); Serial.print("."); }
  Serial.printf("\nWiFi OK. IP: %s\n", WiFi.localIP().toString().c_str());

  // Web
  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/telemetry", handleTelemetry);
  server.begin();
  Serial.println("HTTP server ready.");

  // MQTT
  mqttClient.setServer(MQTT_HOST, MQTT_PORT);
  mqttClient.setCallback(mqttCallback);
  mqttReconnect();
}

void loop(){
  unsigned long now = millis();

  server.handleClient();

  updateIR();
  if(autopilotOn) autoTick();

  if (now - lastImuMs > IMU_INTERVAL) {
    lastImuMs = now;
    updateIMU();
  }

  updateOled();

  if (!mqttClient.connected()) {
    mqttReconnect();
  }
  mqttClient.loop();

  if (now - lastMqttTeleMs > MQTT_TELE_INTERVAL) {
    lastMqttTeleMs = now;
    readDistanceCM();
    publishTelemetryMQTT();
  }
}
