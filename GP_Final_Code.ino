#include <WiFi.h>
#include <WebServer.h>
#include "DHT.h"

// ===== Pin Definitions =====
#define DHTPIN   4
#define DHTTYPE  DHT11
DHT dht(DHTPIN, DHTTYPE);

#define IN1 18
#define IN2 19
#define IN3 21
#define IN4 22
#define ENA 23
#define ENB 5

#define IR_L2 34
#define IR_L1 35
#define IR_C  32
#define IR_R1 33
#define IR_R2 25

#define TRIG   26
#define ECHO   27
#define PUMP   14
#define RAIN   36
#define BUZZER 2

// ===== Relay Logic (Active LOW) =====
// الريلاي بيشتغل بـ LOW وبيوقف بـ HIGH
#define PUMP_ON  LOW
#define PUMP_OFF HIGH

// ===== WiFi =====
const char* ssid     = "YOUR_WIFI";
const char* password = "YOUR_PASS";
WebServer server(80);

// ===== PWM =====
int freq       = 5000;
int resolution = 8;

// ===== State Machine =====
enum RobotState { LINE_FOLLOW, OBSTACLE_STOP, SPRAYING };
RobotState state = LINE_FOLLOW;

// ===== Spray Control =====
volatile bool plantDetected = false;
bool          pumpActive    = false;
unsigned long sprayStart    = 0;
unsigned long sprayElapsed  = 0;

// ===== WiFi flag =====
bool wifiConnected = false;

// ===== Debug =====
bool          debugMode     = true;
unsigned long lastDebugTime = 0;

// ===== DHT Cache =====
float         cachedTemp  = 0;
float         cachedHum   = 0;
unsigned long lastDHTRead = 0;

// ===== Thresholds =====
#define OBSTACLE_CM    20.0
#define CLEAR_CM       20.0
#define SPRAY_DURATION 5000UL

// ===== Ultrasonic Timing =====
float         lastDistance        = 400.0;
unsigned long lastUltrasonicRead  = 0;
unsigned long lastDistDebug       = 0;
#define ULTRASONIC_INTERVAL 60

// ============================================================
// ===== Line Following - PID Params =====
// ============================================================
#define MAX_SPEED       220
#define MIN_SPEED       0

#define BASE_SPEED        170
#define STRAIGHT_SPEED    200
#define SHARP_TURN_SPEED  120
#define STRAIGHT_ERR_TH   0.3
#define SHARP_ERR_TH      1.2

#define SEARCH_SPEED       130
#define SEARCH_SPEED_BOOST  30
#define SEARCH_TIMEOUT    1500UL
#define SWEEP_PERIOD_MS    300UL

// ----- PID -----
float Kp = 35.0;
float Ki = 0.0;
float Kd = 6.0;

float pidLastError    = 0;
float pidIntegral     = 0;
unsigned long pidLastTime = 0;
#define PID_REF_DT 0.05f

// ----- EMA Filter -----
float filteredError = 0;
#define ERROR_ALPHA 0.6f

// ----- Search Memory -----
int           lastDirection  = 0;
unsigned long lineLostSince  = 0;
#define DIRECTION_HOLD_TH 0.2f

// ----- Junction Debounce -----
int junctionCounter = 0;
#define JUNCTION_CONFIRM 3

// ============================================================
float getDistance() {
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  long duration = pulseIn(ECHO, HIGH, 25000);
  if (duration == 0) return 400.0;
  return duration * 0.034 / 2.0;
}

// ===== Pump =====
void startPump() {
  if (pumpActive) return;
  pumpActive = true;
  digitalWrite(PUMP, PUMP_ON);   // LOW = شغّل الريلاي
  Serial.println("[PUMP] Started");
}

void stopPump() {
  if (!pumpActive) return;
  pumpActive = false;
  digitalWrite(PUMP, PUMP_OFF);  // HIGH = وقّف الريلاي
  Serial.println("[PUMP] Stopped");
}

// ===== PWM Setup =====
void setupPWM() {
  ledcAttach(ENA, freq, resolution);
  ledcAttach(ENB, freq, resolution);
}

void setSpeed(int a, int b) {
  ledcWrite(ENA, constrain(a, 0, 255));
  ledcWrite(ENB, constrain(b, 0, 255));
}

// ===== Motor Control =====
void forward()    { digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);  digitalWrite(IN3,LOW);  digitalWrite(IN4,HIGH); }
void turnLeft()   { digitalWrite(IN1,LOW);  digitalWrite(IN2,HIGH); digitalWrite(IN3,LOW);  digitalWrite(IN4,HIGH); }
void turnRight()  { digitalWrite(IN1,HIGH); digitalWrite(IN2,LOW);  digitalWrite(IN3,HIGH); digitalWrite(IN4,LOW);  }
void stopMotors() { digitalWrite(IN1,LOW);  digitalWrite(IN2,LOW);  digitalWrite(IN3,LOW);  digitalWrite(IN4,LOW); setSpeed(0,0); }

// ============================================================
void handleLineLost() {
  if (lineLostSince == 0) lineLostSince = millis();
  unsigned long lostFor = millis() - lineLostSince;

  if (lostFor > SEARCH_TIMEOUT) {
    stopMotors();
    pidIntegral    = 0;
    pidLastError   = 0;
    filteredError  = 0;
    if (debugMode) Serial.println("[PID] Line lost - timeout, stopped");
    return;
  }

  int searchSpeed = (lostFor < 600) ? SEARCH_SPEED : (SEARCH_SPEED + SEARCH_SPEED_BOOST);
  setSpeed(searchSpeed, searchSpeed);

  if (lastDirection == -1) {
    turnLeft();
    if (debugMode) Serial.println("[PID] Searching Left");
  } else if (lastDirection == 1) {
    turnRight();
    if (debugMode) Serial.println("[PID] Searching Right");
  } else {
    if ((lostFor / SWEEP_PERIOD_MS) % 2 == 0) turnLeft();
    else turnRight();
    if (debugMode) Serial.println("[PID] Searching - sweep (unknown dir)");
  }
}

// ============================================================
void lineFollowPID() {
  int L2 = digitalRead(IR_L2);
  int L1 = digitalRead(IR_L1);
  int C  = digitalRead(IR_C);
  int R1 = digitalRead(IR_R1);
  int R2 = digitalRead(IR_R2);

  bool looksLikeJunction = (L2 == LOW && C == LOW && R2 == LOW);
  if (looksLikeJunction) junctionCounter++;
  else                   junctionCounter = 0;

  if (junctionCounter >= JUNCTION_CONFIRM) {
    setSpeed(BASE_SPEED, BASE_SPEED);
    forward();
    pidLastError   = 0;
    pidIntegral    = 0;
    filteredError  = 0;
    lastDirection  = 0;
    lineLostSince  = 0;
    if (debugMode && millis() - lastDebugTime > 300) {
      lastDebugTime = millis();
      Serial.println("[PID] Intersection confirmed - straight");
    }
    return;
  }

  bool anyLine = (L2==LOW || L1==LOW || C==LOW || R1==LOW || R2==LOW);
  if (!anyLine) {
    handleLineLost();
    return;
  }

  lineLostSince = 0;

  float weightedSum = 0.0;
  int   activeCount = 0;

  if (L2 == LOW) { weightedSum += -2.0; activeCount++; }
  if (L1 == LOW) { weightedSum += -1.0; activeCount++; }
  if (C  == LOW) { weightedSum +=  0.0; activeCount++; }
  if (R1 == LOW) { weightedSum += +1.0; activeCount++; }
  if (R2 == LOW) { weightedSum += +2.0; activeCount++; }

  float rawError = weightedSum / activeCount;

  filteredError = (ERROR_ALPHA * rawError) + ((1.0f - ERROR_ALPHA) * filteredError);
  float error = filteredError;

  if (error > DIRECTION_HOLD_TH)       lastDirection = 1;
  else if (error < -DIRECTION_HOLD_TH) lastDirection = -1;

  unsigned long now = millis();
  float dt = (pidLastTime == 0) ? PID_REF_DT : (now - pidLastTime) / 1000.0f;
  dt = constrain(dt, 0.005f, 0.2f);
  pidLastTime = now;

  float derivative = (error - pidLastError) * (PID_REF_DT / dt);

  pidIntegral += error * (dt / PID_REF_DT);
  pidIntegral  = constrain(pidIntegral, -150.0, 150.0);

  float correction = (Kp * error) + (Ki * pidIntegral) + (Kd * derivative);
  pidLastError = error;

  float absErr = fabs(error);
  int dynamicBase;
  if (absErr < STRAIGHT_ERR_TH) {
    dynamicBase = STRAIGHT_SPEED;
  } else if (absErr > SHARP_ERR_TH) {
    dynamicBase = SHARP_TURN_SPEED;
  } else {
    float ratio = (absErr - STRAIGHT_ERR_TH) / (SHARP_ERR_TH - STRAIGHT_ERR_TH);
    dynamicBase = STRAIGHT_SPEED - (int)(ratio * (STRAIGHT_SPEED - SHARP_TURN_SPEED));
  }

  int leftSpeed  = constrain(dynamicBase + (int)correction, MIN_SPEED, MAX_SPEED);
  int rightSpeed = constrain(dynamicBase - (int)correction, MIN_SPEED, MAX_SPEED);

  setSpeed(leftSpeed, rightSpeed);
  forward();

  if (debugMode && millis() - lastDebugTime > 200) {
    lastDebugTime = millis();
    Serial.print("[IR] L2:"); Serial.print(L2);
    Serial.print(" L1:");     Serial.print(L1);
    Serial.print(" C:");      Serial.print(C);
    Serial.print(" R1:");     Serial.print(R1);
    Serial.print(" R2:");     Serial.print(R2);
    Serial.print(" | raw:");  Serial.print(rawError, 2);
    Serial.print(" filt:");   Serial.print(error, 2);
    Serial.print(" dt:");     Serial.print(dt, 3);
    Serial.print(" cor:");    Serial.print(correction, 1);
    Serial.print(" base:");   Serial.print(dynamicBase);
    Serial.print(" L:");      Serial.print(leftSpeed);
    Serial.print(" R:");      Serial.println(rightSpeed);
  }
}

// ===== Web Dashboard =====
void handleRoot() {
  int    rainVal  = analogRead(RAIN);
  float  dist     = lastDistance;
  String tempStr  = (cachedTemp == 0) ? "Warming up" : String(cachedTemp) + " C";
  String humStr   = (cachedHum  == 0) ? "Warming up" : String(cachedHum)  + " %";
  String stateStr = (state == LINE_FOLLOW)   ? "Line Follow" :
                    (state == OBSTACLE_STOP) ? "Obstacle Stop" : "Spraying";

  String page = "<html><head><meta http-equiv='refresh' content='2'>";
  page += "<style>body{font-family:Arial;padding:20px;background:#f5f5f5;}h2{color:#2e7d32;}p{font-size:18px;}</style></head><body>";
  page += "<h2>ESP32 Robot Dashboard</h2>";
  page += "<p><b>Temperature:</b> " + tempStr + "</p>";
  page += "<p><b>Humidity:</b> "    + humStr  + "</p>";
  page += "<p><b>Rain Level:</b> "  + String(rainVal) + "</p>";
  page += "<p><b>Distance:</b> "    + String(dist)    + " cm</p>";
  page += "<p><b>State:</b> "       + stateStr + "</p>";
  page += "<p><b>Pump:</b> "        + String(pumpActive ? "ON" : "OFF") + "</p>";
  page += "<p><b>Plant Signal:</b> "+ String(plantDetected ? "Received" : "Waiting") + "</p>";
  page += "<p><b>PID:</b> Kp=" + String(Kp) + " Ki=" + String(Ki) + " Kd=" + String(Kd) + "</p>";
  page += "<p><b>Error (filtered):</b> " + String(filteredError) + "</p>";
  page += "</body></html>";
  server.send(200, "text/html", page);
}

// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(PUMP,OUTPUT); pinMode(TRIG,OUTPUT); pinMode(BUZZER,OUTPUT);

  pinMode(ECHO,INPUT); pinMode(RAIN,INPUT);
  pinMode(IR_L2,INPUT); pinMode(IR_L1,INPUT); pinMode(IR_C,INPUT);
  pinMode(IR_R1,INPUT); pinMode(IR_R2,INPUT);

  // ← التعديل الأساسي: PUMP_OFF = HIGH عشان الريلاي Active LOW يفضل مطفي
  digitalWrite(PUMP,   PUMP_OFF);
  digitalWrite(BUZZER, LOW);
  digitalWrite(IN1,LOW); digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW); digitalWrite(IN4,LOW);
  digitalWrite(TRIG,LOW);

  state          = LINE_FOLLOW;
  pumpActive     = false;
  plantDetected  = false;
  sprayStart     = 0;
  sprayElapsed   = 0;
  lastDistance   = 400.0;
  lastDirection  = 0;
  lineLostSince  = 0;
  pidLastError   = 0;
  pidIntegral    = 0;
  pidLastTime    = 0;
  filteredError  = 0;
  junctionCounter = 0;

  setupPWM();
  dht.begin();

  delay(2000);
  cachedTemp = dht.readTemperature();
  cachedHum  = dht.readHumidity();
  if (isnan(cachedTemp)) cachedTemp = 0;
  if (isnan(cachedHum))  cachedHum  = 0;
  lastDHTRead = millis();

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 20) {
    delay(500); Serial.print("."); tries++;
  }
  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println("\nWiFi Connected: " + WiFi.localIP().toString());
    server.on("/", handleRoot);
    server.begin();
  } else {
    Serial.println("\nWiFi Failed - Standalone mode");
  }

  Serial.println("=== Robot Ready (PID Mode - Improved) ===");
  Serial.print("Kp="); Serial.print(Kp);
  Serial.print(" Ki="); Serial.print(Ki);
  Serial.print(" Kd="); Serial.println(Kd);
}

// ============================================================
void loop() {

  // ----- WiFi Reconnect -----
  if (wifiConnected) {
    if (WiFi.status() == WL_CONNECTED) {
      server.handleClient();
    } else {
      wifiConnected = false;
      WiFi.reconnect();
      Serial.println("[WiFi] Reconnecting...");
    }
  } else if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    Serial.println("[WiFi] Reconnected: " + WiFi.localIP().toString());
  }

  // ----- DHT Cache (كل 2 ثانية) -----
  if (millis() - lastDHTRead > 2000) {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) cachedTemp = t;
    if (!isnan(h)) cachedHum  = h;
    lastDHTRead = millis();
  }

  // ----- Serial Read (DETECTED من Raspberry) -----
  static String serialBuffer = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      serialBuffer.trim();
      if (serialBuffer == "DETECTED") {
        if (state == LINE_FOLLOW) {
          plantDetected = true;
          Serial.println("[SERIAL] Plant signal received");
        } else {
          Serial.println("[SERIAL] Plant signal ignored (busy)");
        }
      }
      serialBuffer = "";
    } else {
      serialBuffer += c;
    }
  }

  // ----- Ultrasonic كل 60ms -----
  if (millis() - lastUltrasonicRead > ULTRASONIC_INTERVAL) {
    lastDistance = getDistance();
    lastUltrasonicRead = millis();
  }
  float distance = lastDistance;

  // Debug المسافة كل 500ms
  if (debugMode && millis() - lastDistDebug > 500) {
    lastDistDebug = millis();
    Serial.print("[ULTRASONIC] "); Serial.print(distance); Serial.println(" cm");
  }

  // ----- فيه عائق؟ -----
  if (distance < OBSTACLE_CM) {
    if (state == SPRAYING) {
      sprayElapsed += (millis() - sprayStart);
      stopPump();
      Serial.println("[PUMP] Paused - obstacle during spray");
    }
    if (state != OBSTACLE_STOP) {
      state = OBSTACLE_STOP;
      stopMotors();
      pidIntegral  = 0;
      pidLastError = 0;
      digitalWrite(BUZZER, HIGH);
      Serial.println("[STATE] -> OBSTACLE_STOP");
    }
  }

  // ----- الطريق اتفتح؟ -----
  if (distance > CLEAR_CM && state == OBSTACLE_STOP) {
    digitalWrite(BUZZER, LOW);

    if (sprayElapsed > 0 && sprayElapsed < SPRAY_DURATION) {
      state = SPRAYING;
      sprayStart = millis();
      stopMotors();
      startPump();
      Serial.println("[STATE] -> Resuming SPRAYING");
    } else if (plantDetected) {
      plantDetected = false;
      state = SPRAYING;
      sprayStart   = millis();
      sprayElapsed = 0;
      stopMotors();
      startPump();
      Serial.println("[STATE] -> SPRAYING (was waiting)");
    } else {
      state = LINE_FOLLOW;
      sprayElapsed = 0;
      Serial.println("[STATE] -> LINE_FOLLOW");
    }
  }

  // ----- DETECTED جات ومفيش عائق -----
  if (plantDetected && state == LINE_FOLLOW) {
    plantDetected = false;
    state = SPRAYING;
    sprayStart   = millis();
    sprayElapsed = 0;
    stopMotors();
    startPump();
    Serial.println("[STATE] -> SPRAYING");
  }

  // ===== State Machine =====
  switch (state) {
    case LINE_FOLLOW:
      lineFollowPID();
    break;

    case OBSTACLE_STOP:
      stopMotors();
    break;

    case SPRAYING:
      stopMotors();
      if ((millis() - sprayStart) + sprayElapsed >= SPRAY_DURATION) {
        stopPump();
        state        = LINE_FOLLOW;
        sprayElapsed = 0;
        Serial.println("[STATE] Spray done -> LINE_FOLLOW");
      }
    break;
  }
}
