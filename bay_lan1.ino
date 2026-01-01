#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <Servo.h>
#include <Wire.h>
#include <MPU6050_tockn.h>

/* ====================================================================
 * CẤU HÌNH PHẦN CỨNG (V6 - DIAGNOSTIC)
 * ==================================================================== */
const char* ssid = "DRONE_V6_TEST"; 
const char* password = "12345678";

// CHÂN MOTOR
#define PIN_FL D1 
#define PIN_FR D2 
#define PIN_RR D5 
#define PIN_RL D6 

// CHÂN CẢM BIẾN (D3/D4)
#define SDA_PIN D3
#define SCL_PIN D4

#define MIN_THROTTLE 1000    
#define MAX_THROTTLE 1900    
#define IDLE_THROTTLE 1180

/* ====================================================================
 * BIẾN HỆ THỐNG
 * ==================================================================== */
ESP8266WebServer server(80);
MPU6050 mpu6050(Wire);
Servo mFL, mFR, mRR, mRL;

// Biến lưu tốc độ motor để hiển thị lên Web
int pwm_fl = 1000, pwm_fr = 1000, pwm_rl = 1000, pwm_rr = 1000;

int throttle = 1000;
float targetPitch = 0, targetRoll = 0, targetYaw = 0;
float trimPitch = 0, trimRoll = 0;

bool isArmed = false;
unsigned long lastCmdTime = 0;
unsigned long prevTime = 0;
const int FAILSAFE_DELAY = 1500; 

// PID (Đã giảm Kp xuống 0.8 cho mượt hơn)
float Kp = 0.8; float Ki = 0.02; float Kd = 1.0;  
float pitchPID, rollPID, yawPID;

float errorRoll, errorPitch, errorYaw; 
float prevErrorRoll, prevErrorPitch;
float integralRoll = 0, integralPitch = 0;

/* ====================================================================
 * GIAO DIỆN WEB (CÓ THANH MOTOR)
 * ==================================================================== */
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <meta charset="utf-8">
  <title>DRONE V6 DIAGNOSTIC</title>
  <style>
    body { font-family: monospace; background: #111; color: #fff; text-align: center; margin: 0; user-select: none; }
    .container { display: flex; flex-direction: column; height: 98vh; justify-content: space-evenly; }
    .row { display: flex; justify-content: center; gap: 5px; }
    button { border: none; border-radius: 5px; color: white; font-weight: bold; cursor: pointer; touch-action: manipulation;}
    button:active { opacity: 0.7; transform: scale(0.95); }
    
    .btn-stop { background: #d32f2f; width: 90%; height: 50px; font-size: 18px; }
    .btn-calib { background: #0288d1; width: 90%; height: 35px; color: #fff; }
    .btn-arm { background: #f57c00; width: 60%; height: 50px; font-size: 18px; }
    
    .btn-ctrl { width: 60px; height: 60px; background: #1976d2; font-size: 24px; }
    .btn-th { width: 70px; height: 70px; background: #388e3c; }
    .btn-yaw { width: 50px; height: 50px; background: #7b1fa2; font-size: 18px;}
    .btn-trim { width: 40px; height: 40px; background: #444; font-size: 12px; border: 1px solid #666;}

    /* BẢNG MOTOR */
    .motor-panel { background: #222; padding: 5px; margin: 5px 10px; border-radius: 5px; border: 1px solid #444; text-align: left; font-size: 10px;}
    .bar-container { display: flex; align-items: center; margin-bottom: 2px; }
    .lbl { width: 25px; }
    .bar-bg { flex-grow: 1; background: #333; height: 8px; margin-left: 5px; }
    .bar-fill { height: 100%; background: #0f0; width: 0%; transition: width 0.3s; }

    #telemetry { font-size: 14px; color: #0f0; margin-bottom: 5px; }
    #status { font-size: 12px; color: #aaa; margin-bottom:5px; }
    #trim-val { font-size: 12px; color: #ffeb3b; margin-top: 5px;}
  </style>
</head>
<body>
  <div class="container">
    <div id="status">Đang kết nối...</div>
    <div id="telemetry">GÓC: -- | --</div>

    <div class="motor-panel">
      <div class="bar-container"><div class="lbl">FL</div><div class="bar-bg"><div id="b-fl" class="bar-fill"></div></div><span id="t-fl">0</span></div>
      <div class="bar-container"><div class="lbl">FR</div><div class="bar-bg"><div id="b-fr" class="bar-fill"></div></div><span id="t-fr">0</span></div>
      <div class="bar-container"><div class="lbl">RL</div><div class="bar-bg"><div id="b-rl" class="bar-fill"></div></div><span id="t-rl">0</span></div>
      <div class="bar-container"><div class="lbl">RR</div><div class="bar-bg"><div id="b-rr" class="bar-fill"></div></div><span id="t-rr">0</span></div>
    </div>

    <button class="btn-stop" onclick="cmd('kill')">⛔ STOP / DISARM</button>
    <button class="btn-calib" onclick="cmd('calib')">⚖ CÂN BẰNG</button>

    <div style="border:1px dashed #444; padding:2px; margin:2px;">
      <div style="font-size:10px; color:#aaa">TRIM</div>
      <div class="row"> 
        <button class="btn-trim" onclick="cmd('trim_r_left')">◀</button>
        <div style="display:flex; flex-direction:column">
           <button class="btn-trim" onclick="cmd('trim_p_up')">▲</button>
           <span id="trim-val">0|0</span>
           <button class="btn-trim" onclick="cmd('trim_p_down')">▼</button>
        </div>
        <button class="btn-trim" onclick="cmd('trim_r_right')">▶</button>
      </div>
    </div>

    <div class="row">
       <div style="display:flex; flex-direction:column; gap:5px; align-items:center;">
          <button class="btn-th" onclick="cmd('th_up')">TH+</button>
          <div class="row">
             <button class="btn-yaw" onclick="cmd('yaw_l')">↺</button>
             <button class="btn-yaw" onclick="cmd('yaw_r')">↻</button>
          </div>
          <button class="btn-th" style="background:#d32f2f" onclick="cmd('th_down')">TH-</button>
       </div>

       <div style="display:flex; flex-direction:column; gap:5px; align-items:center; margin-left:10px;">
          <button class="btn-ctrl" onclick="cmd('p_fwd')">▲</button>
          <div class="row">
            <button class="btn-ctrl" onclick="cmd('r_left')">◀</button>
            <button class="btn-ctrl" onclick="cmd('r_right')">▶</button>
          </div>
          <button class="btn-ctrl" onclick="cmd('p_back')">▼</button>
       </div>
    </div>
    
    <button class="btn-arm" onclick="cmd('arm')">MỞ KHÓA</button>
  </div>

  <script>
    // Cập nhật thông số mỗi 300ms (Không quá nhanh để đỡ lag)
    setInterval(() => { 
        fetch('/telemetry')
        .then(res => res.json())
        .then(data => { 
            // Cập nhật Góc
            document.getElementById('telemetry').innerText = "P: " + data.p + " | R: " + data.r;
            
            // Hàm vẽ thanh motor (0-100%)
            function setBar(id, val, txtId) {
                var pct = ((val - 1000) / 10.0); 
                if(pct < 0) pct = 0; if(pct > 100) pct = 100;
                document.getElementById(id).style.width = pct + "%";
                document.getElementById(txtId).innerText = val;
            }
            setBar('b-fl', data.m1, 't-fl');
            setBar('b-fr', data.m2, 't-fr');
            setBar('b-rl', data.m3, 't-rl');
            setBar('b-rr', data.m4, 't-rr');
        })
        .catch(err => { }); 
    }, 300);
    
    function cmd(act) { 
        fetch("/cmd?val=" + act).then(res => res.text()).then(text => {
            if(text.includes("T:")) document.getElementById('trim-val').innerText = text;
            else {
                var st = document.getElementById('status');
                st.innerText = text;
                if(text.includes("ARMED")) st.style.color = "#0f0";
                else st.style.color = "#fff";
            }
        }); 
    }
  </script>
</body></html>
)rawliteral";

/* ====================================================================
 * LOGIC CHÍNH
 * ==================================================================== */
void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN); 
  mpu6050.begin(); 
  
  mFL.attach(PIN_FL); mFR.attach(PIN_FR); mRR.attach(PIN_RR); mRL.attach(PIN_RL);
  stopMotors(); 

  WiFi.softAP(ssid, password);
  
  server.on("/", [](){ server.send(200, "text/html", index_html); });
  server.on("/cmd", handleCommand);
  server.on("/telemetry", handleTelemetry); // API mới trả về JSON
  
  server.begin();
  lastCmdTime = millis();
}

void loop() {
  server.handleClient(); 
  mpu6050.update(); 

  if (isArmed) {
    unsigned long now = millis();
    if (now - lastCmdTime > FAILSAFE_DELAY) { softLanding(); }
    else if (abs(mpu6050.getAngleX()) > 60 || abs(mpu6050.getAngleY()) > 60) {
      isArmed = false; stopMotors();
    }
    else { computePID(); mixMotors(); }
  } else {
    stopMotors(); resetPIDVariables();
  }
  delay(0); 
}

// Gửi dữ liệu JSON về Web để vẽ thanh Motor
void handleTelemetry() {
  lastCmdTime = millis(); 
  // Tạo chuỗi JSON thủ công: {"p":1.2, "r":-0.5, "m1":1100, ...}
  String json = "{";
  json += "\"p\":" + String(mpu6050.getAngleX(), 1) + ",";
  json += "\"r\":" + String(mpu6050.getAngleY(), 1) + ",";
  json += "\"m1\":" + String(pwm_fl) + ",";
  json += "\"m2\":" + String(pwm_fr) + ",";
  json += "\"m3\":" + String(pwm_rl) + ",";
  json += "\"m4\":" + String(pwm_rr);
  json += "}";
  server.send(200, "application/json", json);
}

void handleCommand() {
  lastCmdTime = millis();
  String val = server.arg("val");
  String msg = "OK";

  if (val == "calib") {
     if(isArmed) msg = "❌ Tắt máy trước!";
     else {
       mpu6050.calcGyroOffsets(true);
       trimPitch = 0; trimRoll = 0; 
       msg = "✅ Đã Reset!";
     }
  }
  else if (val == "arm") { isArmed = true; throttle = IDLE_THROTTLE; msg = "🔓 ARMED"; }
  else if (val == "kill") { isArmed = false; stopMotors(); msg = "⛔ ĐÃ NGẮT"; }
  
  else if (val == "th_up") throttle = constrain(throttle + 50, MIN_THROTTLE, MAX_THROTTLE);
  else if (val == "th_down") throttle = constrain(throttle - 50, MIN_THROTTLE, MAX_THROTTLE);

  else if (val == "p_fwd") targetPitch = -5.0;  
  else if (val == "p_back") targetPitch = 5.0;  
  else if (val == "r_left") targetRoll = -5.0;  
  else if (val == "r_right") targetRoll = 5.0;  
  else if (val == "yaw_l") targetYaw -= 10;     
  else if (val == "yaw_r") targetYaw += 10;

  else if (val == "trim_p_up") trimPitch -= 1.0;   
  else if (val == "trim_p_down") trimPitch += 1.0; 
  else if (val == "trim_r_left") trimRoll -= 1.0;  
  else if (val == "trim_r_right") trimRoll += 1.0; 

  if (val.startsWith("trim")) msg = "T: P" + String(trimPitch, 0) + "|R" + String(trimRoll, 0);

  server.send(200, "text/plain", msg);
}

void computePID() {
  unsigned long now = millis();
  float dt = (now - prevTime) / 1000.0;
  prevTime = now;
  if(dt > 0.05) dt = 0.004; 

  float pitchInput = mpu6050.getAngleX();
  float rollInput = mpu6050.getAngleY();
  float yawInput = mpu6050.getGyroZ(); 

  float totalTargetPitch = targetPitch + trimPitch;
  float totalTargetRoll = targetRoll + trimRoll;

  errorPitch = totalTargetPitch - pitchInput;
  errorRoll = totalTargetRoll - rollInput;
  errorYaw = targetYaw - yawInput;

  integralPitch = constrain(integralPitch + (errorPitch * Ki * dt), -20, 20);
  integralRoll = constrain(integralRoll + (errorRoll * Ki * dt), -20, 20);

  float dPitch = (errorPitch - prevErrorPitch);
  float dRoll = (errorRoll - prevErrorRoll);

  pitchPID = (Kp * errorPitch) + integralPitch + (Kd * dPitch);
  rollPID = (Kp * errorRoll) + integralRoll + (Kd * dRoll);
  yawPID = (Kp * errorYaw); 

  prevErrorPitch = errorPitch;
  prevErrorRoll = errorRoll;

  targetPitch = targetPitch * 0.95; 
  targetRoll = targetRoll * 0.95;
}

void mixMotors() {
  // Tính toán lực
  int fl = throttle + rollPID + pitchPID + yawPID;
  int fr = throttle - rollPID + pitchPID - yawPID;
  int rl = throttle + rollPID - pitchPID - yawPID;
  int rr = throttle - rollPID - pitchPID + yawPID;

  // Giới hạn
  pwm_fl = constrain(fl, MIN_THROTTLE, MAX_THROTTLE);
  pwm_fr = constrain(fr, MIN_THROTTLE, MAX_THROTTLE);
  pwm_rl = constrain(rl, MIN_THROTTLE, MAX_THROTTLE);
  pwm_rr = constrain(rr, MIN_THROTTLE, MAX_THROTTLE);

  // Xuất ra motor
  mFL.writeMicroseconds(pwm_fl);
  mFR.writeMicroseconds(pwm_fr);
  mRL.writeMicroseconds(pwm_rl);
  mRR.writeMicroseconds(pwm_rr);
}

void stopMotors() {
  pwm_fl = 1000; pwm_fr = 1000; pwm_rl = 1000; pwm_rr = 1000;
  mFL.writeMicroseconds(1000); mFR.writeMicroseconds(1000);
  mRL.writeMicroseconds(1000); mRR.writeMicroseconds(1000);
}

void softLanding() {
  if (throttle > MIN_THROTTLE) throttle -= 3; 
  else { throttle = MIN_THROTTLE; isArmed = false; }
}

void resetPIDVariables() {
  prevErrorRoll = 0; prevErrorPitch = 0;
  integralRoll = 0; integralPitch = 0;
  targetPitch = 0; targetRoll = 0; targetYaw = 0;
}