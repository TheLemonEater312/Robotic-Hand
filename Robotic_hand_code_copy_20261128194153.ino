#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>

// Set a unique password before uploading or publishing a working device.
const char* AP_NAME = "RoboticHand-ESP32";
const char* AP_PASSWORD = "CHANGE_THIS_1234";

// Pins from the current Robotic Hand design. Confirm against latest PCB.
constexpr uint8_t PIN_SHOULDER = 4;
constexpr uint8_t PIN_ELBOW    = 5;
constexpr uint8_t PIN_GRIPPER  = 6;
constexpr uint8_t PIN_IN1 = 7;
constexpr uint8_t PIN_IN2 = 8;
constexpr uint8_t PIN_IN3 = 9;
constexpr uint8_t PIN_IN4 = 10;

// Conservative STARTING range; must be calibrated for real mechanisms.
constexpr int SERVO_MIN = 60;
constexpr int SERVO_MAX = 120;
constexpr long BASE_MIN = -256; // provisional limits, relative to boot position
constexpr long BASE_MAX =  256;
constexpr long BASE_STEP = 32;

Servo shoulder;
Servo elbow;
Servo gripper;
Servo* const servos[] = {&shoulder, &elbow, &gripper};
WebServer server(80);

// 28BYJ-48 half-step order for a conventional ULN2003 wiring:
// IN1, IN3, IN2, IN4 (the middle two are deliberately swapped).
AccelStepper baseMotor(
  AccelStepper::HALF4WIRE, PIN_IN1, PIN_IN3, PIN_IN2, PIN_IN4);

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Robotic Hand</title>
  <style>
    body {font:16px system-ui, sans-serif; background:#101827; color:#f7fafc;
          max-width:520px; margin:28px auto; padding:0 18px;}
    h1 {font-size:1.7rem;}
    .card {background:#1d2a3a; border-radius:14px; padding:20px; margin:14px 0;}
    label {display:flex; justify-content:space-between; margin-bottom:14px;}
    input[type=range] {width:100%; accent-color:#54c2ee;}
    button {font:inherit; padding:12px 18px; margin:5px; border:0; border-radius:9px;
            background:#54c2ee; color:#061827; cursor:pointer;}
    .hint {font-size:.85rem; color:#a5bbcf; line-height:1.5;}
  </style>
</head>
<body>
  <h1>Robotic Hand</h1>
  <p class="hint">Local Wi-Fi prototype. First test motors with the arm unloaded.</p>
  <div class="card">
    <label>Shoulder <output id="v0">90</output>°</label>
    <input aria-label="Shoulder" type="range" min="60" max="120" value="90"
           onchange="servo(0,this.value)" oninput="v0.value=this.value">
  </div>
  <div class="card">
    <label>Elbow <output id="v1">90</output>°</label>
    <input aria-label="Elbow" type="range" min="60" max="120" value="90"
           onchange="servo(1,this.value)" oninput="v1.value=this.value">
  </div>
  <div class="card">
    <label>Gripper <output id="v2">90</output>°</label>
    <input aria-label="Gripper" type="range" min="60" max="120" value="90"
           onchange="servo(2,this.value)" oninput="v2.value=this.value">
  </div>
  <div class="card">
    <p>Base rotation (relative steps)</p>
    <button onclick="base(-32)">◀ Left</button>
    <button onclick="base(32)">Right ▶</button>
    <button onclick="fetch('/stop')">Stop base</button>
    <p class="hint">No homing sensor: software does not know the real base angle.</p>
  </div>
  <p class="hint" id="status">Connect to the ESP32-S3 access point.</p>
  <script>
    async function request(url) {
      try {
        const r = await fetch(url, {cache:'no-store'});
        document.getElementById('status').textContent = await r.text();
      } catch (e) {
        document.getElementById('status').textContent = 'Connection failed';
      }
    }
    function servo(joint, angle) {
      request('/servo?joint=' + joint + '&angle=' + angle);
    }
    function base(steps) { request('/base?steps=' + steps); }
  </script>
</body>
</html>
)HTML";

void reply(const String& message, int status = 200) {
  server.send(status, "text/plain; charset=utf-8", message);
}

void handleServo() {
  if (!server.hasArg("joint") || !server.hasArg("angle")) {
    reply("Missing joint or angle", 400);
    return;
  }
  const int joint = server.arg("joint").toInt();
  const int angle = server.arg("angle").toInt();
  if (joint < 0 || joint > 2 || angle < SERVO_MIN || angle > SERVO_MAX) {
    reply("Servo command outside permitted range", 400);
    return;
  }
  servos[joint]->write(angle);
  reply("Servo " + String(joint) + " = " + String(angle) + " degrees");
}

void handleBase() {
  if (!server.hasArg("steps")) {
    reply("Missing steps", 400);
    return;
  }
  const long requested = server.arg("steps").toInt();
  if (requested != -BASE_STEP && requested != BASE_STEP) {
    reply("Invalid base step request", 400);
    return;
  }
  const long destination = baseMotor.targetPosition() + requested;
  if (destination < BASE_MIN || destination > BASE_MAX) {
    reply("Base software limit reached", 400);
    return;
  }
  baseMotor.moveTo(destination);
  reply("Base target = " + String(destination) + " half-steps");
}

void setup() {
  Serial.begin(115200);

  shoulder.setPeriodHertz(50);
  elbow.setPeriodHertz(50);
  gripper.setPeriodHertz(50);
  shoulder.attach(PIN_SHOULDER, 1000, 2000);
  elbow.attach(PIN_ELBOW, 1000, 2000);
  gripper.attach(PIN_GRIPPER, 1000, 2000);
  // The servos may physically move to the midpoint at power-up.
  shoulder.write(90);
  elbow.write(90);
  gripper.write(90);

  baseMotor.setMaxSpeed(220); // half-steps per second
  baseMotor.setAcceleration(90);
  baseMotor.setCurrentPosition(0); // NOT a real homing operation

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_NAME, AP_PASSWORD)) {
    Serial.println("Unable to start Wi-Fi access point");
  } else {
    Serial.print("Wi-Fi AP: ");
    Serial.println(AP_NAME);
    Serial.print("Open: http://");
    Serial.println(WiFi.softAPIP());
  }

  server.on("/", HTTP_GET, []() {server.send_P(200, "text/html", INDEX_HTML);});
  server.on("/servo", HTTP_GET, handleServo);
  server.on("/base", HTTP_GET, handleBase);
  server.on("/stop", HTTP_GET, []() {
    baseMotor.stop(); // controlled deceleration; not an emergency stop
    reply("Base decelerating to a stop");
  });
  server.onNotFound([]() {reply("Page not found", 404);});
  server.begin();
}

void loop() {
  server.handleClient();
  baseMotor.run(); // must run often; do not use delay() here
}
