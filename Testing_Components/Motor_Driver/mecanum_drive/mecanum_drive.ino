// ═══════════════════════════════════════════════════════════════
//  Mecanum Drive Controller — ESP32-S3
//  4-wheel holonomic robot with L298N drivers
//  Commands via Serial (115200 baud)
// ═══════════════════════════════════════════════════════════════

// ─── PIN DEFINITIONS ──────────────────────────────────────────
// Front-Left motor
#define FL_ENA   4
#define FL_IN1   5
#define FL_IN2   6

// Front-Right motor
#define FR_ENB   7
#define FR_IN3   16
#define FR_IN4   15

// Rear-Left motor
#define RL_ENA   14
#define RL_IN1   12
#define RL_IN2   13

// Rear-Right motor
#define RR_ENB   3
#define RR_IN3   9
#define RR_IN4   46

// ─── LEDC PWM CONFIG ──────────────────────────────────────────
// Core 3.x API: ledcAttach(pin, freq, resolution) — no channel arg
#define PWM_FREQ      1000    // 1 kHz — good for L298N
#define PWM_RES       8       // 8-bit: 0–255
// Channel numbers kept in struct for reference only (not used in 3.x API)
#define CH_FL         0
#define CH_FR         1
#define CH_RL         2
#define CH_RR         3

// ─── GLOBALS ──────────────────────────────────────────────────
int  speedDuty = 180;         // default ~70% duty (0–255)
char lastCmd   = 's';         // last movement command

// ─── MOTOR STRUCT ─────────────────────────────────────────────
struct Motor {
  const char* name;
  int         enPin;
  int         in1Pin;
  int         in2Pin;
  int         pwmChannel;
  int         currentPWM;     // actual sent value
  bool        fwd;            // direction flag
};

Motor motors[4] = {
  { "FL", FL_ENA, FL_IN1, FL_IN2, CH_FL, 0, true },
  { "FR", FR_ENB, FR_IN3, FR_IN4, CH_FR, 0, true },
  { "RL", RL_ENA, RL_IN1, RL_IN2, CH_RL, 0, true },
  { "RR", RR_ENB, RR_IN3, RR_IN4, CH_RR, 0, true },
};

// ─── SETUP ────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  for (int i = 0; i < 4; i++) {
    Motor& m = motors[i];
    pinMode(m.in1Pin, OUTPUT);
    pinMode(m.in2Pin, OUTPUT);
    // Core 3.x: ledcAttach(pin, freq, resolution) — auto-assigns channel
    ledcAttach(m.enPin, PWM_FREQ, PWM_RES);
    stopMotor(m);
  }

  printBanner();
}

// ─── MAIN LOOP ────────────────────────────────────────────────
void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    handleCommand(c);
  }
}

// ─── COMMAND HANDLER ──────────────────────────────────────────
//
//  Movement:           Speed:
//    w = forward         1–9 = set speed 28–255
//    s = stop            + = increase by 20
//    x = backward        - = decrease by 20
//    a = strafe left
//    d = strafe right
//    q = diagonal FL     (front-left)
//    e = diagonal FR     (front-right)
//    z = diagonal RL     (rear-left)
//    c = diagonal RR     (rear-right)
//    r = rotate CW
//    f = rotate CCW
//
void handleCommand(char c) {
  switch (c) {
    // ── Movement ──────────────────────────────
    case 'w': case 'W': forward();         lastCmd = 'w'; break;
    case 'x': case 'X': backward();        lastCmd = 'x'; break;
    case 'a': case 'A': strafeLeft();      lastCmd = 'a'; break;
    case 'd': case 'D': strafeRight();     lastCmd = 'd'; break;
    case 'q': case 'Q': diagFrontLeft();   lastCmd = 'q'; break;
    case 'e': case 'E': diagFrontRight();  lastCmd = 'e'; break;
    case 'z': case 'Z': diagRearLeft();    lastCmd = 'z'; break;
    case 'c': case 'C': diagRearRight();   lastCmd = 'c'; break;
    case 'r': case 'R': rotateCW();        lastCmd = 'r'; break;
    case 'f': case 'F': rotateCCW();       lastCmd = 'f'; break;
    case 's': case 'S': stopAll();         lastCmd = 's'; break;

    // ── Speed control ─────────────────────────
    case '1': setSpeed(28);  break;   // ~11%
    case '2': setSpeed(57);  break;   // ~22%
    case '3': setSpeed(85);  break;   // ~33%
    case '4': setSpeed(113); break;   // ~44%
    case '5': setSpeed(142); break;   // ~56%
    case '6': setSpeed(170); break;   // ~67%
    case '7': setSpeed(198); break;   // ~78%
    case '8': setSpeed(227); break;   // ~89%
    case '9': setSpeed(255); break;   // 100%
    case '+': setSpeed(min(255, speedDuty + 20)); break;
    case '-': setSpeed(max(0,   speedDuty - 20)); break;

    // ── Info ──────────────────────────────────
    case '?': case 'h': case 'H': printHelp(); break;

    default: break;
  }
}

// ─── SPEED ────────────────────────────────────────────────────
void setSpeed(int duty) {
  speedDuty = duty;
  Serial.printf("[SPEED] Duty = %d / 255  (%.0f%%)\n",
                speedDuty, speedDuty / 255.0f * 100);
  // re-apply current movement at new speed
  handleCommand(lastCmd);
}

// ─── MOTOR PRIMITIVES ─────────────────────────────────────────
void driveMotor(Motor& m, bool forward, int duty) {
  m.fwd        = forward;
  m.currentPWM = duty;

  if (duty == 0) {
    digitalWrite(m.in1Pin, LOW);
    digitalWrite(m.in2Pin, LOW);
    ledcWrite(m.enPin, 0);   // core 3.x: write to pin, not channel
    return;
  }

  if (forward) {
    digitalWrite(m.in1Pin, HIGH);
    digitalWrite(m.in2Pin, LOW);
  } else {
    digitalWrite(m.in1Pin, LOW);
    digitalWrite(m.in2Pin, HIGH);
  }
  ledcWrite(m.enPin, duty);  // core 3.x: write to pin, not channel
}

void stopMotor(Motor& m) {
  driveMotor(m, true, 0);
}

// ─── MOVEMENT FUNCTIONS ───────────────────────────────────────
//  Mecanum wheel convention (viewed from above):
//
//      FL (/)   FR (\)
//      RL (\)   RR (/)
//
//  Forward:      all FWD
//  Backward:     all REV
//  Strafe L:     FL REV, FR FWD, RL FWD, RR REV
//  Strafe R:     FL FWD, FR REV, RL REV, RR FWD
//  Diag FL:      FL=0,  FR FWD, RL FWD, RR=0
//  Diag FR:      FL FWD, FR=0, RL=0,   RR FWD
//  Diag RL:      FL FWD(rev ok), FR=0, RL=0, RR FWD(rev) → see below
//  Rotate CW:    FL FWD, FR REV, RL FWD, RR REV
//  Rotate CCW:   FL REV, FR FWD, RL REV, RR FWD

#define SP speedDuty

void forward() {
  driveMotor(motors[0], true,  SP);   // FL fwd
  driveMotor(motors[1], true,  SP);   // FR fwd
  driveMotor(motors[2], true,  SP);   // RL fwd
  driveMotor(motors[3], true,  SP);   // RR fwd
  printStatus("FORWARD");
}

void backward() {
  driveMotor(motors[0], false, SP);
  driveMotor(motors[1], false, SP);
  driveMotor(motors[2], false, SP);
  driveMotor(motors[3], false, SP);
  printStatus("BACKWARD");
}

void strafeLeft() {
  driveMotor(motors[0], false, SP);   // FL rev
  driveMotor(motors[1], true,  SP);   // FR fwd
  driveMotor(motors[2], true,  SP);   // RL fwd
  driveMotor(motors[3], false, SP);   // RR rev
  printStatus("STRAFE LEFT");
}

void strafeRight() {
  driveMotor(motors[0], true,  SP);   // FL fwd
  driveMotor(motors[1], false, SP);   // FR rev
  driveMotor(motors[2], false, SP);   // RL rev
  driveMotor(motors[3], true,  SP);   // RR fwd
  printStatus("STRAFE RIGHT");
}

void diagFrontLeft() {
  driveMotor(motors[0], true,  0);    // FL idle
  driveMotor(motors[1], true,  SP);   // FR fwd
  driveMotor(motors[2], true,  SP);   // RL fwd
  driveMotor(motors[3], true,  0);    // RR idle
  printStatus("DIAGONAL FRONT-LEFT");
}

void diagFrontRight() {
  driveMotor(motors[0], true,  SP);   // FL fwd
  driveMotor(motors[1], true,  0);    // FR idle
  driveMotor(motors[2], true,  0);    // RL idle
  driveMotor(motors[3], true,  SP);   // RR fwd
  printStatus("DIAGONAL FRONT-RIGHT");
}

void diagRearLeft() {
  driveMotor(motors[0], true,  SP);   // FL fwd  (produces rear-left net)
  driveMotor(motors[1], true,  0);    // FR idle
  driveMotor(motors[2], true,  0);    // RL idle
  driveMotor(motors[3], false, SP);   // RR rev
  printStatus("DIAGONAL REAR-LEFT");
}

void diagRearRight() {
  driveMotor(motors[0], true,  0);    // FL idle
  driveMotor(motors[1], false, SP);   // FR rev
  driveMotor(motors[2], false, SP);   // RL rev  (wait — see note)
  driveMotor(motors[3], true,  0);    // RR idle
  printStatus("DIAGONAL REAR-RIGHT");
}

void rotateCW() {
  driveMotor(motors[0], true,  SP);   // FL fwd
  driveMotor(motors[1], false, SP);   // FR rev
  driveMotor(motors[2], true,  SP);   // RL fwd
  driveMotor(motors[3], false, SP);   // RR rev
  printStatus("ROTATE CW");
}

void rotateCCW() {
  driveMotor(motors[0], false, SP);   // FL rev
  driveMotor(motors[1], true,  SP);   // FR fwd
  driveMotor(motors[2], false, SP);   // RL rev
  driveMotor(motors[3], true,  SP);   // RR fwd
  printStatus("ROTATE CCW");
}

void stopAll() {
  for (int i = 0; i < 4; i++) stopMotor(motors[i]);
  printStatus("STOP");
}

// ─── SERIAL OUTPUT ────────────────────────────────────────────
void printStatus(const char* move) {
  Serial.printf("\n[CMD] %-20s  Speed=%d/255 (%.0f%%)\n",
                move, speedDuty, speedDuty / 255.0f * 100);
  Serial.println("  Motor   Dir   PWM  Duty%");
  Serial.println("  ─────   ───   ───  ─────");
  for (int i = 0; i < 4; i++) {
    Motor& m = motors[i];
    Serial.printf("  %-5s   %s    %3d  %.0f%%\n",
                  m.name,
                  m.currentPWM == 0 ? "IDL" : (m.fwd ? "FWD" : "REV"),
                  m.currentPWM,
                  m.currentPWM / 255.0f * 100);
  }
}

void printBanner() {
  Serial.println("\n╔════════════════════════════════════════╗");
  Serial.println("║   MECANUM DRIVE — ESP32-S3 READY      ║");
  Serial.println("╠════════════════════════════════════════╣");
  Serial.println("║  Movement      │  Speed                ║");
  Serial.println("║  w = forward   │  1-9 = set level      ║");
  Serial.println("║  x = backward  │  +/- = adjust ±20     ║");
  Serial.println("║  a = strafe L  │                       ║");
  Serial.println("║  d = strafe R  │  Diagonals:           ║");
  Serial.println("║  r = rotate CW │  q=FL  e=FR           ║");
  Serial.println("║  f = CCW       │  z=RL  c=RR           ║");
  Serial.println("║  s = STOP      │                       ║");
  Serial.println("╚════════════════════════════════════════╝");
  Serial.println("Type 'h' for help at any time.\n");
}

void printHelp() {
  printBanner();
}
