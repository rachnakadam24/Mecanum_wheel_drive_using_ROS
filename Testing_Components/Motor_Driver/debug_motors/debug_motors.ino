void setup() {
  pinMode(14, OUTPUT);  // RL_ENA — driven HIGH directly, no PWM
  pinMode(12, OUTPUT);  // RL_IN1
  pinMode(13,  OUTPUT);  // RL_IN2

  pinMode(3, OUTPUT);  // RL_ENA — driven HIGH directly, no PWM
  pinMode(9, OUTPUT);  // RL_IN1
  pinMode(46,  OUTPUT);  // RL_IN2

  digitalWrite(14, HIGH);  // full enable
  digitalWrite(12, HIGH);
  digitalWrite(13,  LOW);

  digitalWrite(3, HIGH);  // full enable
  digitalWrite(9, HIGH);
  digitalWrite(46,  LOW);
}
void loop() {}