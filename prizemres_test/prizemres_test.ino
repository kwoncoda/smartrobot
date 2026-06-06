void setup() {
  Serial.begin(115200);
}

void loop() {
  if (Serial.available()) {
    String msg = Serial.readStringUntil('\n');
    msg.trim();

    Serial.print("UNO_RECEIVED:");
    Serial.println(msg);

    if (msg == "CMD:STOP") {
      Serial.println("OK:STOP");
    }
  }
}