#include <Arduino.h>
#include <droneDetectionRF.h>

int sweepCount = 0;

void setup() {
  Serial.begin(115200);
  StmSerial.begin(115200, SERIAL_8N1, STM_RX, STM_TX);
  delay(800);

  buildWifiMask();

  pinMode(LORA_AUX, INPUT);
  Serial2.begin(9600, SERIAL_8N1, LORA_RX, LORA_TX);
  waitAuxIdle(1500);
  delay(150);

  String entry = sendCmdRaw("+++", 500, false);
  if (entry.indexOf("Entry AT") < 0) {
    Serial.println("[fatal] Could not enter AT mode. Check DX-LR42 wiring.");
    StmSerial.println("ERR,LORA_INIT_FAIL");
    while (true) delay(1000);
  }

  calibrateBaseline();
}

void loop() {
  sweepCount++;
  runDetectionSweep(sweepCount);
  delay(100);
}