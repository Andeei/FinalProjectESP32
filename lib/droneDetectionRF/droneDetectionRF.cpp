#include "droneDetectionRF.h"

HardwareSerial StmSerial(1);

int baselineRssi[TOTAL_CHANNELS];
uint8_t persistHits[TOTAL_CHANNELS];
bool wifiMasked[TOTAL_CHANNELS];
int sweepRssi[TOTAL_CHANNELS];

// ---- DX-LR42 Fast Helpers ------------------------------------------------

void waitAuxIdle(unsigned long timeoutMs) {
  unsigned long start = millis();
  while (digitalRead(LORA_AUX) == HIGH && (millis() - start < timeoutMs)) {
    delay(1);
  }
}

void flushSerial2() {
  while (Serial2.available()) {
    Serial2.read();
  }
}

String sendCmdRaw(const String &cmd, int waitMs, bool quiet) {
  flushSerial2();
  if (!quiet) {
    Serial.print(">> ");
    Serial.println(cmd);
  }
  Serial2.print(cmd + "\r\n");

  String reply = "";
  unsigned long start = millis();
  while (millis() - start < (unsigned long)waitMs) {
    while (Serial2.available()) {
      char c = (char)Serial2.read();
      reply += c;
      if (!quiet) Serial.write(c);
    }
    delay(1);
  }
  if (!quiet) Serial.println();
  return reply;
}

int parseErssi(const String &reply) {
  int idx = reply.indexOf("+ERSSI=");
  if (idx < 0) return 0x7FFFFFFF;
  String valStr = reply.substring(idx + 7);
  valStr.trim();
  return valStr.toInt();
}

bool tuneChannel(uint8_t ch) {
  if (ch >= TOTAL_CHANNELS) return false;

  char buf[24];
  snprintf(buf, sizeof(buf), "AT+CHANNEL%02X", ch);
  String reply = sendCmdRaw(buf, 250, true);

  // If AT+CHANNEL didn't return OK, re-enter AT mode and retry once
  if (reply.indexOf("OK") < 0) {
    sendCmdRaw("+++", 400, true);
    reply = sendCmdRaw(buf, 250, true);
    if (reply.indexOf("OK") < 0) return false;
  }

  // Proven reboot & settle sequence
  sendCmdRaw("AT+RESET", 500, true);
  waitAuxIdle(1000);
  delay(100);
  flushSerial2();

  // Re-enter AT mode
  String entry = sendCmdRaw("+++", 400, true);
  return entry.indexOf("Entry AT") >= 0;
}

int samplePeakErssi(uint8_t samples) {
  int maxRssi = -200;
  bool gotValid = false;

  for (uint8_t i = 0; i < samples; i++) {
    String reply = sendCmdRaw("AT+ERSSI", 200, true);
    int rssi = parseErssi(reply);
    if (rssi != 0x7FFFFFFF) {
      gotValid = true;
      if (rssi > maxRssi) {
        maxRssi = rssi;
      }
    }
    if (i + 1 < samples) {
      delay(8); // Short offset to catch asynchronous FHSS hops
    }
  }

  return gotValid ? maxRssi : 0x7FFFFFFF;
}

// ---- Wi-Fi Masking & Baseline Calibration --------------------------------

void buildWifiMask() {
  memset(wifiMasked, 0, sizeof(wifiMasked));

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);

  int n = WiFi.scanNetworks(false, true);
  Serial.printf("Found %d local Wi-Fi APs for spectrum masking:\n", n);

  for (int i = 0; i < n; i++) {
    int wifiCh = WiFi.channel(i);
    int rssi = WiFi.RSSI(i);
    if (wifiCh < 1 || wifiCh > 13 || rssi < -75) continue; // Only mask strong local APs

    int centerMhz = 2407 + (wifiCh * 5);
    for (uint8_t ch = 0; ch < TOTAL_CHANNELS; ch++) {
      int freqMhz = 2400 + (ch * 2);
      if (freqMhz <= 2404) continue; // Never mask 2400-2404 MHz (0x00..0x02)
      if (abs(freqMhz - centerMhz) <= 6) {
        wifiMasked[ch] = true;
      }
    }
  }

  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);
}

void calibrateBaseline() {
  Serial.println("Calibrating targeted 2.4 GHz baseline...");
  for (uint8_t ch = 0; ch < TOTAL_CHANNELS; ch++) {
    baselineRssi[ch] = -102;
    persistHits[ch] = 0;
  }

  for (uint8_t idx = 0; idx < NUM_SCAN_CHANNELS; idx++) {
    uint8_t ch = SCAN_CHANNELS[idx];
    if (wifiMasked[ch]) continue;

    if (!tuneChannel(ch)) continue;
    delay(25);
    int rssi = samplePeakErssi(4);
    if (rssi != 0x7FFFFFFF) {
      baselineRssi[ch] = min(rssi, -92); // Prevents active TX at boot from hiding itself
    }
  }
  Serial.println("Baseline calibration complete.");
}

// ---- FHSS Classifier -----------------------------------------------------

bool detectFrequencyHopping(const int rssiArr[TOTAL_CHANNELS], const bool maskedArr[TOTAL_CHANNELS], int sweepNum, uint8_t &outPeakCh, int &outPeakRssi) {
  constexpr uint8_t FHSS_WINDOW_SIZE    = 5;  // Sweeps to track for transient FHSS detection. Increase to 10 for stricter detection.
  constexpr int     FHSS_SPIKE_DB       = 12; // Threshold above noise floor. Increase to 15 for stricter detection.
  constexpr uint8_t FHSS_MAX_DUTY_HITS  = 3;  // Max hits in window before treated as static carrier. Increase to 4 for stricter detection.
  constexpr uint8_t FHSS_MIN_BIN_SEP    = 3;  // Require >= 3 bins separation (6 MHz)
  constexpr uint8_t FHSS_MIN_BANDS      = 3;  // Flag FHSS when >= 4 separated bins hit. Increase to 5 for stricter detection. 

  static float   fhssNoiseFloor[TOTAL_CHANNELS];
  static bool    fhssInitialized = false;
  static uint8_t spikeRing[FHSS_WINDOW_SIZE][TOTAL_CHANNELS];
  static uint8_t ringHead = 0;
  static uint8_t ringFill = 0;

  if (!fhssInitialized) {
    for (uint8_t ch = 0; ch < TOTAL_CHANNELS; ch++) {
      fhssNoiseFloor[ch] = (float)baselineRssi[ch];
    }
    memset(spikeRing, 0, sizeof(spikeRing));
    fhssInitialized = true;
  }

  memset(spikeRing[ringHead], 0, TOTAL_CHANNELS);

  for (uint8_t ch = 0; ch < TOTAL_CHANNELS; ch++) {
    if (maskedArr[ch] || rssiArr[ch] == 0x7FFFFFFF) continue;

    float sample = (float)rssiArr[ch];
    float delta  = sample - fhssNoiseFloor[ch];

    if (delta >= (float)FHSS_SPIKE_DB) {
      spikeRing[ringHead][ch] = 1;
      fhssNoiseFloor[ch] = fhssNoiseFloor[ch] * 0.98f + sample * 0.02f;
    } else {
      fhssNoiseFloor[ch] = fhssNoiseFloor[ch] * 0.85f + sample * 0.15f;
    }
  }

  ringHead = (ringHead + 1) % FHSS_WINDOW_SIZE;
  if (ringFill < FHSS_WINDOW_SIZE) ringFill++;

  uint8_t activeBins[TOTAL_CHANNELS];
  uint8_t activeCount = 0;

  for (uint8_t ch = 0; ch < TOTAL_CHANNELS; ch++) {
    if (maskedArr[ch]) continue;

    uint8_t hits = 0;
    for (uint8_t w = 0; w < ringFill; w++) {
      hits += spikeRing[w][ch];
    }

    if (hits > 0 && hits <= FHSS_MAX_DUTY_HITS) {
      activeBins[activeCount++] = ch;
    }
  }

  uint8_t separatedBands = 0;
  int lastAcceptedBin = -100;
  uint8_t repCh = 0;

  for (uint8_t i = 0; i < activeCount; i++) {
    if ((int)activeBins[i] - lastAcceptedBin >= FHSS_MIN_BIN_SEP) {
      separatedBands++;
      lastAcceptedBin = activeBins[i];
      if (spikeRing[(ringHead + FHSS_WINDOW_SIZE - 1) % FHSS_WINDOW_SIZE][activeBins[i]]) {
        repCh = activeBins[i];
      }
    }
  }

  if (separatedBands >= FHSS_MIN_BANDS) {
    unsigned int repFreq = 2400 + (repCh * 2);
    int repRssi = (rssiArr[repCh] != 0x7FFFFFFF) ? rssiArr[repCh] : -80;
    int repDelta = repRssi - (int)fhssNoiseFloor[repCh];

    Serial.printf("  [FHSS_HOP] bands=%u/%u within %u sweeps -> [FHSS]\n",
                  separatedBands, FHSS_MIN_BANDS, ringFill);
    StmSerial.printf("EVT,%d,0x%02X,%u,%d,%d,FHSS\n",
                     sweepNum, repCh, repFreq, repRssi, repDelta);

    if (outPeakRssi == -120) {
      outPeakCh = repCh;
      outPeakRssi = repRssi;
    }

    return true;
  }

  return false;
}

// ---- Fast Detection Sweep & Forward to STM32 -----------------------------

void runDetectionSweep(int sweepNum) {
  unsigned long sweepStartMs = millis();
  int unknownHits = 0;
  int peakDelta = 0;
  uint8_t peakCh = 0;
  int peakRssi = -120;
  for (uint8_t c = 0; c < TOTAL_CHANNELS; c++) sweepRssi[c] = 0x7FFFFFFF;

  Serial.printf("\n=== FAST RC SWEEP #%d ===\n", sweepNum);

  for (uint8_t idx = 0; idx < NUM_SCAN_CHANNELS; idx++) {
    uint8_t ch = SCAN_CHANNELS[idx];
    unsigned int freqMhz = 2400 + (ch * 2);

    if (wifiMasked[ch]) {
      Serial.printf("  [SKIP_WIFI] 0x%02X (%u MHz)\n", ch, freqMhz);
      continue;
    }

    if (!tuneChannel(ch)) {
      delay(60);
      if (!tuneChannel(ch)) {
        Serial.printf("  [TUNE_FAIL] 0x%02X (%u MHz)\n", ch, freqMhz);
        continue;
      }
    }

    delay(20); // Front-end settle
    int rssi = samplePeakErssi(BURST_SAMPLES);
    if (rssi == 0x7FFFFFFF) {
      Serial.printf("  [ERSSI_FAIL] 0x%02X (%u MHz)\n", ch, freqMhz);
      continue;
    }

    sweepRssi[ch] = rssi;
    int delta = rssi - baselineRssi[ch];

    Serial.printf("  [SCAN] 0x%02X (%u MHz) rssi=%d base=%d delta=%d\n",
                  ch, freqMhz, rssi, baselineRssi[ch], delta);

    // Adapt baseline slowly when channel is quiet
    if (delta < 4) {
      baselineRssi[ch] = (baselineRssi[ch] * 3 + rssi) / 4;
      if (persistHits[ch] > 0) persistHits[ch]--;
      continue;
    }

    if (delta < SPIKE_THRESHOLD_DB) {
      if (persistHits[ch] > 0) persistHits[ch]--;
      continue;
    }

    if (persistHits[ch] < 10) persistHits[ch]++;

    bool upperRcBand = (freqMhz >= 2474);
    uint8_t requiredHits = upperRcBand ? MIN_PERSIST_HI : MIN_PERSIST_LO;

    if (persistHits[ch] >= requiredHits) {
      unknownHits++;
      const char *tag = upperRcBand ? "RC_HI" : "UNK_RF";

      Serial.printf("  0x%02X (%u MHz) %d dBm (+%d dB, hits=%u) -> [%s]\n",
                    ch, freqMhz, rssi, delta, persistHits[ch], tag);

      StmSerial.printf("EVT,%d,0x%02X,%u,%d,%d,%s\n",
                       sweepNum, ch, freqMhz, rssi, delta, tag);

      if (delta > peakDelta) {
        peakDelta = delta;
        peakCh = ch;
        peakRssi = rssi;
      }
    }
  }

  if (detectFrequencyHopping(sweepRssi, wifiMasked, sweepNum, peakCh, peakRssi)) {
    unknownHits++;
  }

  unsigned long elapsedMs = millis() - sweepStartMs;
  Serial.printf("Sweep #%d finished in %lu ms (candidates=%d)\n",
                sweepNum, elapsedMs, unknownHits);

  StmSerial.printf("SUM,%d,%d,0x%02X,%u,%d\n",
                   sweepNum, unknownHits, peakCh, 2400 + (peakCh * 2), peakRssi);
}