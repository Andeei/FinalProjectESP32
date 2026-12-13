#ifndef DRONE_DETECTION_RF_H
#define DRONE_DETECTION_RF_H

#include <Arduino.h>
#include <WiFi.h>

// ---- Pin Definitions -----------------------------------------------------
// DX-LR42 (SX1281) on Serial2
constexpr int LORA_RX  = 27;
constexpr int LORA_TX  = 18;
constexpr int LORA_AUX = 15;

// STM32F401RE link on Serial1 (avoid GPIO 2 strapping pin)
constexpr int STM_RX   = 16;
constexpr int STM_TX   = 17;

// ---- RF & Sweep Constants ------------------------------------------------
constexpr uint8_t TOTAL_CHANNELS    = 51;  // 0x00..0x32 (2400..2500 MHz, 2 MHz step)
constexpr int SPIKE_THRESHOLD_DB    = 10;  // dB above channel baseline to flag energy
constexpr uint8_t BURST_SAMPLES     = 4;   // Rapid AT+ERSSI reads per tuned channel
constexpr uint8_t MIN_PERSIST_LO    = 1;   // Sweeps needed below 2474 MHz
constexpr uint8_t MIN_PERSIST_HI    = 1;   // Sweeps needed at/above 2474 MHz (above Wi-Fi Ch 11)

// Targeted channel table:
// - Lower/mid ISM gaps between Wi-Fi Ch 1 (2412), Ch 6 (2437), Ch 11 (2462)
// - Upper RC / ELRS edge channels (2474..2500 MHz)
constexpr uint8_t SCAN_CHANNELS[] = {
  0x01, // 2402 MHz (below Wi-Fi Ch 1)
  0x02, // 2404 MHz (shared lower band)
  0x0B, // 2422 MHz (Ch 1 / Ch 6 gap)
  0x0C, // 2424 MHz (Ch 1 / Ch 6 gap)
  0x0D, // 2426 MHz (Ch 1 / Ch 6 gap)
  0x17, // 2446 MHz (Ch 6 / Ch 11 gap)
  0x18, // 2448 MHz (Ch 6 / Ch 11 gap)
  0x19, // 2450 MHz (Ch 6 / Ch 11 gap)
  0x1A, // 2452 MHz (Ch 6 / Ch 11 gap)
  0x24, // 2472 MHz (upper edge of Ch 11)
  0x25, // 2474 MHz (upper RC band)
  0x26, // 2476 MHz
  0x27, // 2478 MHz
  0x28, // 2480 MHz
  0x29, // 2482 MHz
  0x2B, // 2486 MHz
  0x2D, // 2490 MHz
  0x2F, // 2494 MHz
  0x31, // 2498 MHz
  0x32  // 2500 MHz
};
constexpr uint8_t NUM_SCAN_CHANNELS = sizeof(SCAN_CHANNELS) / sizeof(SCAN_CHANNELS[0]);

// ---- Shared State & Serial Interface -------------------------------------
extern HardwareSerial StmSerial;

extern int baselineRssi[TOTAL_CHANNELS];
extern uint8_t persistHits[TOTAL_CHANNELS];
extern bool wifiMasked[TOTAL_CHANNELS];
extern int sweepRssi[TOTAL_CHANNELS];

// ---- DX-LR42 Fast Helpers ------------------------------------------------
void waitAuxIdle(unsigned long timeoutMs = 1000);
void flushSerial2();
String sendCmdRaw(const String &cmd, int waitMs = 300, bool quiet = true);
int parseErssi(const String &reply);
bool tuneChannel(uint8_t ch);
int samplePeakErssi(uint8_t samples = BURST_SAMPLES);

// ---- Wi-Fi Masking & Baseline Calibration --------------------------------
void buildWifiMask();
void calibrateBaseline();

// ---- FHSS Classifier & Sweep Execution -----------------------------------
bool detectFrequencyHopping(const int rssiArr[TOTAL_CHANNELS], const bool maskedArr[TOTAL_CHANNELS], int sweepNum, uint8_t &outPeakCh, int &outPeakRssi);
void runDetectionSweep(int sweepNum);

#endif // DRONE_DETECTION_RF_H