#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#define CE_PIN 9
#define CSN_PIN 10

RF24 radio(CE_PIN, CSN_PIN);

// --- USER CONFIG ---
#define TEST_CHANNEL 76   // DJI centrālais kanāls
#define MODE 2           // 1=BEACON, 2=TELEMETRY, 3=CONTINUOUS, 4=PULSED

// Mode parameters (optimized for DJI-like behavior)
const unsigned long BEACON_interval_ms = 20;    // 50 Hz
const int TELE_PACKETS = 8;
const unsigned long TELE_inner_delay_ms = 2;
const unsigned long TELE_period_ms = 100;
const unsigned long CONT_delay_ms = 5;         // 200 Hz
const unsigned long PULSE_burst_ms = 200;
const unsigned long PULSE_period_ms = 1000;

// Randomization options
const bool ENABLE_CHANNEL_HOP = true; 
const bool RANDOMIZE_PIPE   = true; 
const bool USE_JITTER       = true; 

// DJI characteristic channels
const byte CHANNEL_LIST[] = {1, 12, 40, 76, 100, 124}; 
const int CHANNEL_LIST_COUNT = sizeof(CHANNEL_LIST) / sizeof(CHANNEL_LIST[0]);

// DJI-like pipe addresses
const byte DJI_PIPES[][5] = {
  {0x37, 0x44, 0x4A, 0x31, 0x00},
  {0x37, 0x44, 0x4A, 0x31, 0x01},
  {0x44, 0x4A, 0x31, 0x37, 0x00},
  {0x44, 0x4A, 0x31, 0x37, 0x01}
};
const int PIPE_COUNT = sizeof(DJI_PIPES) / sizeof(DJI_PIPES[0]);

byte currentPipe[5] = {0x37, 0x44, 0x4A, 0x31, 0x00};

// misc
const int MAX_PAYLOAD = 32;
unsigned long lastHopMillis = 0;
const unsigned long HOP_INTERVAL_MS = 100; // DJI hops ~100ms

// RNG helper
uint32_t rnd32() {
  return ((uint32_t)random(0, 65536) << 16) | (uint32_t)random(0, 65536);
}

// Simple CRC-8 calculation
byte calculateCRC8(const byte *data, byte length) {
  byte crc = 0x00;
  for (byte i = 0; i < length; i++) {
    crc ^= data[i];
    for (byte j = 0; j < 8; j++) {
      if (crc & 0x80) {
        crc = (crc << 1) ^ 0x07;
      } else {
        crc <<= 1;
      }
    }
  }
  return crc;
}

// Create DJI-like payload
void makeDJIPayload(byte *buf, byte &len) {
  len = 32; // Fixed 32-byte packets like DJI
  
  // DJI-like header structure
  buf[0] = 0xAA; // Sync byte 1
  buf[1] = 0x55; // Sync byte 2
  buf[2] = radio.getChannel(); // Current channel
  buf[3] = 0x08; // Packet type indicator
  buf[4] = millis() & 0xFF; // Timestamp LSB
  buf[5] = (millis() >> 8) & 0xFF; // Timestamp MSB
  
  // Payload data (simulated)
  for (byte i = 6; i < len - 2; i++) {
    buf[i] = (byte)(rnd32() & 0xFF);
  }
  
  // Calculate CRC for the packet (excluding CRC bytes themselves)
  buf[len - 2] = calculateCRC8(buf, len - 2);
  buf[len - 1] = ~buf[len - 2]; // Simple complement as second CRC byte
}

// Apply small jitter +/- range_ms
unsigned long withJitter(unsigned long base_ms, unsigned long range_ms = 5) {
  if (!USE_JITTER || range_ms == 0) return base_ms;
  long jitter = (long)(rnd32() % (2 * range_ms + 1)) - (long)range_ms;
  long v = (long)base_ms + jitter;
  if (v < 1) v = 1;
  return (unsigned long)v;
}

// Apply jitter in microseconds
unsigned long withJitterMicros(unsigned long base_us, unsigned long range_us = 100) {
  if (!USE_JITTER || range_us == 0) return base_us;
  long jitter = (long)(rnd32() % (2 * range_us + 1)) - (long)range_us;
  long v = (long)base_us + jitter;
  if (v < 10) v = 10;
  return (unsigned long)v;
}

void setup() {
  Serial.begin(19200);
  Serial.println(F("=== DJI Drone Remote Simulator ==="));
  Serial.println(F("For laboratory radar testing only"));
  
  randomSeed(analogRead(A0) ^ micros());

  if (!radio.begin()) {
    Serial.println(F("NRF24L01 init FAILED - check wiring"));
    while (1) {
      delay(1000);
      Serial.print(".");
    }
  }

  // Configure for DJI-like transmission characteristics
  radio.setPALevel(RF24_PA_MAX);
  radio.setDataRate(RF24_1MBPS);
  radio.setChannel(TEST_CHANNEL);
  radio.setAutoAck(false);
  radio.setCRCLength(RF24_CRC_DISABLED);
  radio.setAddressWidth(3);
  radio.setRetries(0, 0);
  
  // Set initial pipe
  memcpy(currentPipe, DJI_PIPES[0], 5);
  radio.openWritingPipe(currentPipe);
  radio.stopListening();

  Serial.print(F("Start channel: ")); Serial.println(TEST_CHANNEL);
  Serial.print(F("Mode: ")); 
  switch(MODE) {
    case 1: Serial.println(F("BEACON (50Hz)")); break;
    case 2: Serial.println(F("TELEMETRY (burst)")); break;
    case 3: Serial.println(F("CONTINUOUS (200Hz)")); break;
    case 4: Serial.println(F("PULSED")); break;
  }
  Serial.print(F("Channel hopping: ")); Serial.println(ENABLE_CHANNEL_HOP ? F("ON") : F("OFF"));
  Serial.print(F("Randomize pipe: ")); Serial.println(RANDOMIZE_PIPE ? F("ON") : F("OFF"));
  Serial.println(F("================================"));
}

void loop() {
  // Frequency and pipe hopping
  if (ENABLE_CHANNEL_HOP && (millis() - lastHopMillis >= HOP_INTERVAL_MS)) {
    lastHopMillis = millis();
    
    // Change channel
    byte newChannel = CHANNEL_LIST[rnd32() % CHANNEL_LIST_COUNT];
    radio.setChannel(newChannel);
    
    // Change pipe if enabled
    if (RANDOMIZE_PIPE) {
      byte pipeIndex = rnd32() % PIPE_COUNT;
      memcpy(currentPipe, DJI_PIPES[pipeIndex], 5);
      radio.openWritingPipe(currentPipe);
    }
    
    // Debug output
    Serial.print(F("HOP -> Ch:")); Serial.print(newChannel);
    Serial.print(F(" Pipe:0x"));
    for (int i = 0; i < 5; i++) {
      if (currentPipe[i] < 0x10) Serial.print('0');
      Serial.print(currentPipe[i], HEX);
    }
    Serial.println();
  }

  // Run selected transmission mode
  switch(MODE) {
    case 1: beaconMode(); break;
    case 2: telemetryMode(); break;
    case 3: continuousMode(); break;
    case 4: pulsedMode(); break;
    default: beaconMode(); break;
  }

  // Periodic status report
  printStatus();
}

void sendDJIPacket() {
  byte buf[MAX_PAYLOAD];
  byte len;
  makeDJIPayload(buf, len);

  bool ok = radio.write(buf, len);

  // Debug output with reduced frequency
  static unsigned long lastDebug = 0;
  static uint32_t packetCounter = 0;
  packetCounter++;

  if (millis() - lastDebug > 2000) {
    lastDebug = millis();
    Serial.print(F("TX: ")); Serial.print(packetCounter / 2); Serial.print(F(" pkt/s"));
    Serial.print(F(" | Ch:")); Serial.print(radio.getChannel());
    Serial.print(F(" | ")); Serial.println(ok ? F("OK") : F("FAIL"));
    packetCounter = 0;
  }
}

void beaconMode() {
  sendDJIPacket();
  delay(withJitter(BEACON_interval_ms, 2));
}

void telemetryMode() {
  unsigned long burstStart = micros();
  for (int i = 0; i < TELE_PACKETS; i++) {
    sendDJIPacket();
    delayMicroseconds(withJitterMicros(TELE_inner_delay_ms * 1000, 500));
  }
  unsigned long burstTime = (micros() - burstStart) / 1000;
  if (TELE_period_ms > burstTime) {
    delay(withJitter(TELE_period_ms - burstTime, 5));
  }
}

void continuousMode() {
  sendDJIPacket();
  delayMicroseconds(withJitterMicros(CONT_delay_ms * 1000, 200));
}

void pulsedMode() {
  unsigned long burstStart = millis();
  while (millis() - burstStart < PULSE_burst_ms) {
    sendDJIPacket();
    delayMicroseconds(withJitterMicros(500, 100)); // High rate during burst
  }
  unsigned long elapsed = millis() - burstStart;
  if (PULSE_period_ms > elapsed) {
    delay(withJitter(PULSE_period_ms - elapsed, 10));
  }
}

void printStatus() {
  static unsigned long lastStatus = 0;
  if (millis() - lastStatus > 10000) { // Every 10 seconds
    lastStatus = millis();
    Serial.println(F("--- STATUS ---"));
    Serial.print(F("Mode: ")); 
    switch(MODE) {
      case 1: Serial.println(F("BEACON")); break;
      case 2: Serial.println(F("TELEMETRY")); break;
      case 3: Serial.println(F("CONTINUOUS")); break;
      case 4: Serial.println(F("PULSED")); break;
    }
    Serial.print(F("Channel: ")); Serial.println(radio.getChannel());
    Serial.print(F("Data Rate: 1Mbps | PA Level: MAX"));
    Serial.print(F(" | Auto ACK: ")); Serial.println(radio.isAckPayloadAvailable() ? F("ON") : F("OFF"));
    Serial.println(F("--------------"));
  }
}