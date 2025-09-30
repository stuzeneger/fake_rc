#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#define CE_PIN 9
#define CSN_PIN 10

RF24 radio(CE_PIN, CSN_PIN);

// --- HIGH PERFORMANCE CONFIG ---
#define TEST_CHANNEL 76
#define MODE 4  // 1=BEACON, 2=TELEMETRY, 3=CONTINUOUS, 4=PULSED

// Maximized transmission parameters
const unsigned long BEACON_interval_ms = 1;     // 1000 Hz (!)
const int TELE_PACKETS = 16;                    // Vairāk paketes burstā
const unsigned long TELE_inner_delay_ms = 0;    // Bez aiztures burstā
const unsigned long TELE_period_ms = 10;        // Īsāks periods
const unsigned long CONT_delay_ms = 0;          // Bez aiztures
const unsigned long PULSE_burst_ms = 500;       // Garāks bursts
const unsigned long PULSE_period_ms = 100;      // Īsāks periods

// Randomization - atstāj ieslēgtu reālistiskumam
const bool ENABLE_CHANNEL_HOP = true; 
const bool RANDOMIZE_PIPE = true; 
const bool USE_JITTER = false;                   // Izslēdz jitter maksimālam ātrumam

// DJI channels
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

// Performance monitoring
const int MAX_PAYLOAD = 32;
unsigned long lastHopMillis = 0;
const unsigned long HOP_INTERVAL_MS = 50;       // Ātrāks hopping

uint32_t totalPackets = 0;
unsigned long lastStatsMillis = 0;

// High-speed RNG
uint32_t rnd32() {
  static uint32_t y = 2463534242UL;
  y ^= (y << 13);
  y ^= (y >> 17);
  y ^= (y << 5);
  return y;
}

// Optimized payload generation
void makeDJIPayload(byte *buf) {
  static uint32_t counter = 0;
  
  // DJI-like header
  buf[0] = 0xAA;
  buf[1] = 0x55;
  buf[2] = radio.getChannel();
  buf[3] = 0x08;
  buf[4] = counter & 0xFF;
  buf[5] = (counter >> 8) & 0xFF;
  
  // Fast payload fill
  uint32_t rnd = rnd32();
  for (byte i = 6; i < 30; i++) {
    if (i % 4 == 0) rnd = rnd32();
    buf[i] = (byte)(rnd >> ((i % 4) * 8));
  }
  
  // Simple checksum
  buf[30] = buf[0] ^ buf[1] ^ buf[2];
  buf[31] = buf[3] ^ buf[4] ^ buf[5];
  
  counter++;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("=== DJI DRONE SIMULATOR - MAX PERFORMANCE ==="));
  Serial.println(F("Transmitting at maximum possible rate"));
  
  // Fast random seed
  randomSeed(analogRead(A0) ^ micros());

  if (!radio.begin()) {
    Serial.println(F("NRF24L01 INIT FAILED"));
    while (1) {
      delay(1000);
      Serial.print(".");
    }
  }

  // MAXIMUM PERFORMANCE SETTINGS
  radio.setPALevel(RF24_PA_MAX);        // Maximum power
  radio.setDataRate(RF24_1MBPS);        // Fastest reliable data rate
  radio.setChannel(TEST_CHANNEL);
  radio.setAutoAck(false);              // No ACK - maximum speed
  radio.setCRCLength(RF24_CRC_DISABLED);// No CRC - faster
  radio.setAddressWidth(3);             // Shorter addresses
  radio.setRetries(0, 0);               // No retries
  
  // NOVĒRSTA KĻŪDA: izņemts setDynamicPayloads
  // radio.setDynamicPayloads(false); // Šī komanda nav vajadzīga
  
  // Set fixed payload size manually
  radio.setPayloadSize(32);             // Fixed payload size
  
  // Set initial pipe
  memcpy(currentPipe, DJI_PIPES[0], 5);
  radio.openWritingPipe(currentPipe);
  radio.stopListening();

  Serial.println(F("CONFIG: MAX POWER, NO ACK, NO CRC"));
  Serial.println(F("READY FOR MAXIMUM TRANSMISSION RATE"));
  Serial.println(F("====================================="));
}

void loop() {
  // Fast frequency hopping
  if (ENABLE_CHANNEL_HOP && (millis() - lastHopMillis >= HOP_INTERVAL_MS)) {
    lastHopMillis = millis();
    
    byte newChannel = CHANNEL_LIST[rnd32() % CHANNEL_LIST_COUNT];
    radio.setChannel(newChannel);
    
    if (RANDOMIZE_PIPE) {
      byte pipeIndex = rnd32() % PIPE_COUNT;
      memcpy(currentPipe, DJI_PIPES[pipeIndex], 5);
      radio.openWritingPipe(currentPipe);
    }
  }

  // High-speed transmission modes
  switch(MODE) {
    case 1: beaconMode(); break;
    case 2: telemetryMode(); break;
    case 3: continuousMode(); break;
    case 4: pulsedMode(); break;
    default: continuousMode(); break; // Default to fastest
  }

  // Performance monitoring
  printPerformanceStats();
}

void sendDJIPacket() {
  byte buf[32];
  makeDJIPayload(buf);
  
  // ULTRA FAST TRANSMISSION - no error checking
  radio.writeFast(buf, 32);
  totalPackets++;
}

void beaconMode() {
  sendDJIPacket();
  // Minimālā aizture
  delayMicroseconds(100); // ~10,000 packets/second
}

void telemetryMode() {
  // Mega-burst mode
  for (int i = 0; i < TELE_PACKETS; i++) {
    sendDJIPacket();
  }
  delay(1); // Īsa aizture starp burstiem
}

void continuousMode() {
  // ABSOLŪTI MAKSIMĀLAIS ĀTRUMS - bez aiztures
  sendDJIPacket();
  // Nulle aiztures - maksimālā iespējamā frekvence
}

void pulsedMode() {
  unsigned long burstStart = millis();
  while (millis() - burstStart < PULSE_burst_ms) {
    sendDJIPacket(); // Continuous transmission during burst
  }
  delay(PULSE_period_ms);
}

void printPerformanceStats() {
  if (millis() - lastStatsMillis >= 1000) {
    uint32_t packetsPerSecond = totalPackets;
    totalPackets = 0;
    lastStatsMillis = millis();
    
    Serial.print(F("SPEED: ")); Serial.print(packetsPerSecond); Serial.print(F(" pkt/s"));
    Serial.print(F(" | DATA: ")); Serial.print(packetsPerSecond * 32); Serial.print(F(" B/s"));
    Serial.print(F(" | Ch: ")); Serial.print(radio.getChannel());
    Serial.print(F(" | Pipe: 0x"));
    for (int i = 0; i < 3; i++) { // Show only first 3 bytes for speed
      if (currentPipe[i] < 0x10) Serial.print('0');
      Serial.print(currentPipe[i], HEX);
    }
    Serial.println();
    
    // Warn if speed is low
    if (packetsPerSecond < 1000) {
      Serial.println(F("WARNING: Low transmission rate - check hardware"));
    }
  }
}