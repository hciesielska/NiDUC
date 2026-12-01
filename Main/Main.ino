#include <Arduino.h>
#include <stdint.h>

static constexpr uint8_t SOF_MARKER = 0xAA;
static constexpr uint8_t FRAME_TYPE_DATA = 0x01;
static constexpr uint8_t FRAME_TYPE_ACK  = 0x02;

static constexpr uint8_t  MAX_RETRIES   = 3;     // Limit N prób retransmisji
static constexpr uint32_t ACK_TIMEOUT_MS = 15;   // Czas oczekiwania na ACK

struct __attribute__((packed)) DataFrame {
  uint8_t  sof;          // Identyfikacja początku ramki (0xAA)
  uint8_t  pairing_id;   // Parowanie urządzeń
  uint8_t  frame_type_and_flags;   // Typ ramki i dodatkowe flagi
  uint16_t seq_num;      // Nr sekwencyjny
  int16_t  joy_x;        // Joystick oś X (2 B)
  int16_t  joy_y;        // Joystick oś Y (2 B) -> razem 4 B
  uint8_t  buttons;      // 4 przyciski (np. bity 0..3)
  uint8_t  crc8;         // CRC-8 liczone po wszystkich poprzednich bajtach
};

struct __attribute__((packed)) AckFrame {
  uint8_t  sof;          // Identyfikacja początku ramki (0xAA)
  uint8_t  pairing_id;   // Parowanie urządzeń
  uint8_t  frame_type_and_flags;   // Typ ramki i dodatkowe flagi
  uint16_t seq_num;      // Nr sekwencyjny potwierdzanej ramki
  uint8_t  reserved;     // Rezerwa
  uint8_t  status;       // Status (np. 0 = OK, 1 = CRC error)
  uint8_t  flags;        // Flagi
  uint8_t  crc8;         // CRC-8
};


struct __attribute__((packed)) Sample4BitFrame {
  uint8_t nibble_pack; 
};

// Zapis dwóch 4-bitowych wartości 
uint8_t packNibbles(uint8_t low4, uint8_t high4) {
  return (uint8_t)((low4 & 0x0F) | ((high4 & 0x0F) << 4));
}

// Odczyt dolnych 4 bitów (0..15):
uint8_t getFrameType (uint8_t packed) {
  return (uint8_t)(packed & 0x0F);
}

// Odczyt górnych 4 bitów (0..15):
uint8_t getFlags(uint8_t packed) {
  return (uint8_t)((packed >> 4) & 0x0F);
}


// Prosty CRC-8 (wielomian 0x07 / SMBus)
uint8_t calcCRC8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x80) {
        crc = (uint8_t)((crc << 1) ^ 0x07);
      } else {
        crc = (uint8_t)(crc << 1);
      }
    }
  }
  return crc;
}

// --- Stan protokołu Stop-and-Wait ---
enum TxState {
  IDLE_READY_TO_SEND,
  WAITING_FOR_ACK
};

TxState txState = IDLE_READY_TO_SEND;
DataFrame currentFrame;
uint16_t nextSeq = 1;
uint8_t retryCount = 0;
uint32_t lastTxTimeMs = 0;
uint8_t latchedButtons = 0; // Bufor przycisków podczas retransmisji

// Statystyki do testów i porównań
uint32_t totalSent = 0;
uint32_t totalRetransmissions = 0;
uint32_t totalDroppedAfterN = 0;
uint32_t totalAckReceived = 0;

// Podmień na wysyłkę przez ESP-NOW lub inny kanał
bool sendRawBytes(const uint8_t* buf, size_t len) {
  (void)buf;
  (void)len;
  return true;
}

// Podmień na odbiór ramki ACK (zwraca true, gdy przyszła poprawna ACK dla seq_num)
bool pollAckForSeq(uint16_t expectedSeq) {
  (void)expectedSeq;
  return false;
}

void readInputs(int16_t& jx, int16_t& jy, uint8_t& btnMask) {
  // Na razie testowe wartości; później analogRead() i digitalRead()
  jx = 0;
  jy = 0;
  btnMask = 0;
}

void transmitCurrentFrame() {
  currentFrame.crc8 = calcCRC8(reinterpret_cast<const uint8_t*>(&currentFrame),
                               sizeof(DataFrame) - sizeof(uint8_t));
  sendRawBytes(reinterpret_cast<const uint8_t*>(&currentFrame), sizeof(DataFrame));
  lastTxTimeMs = millis();
  totalSent++;
}

void setup() {
  Serial.begin(115200);
  Serial.print("DataFrame size: ");
  Serial.print(sizeof(DataFrame));
  Serial.print(" B, AckFrame size: ");
  Serial.print(sizeof(AckFrame));
  Serial.println(" B");
}

void loop() {
  int16_t jx, jy;
  uint8_t liveButtons;
  readInputs(jx, jy, liveButtons);

  // Zapamiętujemy wciśnięcia w buforze, aby nie zginęły przy retransmisji
  latchedButtons |= liveButtons;

  uint32_t now = millis();

  if (txState == IDLE_READY_TO_SEND) {
    currentFrame.sof = SOF_MARKER;
    currentFrame.pairing_id = 0x01;
    currentFrame.frame_type = FRAME_TYPE_DATA;
    currentFrame.seq_num = nextSeq++;
    currentFrame.reserved = 0x00;
    currentFrame.flags = 0x00;
    currentFrame.joy_x = jx;
    currentFrame.joy_y = jy;
    currentFrame.buttons = latchedButtons;

    retryCount = 0;
    latchedButtons = liveButtons; // Czyścimy zbuforowane kliknięcia po włożeniu w pakiet
    transmitCurrentFrame();
    txState = WAITING_FOR_ACK;
  } else if (txState == WAITING_FOR_ACK) {
    if (pollAckForSeq(currentFrame.seq_num)) {
      totalAckReceived++;
      txState = IDLE_READY_TO_SEND;
    } else if (now - lastTxTimeMs >= ACK_TIMEOUT_MS) {
      if (retryCount < MAX_RETRIES) {
        // Aktualizujemy joystick na bieżący, zostawiając zbuforowane przyciski
        currentFrame.joy_x = jx;
        currentFrame.joy_y = jy;
        currentFrame.buttons |= latchedButtons;
        latchedButtons = 0;

        retryCount++;
        totalRetransmissions++;
        transmitCurrentFrame();
      } else {
        // Przekroczono limit N prób: porzucamy starą ramkę i przechodzimy dalej
        totalDroppedAfterN++;
        latchedButtons = 0;
        txState = IDLE_READY_TO_SEND;
      }
    }
  }
}