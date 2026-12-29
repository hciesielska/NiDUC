#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <stdint.h>

// --- Role & Radio Config ---
static constexpr bool IS_SENDER = true; // true = Controller/TX, false = Receiver/ACK
static constexpr uint8_t WIFI_CHANNEL = 1;

// Replace with the OTHER ESP32-S3's STA MAC address
static uint8_t PEER_MAC[6] = {0x28, 0x84, 0x85, 0xA2, 0xD3, 0xCC};

static constexpr uint8_t SOF_MARKER      = 0xAA;
static constexpr uint8_t FRAME_TYPE_DATA = 0x01;
static constexpr uint8_t FRAME_TYPE_ACK  = 0x02;

static constexpr uint8_t  MAX_RETRIES    = 3;
static constexpr uint32_t ACK_TIMEOUT_MS = 25; // Slightly safer than 15 ms over Wi-Fi
static constexpr uint8_t BTN_PINS[4] = {12, 14, 17, 9};

static constexpr uint8_t JOY_X_PIN = 4; // ADC1 pin
static constexpr uint8_t JOY_Y_PIN = 5; // ADC1 pin

static constexpr int JOY_RAW_MIN = 0;
static constexpr int JOY_RAW_MAX = 4095;
static constexpr int JOY_DEADZONE = 120; // Raw ADC counts around center
static constexpr int16_t JOY_OUT_MAX = 1000;

int joyCenterX = 2048;
int joyCenterY = 2048;


struct __attribute__((packed)) DataFrame {
  uint8_t  sof;
  uint8_t  pairing_id;
  uint8_t  frame_type_and_flags; // low 4 bits: type, high 4 bits: flags
  uint16_t seq_num;
  int16_t  joy_x;
  int16_t  joy_y;
  uint8_t  buttons;
  uint8_t  crc8;
};

struct __attribute__((packed)) AckFrame {
  uint8_t  sof;
  uint8_t  pairing_id;
  uint8_t  frame_type_and_flags;
  uint16_t seq_num;
  uint8_t  reserved;
  uint8_t  status; // 0 = OK, 1 = CRC error
  uint8_t  flags;
  uint8_t  crc8;
};

uint8_t packNibbles(uint8_t low4, uint8_t high4) {
  return static_cast<uint8_t>((low4 & 0x0F) | ((high4 & 0x0F) << 4));
}

uint8_t getFrameType(uint8_t packed) {
  return static_cast<uint8_t>(packed & 0x0F);
}

uint8_t calcCRC8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                         : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

int16_t mapAxis(int raw, int center) {
  int delta = raw - center;
  if (abs(delta) <= JOY_DEADZONE) {
    return 0;
  }
  long scaled = 0;
  if (delta > 0) {
    int span = max(1, JOY_RAW_MAX - center - JOY_DEADZONE);
    scaled = static_cast<long>(delta - JOY_DEADZONE) * JOY_OUT_MAX / span;
  } else {
    int span = max(1, center - JOY_RAW_MIN - JOY_DEADZONE);
    scaled = static_cast<long>(delta + JOY_DEADZONE) * JOY_OUT_MAX / span;
  }

  if (scaled > JOY_OUT_MAX) scaled = JOY_OUT_MAX;
  if (scaled < -JOY_OUT_MAX) scaled = -JOY_OUT_MAX;
  return static_cast<int16_t>(scaled);
}

void setupJoystick() {
  analogReadResolution(12);
  analogSetPinAttenuation(JOY_X_PIN, ADC_11db);
  analogSetPinAttenuation(JOY_Y_PIN, ADC_11db);

  long sumX = 0;
  long sumY = 0;
  for (int i = 0; i < 16; i++) {
    sumX += analogRead(JOY_X_PIN);
    sumY += analogRead(JOY_Y_PIN);
    delay(5);
  }
  joyCenterX = static_cast<int>(sumX / 16);
  joyCenterY = static_cast<int>(sumY / 16);
}

// --- Stop-and-Wait State ---
enum TxState { IDLE_READY_TO_SEND, WAITING_FOR_ACK };

TxState txState = IDLE_READY_TO_SEND;
DataFrame currentFrame;
uint16_t nextSeq = 1;
uint8_t retryCount = 0;
uint32_t lastTxTimeMs = 0;
uint8_t latchedButtons = 0;

uint32_t totalSent = 0;
uint32_t totalRetransmissions = 0;
uint32_t totalDroppedAfterN = 0;
uint32_t totalAckReceived = 0;

// Mailbox populated by ESP-NOW RX callback
volatile bool ackReceivedFlag = false;
volatile uint16_t lastAckSeq = 0;
volatile uint8_t lastAckStatus = 1;

bool sendRawBytes(const uint8_t* buf, size_t len) {
  esp_err_t err = esp_now_send(PEER_MAC, buf, len);
  return (err == ESP_OK);
}

bool pollAckForSeq(uint16_t expectedSeq) {
  noInterrupts();
  bool hit = ackReceivedFlag && (lastAckSeq == expectedSeq) && (lastAckStatus == 0);
  if (hit) {
    ackReceivedFlag = false;
  }
  interrupts();
  return hit;
}

void sendAck(const uint8_t* peerMac, uint8_t pairingId, uint16_t seq, uint8_t status) {
  AckFrame ack{};
  ack.sof = SOF_MARKER;
  ack.pairing_id = pairingId;
  ack.frame_type_and_flags = packNibbles(FRAME_TYPE_ACK, 0);
  ack.seq_num = seq;
  ack.reserved = 0;
  ack.status = status;
  ack.flags = 0;
  ack.crc8 = calcCRC8(reinterpret_cast<const uint8_t*>(&ack), sizeof(AckFrame) - 1);
  esp_now_send(peerMac, reinterpret_cast<const uint8_t*>(&ack), sizeof(AckFrame));
}

void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len == static_cast<int>(sizeof(DataFrame))) {
    DataFrame rx{};
    memcpy(&rx, data, sizeof(DataFrame));
    uint8_t expectedCrc = calcCRC8(reinterpret_cast<const uint8_t*>(&rx), sizeof(DataFrame) - 1);
    if (rx.sof != SOF_MARKER || getFrameType(rx.frame_type_and_flags) != FRAME_TYPE_DATA) {
      return;
    }
    if (rx.crc8 != expectedCrc) {
      sendAck(info->src_addr, rx.pairing_id, rx.seq_num, 1);
      return;
    }
    sendAck(info->src_addr, rx.pairing_id, rx.seq_num, 0);
  } else if (len == static_cast<int>(sizeof(AckFrame))) {
    AckFrame ack{};
    memcpy(&ack, data, sizeof(AckFrame));
    uint8_t expectedCrc = calcCRC8(reinterpret_cast<const uint8_t*>(&ack), sizeof(AckFrame) - 1);
    if (ack.sof == SOF_MARKER &&
        getFrameType(ack.frame_type_and_flags) == FRAME_TYPE_ACK &&
        ack.crc8 == expectedCrc) {
      lastAckSeq = ack.seq_num;
      lastAckStatus = ack.status;
      ackReceivedFlag = true;
    }
  }
}

void readInputs(int16_t& jx, int16_t& jy, uint8_t& btnMask) {
  int rawX = analogRead(JOY_X_PIN);
  int rawY = analogRead(JOY_Y_PIN);

  jx = mapAxis(rawX, joyCenterX);
  jy = -mapAxis(rawY, joyCenterY);
  Serial.printf("Joystick X: %d, Y: %d\n", jx, jy);
  btnMask = 0;

  for (uint8_t i = 0; i < 4; i++) {
    if (digitalRead(BTN_PINS[i]) == LOW) { // Active-low with INPUT_PULLUP
      btnMask |= static_cast<uint8_t>(1U << i);
    }
  }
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
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.setChannel(WIFI_CHANNEL);
  while (!WiFi.STA.started()) {
    delay(50);
  }

  Serial.println("STA MAC: " + WiFi.macAddress());


  if (esp_now_init() != ESP_OK) {
    Serial.println("esp_now_init failed");
    delay(2000);
    ESP.restart();
  }

  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, PEER_MAC, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) {
    Serial.println("esp_now_add_peer failed");
  }

  for (uint8_t i = 0; i < 4; i++) {
  pinMode(BTN_PINS[i], INPUT_PULLUP);
}
  setupJoystick();

}

void loop() {
  if (!IS_SENDER) {
    delay(10);
    return;
  }

  int16_t jx, jy;
  uint8_t liveButtons;
  readInputs(jx, jy, liveButtons);
  latchedButtons |= liveButtons;

  uint32_t now = millis();

  if (txState == IDLE_READY_TO_SEND) {
    currentFrame.sof = SOF_MARKER;
    currentFrame.pairing_id = 0x01;
    currentFrame.frame_type_and_flags = packNibbles(FRAME_TYPE_DATA, 0x00);
    currentFrame.seq_num = nextSeq++;
    currentFrame.joy_x = jx;
    currentFrame.joy_y = jy;
    currentFrame.buttons = latchedButtons;

    retryCount = 0;
    latchedButtons = liveButtons;
    transmitCurrentFrame();
    txState = WAITING_FOR_ACK;
  } else if (txState == WAITING_FOR_ACK) {
    if (pollAckForSeq(currentFrame.seq_num)) {
      totalAckReceived++;
      txState = IDLE_READY_TO_SEND;
    } else if (now - lastTxTimeMs >= ACK_TIMEOUT_MS) {
      if (retryCount < MAX_RETRIES) {
        currentFrame.joy_x = jx;
        currentFrame.joy_y = jy;
        currentFrame.buttons |= latchedButtons;
        latchedButtons = 0;

        retryCount++;
        totalRetransmissions++;
        transmitCurrentFrame();
      } else {
        totalDroppedAfterN++;
        latchedButtons = 0;
        txState = IDLE_READY_TO_SEND;
      }
    }
  }
}