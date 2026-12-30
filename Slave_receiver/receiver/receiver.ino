#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <stdint.h>

// --- Radio & Pairing Config ---
static constexpr uint8_t WIFI_CHANNEL = 1;
static constexpr uint8_t EXPECTED_PAIRING_ID = 0x01;


static uint8_t SENDER_MAC[6] = {0x28, 0x84, 0x85, 0xA2, 0xCE, 0x14};

static constexpr uint8_t SOF_MARKER      = 0xAA;
static constexpr uint8_t FRAME_TYPE_DATA = 0x01;
static constexpr uint8_t FRAME_TYPE_ACK  = 0x02;

static constexpr bool UNITY_STREAM_STATE = true; // true = clean STATE lines for Unity, false = debug prints
static bool hasRxSeq = false;
static uint16_t lastRxSeq = 0;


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

uint8_t getFlags(uint8_t packed) {
  return static_cast<uint8_t>((packed >> 4) & 0x0F);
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

// --- RX Queue (keeps Serial & logic out of the ESP-NOW callback) ---
struct RxEvent {
  uint8_t senderMac[6];
  DataFrame frame;
  bool crcOk;
};

bool popRxEvent(RxEvent& out);

static constexpr size_t RX_QUEUE_LEN = 16;
volatile RxEvent rxQueue[RX_QUEUE_LEN];
volatile size_t rxHead = 0;
volatile size_t rxTail = 0;

bool pushRxEvent(const uint8_t* mac, const DataFrame& frame, bool crcOk) {
  size_t nextHead = (rxHead + 1) % RX_QUEUE_LEN;
  if (nextHead == rxTail) {
    return false; // Queue full
  }
  memcpy(const_cast<uint8_t*>(rxQueue[rxHead].senderMac), mac, 6);
  memcpy(const_cast<DataFrame*>(&rxQueue[rxHead].frame), &frame, sizeof(DataFrame)); 
  rxQueue[rxHead].crcOk = static_cast<volatile bool>(crcOk);
  rxHead = nextHead;
  return true;
}

bool popRxEvent(RxEvent& out) {
  if (rxTail == rxHead) {
    return false;
  }
  memcpy(&out.frame,
       const_cast<const DataFrame*>(&rxQueue[rxTail].frame),
       sizeof(DataFrame));
  memcpy(out.senderMac, const_cast<uint8_t*>(rxQueue[rxTail].senderMac), 6);
  out.crcOk = rxQueue[rxTail].crcOk;
  rxTail = (rxTail + 1) % RX_QUEUE_LEN;
  return true;
}

// --- Receiver State & Stats ---
bool hasLastSeq = false;
uint16_t lastAcceptedSeq = 0;

uint32_t rxTotalFrames = 0;
uint32_t rxValidFrames = 0;
uint32_t rxDuplicateFrames = 0;
uint32_t rxCrcErrors = 0;
uint32_t acksSent = 0;

bool ensurePeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) {
    return true;
  }
  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  return (esp_now_add_peer(&peer) == ESP_OK);
}

void sendAck(const uint8_t* peerMac, uint8_t pairingId, uint16_t seq, uint8_t status) {
  ensurePeer(peerMac);

  AckFrame ack{};
  ack.sof = SOF_MARKER;
  ack.pairing_id = pairingId;
  ack.frame_type_and_flags = packNibbles(FRAME_TYPE_ACK, 0x00);
  ack.seq_num = seq;
  ack.reserved = 0x00;
  ack.status = status;
  ack.flags = 0x00;
  ack.crc8 = calcCRC8(reinterpret_cast<const uint8_t*>(&ack), sizeof(AckFrame) - 1);

  if (esp_now_send(peerMac, reinterpret_cast<const uint8_t*>(&ack), sizeof(AckFrame)) == ESP_OK) {
    acksSent++;
  }
}

void onDataRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr) {
    return;
  }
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

    if (!IS_SENDER && (!hasRxSeq || rx.seq_num != lastRxSeq)) {
      hasRxSeq = true;
      lastRxSeq = rx.seq_num;

      if (UNITY_STREAM_STATE) {
        Serial.print("STATE,");
        Serial.print(rx.joy_x);
        Serial.print(',');
        Serial.print(rx.joy_y);
        Serial.print(',');
        Serial.println(rx.buttons);
      }
    }
  }

void setup() {
  Serial.begin(115200);
  delay(300);

  WiFi.mode(WIFI_STA);
  WiFi.setChannel(WIFI_CHANNEL);
  while (!WiFi.STA.started()) {
    delay(50);
  } 


  Serial.println("ESP32-S3 Stop-and-Wait Receiver");
  Serial.println("Receiver STA MAC: " + WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("esp_now_init failed; rebooting...");
    delay(2000);
    ESP.restart();
  }

  esp_now_register_recv_cb(onDataRecv);
  ensurePeer(SENDER_MAC);
}

void loop() {
  RxEvent ev{};
  while (popRxEvent(ev)) {
    rxTotalFrames++;

    if (!ev.crcOk) {
      rxCrcErrors++;
      sendAck(ev.senderMac, ev.frame.pairing_id, ev.frame.seq_num, 1);
      Serial.printf("RX seq=%u CRC ERR -> NACK sent (err=%lu)\n",
                    ev.frame.seq_num, static_cast<unsigned long>(rxCrcErrors));
      continue;
    }

    // Always ACK a valid frame so the sender can exit WAITING_FOR_ACK
    sendAck(ev.senderMac, ev.frame.pairing_id, ev.frame.seq_num, 0);

    // Handle 16-bit sequence wrap-around safely
    bool isDuplicate = false;
    if (hasLastSeq) {
      int16_t diff = static_cast<int16_t>(ev.frame.seq_num - lastAcceptedSeq);
      if (diff <= 0) {
        isDuplicate = true;
      }
    }

    if (isDuplicate) {
      rxDuplicateFrames++;
      if (!UNITY_STREAM_STATE) {
      Serial.printf("RX seq=%u DUP (ack sent, dup=%lu)\n",
                    ev.frame.seq_num, static_cast<unsigned long>(rxDuplicateFrames));
      }
      continue;
    }

    hasLastSeq = true;
    lastAcceptedSeq = ev.frame.seq_num;
    rxValidFrames++;
    if (!UNITY_STREAM_STATE) {
    Serial.printf("RX seq=%u flags=0x%X joy=(%d, %d) btn=0x%02X valid=%lu acks=%lu\n",
                  ev.frame.seq_num,
                  getFlags(ev.frame.frame_type_and_flags),
                  ev.frame.joy_x,
                  ev.frame.joy_y,
                  ev.frame.buttons,
                  static_cast<unsigned long>(rxValidFrames),
                  static_cast<unsigned long>(acksSent));
    }
  }
}