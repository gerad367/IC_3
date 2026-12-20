#include <SPI.h>
#include <LoRa.h>
#include <Arduino_PMIC.h>

#define LOG
#define TIMEOUT_MS 600000

const uint8_t localAddress = 0x33;
const uint8_t remoteAddress = 0xCF;

volatile bool txDoneFlag = true;
volatile bool transmitting = false;

volatile bool received_pair_req_flag = false;
volatile bool received_pair_ack_flag = false;
volatile bool received_ping = false;
volatile bool received_conf = false;
volatile bool paired = false;

typedef struct {
  uint8_t bandwidth_index;
  uint8_t spreadingFactor;
  uint8_t codingRate;
  uint8_t txPower; 
} LoRaConfig_t;

double bandwidth_kHz[10] = {7.8E3, 10.4E3, 15.6E3, 20.8E3, 31.25E3,
                            41.7E3, 62.5E3, 125E3, 250E3, 500E3 };

LoRaConfig_t thisNodeConf   = { 6, 10, 5, 2};
LoRaConfig_t remoteNodeConf = { 0,  0, 0, 0};

void setup ()
{
  #ifdef LOG
  SerialUSB.begin(115200);
  while (!SerialUSB) {}
  #endif

  if (!init_PMIC) {
    serialLog("[FAIL] - BQ24195L initialization");
  } else {
    serialLog("[ OK ] - BQ24195L initialization");
  }

  // Initialize and configure LoRa module
  if (!LoRa.begin(868E6)) {
    serialLog("LoRa init failed. Check your connections.");
    while (true);
  }

  LoRa.setSignalBandwidth(long(bandwidth_kHz[thisNodeConf.bandwidth_index]));
  LoRa.setSpreadingFactor(thisNodeConf.spreadingFactor);
  LoRa.setCodingRate4(thisNodeConf.codingRate);
  LoRa.setTxPower(thisNodeConf.txPower, PA_OUTPUT_PA_BOOST_PIN);
  LoRa.setSyncWord(0x12);
  LoRa.setPreambleLength(8);
  LoRa.onReceive(receive_pair_request);
  //LoRa.onTxDone(TxFinished);

  serialLog("LoRa init succeeded.\n");
}

void loop ()
{
  while (!paired)
  {
    received_pair_req_flag = false;
    LoRa.onReceive(receive_pair_request);
    LoRa.receive();
    while (!received_pair_req_flag) {
      delay(100);
    }

    serialLog("sending ack");
    sendMessage((uint8_t*) "ack", 3);
    unsigned long ts = millis();

    received_pair_ack_flag = false;
    LoRa.onReceive(receive_pair_ack);
    LoRa.receive();
    while (millis_ellapsed(ts) < TIMEOUT_MS) {
      if (received_pair_ack_flag) break;
      delay(10);
    }
    if (!received_pair_ack_flag) {
      serialLog("Timeout");
      continue;
    }

    paired = true;
    break;
  }

  LoRa.onReceive(onReceive);
  LoRa.receive();

  while (true)
  {
    if (received_ping) {
      received_ping = false;
      serialLog("sending ack");
      sendMessage((uint8_t*) "ack", 3);
    } else if (received_conf) {
      received_conf = false;
      serialLog("sending ack");
      sendMessage((uint8_t*) "ack", 3);
      // Setting up new config
      setRemoteConf();
    }

    LoRa.receive();
    delay(100);

  }
}

void sendMessage(uint8_t* payload, uint8_t payloadLength) 
{
  static unsigned long min_wait_time = 0;
  static unsigned long last_send_ts = 0;
  static unsigned long txStart_ts = 0;

  // Espera para respetar el duty-cycle del 1%
  while(millis_ellapsed(last_send_ts) < min_wait_time);
  txStart_ts = millis();
  while(!LoRa.beginPacket()) {
    delay(10);
  }
  LoRa.write(remoteAddress);
  LoRa.write(localAddress);
  LoRa.write(payloadLength);
  LoRa.write(payload, (size_t)payloadLength);
  LoRa.endPacket();

  last_send_ts = millis();
  min_wait_time = millis_ellapsed(txStart_ts) * 10;
}

void receive_pair_request (int packetSize)
{
  uint8_t payloadLength;
  static char* pair_req = "pair-req";
  if (packetSize == 0) return;
  if (LoRa.read() != localAddress) goto not_ack;
  if (LoRa.read() != remoteAddress) goto not_ack;
  payloadLength = LoRa.read();
  if (payloadLength != 8) goto not_ack;
  for (int i = 0; i < 8; i++) {
    if (LoRa.read() != pair_req[i]) goto not_ack;
  }
  received_pair_req_flag = true;
  serialLog("Received pair request.");
  return;

not_ack:
  // Clear LoRa buffer
  while (LoRa.available()) LoRa.read();
}

void receive_pair_ack (int packetSize)
{
  uint8_t payloadLength;
  if (packetSize == 0) return;
  if (LoRa.read() != localAddress) goto not_ack;
  if (LoRa.read() != remoteAddress) goto not_ack;
  payloadLength = LoRa.read();
  if (payloadLength != 3) goto not_ack;
  if (LoRa.read() != 'a') goto not_ack;
  if (LoRa.read() != 'c') goto not_ack;
  if (LoRa.read() != 'k') goto not_ack;
  received_pair_ack_flag = true;
  serialLog("Received pair acknowledge.");
  return;

not_ack:
  // Clear LoRa buffer
  while (LoRa.available()) LoRa.read();
}

void onReceive (int packetSize)
{
  uint8_t payloadLength;
  char buffer[16];
  for (int i = 0; i < 16; i++) buffer[i] = 0;
  String str;

  if (packetSize == 0) return;
  if (LoRa.read() != localAddress) goto error;
  if (LoRa.read() != remoteAddress) goto error;
  payloadLength = LoRa.read();
  if (payloadLength >= 16) goto error;
  for (int i = 0; i < 4; i++) buffer[i] = LoRa.read();
  str = String(buffer);
  if (str == "ping") {
    serialLog("Ping received.");
    received_ping = true;
    return;
  } else if (str == "conf") {
    serialLog("New config received");
    received_conf = true;
    buffer[0] = LoRa.read();
    buffer[1] = LoRa.read();

    remoteNodeConf.bandwidth_index = buffer[0] >> 4;
    remoteNodeConf.spreadingFactor = 6 + ((buffer[0] & 0x0F) >> 1);
    remoteNodeConf.codingRate = 5 + (buffer[1] >> 6);
    remoteNodeConf.txPower = 2 + ((buffer[1] & 0x3F) >> 1);
  }
  SerialUSB.println(str);
  return;

error:
  serialLog("Receive error.");
  while (LoRa.available()) LoRa.read();
}

void setRemoteConf ()
{
  LoRa.setSignalBandwidth(long(bandwidth_kHz[remoteNodeConf.bandwidth_index]));
  LoRa.setSpreadingFactor(remoteNodeConf.spreadingFactor);
  LoRa.setCodingRate4(remoteNodeConf.codingRate);
  LoRa.setTxPower(remoteNodeConf.txPower, PA_OUTPUT_PA_BOOST_PIN);

  Serial.print("New config: BW: ");
  Serial.print(bandwidth_kHz[remoteNodeConf.bandwidth_index]);
  Serial.print(" kHz, SPF: ");
  Serial.print(remoteNodeConf.spreadingFactor);
  Serial.print(", CR: ");
  Serial.print(remoteNodeConf.codingRate);
  Serial.print(", TxPwr: ");
  Serial.println(remoteNodeConf.txPower);
}

unsigned long millis_ellapsed (unsigned long ts)
{
  unsigned long now = millis();

  if (now < ts) {
    // Ha ocurrido overflow
    return ((unsigned long) -1) - ts + now;
  }

  return now - ts;
}

void serialLog (const char* msg)
{
  #ifdef LOG
  SerialUSB.println(msg);
  SerialUSB.flush();
  #endif
}
