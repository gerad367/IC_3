#include <SPI.h>
#include <LoRa.h>
#include <Arduino_PMIC.h>

#define LOG
#define PAIR_TIMEOUT_MS 1000

const uint8_t localAddress = 0xCF;
uint8_t remoteAddress = 0x33;

volatile bool txDoneFlag = true;
volatile bool transmitting = false;

volatile bool received_pair_req_flag = false;
volatile bool received_pair_ack_flag = false;
volatile bool paired = false;
volatile bool isMaster = true;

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
int remoteRSSI = 0;
float remoteSNR = 0;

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
    LoRa.onReceive(receive_pair_request);
    LoRa.receive();
    // Escuchar solicitud de conexión
    // Esperar tiempo aleatorio
    // Enviar solicitud de conexión
    pair();
  }
}

void sendMessage(uint8_t dest, uint8_t* payload, uint8_t payloadLength) 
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
  LoRa.write(dest);
  LoRa.write(localAddress);
  LoRa.write(payloadLength);
  LoRa.write(payload, (size_t)payloadLength);
  LoRa.endPacket();

  last_send_ts = millis();
  min_wait_time = millis_ellapsed(txStart_ts) * 100;
}

int pair ()
{
  serialLog("Sending pair request.");
  static uint8_t* message = "pair-req"
  sendMessage((uint8_t) 0xFF, message, 8);
  LoRa.onReceive(receive_pair_ack);
  unsigned long ts = millis();
  received_pair_ack_flag = false;
  LoRa.receive();

  while (millis_ellapsed(ts) < PAIR_TIMEOUT_MS) {
    if (received_pair_ack_flag) break;
    delay(10);
  }
  if (!received_pair_ack_flag)

timeout:
  return -1;
}

void receive_pair_ack (int packetSize)
{
  if (packetSize == 0) return;
  serialLog("Received pair acknowledge.");
  if (LoRa.read() != localAddress) goto not_ack;
  byte peer_addr = LoRa.read();
  if (LoRa.read() != 'a') goto not_ack;
  if (LoRa.read() != 'c') goto not_ack;
  if (LoRa.read() != 'k') goto not_ack;
  received_pair_ack_flag = true;
  return;

not_ack:
  // Clear LoRa buffer
  while (LoRa.available()) LoRa.read();
}

void receive_pair_request (int packetSize)
{
  if (packetSize == 0) return;
  serialLog("Received pair request.");
  // Pair request always by "broadcast"
  if (LoRa.read() != 0xFF) return;
  return;

pair_req_error:
  // Clear LoRa buffer
  while (LoRa.available()) LoRa.read();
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
