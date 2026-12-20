#include <SPI.h>
#include <LoRa.h>
#include <Arduino_PMIC.h>

#define LOG
#define TIMEOUT_MS 20000

const uint8_t localAddress = 0xCF;
const uint8_t remoteAddress = 0x33;

volatile bool txDoneFlag = true;
volatile bool transmitting = false;

volatile bool received_pair_ack_flag = false;
volatile bool paired = false;

bool newConf = false;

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
int rssi = 0;
float snr = 0;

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

  serialLog("LoRa init succeeded.\n");
}

void loop ()
{
  while (!paired)
  {
    pair();
  }


  send_config();

  // Paired
  while (true)
  {
    // Send pings and wait
    newConf = false;
    while(ping())
    {
      serialLog("Retrying ping.");
    }

    if (newConf)
    {
      send_config();
      if (check_ack() == -1) {
        serialLog("Timeout in ping");
        continue;
      }

      serialLog("Changing local conf");
      change_config();
    }

    delay(10000);
  }
}

void sendMessage(uint8_t* payload, uint8_t payloadLength) 
{
  static unsigned long min_wait_time = 0;
  static unsigned long last_send_ts = 0;
  static unsigned long txStart_ts = 0;

  // Espera para respetar el duty-cycle del 1%
  while(millis_ellapsed(last_send_ts) < min_wait_time);
  while(!LoRa.beginPacket()) {
    delay(10);
  }
  LoRa.write(remoteAddress);
  LoRa.write(localAddress);
  LoRa.write(payloadLength);
  LoRa.write(payload, (size_t)payloadLength);
  txStart_ts = millis();
  LoRa.endPacket();

  last_send_ts = millis();
  min_wait_time = millis_ellapsed(txStart_ts) * 10;
}

void pair ()
{
  serialLog("Sending pair request.");
  sendMessage((uint8_t*) "pair-req", 8);

  if (check_ack() == -1) goto timeout;

  // Send final ack
  sendMessage((uint8_t*) "ack", 3);
  serialLog("LoRa device paired.");
  paired = true;
  return;

timeout:
  serialLog("Pair request timeout.");
}

int check_ack ()
{
  LoRa.onReceive(receive_ack);
  unsigned long ts = millis();
  received_pair_ack_flag = false;
  LoRa.receive();

  // Wait for pair acknowledge until timeout
  while (millis_ellapsed(ts) < TIMEOUT_MS) {
    if (received_pair_ack_flag) break;
    delay(50);
  }
  if (!received_pair_ack_flag) return -1;

  return 1;
}

void receive_ack (int packetSize)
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
  serialLog("Received acknowledge.");
  return;

not_ack:
  // Clear LoRa buffer
  while (LoRa.available()) LoRa.read();
}

int ping ()
{
  serialLog("Sending ping.");
  sendMessage((uint8_t*) "ping", 4);

  if (check_ack() == -1) {
    serialLog("Timeout in ping");
    return -1;
  }

  SerialUSB.print("RSSI: ");
  SerialUSB.println(rssi = LoRa.packetRssi());
  SerialUSB.print("SNR: ");
  SerialUSB.println(snr = LoRa.packetSnr());

  if (rssi < -90 && thisNodeConf.txPower < 10) {
    thisNodeConf.txPower += 1;
    newConf = true;
  }
  return 0;
}

void send_config ()
{
  uint8_t payload[50] = "conf";
  uint8_t payloadLength = 4;

  payload[payloadLength]    = (thisNodeConf.bandwidth_index << 4);
  payload[payloadLength++] |= ((thisNodeConf.spreadingFactor - 6) << 1);
  payload[payloadLength]    = ((thisNodeConf.codingRate - 5) << 6);
  payload[payloadLength++] |= ((thisNodeConf.txPower - 2) << 1);

  sendMessage(payload, payloadLength);
}

void change_config ()
{
  LoRa.setSignalBandwidth(long(bandwidth_kHz[thisNodeConf.bandwidth_index]));
  LoRa.setSpreadingFactor(thisNodeConf.spreadingFactor);
  LoRa.setCodingRate4(thisNodeConf.codingRate);
  LoRa.setTxPower(thisNodeConf.txPower, PA_OUTPUT_PA_BOOST_PIN);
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
