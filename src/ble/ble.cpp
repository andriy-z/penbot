#include "ble.h"

#include <bluefruit.h>

const uint16_t MTU        = 247;                // the maximum of Bluefruit
const uint16_t MTU_HEADER = 3;                  // service bytes in each packet
const uint16_t MIN_MTU    = sizeof(Frame) + MTU_HEADER;

// UUIDs are from docs/PROTOCOL.md.
static BLEService service("a1b20001-7c3d-4e5f-8a9b-0c1d2e3f4a5b");
static BLECharacteristic frameChar("a1b20002-7c3d-4e5f-8a9b-0c1d2e3f4a5b");

// The PC has connected. By default a packet carries only 20 bytes of data:
// ask for bigger ones. The answer comes later, bleIsReady() checks it.
static void onConnect(uint16_t connHandle) {
  Serial.println("ble: connected");
  BLEConnection *conn = Bluefruit.Connection(connHandle);
  conn->requestDataLengthUpdate();
  conn->requestMtuExchange(MTU);
  conn->monitorRssi();
}

static void onDisconnect(uint16_t, uint8_t reason) {
  Serial.print("ble: disconnected, reason 0x");
  Serial.println(reason, HEX);
}

static bool setupService() {
  if (service.begin() != ERROR_NONE) return false;

  // notify = the robot sends by itself, the PC doesn't have to ask.
  frameChar.setProperties(CHR_PROPS_NOTIFY);
  frameChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);   // no password
  frameChar.setFixedLen(sizeof(Frame));
  // Text for people, visible in apps like nRF Connect.
  frameChar.setUserDescriptor("Sensor frame, 240 bytes");
  return frameChar.begin() == ERROR_NONE;
}

// Advertising: tell everybody around "I am penbot, you can connect".
static bool startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(service);
  Bluefruit.ScanResponse.addName();             // doesn't fit into the first packet
  Bluefruit.Advertising.restartOnDisconnect(true);
  return Bluefruit.Advertising.start(0);        // 0 = without a time limit
}

bool bleStart() {
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);   // only works before begin()
  if (!Bluefruit.begin()) {
    Serial.println("ble error: Bluetooth didn't start");
    return false;
  }
  Bluefruit.setName("penbot");
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);

  if (!setupService() || !startAdvertising()) {
    Serial.println("ble error: service or advertising didn't start");
    return false;
  }
  Serial.println("ble: waiting for the PC, name penbot");
  return true;
}

// NULL if nobody is connected.
static BLEConnection *currentConnection() {
  return Bluefruit.Connection(Bluefruit.connHandle());
}

bool bleIsConnected() {
  return Bluefruit.connected() > 0;
}

bool bleIsReady() {
  BLEConnection *conn = currentConnection();
  return conn != NULL && conn->getMtu() >= MIN_MTU && frameChar.notifyEnabled();
}

bool bleSendFrame(const Frame &frame) {
  return bleIsReady() && frameChar.notify(&frame, sizeof(frame));
}

int8_t bleRssi() {
  BLEConnection *conn = currentConnection();
  return conn != NULL ? conn->getRssi() : 0;
}
