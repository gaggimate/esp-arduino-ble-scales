#include "lumicurve.h"
#include <atomic>
#include <cstdio>
#include <strings.h>

// MAVO Lumicurve third-party protocol v1.0, little-endian, no checksum.
//
// Manufacturer data: battery % | MAC (6) | mode | reserved (12)
// FFF3 notify, ~10 Hz: 01 0E | status (2) | timer s (2) | weight 0.1 g (4) | ratio (2) | flow 0.1 g/s (2) | dose (2)
// FFF1 write (with response only): 6C 02 03 00 = tare
//
// The mode is the low 3 bits of the advertised mode and of the first status byte, 0 = Basic Mode. The vendor requires
// clients to connect only in Basic Mode, to disconnect once it is left, and to stay away from FFF2.
// The flow field stays 0 while the weight falls, so it is not exposed; the vendor recommends deriving flow from weight.

namespace {

const NimBLEUUID SERVICE_UUID("FFF0");
const NimBLEUUID COMMAND_UUID("FFF1");
const NimBLEUUID DATA_UUID("FFF3");

constexpr size_t ADV_BATTERY_OFFSET = 0;
constexpr size_t ADV_MAC_SUFFIX_OFFSET = 5;
constexpr size_t ADV_MODE_OFFSET = 7;

constexpr size_t PACKET_LENGTH = 16;
constexpr uint8_t PACKET_ID = 0x01;
constexpr uint8_t PACKET_PAYLOAD_LENGTH = 0x0E;
constexpr uint8_t MODE_MASK = 0x07;

constexpr uint8_t TARE_COMMAND[] = { 0x6C, 0x02, 0x03, 0x00 };

// File scope because the acknowledgement may arrive after the driver object is gone.
std::atomic<bool> tarePending{false};

int onTareAcknowledged(uint16_t, const ble_gatt_error*, ble_gatt_attr*, void*) {
  tarePending = false;
  return 0;
}

}  // namespace

//-----------------------------------------------------------------------------------/
//---------------------------        PUBLIC       -----------------------------------/
//-----------------------------------------------------------------------------------/
LumicurveScales::LumicurveScales(const DiscoveredDevice& device) : RemoteScales(device) {}

bool LumicurveScales::matches(const DiscoveredDevice& device) {
  const std::string& data = device.getManufacturerData();
  if (data.size() <= ADV_MODE_OFFSET) return false;
  // "LC-" alone is too generic, so the name also has to end in the last two bytes of the advertised MAC.
  char expectedName[8];
  snprintf(expectedName, sizeof(expectedName), "LC-%02X%02X", static_cast<uint8_t>(data[ADV_MAC_SUFFIX_OFFSET]),
           static_cast<uint8_t>(data[ADV_MAC_SUFFIX_OFFSET + 1]));
  if (strcasecmp(device.getName().c_str(), expectedName) != 0) return false;
  return (static_cast<uint8_t>(data[ADV_MODE_OFFSET]) & MODE_MASK) == 0;
}

bool LumicurveScales::connect() {
  if (RemoteScales::clientIsConnected()) {
    RemoteScales::log("Already connected\n");
    return true;
  }
  RemoteScales::log("Connecting to %s[%s]\n", RemoteScales::getDeviceName().c_str(), RemoteScales::getDeviceAddress().c_str());

  if (!RemoteScales::clientConnect() || !discoverCharacteristics()) {
    RemoteScales::clientCleanup();
    return false;
  }
  tarePending = false;
  RemoteScales::setBatteryLevel(static_cast<uint8_t>(getDevice().getManufacturerData()[ADV_BATTERY_OFFSET]));
  RemoteScales::setWeight(0.f);

  auto callback = [this](NimBLERemoteCharacteristic* characteristic, uint8_t* data, size_t length, bool) {
    onNotify(characteristic, data, length);
  };
  if (!dataCharacteristic->subscribe(true, callback, true)) {
    RemoteScales::log("Subscribing to FFF3 failed\n");
    RemoteScales::clientCleanup();
    return false;
  }
  return true;
}

void LumicurveScales::disconnect() {
  RemoteScales::clientCleanup();
}

bool LumicurveScales::isConnected() {
  return RemoteScales::clientIsConnected();
}

// No keep-alive needed, and a lost link is left to the application so the mode is checked again before reconnecting.
void LumicurveScales::update() {}

// FFF1 only takes writes with response, but writeValue() would block the caller until the scale answers.
bool LumicurveScales::tare() {
  if (!isConnected() || commandCharacteristic == nullptr) return false;
  // ATT allows one open request at a time, and a second tare on top of a pending one adds nothing.
  if (tarePending.exchange(true)) return true;
  const uint16_t connection = commandCharacteristic->getRemoteService()->getClient()->getConnId();
  const int rc = ble_gattc_write_flat(connection, commandCharacteristic->getHandle(), TARE_COMMAND, sizeof(TARE_COMMAND),
                                      onTareAcknowledged, nullptr);
  if (rc != 0) {
    tarePending = false;
    RemoteScales::log("Sending tare failed, rc=%d\n", rc);
  }
  return rc == 0;
}

//-----------------------------------------------------------------------------------/
//---------------------------       PRIVATE       -----------------------------------/
//-----------------------------------------------------------------------------------/
bool LumicurveScales::discoverCharacteristics() {
  NimBLERemoteService* service = RemoteScales::clientGetService(SERVICE_UUID);
  if (service == nullptr) {
    RemoteScales::log("Service FFF0 not found\n");
    return false;
  }
  dataCharacteristic = service->getCharacteristic(DATA_UUID);
  commandCharacteristic = service->getCharacteristic(COMMAND_UUID);
  if (dataCharacteristic == nullptr || commandCharacteristic == nullptr) {
    RemoteScales::log("Characteristics FFF3/FFF1 not found\n");
    return false;
  }
  return true;
}

void LumicurveScales::onNotify(NimBLERemoteCharacteristic* characteristic, const uint8_t* data, size_t length) {
  if (length < PACKET_LENGTH || data[0] != PACKET_ID || data[1] != PACKET_PAYLOAD_LENGTH) return;

  if ((data[2] & MODE_MASK) != 0) {
    RemoteScales::log("Scale left Basic Mode, disconnecting\n");
    // Only ends the link; the client must not be deleted from inside its own callback.
    characteristic->getRemoteService()->getClient()->disconnect();
    return;
  }

  const uint32_t raw = static_cast<uint32_t>(data[6]) | (static_cast<uint32_t>(data[7]) << 8) |
                       (static_cast<uint32_t>(data[8]) << 16) | (static_cast<uint32_t>(data[9]) << 24);
  RemoteScales::setWeight(static_cast<int32_t>(raw) / 10.0f);
}
