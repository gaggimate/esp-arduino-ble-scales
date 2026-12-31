#pragma once
#include "remote_scales.h"
#include "remote_scales_plugin_registry.h"
#include <memory>

// MAVO Lumicurve (CK850, CK850_EN, CK850_JP), Basic Mode only as the vendor protocol requires.
class LumicurveScales : public RemoteScales {

public:
  explicit LumicurveScales(const DiscoveredDevice& device);
  void update() override;
  bool connect() override;
  void disconnect() override;
  bool isConnected() override;
  bool tare() override;

  bool hasBatteryLevel() const override { return true; }

  // True for a Lumicurve that currently advertises Basic Mode.
  static bool matches(const DiscoveredDevice& device);

private:
  NimBLERemoteCharacteristic* dataCharacteristic = nullptr;
  NimBLERemoteCharacteristic* commandCharacteristic = nullptr;

  bool discoverCharacteristics();
  void onNotify(NimBLERemoteCharacteristic* characteristic, const uint8_t* data, size_t length);
};

class LumicurveScalesPlugin {
public:
  static void apply() {
    auto plugin = RemoteScalesPlugin{
      .id = "plugin-lumicurve",
      .handles = [](const DiscoveredDevice& device) { return LumicurveScales::matches(device); },
      .initialise = [](const DiscoveredDevice& device) -> std::unique_ptr<RemoteScales> { return std::make_unique<LumicurveScales>(device); },
    };
    RemoteScalesPluginRegistry::getInstance()->registerPlugin(plugin);
  }
};
