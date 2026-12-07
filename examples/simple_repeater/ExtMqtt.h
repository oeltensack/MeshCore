#pragma once
/*
 * ExtMqtt – MQTT observer for ESP32 repeaters with WiFi (REPEATER_EXT + WITH_MQTT_OBSERVER)
 *
 * Publishes every received packet (and optionally own transmissions) as JSON, in the
 * layout used by meshcoretomqtt, so existing collectors/dashboards can consume it:
 *   meshcore/<IATA>/<PUBKEY>/packets   one JSON object per packet
 *   meshcore/<IATA>/<PUBKEY>/status    retained online/offline (LWT)
 * Plain MQTT (user/password) to your own broker; no TLS/JWT.
 *
 * Config (CLI, also remote):  set wifi.ssid / wifi.pass / mqtt.host / mqtt.port /
 *   mqtt.user / mqtt.pass / mqtt.iata / mqtt on|off / mqtt.tx on|off ; status: mqtt
 */

#if defined(ESP32) && defined(WITH_MQTT_OBSERVER)

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Packet.h>
#include "ExtPrefs.h"

class ExtMqtt {
  WiFiClient   _net;
  PubSubClient _mqtt;
  const ExtPrefs* _p = NULL;
  char _pubkey[65];
  char _name[33];
  char _fw[24];
  char _radio[40];
  char _topic_pkt[96];
  char _topic_status[96];
  bool _wifi_started = false;
  uint32_t _next_try = 0;
  uint32_t _n_pub = 0, _n_fail = 0, _n_connects = 0;

  // last raw frame (logRxRaw comes before the parsed packet)
  uint8_t _raw[256];
  int     _raw_len = 0;
  float   _snr = 0, _rssi = 0;

  bool connectBroker();
  void publishStatus(bool online);

public:
  ExtMqtt() : _mqtt(_net) { _pubkey[0] = _name[0] = _fw[0] = _radio[0] = 0; }

  void begin(const ExtPrefs* p, const char* pubkey_hex, const char* name, const char* fw, const char* radio);
  void restart();                // apply changed settings
  void loop();
  bool isActive() const { return _p && _p->mqtt_on; }

  void onRxRaw(const uint8_t* raw, int len, float snr, float rssi);
  void onRx(const mesh::Packet* pkt, float score, uint32_t rtc_now);
  void onTx(const mesh::Packet* pkt, uint32_t rtc_now);

  void formatStatus(char* reply);
  void setName(const char* name);
};

#endif
