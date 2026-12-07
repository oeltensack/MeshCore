#if defined(REPEATER_EXT) && defined(ESP32) && defined(WITH_MQTT_OBSERVER)

#include "ExtMqtt.h"
#include <RTClib.h>
#include <Utils.h>
#include <helpers/TxtDataHelpers.h>

#define MQTT_RETRY_MS   15000

void ExtMqtt::begin(const ExtPrefs* p, const char* pubkey_hex, const char* name, const char* fw, const char* radio) {
  _p = p;
  StrHelper::strncpy(_pubkey, pubkey_hex, sizeof(_pubkey));
  StrHelper::strncpy(_name, name, sizeof(_name));
  StrHelper::strncpy(_fw, fw, sizeof(_fw));
  StrHelper::strncpy(_radio, radio, sizeof(_radio));
  _mqtt.setBufferSize(1400);
  _mqtt.setKeepAlive(60);
  restart();
}

void ExtMqtt::setName(const char* name) { StrHelper::strncpy(_name, name, sizeof(_name)); }

void ExtMqtt::restart() {
  if (_mqtt.connected()) {
    publishStatus(false);
    _mqtt.disconnect();
  }
  snprintf(_topic_pkt, sizeof(_topic_pkt), "meshcore/%s/%s/packets", _p->mqtt_iata, _pubkey);
  snprintf(_topic_status, sizeof(_topic_status), "meshcore/%s/%s/status", _p->mqtt_iata, _pubkey);
  if (!_p->mqtt_on || _p->wifi_ssid[0] == 0) {
    if (_wifi_started) { WiFi.disconnect(true); WiFi.mode(WIFI_OFF); _wifi_started = false; }
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(_p->wifi_ssid, _p->wifi_pass);
  _wifi_started = true;
  _next_try = millis() + 3000;
}

bool ExtMqtt::connectBroker() {
  if (_p->mqtt_host[0] == 0) return false;
  _mqtt.setServer(_p->mqtt_host, _p->mqtt_port);
  char client_id[40];
  snprintf(client_id, sizeof(client_id), "meshcore_%.16s", _pubkey);
  char lwt[200];
  snprintf(lwt, sizeof(lwt), "{\"status\":\"offline\",\"origin\":\"%s\",\"origin_id\":\"%s\"}", _name, _pubkey);
  bool ok;
  if (_p->mqtt_user[0]) {
    ok = _mqtt.connect(client_id, _p->mqtt_user, _p->mqtt_pass, _topic_status, 0, true, lwt);
  } else {
    ok = _mqtt.connect(client_id, NULL, NULL, _topic_status, 0, true, lwt);
  }
  if (ok) {
    _n_connects++;
    publishStatus(true);
  }
  return ok;
}

void ExtMqtt::publishStatus(bool online) {
  char js[320];
  snprintf(js, sizeof(js),
           "{\"status\":\"%s\",\"origin\":\"%s\",\"origin_id\":\"%s\",\"firmware_version\":\"%s\",\"radio\":\"%s\",\"client_version\":\"meshcore-ext-observer/1.0\"}",
           online ? "online" : "offline", _name, _pubkey, _fw, _radio);
  _mqtt.publish(_topic_status, js, true);
}

void ExtMqtt::loop() {
  if (!_p || !_p->mqtt_on || !_wifi_started) return;
  if (_mqtt.connected()) {
    _mqtt.loop();
    return;
  }
  if ((int32_t)(millis() - _next_try) < 0) return;
  _next_try = millis() + MQTT_RETRY_MS;
  if (WiFi.status() != WL_CONNECTED) return;   // auto-reconnect is running
  connectBroker();
}

void ExtMqtt::onRxRaw(const uint8_t* raw, int len, float snr, float rssi) {
  if (!isActive()) return;
  if (len > (int)sizeof(_raw)) len = sizeof(_raw);
  memcpy(_raw, raw, len);
  _raw_len = len;
  _snr = snr;
  _rssi = rssi;
}

static void fmtTime(uint32_t t, char* iso, char* hms, char* dmy) {
  DateTime dt(t);
  sprintf(iso, "%04d-%02d-%02dT%02d:%02d:%02d", dt.year(), dt.month(), dt.day(), dt.hour(), dt.minute(), dt.second());
  sprintf(hms, "%02d:%02d:%02d", dt.hour(), dt.minute(), dt.second());
  sprintf(dmy, "%d/%d/%d", dt.day(), dt.month(), dt.year());
}

static int fmt1(char* dest, float v) {   // one decimal, no %f dependence
  int x = (int)(v * 10.0f + (v >= 0 ? 0.5f : -0.5f));
  int a = x < 0 ? -x : x;
  return sprintf(dest, "%s%d.%d", x < 0 ? "-" : "", a / 10, a % 10);
}

void ExtMqtt::onRx(const mesh::Packet* pkt, float score, uint32_t rtc_now) {
  if (!isActive() || !_mqtt.connected() || _raw_len == 0) return;

  static char js[1300];
  char iso[24], hms[12], dmy[14], hash[MAX_HASH_SIZE * 2 + 1], snr[10], rssi[10];
  fmtTime(rtc_now, iso, hms, dmy);
  uint8_t h[MAX_HASH_SIZE];
  pkt->calculatePacketHash(h);
  mesh::Utils::toHex(hash, h, MAX_HASH_SIZE);
  fmt1(snr, _snr);
  fmt1(rssi, _rssi);

  int n = snprintf(js, sizeof(js),
                   "{\"origin\":\"%s\",\"origin_id\":\"%s\",\"timestamp\":\"%s\",\"type\":\"PACKET\",\"direction\":\"rx\","
                   "\"time\":\"%s\",\"date\":\"%s\",\"len\":\"%d\",\"packet_type\":\"%d\",\"route\":\"%s\","
                   "\"payload_len\":\"%d\",\"SNR\":\"%s\",\"RSSI\":\"%s\",\"score\":\"%d\",\"hash\":\"%s\",\"raw\":\"",
                   _name, _pubkey, iso, hms, dmy, _raw_len, (int)pkt->getPayloadType(),
                   pkt->isRouteDirect() ? "D" : "F", (int)pkt->payload_len, snr, rssi,
                   (int)(score * 1000), hash);
  if (n < 0 || n + _raw_len * 2 + 4 >= (int)sizeof(js)) return;
  mesh::Utils::toHex(&js[n], _raw, _raw_len);
  n += _raw_len * 2;
  strcpy(&js[n], "\"}");
  if (_mqtt.publish(_topic_pkt, js)) _n_pub++; else _n_fail++;
  _raw_len = 0;
}

void ExtMqtt::onTx(const mesh::Packet* pkt, uint32_t rtc_now) {
  if (!isActive() || !_p->mqtt_tx || !_mqtt.connected()) return;
  static char js[1300];
  uint8_t raw[256];
  int len = pkt->writeTo(raw);
  char iso[24], hms[12], dmy[14], hash[MAX_HASH_SIZE * 2 + 1];
  fmtTime(rtc_now, iso, hms, dmy);
  uint8_t h[MAX_HASH_SIZE];
  pkt->calculatePacketHash(h);
  mesh::Utils::toHex(hash, h, MAX_HASH_SIZE);
  int n = snprintf(js, sizeof(js),
                   "{\"origin\":\"%s\",\"origin_id\":\"%s\",\"timestamp\":\"%s\",\"type\":\"PACKET\",\"direction\":\"tx\","
                   "\"time\":\"%s\",\"date\":\"%s\",\"len\":\"%d\",\"packet_type\":\"%d\",\"route\":\"%s\","
                   "\"payload_len\":\"%d\",\"hash\":\"%s\",\"raw\":\"",
                   _name, _pubkey, iso, hms, dmy, len, (int)pkt->getPayloadType(),
                   pkt->isRouteDirect() ? "D" : "F", (int)pkt->payload_len, hash);
  if (n < 0 || n + len * 2 + 4 >= (int)sizeof(js)) return;
  mesh::Utils::toHex(&js[n], raw, len);
  n += len * 2;
  strcpy(&js[n], "\"}");
  if (_mqtt.publish(_topic_pkt, js)) _n_pub++; else _n_fail++;
}

void ExtMqtt::formatStatus(char* reply) {
  const char* wifi = !_wifi_started ? "off" : (WiFi.status() == WL_CONNECTED ? "up" : "connecting");
  if (WiFi.status() == WL_CONNECTED) {
    IPAddress ip = WiFi.localIP();
    sprintf(reply, "> mqtt=%s wifi=%s ip=%u.%u.%u.%u rssi=%d broker=%s pub=%lu fail=%lu conn=%lu",
            _p->mqtt_on ? "on" : "off", wifi, ip[0], ip[1], ip[2], ip[3], (int)WiFi.RSSI(),
            _mqtt.connected() ? "up" : "down",
            (unsigned long)_n_pub, (unsigned long)_n_fail, (unsigned long)_n_connects);
  } else {
    sprintf(reply, "> mqtt=%s wifi=%s broker=%s pub=%lu fail=%lu",
            _p->mqtt_on ? "on" : "off", wifi, _mqtt.connected() ? "up" : "down",
            (unsigned long)_n_pub, (unsigned long)_n_fail);
  }
}

#endif
