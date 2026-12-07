// Repeater extensions (REPEATER_EXT). Hooks are called from MyMesh.cpp; everything that is
// not a one-line hook lives here, to keep the diff against upstream small.
#ifdef REPEATER_EXT

#include "MyMesh.h"

#if defined(ESP32)
  #include <esp_task_wdt.h>
#endif

void MyMesh::extBegin() {
  _ext.load(_fs);
  _x_last_rx_ms = millis();
  _x_wdt_running = false;
  if (_ext.p.wdt_on) extWatchdogStart();
#if defined(ESP32) && defined(WITH_MQTT_OBSERVER)
  {
    char pub[PUB_KEY_SIZE * 2 + 1];
    mesh::Utils::toHex(pub, self_id.pub_key, PUB_KEY_SIZE);
    char radio[40];
    sprintf(radio, "%d.%03d,%d.%d,%d,%d", (int)_prefs.freq, ((int)(_prefs.freq * 1000)) % 1000,
            (int)_prefs.bw, ((int)(_prefs.bw * 10)) % 10, (int)_prefs.sf, (int)_prefs.cr);
    _xmqtt.begin(&_ext.p, pub, _prefs.node_name, FIRMWARE_VERSION, radio);
  }
#endif
}

// ---------------- watchdog / auto reboot ----------------
void MyMesh::extWatchdogStart() {
  uint32_t secs = _ext.p.wdt_secs < 10 ? 10 : _ext.p.wdt_secs;
#if defined(NRF52_PLATFORM)
  if ((NRF_WDT->RUNSTATUS & 1) == 0) {   // can only be configured once per reset
    // paused while the CPU sleeps (powersaving) or is halted by a debugger
    NRF_WDT->CONFIG = (WDT_CONFIG_HALT_Pause << WDT_CONFIG_HALT_Pos) | (WDT_CONFIG_SLEEP_Pause << WDT_CONFIG_SLEEP_Pos);
    NRF_WDT->CRV = secs * 32768UL;
    NRF_WDT->RREN = WDT_RREN_RR0_Msk;
    NRF_WDT->TASKS_START = 1;
  }
  _x_wdt_running = true;
#elif defined(ESP32)
  esp_task_wdt_init(secs, true);   // panic -> reboot
  esp_task_wdt_add(NULL);          // this (loop) task
  _x_wdt_running = true;
#endif
}

void MyMesh::extWatchdogFeed() {
  if (!_x_wdt_running) return;
#if defined(NRF52_PLATFORM)
  NRF_WDT->RR[0] = WDT_RR_RR_Reload;
#elif defined(ESP32)
  esp_task_wdt_reset();
#endif
}

void MyMesh::extCheckReboot() {
  uint32_t now = millis();
  bool idle = _mgr->getOutboundTotal() == 0 && !_radio->isReceiving();
  if (_ext.p.reboot_hours && uptime_millis >= (uint64_t)_ext.p.reboot_hours * 3600000ULL && idle) {
    MESH_DEBUG_PRINTLN("ext: scheduled reboot");
    board.reboot();
  }
  if (_ext.p.rxstall_mins && (uint32_t)(now - _x_last_rx_ms) >= (uint32_t)_ext.p.rxstall_mins * 60000UL && idle) {
    MESH_DEBUG_PRINTLN("ext: nothing received for %d min -> reboot", (int)_ext.p.rxstall_mins);
    board.reboot();
  }
}

void MyMesh::extFormatSys(char* reply) {
  uint32_t ago = (millis() - _x_last_rx_ms) / 1000;
  sprintf(reply, "> wdt=%s/%us reboot.hours=%u rxstall=%um lastrx=%lus reset=%s",
          _x_wdt_running ? "run" : (_ext.p.wdt_on ? "on(reboot)" : "off"), (unsigned)_ext.p.wdt_secs,
          (unsigned)_ext.p.reboot_hours, (unsigned)_ext.p.rxstall_mins, (unsigned long)ago,
          board.getResetReasonString(board.getResetReason()));
}

// "do <cmd1>; <cmd2>; ..." – several commands in one remote round trip
void MyMesh::extRunBatch(uint32_t sender_timestamp, const char* cmds, char* reply) {
  char buf[160];
  StrHelper::strncpy(buf, cmds, sizeof(buf));
  int ok = 0, n = 0;
  char err[100];
  err[0] = 0;
  char* sp = buf;
  while (sp && *sp) {
    char* ep = strchr(sp, ';');
    if (ep) *ep++ = 0;
    while (*sp == ' ') sp++;
    char* end = sp + strlen(sp);
    while (end > sp && end[-1] == ' ') *--end = 0;
    if (*sp && memcmp(sp, "do ", 3) != 0) {
      char sub[160];
      char cmd[160];
      StrHelper::strncpy(cmd, sp, sizeof(cmd));
      sub[0] = 0;
      handleCommand(sender_timestamp, cmd, sub);
      n++;
      if (memcmp(sub, "Err", 3) == 0 || memcmp(sub, "Error", 5) == 0) {
        if (err[0] == 0) snprintf(err, sizeof(err), " | %.30s: %.50s", sp, sub);
      } else {
        ok++;
      }
    }
    sp = ep;
  }
  snprintf(reply, 160, "> %d/%d ok%s", ok, n, err);
}

int MyMesh::extActiveNeighbours() const {
  int n = 0;
  uint32_t now_s = const_cast<MyMesh*>(this)->getRTCClock()->getCurrentTime();
  int heard = _xnbr.countActive(now_s, 30 * 60);
#if MAX_NEIGHBOURS
  uint32_t now = const_cast<MyMesh*>(this)->getRTCClock()->getCurrentTime();
  for (int i = 0; i < MAX_NEIGHBOURS; i++) {
    if (neighbours[i].heard_timestamp && now - neighbours[i].heard_timestamp < 30 * 60) n++;
  }
#endif
  return heard > n ? heard : n;
}

// t = airtime * txdelay factor (stock window is [0, 5*t])
uint32_t MyMesh::extFloodDelay(const mesh::Packet* packet, uint32_t t) {
  uint32_t window = 5 * t;
  if (_ext.p.txd_mode == TXD_MODE_STOCK || !packet->isRouteFlood()) {
    return getRNG()->nextInt(0, window + 1);
  }
  if (_ext.p.txd_mode == TXD_MODE_ADAPTIVE) {
    window = (uint32_t)(window * _xradio.loadFactor(_ext.p.txd_load_max, extActiveNeighbours()));
  }
  float rnd = getRNG()->nextInt(0, 10001) / 10000.0f;
  _xradio.n_delayed++;
  return ExtRadio::snrDelay(packet->getSNR(), _prefs.sf, window, rnd, _ext.p.txd_snr_weight);
}

// called for every parsed RX packet, before it is processed
void MyMesh::extOnRx(mesh::Packet* pkt) {
  _x_last_rx_ms = millis();
  if (!pkt->isRouteFlood()) return;   // direct-routed packets are never suppressed

  // neighbour statistics: last hop of a flood path, or sender of a zero-hop advert
  {
    uint32_t now_s = getRTCClock()->getCurrentTime();
    int16_t rssi = (int16_t)_radio->getLastRSSI();
    uint8_t n = pkt->getPathHashCount();
    if (n > 0) {
      uint8_t sz = pkt->getPathHashSize();
      _xnbr.record(&pkt->path[(n - 1) * sz], sz, pkt->getSNR(), rssi, now_s);
    } else if (pkt->getPayloadType() == PAYLOAD_TYPE_ADVERT && pkt->payload_len >= PUB_KEY_SIZE) {
      _xnbr.record(pkt->payload, 3, pkt->getSNR(), rssi, now_s);
    }
  }

  // is the same packet waiting in our TX queue?
  uint8_t hash[MAX_HASH_SIZE];
  bool have_hash = false;
  for (int i = 0; i < _mgr->getOutboundTotal(); i++) {
    mesh::Packet* q = _mgr->getOutboundByIdx(i);
    if (q == NULL || !q->isRouteFlood() || q->getPayloadType() != pkt->getPayloadType()) continue;
    if (q->payload_len != pkt->payload_len) continue;
    if (!have_hash) { pkt->calculatePacketHash(hash); have_hash = true; }
    uint8_t qh[MAX_HASH_SIZE];
    q->calculatePacketHash(qh);
    if (memcmp(hash, qh, MAX_HASH_SIZE) != 0) continue;

    // only echoes from the same or a later hop count: a copy from the hop before us
    // says nothing about whether our area is covered
    if (pkt->getPathHashCount() >= q->getPathHashCount()) {
      if (_xradio.onEcho(hash, pkt->getSNR(), _ext.p.echo_on, extEchoSnr(), extEchoCount())) {
        _mgr->removeOutboundByIdx(i);
        _mgr->free(q);
        MESH_DEBUG_PRINTLN("ext: flood copy suppressed (echo SNR=%d)", (int)pkt->getSNR());
      }
    }
    return;
  }
}

float MyMesh::extEchoSnr() const { return _ext.p.echo_snr; }
uint8_t MyMesh::extEchoCount() const { return _ext.p.echo_count; }

void MyMesh::extLoop() {
  uint32_t now = millis();
  _xradio.updateLoad(now, getTotalAirTime() + getReceiveAirTime());
  extWatchdogFeed();
  extCheckReboot();
#if defined(ESP32) && defined(WITH_MQTT_OBSERVER)
  _xmqtt.loop();
#endif
}

static void fmtPct(char* dest, float v) {
  int x = (int)(v * 1000.0f + 0.5f);
  sprintf(dest, "%d.%d%%", x / 10, x % 10);
}

// rough LiPo/Li-Ion state of charge from resting voltage
static int battPercent(uint16_t mv) {
  static const uint16_t MV[]  = { 3270, 3610, 3690, 3710, 3730, 3750, 3770, 3790, 3800, 3820, 3840, 3850, 3870, 3910, 3950, 3980, 4020, 4080, 4110, 4150, 4200 };
  if (mv == 0) return -1;
  if (mv <= MV[0]) return 0;
  for (int i = 1; i < (int)(sizeof(MV) / sizeof(MV[0])); i++) {
    if (mv <= MV[i]) {
      return (i - 1) * 5 + (int)((mv - MV[i - 1]) * 5 / (MV[i] - MV[i - 1]));
    }
  }
  return 100;
}

void MyMesh::extAddTelemetry(CayenneLPP& lpp) {
  if (!_ext.p.telem_ext) return;
  int pct = battPercent(board.getBattMilliVolts());
  if (pct >= 0) lpp.addPercentage(TELEM_CHANNEL_SELF, pct);
  lpp.addDigitalInput(TELEM_CHANNEL_SELF, board.isExternalPowered() ? 1 : 0);
  lpp.addDigitalOutput(TELEM_CHANNEL_SELF, board.isSolarChargerActive() ? 1 : 0);
}

static void fmtSnr4(char* dest, int v4) {   // x4 -> "-3.2"
  int a = v4 < 0 ? -v4 : v4;
  sprintf(dest, "%s%d.%d", v4 < 0 ? "-" : "", a / 4, (a % 4) * 25 / 10);
}

void MyMesh::extFormatTelem(char* reply) {
  uint16_t mv = board.getBattMilliVolts();
  int pct = battPercent(mv);
  float t = board.getMCUTemperature();
  uint32_t up = (uint32_t)(uptime_millis / 1000);
  char temp[12];
  if (isnan(t)) strcpy(temp, "n/a");
  else sprintf(temp, "%d.%dC", (int)t, abs((int)(t * 10)) % 10);
  char util[12];
  fmtPct(util, _xradio.load_util);
  sprintf(reply, "> batt=%umV %d%% ext=%s solar=%s temp=%s up=%lud%02luh nf=%d util=%s",
          (unsigned)mv, pct, board.isExternalPowered() ? "yes" : "no",
          board.isSolarChargerActive() ? "chg" : "no", temp,
          (unsigned long)(up / 86400), (unsigned long)((up / 3600) % 24),
          (int)_radio->getNoiseFloor(), util);
}

// one line per neighbour, paged (remote replies are limited to ~160 chars)
void MyMesh::extFormatNbrStats(int start, char* reply) {
  uint32_t now = getRTCClock()->getCurrentTime();
  char* dp = reply;
  int room = 150;
  int i = start;
  int shown = 0;
  dp[0] = 0;
  for (; i < EXT_NBR_STATS_MAX; i++) {
    const ExtNbrEntry& e = _xnbr.tab[i];
    if (e.id_len == 0) continue;
    char id[8], mn[8], av[8], mx[8], line[80];
    mesh::Utils::toHex(id, e.id, e.id_len);
    fmtSnr4(mn, e.snr_min4);
    fmtSnr4(av, (int)(e.snr_sum * 4.0f / (float)e.count));
    fmtSnr4(mx, e.snr_max4);
    uint32_t age = now - e.last_heard;
    int n = snprintf(line, sizeof(line), "%s%s n%lu snr%s/%s/%s rssi%d %lum",
                     shown ? "\n" : "", id, (unsigned long)e.count, mn, av, mx,
                     (int)(e.rssi_sum / (int32_t)e.count), (unsigned long)(age / 60));
    if (n >= room) break;
    memcpy(dp, line, n + 1);
    dp += n;
    room -= n;
    shown++;
  }
  // more entries after i?
  int more = -1;
  for (int k = i; k < EXT_NBR_STATS_MAX; k++) { if (_xnbr.tab[k].id_len) { more = k; break; } }
  if (more >= 0) sprintf(dp, "\n+%d", more);
  if (shown == 0 && more < 0) strcpy(reply, "> no neighbours heard yet");
}

bool MyMesh::extHandleCommand(uint32_t sender_timestamp, const char* command, char* reply) {
  bool changed = false;
  if (_ext.handleCommand(_fs, command, reply, changed)) {
    if (changed && memcmp(command, "set wdt", 7) == 0 && _ext.p.wdt_on && !_x_wdt_running) extWatchdogStart();
#if defined(ESP32) && defined(WITH_MQTT_OBSERVER)
    if (changed && (memcmp(command, "set mqtt", 8) == 0 || memcmp(command, "set wifi.", 9) == 0)) _xmqtt.restart();
#endif
    return true;
  }
  if (memcmp(command, "do ", 3) == 0) {
    extRunBatch(sender_timestamp, &command[3], reply);
    return true;
  }
  if (strcmp(command, "sys") == 0) {
    extFormatSys(reply);
    return true;
  }
#if defined(ESP32) && defined(WITH_MQTT_OBSERVER)
  if (strcmp(command, "mqtt") == 0) {
    _xmqtt.formatStatus(reply);
    return true;
  }
  if (strcmp(command, "mqtt restart") == 0) {
    _xmqtt.restart();
    strcpy(reply, "OK");
    return true;
  }
#endif
  if (strcmp(command, "telem") == 0) {
    extFormatTelem(reply);
    return true;
  }
  if (strcmp(command, "nstats reset") == 0) {
    _xnbr.reset();
    strcpy(reply, "OK");
    return true;
  }
  if (strcmp(command, "nstats") == 0 || memcmp(command, "nstats ", 7) == 0) {
    extFormatNbrStats(command[6] ? atoi(&command[7]) : 0, reply);
    return true;
  }
  if (strcmp(command, "radio.ext") == 0 || strcmp(command, "ext stats") == 0) {
    char util[12];
    fmtPct(util, _xradio.load_util);
    sprintf(reply, "> txd=%s load=%s x%d.%02d nbrs=%d echoes=%u suppressed=%u",
            _ext.p.txd_mode == TXD_MODE_ADAPTIVE ? "adaptive" : (_ext.p.txd_mode == TXD_MODE_SNR ? "snr" : "stock"),
            util,
            (int)_xradio.loadFactor(_ext.p.txd_load_max, extActiveNeighbours()),
            ((int)(_xradio.loadFactor(_ext.p.txd_load_max, extActiveNeighbours()) * 100)) % 100,
            extActiveNeighbours(), (unsigned)_xradio.n_echoes, (unsigned)_xradio.n_suppressed);
    return true;
  }
  return false;
}

#endif
