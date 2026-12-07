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
  _x_batt = 0;
  _x_crit_count = 0;
  _x_next_batt = millis() + 30000UL;   // first battery check after 30 s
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
    // same payload in another scope (e.g. our own scope-bridge copy) is not an echo of this one
    if (q->hasTransportCodes() != pkt->hasTransportCodes()) continue;
    if (q->hasTransportCodes() && q->transport_codes[0] != pkt->transport_codes[0]) continue;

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

// battery save mode suppresses more aggressively: one echo of any strength is enough
float MyMesh::extEchoSnr() const { return (_ext.p.solar_on && _x_batt) ? -99.0f : _ext.p.echo_snr; }
uint8_t MyMesh::extEchoCount() const { return (_ext.p.solar_on && _x_batt) ? 1 : _ext.p.echo_count; }

void MyMesh::extLoop() {
  uint32_t now = millis();
  _xradio.updateLoad(now, getTotalAirTime() + getReceiveAirTime());
  extWatchdogFeed();
  extCheckReboot();
  extSolarCheck();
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
  if (extListCommand(command, reply)) return true;
  if (memcmp(command, "profile", 7) == 0 && (command[7] == 0 || command[7] == ' ')) {
    extApplyProfile(command[7] ? &command[8] : "", reply);
    return true;
  }
  if (strcmp(command, "filters") == 0) {
    sprintf(reply, "> minsnr=%lu hash=%lu hops=%lu rate=%lu advthr=%lu solar=%lu bridged=%lu seenclr=%lu batt=%s",
            (unsigned long)_xfs.n_minsnr, (unsigned long)_xfs.n_hashfilter, (unsigned long)_xfs.n_regionhops,
            (unsigned long)_xfs.n_rate, (unsigned long)_xfs.n_advthr, (unsigned long)_xfs.n_solar,
            (unsigned long)_xfs.n_bridged, (unsigned long)_xfs.n_seen_cleared,
            _x_batt == 0 ? "ok" : (_x_batt == 1 ? "save" : "crit"));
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

// ======================== repeater filters ========================

static uint32_t key4(const uint8_t* b) { uint32_t k; memcpy(&k, b, 4); return k; }

bool MyMesh::extHashFilterPass(const mesh::Packet* packet) const {
  if (_ext.p.hf_mode == HF_MODE_OFF || _ext.p.hf_count == 0) return true;
  uint8_t n = packet->getPathHashCount();
  uint8_t sz = packet->getPathHashSize();
  if (n == 0) return true;   // heard directly from the originator (allowPacketForward runs before we append our hash)
  bool hit = false;
  for (uint8_t i = 0; i < n && !hit; i++) {
    uint8_t idx;
    if (_ext.p.hf_match == HF_MATCH_LAST) { if (i > 0) break; idx = n - 1; }
    else if (_ext.p.hf_match == HF_MATCH_FIRST) { if (i > 0) break; idx = 0; }
    else idx = i;
    uint8_t b = packet->path[idx * sz];   // first byte of the hop hash
    for (uint8_t k = 0; k < _ext.p.hf_count; k++) {
      if (_ext.p.hf_list[k] == b) { hit = true; break; }
    }
  }
  return _ext.p.hf_mode == HF_MODE_BLOCK ? !hit : hit;
}

// called at the end of allowPacketForward() (stock checks already passed)
bool MyMesh::extAllowForward(const mesh::Packet* packet) {
  if (!packet->isRouteFlood()) return true;    // direct routes are never filtered here
  uint8_t type = packet->getPayloadType();

  if (_ext.p.solar_on && _x_batt == 2) { _xfs.n_solar++; return false; }
  if (_ext.p.solar_on && _x_batt == 1 && type == PAYLOAD_TYPE_ADVERT) { _xfs.n_solar++; return false; }

  if (_ext.p.fwd_minsnr > -98.0f && packet->getSNR() < _ext.p.fwd_minsnr) { _xfs.n_minsnr++; return false; }

  if (!extHashFilterPass(packet)) { _xfs.n_hashfilter++; return false; }

  if (recv_pkt_region) {
    const char* rname = recv_pkt_region->isWildcard() ? "*" : recv_pkt_region->name;
    for (int i = 0; i < EXT_RHOPS_MAX; i++) {
      if (_ext.p.rhops[i].name[0] && strcmp(_ext.p.rhops[i].name, rname) == 0) {
        if (packet->getPathHashCount() >= _ext.p.rhops[i].max_hops) { _xfs.n_regionhops++; return false; }
        break;
      }
    }
  }

  uint32_t now = millis();
  if (type == PAYLOAD_TYPE_ADVERT && _ext.p.advert_throttle && packet->payload_len >= 4) {
    if (!_xadvthr.allow(key4(packet->payload), now, (uint32_t)_ext.p.advert_throttle * 60000UL)) {
      _xfs.n_advthr++;
      return false;
    }
  }

  if (_ext.p.rate_limit) {
    // source key: who sent it (as far as the packet tells) + where it entered the mesh
    uint32_t key = (uint32_t)type << 24;
    if (packet->getPathHashCount() > 0) key |= (uint32_t)packet->path[0] << 16;   // first repeater
    if (type == PAYLOAD_TYPE_ADVERT || type == PAYLOAD_TYPE_ANON_REQ) {
      if (packet->payload_len >= 3) key |= (type == PAYLOAD_TYPE_ADVERT) ? (packet->payload[0] << 8 | packet->payload[1])
                                                                          : (packet->payload[1] << 8 | packet->payload[2]);
    } else if (type == PAYLOAD_TYPE_TXT_MSG || type == PAYLOAD_TYPE_REQ || type == PAYLOAD_TYPE_RESPONSE || type == PAYLOAD_TYPE_PATH) {
      if (packet->payload_len >= 2) key |= packet->payload[1];   // src hash
    } else if (type == PAYLOAD_TYPE_GRP_TXT || type == PAYLOAD_TYPE_GRP_DATA) {
      if (packet->payload_len >= 1) key |= (uint32_t)packet->payload[0] << 8;   // channel hash
    }
    if (type != PAYLOAD_TYPE_ACK && !_xrate.allow(key, now, _ext.p.rate_limit)) { _xfs.n_rate++; return false; }
  }
  return true;
}

// a flood was refused because its scope is not allowed here
void MyMesh::extOnScopeDenied(const mesh::Packet* packet) {
  if (!_ext.p.seen_scoped || packet->getPayloadType() == PAYLOAD_TYPE_ADVERT) return;
  // forget it, so the same payload arriving later in an allowed scope (scope bridge,
  // multi-scope sender) is not dropped as a duplicate
  getTables()->clear(packet);
  _xfs.n_seen_cleared++;
}

static bool bridgeableType(uint8_t t) {
  return t == PAYLOAD_TYPE_TXT_MSG || t == PAYLOAD_TYPE_GRP_TXT || t == PAYLOAD_TYPE_GRP_DATA ||
         t == PAYLOAD_TYPE_REQ || t == PAYLOAD_TYPE_RESPONSE || t == PAYLOAD_TYPE_PATH || t == PAYLOAD_TYPE_ACK;
}

// scope bridge: the packet is about to be re-transmitted in scope A; queue a copy in scope B first.
// The copy goes out BEFORE our own A-forward: neighbours on the B side then hear B first (A-side
// neighbours have mostly seen the packet already, it came from there).
mesh::DispatcherAction MyMesh::extAfterRecv(mesh::Packet* pkt, mesh::DispatcherAction action) {
  if (action == ACTION_RELEASE || action == ACTION_MANUAL_HOLD) return action;
  if (pkt->getRouteType() != ROUTE_TYPE_TRANSPORT_FLOOD || recv_pkt_region == NULL || recv_pkt_region->isWildcard()) return action;
  if (!bridgeableType(pkt->getPayloadType())) return action;
  if (pkt->getPathHashCount() > _ext.p.sb_maxhops) return action;

  uint8_t pri = (action >> 24) - 1;
  uint32_t d = action & 0xFFFFFF;
  uint32_t extra = 0;
  for (int i = 0; i < EXT_SBRIDGE_MAX; i++) {
    const char* target = NULL;
    if (_ext.p.sbridge[i].a[0] == 0) continue;
    if (strcmp(_ext.p.sbridge[i].a, recv_pkt_region->name) == 0) target = _ext.p.sbridge[i].b;
    else if (strcmp(_ext.p.sbridge[i].b, recv_pkt_region->name) == 0) target = _ext.p.sbridge[i].a;
    if (target == NULL) continue;
    RegionEntry* t = region_map.findByName(target);
    if (t == NULL) continue;
    TransportKey k;
    if (region_map.getTransportKeysFor(*t, &k, 1) == 0) continue;
    mesh::Packet* copy = obtainNewPacket();
    if (copy == NULL) break;
    *copy = *pkt;
    copy->transport_codes[0] = k.calcTransportCode(copy);
    copy->transport_codes[1] = 0;
    sendPacket(copy, pri, d + extra);
    extra += _radio->getEstAirtimeFor(copy->getRawLength()) + 40;
    _xfs.n_bridged++;
  }
  if (extra == 0) return action;
  return ACTION_RETRANSMIT_DELAYED(pri, d + extra);   // own forward after the bridged copies
}

// ======================== solar / battery mode ========================

void MyMesh::extSolarCheck() {
  uint32_t now = millis();
  if ((int32_t)(now - _x_next_batt) < 0) return;
  _x_next_batt = now + 60000UL;
  uint8_t prev = _x_batt;
  if (!_ext.p.solar_on) {
    _x_batt = 0;
  } else {
    uint16_t mv = board.getBattMilliVolts();
    if (board.isExternalPowered() || mv == 0) {
      _x_batt = 0; _x_crit_count = 0;
    } else if (mv < _ext.p.solar_crit_mv) {
      if (++_x_crit_count >= 3) _x_batt = 2; else if (_x_batt == 0) _x_batt = 1;
    } else {
      _x_crit_count = 0;
      if (mv < _ext.p.solar_save_mv) _x_batt = 1;
      else if (mv > _ext.p.solar_save_mv + 100) _x_batt = 0;   // hysteresis
      else if (_x_batt == 2) _x_batt = 1;
    }
  }
  if (_x_batt != prev) {
    if (_x_batt == 0) radio_driver.setTxPower(_prefs.tx_power_dbm);
    else radio_driver.setTxPower(_prefs.tx_power_dbm < _ext.p.solar_txmax ? _prefs.tx_power_dbm : _ext.p.solar_txmax);
    MESH_DEBUG_PRINTLN("ext: battery state %d -> %d", (int)prev, (int)_x_batt);
  }
  if (_x_batt == 2 && _ext.p.solar_sleep && _mgr->getOutboundTotal() == 0) {
    if (dirty_contacts_expiry) { acl.save(_fs); dirty_contacts_expiry = 0; }
#if defined(NRF52_PLATFORM) && defined(NRF52_POWER_MANAGEMENT)
    board.shutdownLowVoltage();
#endif
  }
}

// ======================== list settings: hash filter, region hops, scope bridge ========================

static bool parseHexByte(const char* s, uint8_t& out) {
  if (!s[0] || !s[1]) return false;
  return mesh::Utils::fromHex(&out, 1, (char*)s);
}

bool MyMesh::extListCommand(const char* command, char* reply) {
  // ---- hashfilter ----
  if (memcmp(command, "hashfilter", 10) == 0 && (command[10] == 0 || command[10] == ' ')) {
    const char* arg = command[10] ? &command[11] : "";
    if (memcmp(arg, "add ", 4) == 0 || memcmp(arg, "del ", 4) == 0) {
      bool add = arg[0] == 'a';
      const char* sp = &arg[4];
      int n = 0;
      while (*sp) {
        while (*sp == ' ' || *sp == ',') sp++;
        if (!*sp) break;
        char hx[3] = { sp[0], sp[1], 0 };
        uint8_t b;
        if (!parseHexByte(hx, b)) { strcpy(reply, "Err - hex bytes, e.g. hashfilter add 3F A1"); return true; }
        int found = -1;
        for (int k = 0; k < _ext.p.hf_count; k++) if (_ext.p.hf_list[k] == b) { found = k; break; }
        if (add && found < 0) {
          if (_ext.p.hf_count >= EXT_HF_MAX) { sprintf(reply, "Err - max %d entries", EXT_HF_MAX); return true; }
          _ext.p.hf_list[_ext.p.hf_count++] = b;
        } else if (!add && found >= 0) {
          _ext.p.hf_list[found] = _ext.p.hf_list[--_ext.p.hf_count];
        }
        n++;
        sp += 2;
      }
      _ext.save(_fs);
      sprintf(reply, "OK - %d entries", _ext.p.hf_count);
      return true;
    }
    if (strcmp(arg, "clear") == 0) {
      _ext.p.hf_count = 0;
      _ext.save(_fs);
      strcpy(reply, "OK");
      return true;
    }
    char* dp = reply;
    dp += sprintf(dp, "> mode=%s match=%s list=", _ext.p.hf_mode == HF_MODE_BLOCK ? "block" : (_ext.p.hf_mode == HF_MODE_ALLOW ? "allow" : "off"),
                  _ext.p.hf_match == HF_MATCH_LAST ? "last" : (_ext.p.hf_match == HF_MATCH_FIRST ? "first" : "any"));
    for (int k = 0; k < _ext.p.hf_count; k++) dp += sprintf(dp, "%s%02X", k ? "," : "", _ext.p.hf_list[k]);
    if (_ext.p.hf_count == 0) strcpy(dp, "-");
    return true;
  }

  // ---- regionhops <name> <n|off> ----
  if (memcmp(command, "regionhops", 10) == 0 && (command[10] == 0 || command[10] == ' ')) {
    const char* arg = command[10] ? &command[11] : "";
    if (*arg == 0) {
      char* dp = reply;
      dp += sprintf(dp, ">");
      int shown = 0;
      for (int i = 0; i < EXT_RHOPS_MAX; i++) {
        if (_ext.p.rhops[i].name[0] == 0) continue;
        dp += snprintf(dp, 40, " %s=%u", _ext.p.rhops[i].name, (unsigned)_ext.p.rhops[i].max_hops);
        shown++;
      }
      if (!shown) strcpy(dp, " none");
      return true;
    }
    char name[31];
    const char* sp = strchr(arg, ' ');
    if (sp == NULL || sp - arg >= (int)sizeof(name)) { strcpy(reply, "Err - regionhops <name|*> <hops|off>"); return true; }
    memcpy(name, arg, sp - arg); name[sp - arg] = 0;
    sp++;
    int slot = -1, free_slot = -1;
    for (int i = 0; i < EXT_RHOPS_MAX; i++) {
      if (_ext.p.rhops[i].name[0] == 0) { if (free_slot < 0) free_slot = i; continue; }
      if (strcmp(_ext.p.rhops[i].name, name) == 0) slot = i;
    }
    if (strcmp(sp, "off") == 0) {
      if (slot >= 0) memset(&_ext.p.rhops[slot], 0, sizeof(_ext.p.rhops[slot]));
    } else {
      int h = atoi(sp);
      if (h < 0 || h > 63) { strcpy(reply, "Err - hops 0..63"); return true; }
      if (strcmp(name, "*") != 0 && region_map.findByName(name) == NULL) { strcpy(reply, "Err - unknown region"); return true; }
      if (slot < 0) slot = free_slot;
      if (slot < 0) { sprintf(reply, "Err - max %d entries", EXT_RHOPS_MAX); return true; }
      StrHelper::strncpy(_ext.p.rhops[slot].name, name, sizeof(_ext.p.rhops[slot].name));
      _ext.p.rhops[slot].max_hops = h;
    }
    _ext.save(_fs);
    strcpy(reply, "OK");
    return true;
  }

  // ---- scopebridge add|del <a> <b> ----
  if (memcmp(command, "scopebridge", 11) == 0 && (command[11] == 0 || command[11] == ' ')) {
    const char* arg = command[11] ? &command[12] : "";
    if (*arg == 0) {
      char* dp = reply;
      dp += sprintf(dp, "> maxhops=%u", (unsigned)_ext.p.sb_maxhops);
      int shown = 0;
      for (int i = 0; i < EXT_SBRIDGE_MAX; i++) {
        if (_ext.p.sbridge[i].a[0] == 0) continue;
        dp += snprintf(dp, 70, " %s<->%s", _ext.p.sbridge[i].a, _ext.p.sbridge[i].b);
        shown++;
      }
      if (!shown) strcpy(dp, " none");
      return true;
    }
    bool add = memcmp(arg, "add ", 4) == 0;
    bool del = memcmp(arg, "del ", 4) == 0;
    if (!add && !del) { strcpy(reply, "Err - scopebridge add|del <region-a> <region-b>"); return true; }
    char a[31], b[31];
    const char* sp = &arg[4];
    const char* mid = strchr(sp, ' ');
    if (mid == NULL || mid - sp >= (int)sizeof(a) || strlen(mid + 1) >= sizeof(b) || mid[1] == 0) {
      strcpy(reply, "Err - scopebridge add|del <region-a> <region-b>");
      return true;
    }
    memcpy(a, sp, mid - sp); a[mid - sp] = 0;
    strcpy(b, mid + 1);
    int slot = -1, free_slot = -1;
    for (int i = 0; i < EXT_SBRIDGE_MAX; i++) {
      if (_ext.p.sbridge[i].a[0] == 0) { if (free_slot < 0) free_slot = i; continue; }
      if ((strcmp(_ext.p.sbridge[i].a, a) == 0 && strcmp(_ext.p.sbridge[i].b, b) == 0) ||
          (strcmp(_ext.p.sbridge[i].a, b) == 0 && strcmp(_ext.p.sbridge[i].b, a) == 0)) slot = i;
    }
    if (del) {
      if (slot >= 0) memset(&_ext.p.sbridge[slot], 0, sizeof(_ext.p.sbridge[slot]));
    } else if (slot < 0) {
      if (region_map.findByName(a) == NULL || region_map.findByName(b) == NULL) {
        strcpy(reply, "Err - both regions must exist (region put ...)");
        return true;
      }
      if (free_slot < 0) { sprintf(reply, "Err - max %d bridges", EXT_SBRIDGE_MAX); return true; }
      StrHelper::strncpy(_ext.p.sbridge[free_slot].a, a, sizeof(_ext.p.sbridge[free_slot].a));
      StrHelper::strncpy(_ext.p.sbridge[free_slot].b, b, sizeof(_ext.p.sbridge[free_slot].b));
    }
    _ext.save(_fs);
    strcpy(reply, "OK");
    return true;
  }
  return false;
}

// ======================== role profiles ========================
// A profile only sets existing settings (ext + txdelay), everything can be fine-tuned afterwards.
bool MyMesh::extApplyProfile(const char* name, char* reply) {
  ExtPrefs& p = _ext.p;
  if (strcmp(name, "bridge") == 0) {
    // long-range bridge (high site): always relays, goes last so local repeaters serve their area first
    p.txd_mode = TXD_MODE_SNR; p.txd_snr_weight = 50;
    p.echo_on = 0;
    p.fwd_minsnr = -99.0f;
    _prefs.tx_delay_factor = 1.2f; _prefs.direct_tx_delay_factor = 0.3f;
  } else if (strcmp(name, "local") == 0) {
    // local node in a dense area: quick, steps back when neighbours already covered it
    p.txd_mode = TXD_MODE_ADAPTIVE; p.txd_snr_weight = 60; p.txd_load_max = 2.0f;
    p.echo_on = 1; p.echo_snr = 3.0f; p.echo_count = 2;
    _prefs.tx_delay_factor = 0.4f; _prefs.direct_tx_delay_factor = 0.2f;
  } else if (strcmp(name, "solar") == 0) {
    // solar/battery node: saves airtime and energy
    p.txd_mode = TXD_MODE_ADAPTIVE; p.txd_snr_weight = 60; p.txd_load_max = 2.5f;
    p.echo_on = 1; p.echo_snr = 3.0f; p.echo_count = 2;
    p.solar_on = 1;
    _prefs.tx_delay_factor = 0.7f; _prefs.direct_tx_delay_factor = 0.2f;
  } else if (strcmp(name, "stock") == 0) {
    // radio + forwarding back to upstream behaviour; MQTT/watchdog/list settings stay
    ExtConfig def;
    def.setDefaults();
    p.txd_mode = def.p.txd_mode; p.txd_snr_weight = def.p.txd_snr_weight; p.txd_load_max = def.p.txd_load_max;
    p.echo_on = def.p.echo_on; p.echo_snr = def.p.echo_snr; p.echo_count = def.p.echo_count;
    p.fwd_minsnr = def.p.fwd_minsnr; p.rate_limit = def.p.rate_limit; p.advert_throttle = def.p.advert_throttle;
    p.hf_mode = HF_MODE_OFF; p.solar_on = 0;
    _prefs.tx_delay_factor = 0.5f; _prefs.direct_tx_delay_factor = 0.3f;
  } else {
    strcpy(reply, "Err - profile bridge|local|solar|stock");
    return false;
  }
  _ext.save(_fs);
  savePrefs();
  sprintf(reply, "OK - %s: txd=%s echo=%s solar=%s txdelay=%d.%d", name,
          p.txd_mode == TXD_MODE_ADAPTIVE ? "adaptive" : (p.txd_mode == TXD_MODE_SNR ? "snr" : "stock"),
          p.echo_on ? "on" : "off", p.solar_on ? "on" : "off",
          (int)_prefs.tx_delay_factor, ((int)(_prefs.tx_delay_factor * 10 + 0.5f)) % 10);
  return true;
}

#endif
