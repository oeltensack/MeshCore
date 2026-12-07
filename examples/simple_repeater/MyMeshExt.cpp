// Repeater extensions (REPEATER_EXT). Hooks are called from MyMesh.cpp; everything that is
// not a one-line hook lives here, to keep the diff against upstream small.
#ifdef REPEATER_EXT

#include "MyMesh.h"

void MyMesh::extBegin() {
  _ext.load(_fs);
}

int MyMesh::extActiveNeighbours() const {
  int n = 0;
#if MAX_NEIGHBOURS
  uint32_t now = const_cast<MyMesh*>(this)->getRTCClock()->getCurrentTime();
  for (int i = 0; i < MAX_NEIGHBOURS; i++) {
    if (neighbours[i].heard_timestamp && now - neighbours[i].heard_timestamp < 30 * 60) n++;
  }
#endif
  return n;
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
  if (!pkt->isRouteFlood()) return;   // direct-routed packets are never suppressed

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
}

static void fmtPct(char* dest, float v) {
  int x = (int)(v * 1000.0f + 0.5f);
  sprintf(dest, "%d.%d%%", x / 10, x % 10);
}

bool MyMesh::extHandleCommand(uint32_t sender_timestamp, const char* command, char* reply) {
  bool changed = false;
  if (_ext.handleCommand(_fs, command, reply, changed)) {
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
