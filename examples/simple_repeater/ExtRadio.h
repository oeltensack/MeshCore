#pragma once
/*
 * ExtRadio – collision avoidance for flood forwarding (REPEATER_EXT)
 *
 *  - SNR ordered tx delay: a repeater that heard the packet weakly is far from the
 *    previous hop and adds the most new coverage, so it goes first. Strong receivers
 *    wait. Part of the window stays random so equally placed repeaters still spread.
 *  - Adaptive window: the window is stretched by measured channel load (RX airtime share)
 *    and by the number of neighbour repeaters heard recently.
 *  - Echo suppression: while our flood copy waits in the queue we keep listening. If a
 *    neighbour at the same or a later hop already repeated it (one strong echo, or N echoes),
 *    our copy is dropped. Direct-routed packets are never touched.
 *
 * Pure logic, no radio access – MyMesh feeds it.
 */

#include <stdint.h>
#include <string.h>

class ExtRadio {
public:
  // statistics
  uint32_t n_echoes = 0, n_suppressed = 0, n_delayed = 0;
  float    load_util = 0.0f;     // EMA of RX+TX airtime share (0..1)

  // -------- adaptive window --------
  // call about once per second with running airtime totals (ms)
  void updateLoad(uint32_t now_ms, uint32_t air_total_ms) {
    if (_load_t0 == 0) { _load_t0 = now_ms; _load_air0 = air_total_ms; return; }
    uint32_t dt = now_ms - _load_t0;
    if (dt < 10000) return;    // 10 s buckets
    float u = (float)(air_total_ms - _load_air0) / (float)dt;
    if (u < 0) u = 0;
    if (u > 1) u = 1;
    load_util = load_util * 0.8f + u * 0.2f;   // ~50 s time constant
    _load_t0 = now_ms;
    _load_air0 = air_total_ms;
  }

  float loadFactor(float load_max, int neighbours) const {
    float f = 1.0f + 3.0f * load_util;                   // 10 % airtime -> x1.3, 33 % -> x2
    if (neighbours > 2) f += 0.15f * (neighbours - 2);   // dense area: more room to spread
    if (f > load_max) f = load_max;
    if (f < 1.0f) f = 1.0f;
    return f;
  }

  // window: the stock random window (5 * airtime * txdelay), rnd: 0..1
  static uint32_t snrDelay(float rx_snr, uint8_t sf, uint32_t window, float rnd, uint8_t snr_weight_pct) {
    float weak = snrFloor(sf) + 3.0f;           // just above the decode limit
    float f = (rx_snr - weak) / 13.0f;          // 13 dB span weak -> strong
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    float w = snr_weight_pct / 100.0f;
    return (uint32_t)(f * w * window + rnd * (1.0f - w) * window);
  }

  static float snrFloor(uint8_t sf) { return -2.5f * ((float)sf - 4.0f); }

  // -------- echo suppression --------
  // returns true -> drop our queued copy
  bool onEcho(const uint8_t* hash, float snr, bool enabled, float strong_snr, uint8_t need_count) {
    n_echoes++;
    Entry* e = find(hash);
    if (!e) {
      e = &_tab[_next];
      _next = (_next + 1) % TAB_SIZE;
      memcpy(e->hash, hash, HASH_LEN);
      e->count = 0;
    }
    if (e->count < 255) e->count++;
    if (!enabled) return false;
    if (snr >= strong_snr || e->count >= need_count) {
      n_suppressed++;
      return true;
    }
    return false;
  }

private:
  static const int HASH_LEN = 6;
  static const int TAB_SIZE = 12;
  struct Entry { uint8_t hash[HASH_LEN]; uint8_t count; };
  Entry _tab[TAB_SIZE] = {};
  int _next = 0;
  uint32_t _load_t0 = 0, _load_air0 = 0;

  Entry* find(const uint8_t* hash) {
    for (int i = 0; i < TAB_SIZE; i++) {
      if (memcmp(_tab[i].hash, hash, HASH_LEN) == 0) return &_tab[i];
    }
    return nullptr;
  }
};
