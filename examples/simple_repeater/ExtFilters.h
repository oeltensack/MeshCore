#pragma once
/*
 * ExtFilters – small fixed-size tables for repeater forwarding filters (REPEATER_EXT)
 *   - per source rate limit (token window per minute)
 *   - advert throttle (one flood advert per node per N minutes)
 */

#include <stdint.h>
#include <string.h>

#define EXT_RATE_SLOTS     32
#define EXT_ADVTHR_SLOTS   48

class ExtRateTable {
  struct Slot { uint32_t key; uint32_t win_start; uint16_t count; };
  Slot _s[EXT_RATE_SLOTS];
public:
  ExtRateTable() { memset(_s, 0, sizeof(_s)); }

  // returns false if 'key' exceeded 'per_min' within the current minute
  bool allow(uint32_t key, uint32_t now_ms, uint8_t per_min) {
    Slot* e = NULL;
    Slot* oldest = &_s[0];
    for (int i = 0; i < EXT_RATE_SLOTS; i++) {
      if (_s[i].key == key && _s[i].count) { e = &_s[i]; break; }
      if (_s[i].count == 0 || (int32_t)(_s[i].win_start - oldest->win_start) < 0) oldest = &_s[i];
    }
    if (e == NULL || now_ms - e->win_start >= 60000UL) {
      if (e == NULL) e = oldest;
      e->key = key;
      e->win_start = now_ms;
      e->count = 1;
      return true;
    }
    if (e->count < 0xFFFF) e->count++;
    return e->count <= per_min;
  }
};

class ExtAdvertThrottle {
  struct Slot { uint32_t key; uint32_t last_ms; };
  Slot _s[EXT_ADVTHR_SLOTS];
  int _next = 0;
public:
  ExtAdvertThrottle() { memset(_s, 0, sizeof(_s)); }

  bool allow(uint32_t key, uint32_t now_ms, uint32_t min_gap_ms) {
    for (int i = 0; i < EXT_ADVTHR_SLOTS; i++) {
      if (_s[i].key == key && _s[i].last_ms) {
        if (now_ms - _s[i].last_ms < min_gap_ms) return false;
        _s[i].last_ms = now_ms;
        return true;
      }
    }
    _s[_next].key = key;
    _s[_next].last_ms = now_ms ? now_ms : 1;
    _next = (_next + 1) % EXT_ADVTHR_SLOTS;
    return true;
  }
};

struct ExtFilterStats {
  uint32_t n_minsnr = 0, n_hashfilter = 0, n_regionhops = 0, n_rate = 0, n_advthr = 0,
           n_solar = 0, n_bridged = 0, n_seen_cleared = 0;
};
