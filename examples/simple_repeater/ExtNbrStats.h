#pragma once
/*
 * ExtNbrStats – RSSI/SNR statistics per neighbour (REPEATER_EXT)
 *
 * A neighbour is identified by the last hop in the path of a received flood packet
 * (the repeater we actually heard), or by the public key prefix of a zero-hop advert.
 * Kept per neighbour: packet count, SNR min/avg/max, RSSI avg/min/max, last heard.
 */

#include <stdint.h>
#include <string.h>

#ifndef EXT_NBR_STATS_MAX
  #define EXT_NBR_STATS_MAX  24
#endif

struct ExtNbrEntry {
  uint8_t  id[3];        // hash / pubkey prefix
  uint8_t  id_len;       // 0 = free slot
  uint32_t count;
  float    snr_sum;
  int16_t  snr_min4, snr_max4;   // x4
  int32_t  rssi_sum;
  int16_t  rssi_min, rssi_max;
  float    snr_ema;      // recent quality (EMA, alpha 0.2)
  uint32_t last_heard;   // RTC seconds
};

class ExtNbrStats {
public:
  ExtNbrEntry tab[EXT_NBR_STATS_MAX];

  ExtNbrStats() { reset(); }
  void reset() { memset(tab, 0, sizeof(tab)); }

  // id_len 1..3 (bytes compared: min of stored and given length, so a 1-byte path hash
  // and a 3-byte advert prefix of the same node end up in one entry)
  ExtNbrEntry* record(const uint8_t* id, uint8_t id_len, float snr, int16_t rssi, uint32_t now) {
    if (id_len == 0) return NULL;
    if (id_len > 3) id_len = 3;
    ExtNbrEntry* e = find(id, id_len);
    if (e == NULL) {
      // free slot, else least recently heard
      ExtNbrEntry* oldest = &tab[0];
      for (int i = 0; i < EXT_NBR_STATS_MAX; i++) {
        if (tab[i].id_len == 0) { oldest = &tab[i]; break; }
        if (tab[i].last_heard < oldest->last_heard) oldest = &tab[i];
      }
      e = oldest;
      memset(e, 0, sizeof(*e));
      memcpy(e->id, id, id_len);
      e->id_len = id_len;
      e->snr_min4 = 32767; e->snr_max4 = -32768;
      e->rssi_min = 32767; e->rssi_max = -32768;
      e->snr_ema = snr;
    } else if (id_len > e->id_len) {
      memcpy(e->id, id, id_len);     // learn the longer prefix
      e->id_len = id_len;
    }
    int16_t s4 = (int16_t)(snr * 4.0f);
    e->count++;
    e->snr_sum += snr;
    if (s4 < e->snr_min4) e->snr_min4 = s4;
    if (s4 > e->snr_max4) e->snr_max4 = s4;
    e->rssi_sum += rssi;
    if (rssi < e->rssi_min) e->rssi_min = rssi;
    if (rssi > e->rssi_max) e->rssi_max = rssi;
    e->snr_ema = e->snr_ema * 0.8f + snr * 0.2f;
    e->last_heard = now;
    return e;
  }

  ExtNbrEntry* find(const uint8_t* id, uint8_t id_len) {
    for (int i = 0; i < EXT_NBR_STATS_MAX; i++) {
      if (tab[i].id_len == 0) continue;
      uint8_t n = id_len < tab[i].id_len ? id_len : tab[i].id_len;
      if (memcmp(tab[i].id, id, n) == 0) return &tab[i];
    }
    return NULL;
  }

  int countActive(uint32_t now, uint32_t max_age_secs) const {
    int n = 0;
    for (int i = 0; i < EXT_NBR_STATS_MAX; i++) {
      if (tab[i].id_len && now - tab[i].last_heard < max_age_secs) n++;
    }
    return n;
  }
};
