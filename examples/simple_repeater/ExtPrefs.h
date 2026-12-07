#pragma once
/*
 * ExtPrefs – optional repeater extensions (build flag: -D REPEATER_EXT=1)
 *
 * All settings live in their own file (/ext_prefs), so the stock NodePrefs file
 * format stays untouched and a node can be flashed back to stock firmware at any time.
 * The struct is append-only: older files load fine, new fields get their defaults.
 *
 * Every setting is described once in EXT_FIELDS[] (ExtPrefs.cpp). That table drives
 * 'get', 'set', 'ext dump' and the remote CLI, so a new setting is a struct member
 * plus one table line.
 */

#include <Arduino.h>
#include <stdint.h>
#include <stddef.h>
#include <helpers/IdentityStore.h>   // FILESYSTEM

#define EXT_PREFS_FILE    "/ext_prefs"
#define EXT_PREFS_MAGIC   0xE7C1

// tx delay modes
#define TXD_MODE_STOCK      0   // upstream behaviour: uniform random in [0, 5*t]
#define TXD_MODE_SNR        1   // weak RX -> send first, strong RX -> wait (spreads neighbours apart)
#define TXD_MODE_ADAPTIVE   2

#define EXT_HF_MAX        16
#define EXT_RHOPS_MAX     6
#define EXT_SBRIDGE_MAX   4

#define HF_MODE_OFF       0
#define HF_MODE_BLOCK     1   // don't forward when a listed hash matches
#define HF_MODE_ALLOW     2   // forward only when a listed hash matches (zero-hop packets always pass)

#define HF_MATCH_LAST     0   // previous hop (the repeater we heard)
#define HF_MATCH_FIRST    1   // first repeater of the path
#define HF_MATCH_ANY      2   // anywhere in the path   // SNR mode + window widened by measured channel load / neighbour count

struct ExtPrefs {
  uint16_t magic;
  uint16_t size;

  // ---- radio: adaptive tx delay ----
  uint8_t  txd_mode;          // TXD_MODE_*
  uint8_t  txd_snr_weight;    // % of the window taken by the SNR ordering (rest is random)
  float    txd_load_max;      // max window stretch factor in adaptive mode (1.0 .. 4.0)

  // ---- radio: echo suppression (duplicate / collision avoidance) ----
  uint8_t  echo_on;           // drop our queued flood copy once neighbours have repeated it
  float    echo_snr;          // one echo at/above this SNR is enough
  uint8_t  echo_count;        // or this many echoes at any SNR

  // ---- telemetry ----
  uint8_t  telem_ext;         // add battery %, external power and solar charging to LPP telemetry

  // ---- operation: watchdog / auto reboot ----
  uint8_t  wdt_on;            // hardware watchdog (nRF52 WDT / ESP32 task WDT); 'off' needs a reboot
  uint16_t wdt_secs;          // watchdog timeout
  uint16_t reboot_hours;      // periodic reboot after N hours uptime (0 = off)
  uint16_t rxstall_mins;      // reboot if nothing was received for N minutes (0 = off)

  // ---- operation: MQTT observer (ESP32 + WiFi builds with WITH_MQTT_OBSERVER) ----
  uint8_t  mqtt_on;
  uint8_t  mqtt_tx;           // also publish own transmissions
  uint16_t mqtt_port;
  char     wifi_ssid[33];
  char     wifi_pass[65];
  char     mqtt_host[65];
  char     mqtt_user[33];
  char     mqtt_pass[65];
  char     mqtt_iata[9];      // region code in the topic: meshcore/<IATA>/<PUBKEY>/packets

  // ---- repeater filters ----
  float    fwd_minsnr;        // don't forward floods received below this SNR (-99 = off)
  uint8_t  rate_limit;        // max forwarded floods per source per minute (0 = off)
  uint16_t advert_throttle;   // forward flood adverts of one node at most every N minutes (0 = off)
  uint8_t  seen_scoped;       // forget packets dropped for an unknown scope, so a copy in an allowed scope still passes

  // 1-byte path hash filter
  uint8_t  hf_mode;           // HF_MODE_*
  uint8_t  hf_match;          // HF_MATCH_*
  uint8_t  hf_count;
  uint8_t  hf_list[EXT_HF_MAX];

  // hop limit per region
  struct { char name[31]; uint8_t max_hops; } rhops[EXT_RHOPS_MAX];

  // scope bridge: floods in scope a are also sent in scope b, and vice versa
  struct { char a[31]; char b[31]; } sbridge[EXT_SBRIDGE_MAX];
  uint8_t  sb_maxhops;

  // solar / battery mode
  uint8_t  solar_on;
  uint16_t solar_save_mv;     // below: TX power capped, no own adverts, no advert forwarding, stronger echo suppression
  uint16_t solar_crit_mv;     // below: flood forwarding off (direct only)
  int8_t   solar_txmax;       // TX power cap (dBm) in save mode
  uint8_t  solar_sleep;       // nRF52: deep sleep at critical voltage, wakes when the panel recharged
};

enum ExtFieldType : uint8_t { EXT_BOOL, EXT_U8, EXT_U16, EXT_I8, EXT_F32, EXT_STR, EXT_ENUM };

struct ExtField {
  const char* key;
  uint8_t  type;
  uint16_t offset;
  float    minv, maxv;      // range for numbers; for EXT_STR: maxv = buffer size
  const char* enum_names;   // EXT_ENUM: "stock|snr|adaptive"
  bool     secret;          // don't print value (passwords)
};

class ExtConfig {
public:
  ExtPrefs p;

  void setDefaults();
  bool load(FILESYSTEM* fs);
  bool save(FILESYSTEM* fs);

  // returns true if 'cmd' was an ext setting command (and 'reply' is filled)
  // handles: "get <key>", "set <key> <value>", "ext", "ext dump [n]", "ext reset"
  bool handleCommand(FILESYSTEM* fs, const char* cmd, char* reply, bool& changed);

  static const ExtField* findField(const char* key, int& key_len);
  bool formatValue(const ExtField* f, char* dest, int max_len) const;
  bool parseValue(const ExtField* f, const char* src, char* err);
  static int numFields();
  static const ExtField* fieldAt(int i);
};
