#ifdef REPEATER_EXT

#include "MyMesh.h"   // FILESYSTEM, File, platform includes
#include "ExtPrefs.h"
#include <helpers/TxtDataHelpers.h>

#define EXT_OFS(m)  ((uint16_t)offsetof(ExtPrefs, m))

static const ExtField EXT_FIELDS[] = {
  // key                type       offset                    min    max   enum names            secret
  { "txd.mode",        EXT_ENUM,  EXT_OFS(txd_mode),        0,     2,    "stock|snr|adaptive", false },
  { "txd.snrweight",   EXT_U8,    EXT_OFS(txd_snr_weight),  0,     100,  NULL,                 false },
  { "txd.loadmax",     EXT_F32,   EXT_OFS(txd_load_max),    1.0f,  4.0f, NULL,                 false },
  { "echo",            EXT_BOOL,  EXT_OFS(echo_on),         0,     1,    NULL,                 false },
  { "echo.snr",        EXT_F32,   EXT_OFS(echo_snr),        -20,   30,   NULL,                 false },
  { "echo.count",      EXT_U8,    EXT_OFS(echo_count),      1,     10,   NULL,                 false },
  { "telem.ext",       EXT_BOOL,  EXT_OFS(telem_ext),       0,     1,    NULL,                 false },
  { "wdt",             EXT_BOOL,  EXT_OFS(wdt_on),          0,     1,    NULL,                 false },
  { "wdt.secs",        EXT_U16,   EXT_OFS(wdt_secs),        10,    600,  NULL,                 false },
  { "reboot.hours",    EXT_U16,   EXT_OFS(reboot_hours),    0,     2000, NULL,                 false },
  { "rxstall.mins",    EXT_U16,   EXT_OFS(rxstall_mins),    0,     2880, NULL,                 false },
  { "fwd.minsnr",      EXT_F32,   EXT_OFS(fwd_minsnr),      -99,   30,   NULL,                 false },
  { "rate.limit",      EXT_U8,    EXT_OFS(rate_limit),      0,     120,  NULL,                 false },
  { "advert.throttle", EXT_U16,   EXT_OFS(advert_throttle), 0,     1440, NULL,                 false },
  { "seen.scoped",     EXT_BOOL,  EXT_OFS(seen_scoped),     0,     1,    NULL,                 false },
  { "hf.mode",         EXT_ENUM,  EXT_OFS(hf_mode),         0,     2,    "off|block|allow",    false },
  { "hf.match",        EXT_ENUM,  EXT_OFS(hf_match),        0,     2,    "last|first|any",     false },
  { "sb.maxhops",      EXT_U8,    EXT_OFS(sb_maxhops),      0,     63,   NULL,                 false },
  { "solar",           EXT_BOOL,  EXT_OFS(solar_on),        0,     1,    NULL,                 false },
  { "solar.save",      EXT_U16,   EXT_OFS(solar_save_mv),   2800,  4200, NULL,                 false },
  { "solar.crit",      EXT_U16,   EXT_OFS(solar_crit_mv),   2800,  4200, NULL,                 false },
  { "solar.txmax",     EXT_I8,    EXT_OFS(solar_txmax),     -9,    30,   NULL,                 false },
  { "solar.sleep",     EXT_BOOL,  EXT_OFS(solar_sleep),     0,     1,    NULL,                 false },
#ifdef WITH_MQTT_OBSERVER
  { "mqtt",            EXT_BOOL,  EXT_OFS(mqtt_on),         0,     1,    NULL,                 false },
  { "mqtt.tx",         EXT_BOOL,  EXT_OFS(mqtt_tx),         0,     1,    NULL,                 false },
  { "mqtt.host",       EXT_STR,   EXT_OFS(mqtt_host),       0,     65,   NULL,                 false },
  { "mqtt.port",       EXT_U16,   EXT_OFS(mqtt_port),       1,     65535,NULL,                 false },
  { "mqtt.user",       EXT_STR,   EXT_OFS(mqtt_user),       0,     33,   NULL,                 false },
  { "mqtt.pass",       EXT_STR,   EXT_OFS(mqtt_pass),       0,     65,   NULL,                 true  },
  { "mqtt.iata",       EXT_STR,   EXT_OFS(mqtt_iata),       0,     9,    NULL,                 false },
  { "wifi.ssid",       EXT_STR,   EXT_OFS(wifi_ssid),       0,     33,   NULL,                 false },
  { "wifi.pass",       EXT_STR,   EXT_OFS(wifi_pass),       0,     65,   NULL,                 true  },
#endif
};

#define NUM_EXT_FIELDS  ((int)(sizeof(EXT_FIELDS) / sizeof(EXT_FIELDS[0])))

int ExtConfig::numFields() { return NUM_EXT_FIELDS; }
const ExtField* ExtConfig::fieldAt(int i) { return (i >= 0 && i < NUM_EXT_FIELDS) ? &EXT_FIELDS[i] : NULL; }

void ExtConfig::setDefaults() {
  memset(&p, 0, sizeof(p));
  p.magic = EXT_PREFS_MAGIC;
  p.size = sizeof(p);
  // everything defaults to stock behaviour, except where noted
  p.txd_mode = TXD_MODE_STOCK;
  p.txd_snr_weight = 60;
  p.txd_load_max = 2.5f;
  p.echo_on = 0;
  p.echo_snr = 3.0f;
  p.echo_count = 2;
  p.telem_ext = 0;
  p.wdt_on = 0;
  p.wdt_secs = 60;
  p.reboot_hours = 0;
  p.rxstall_mins = 0;
  p.mqtt_on = 0;
  p.mqtt_tx = 0;
  p.mqtt_port = 1883;
  strcpy(p.mqtt_iata, "XXX");
  p.fwd_minsnr = -99.0f;
  p.rate_limit = 0;
  p.advert_throttle = 0;
  p.seen_scoped = 0;
  p.hf_mode = HF_MODE_OFF;
  p.hf_match = HF_MATCH_LAST;
  p.sb_maxhops = 8;
  p.solar_on = 0;
  p.solar_save_mv = 3500;
  p.solar_crit_mv = 3300;
  p.solar_txmax = 14;
  p.solar_sleep = 0;
}

bool ExtConfig::load(FILESYSTEM* fs) {
  setDefaults();
  if (!fs->exists(EXT_PREFS_FILE)) return false;
#if defined(RP2040_PLATFORM)
  File f = fs->open(EXT_PREFS_FILE, "r");
#else
  File f = fs->open(EXT_PREFS_FILE);
#endif
  if (!f) return false;
  ExtPrefs tmp;
  memcpy(&tmp, &p, sizeof(tmp));   // keep defaults for fields missing in an older file
  uint16_t hdr[2];
  bool ok = false;
  if (f.read((uint8_t*)hdr, 4) == 4 && hdr[0] == EXT_PREFS_MAGIC && hdr[1] >= 4) {
    uint16_t n = hdr[1] < sizeof(tmp) ? hdr[1] : sizeof(tmp);
    f.read(((uint8_t*)&tmp) + 4, n - 4);
    tmp.magic = EXT_PREFS_MAGIC;
    tmp.size = sizeof(tmp);
    memcpy(&p, &tmp, sizeof(p));
    ok = true;
  }
  f.close();
  return ok;
}

bool ExtConfig::save(FILESYSTEM* fs) {
  p.magic = EXT_PREFS_MAGIC;
  p.size = sizeof(p);
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  fs->remove(EXT_PREFS_FILE);
  File f = fs->open(EXT_PREFS_FILE, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  File f = fs->open(EXT_PREFS_FILE, "w");
#else
  File f = fs->open(EXT_PREFS_FILE, "w", true);
#endif
  if (!f) return false;
  bool ok = f.write((const uint8_t*)&p, sizeof(p)) == sizeof(p);
  f.close();
  return ok;
}

const ExtField* ExtConfig::findField(const char* key, int& key_len) {
  // longest match wins ("echo.snr" before "echo")
  const ExtField* best = NULL;
  int best_len = 0;
  for (int i = 0; i < NUM_EXT_FIELDS; i++) {
    int n = strlen(EXT_FIELDS[i].key);
    if (memcmp(key, EXT_FIELDS[i].key, n) == 0 && (key[n] == 0 || key[n] == ' ') && n > best_len) {
      best = &EXT_FIELDS[i];
      best_len = n;
    }
  }
  key_len = best_len;
  return best;
}

static bool enumName(const char* names, int idx, char* dest, int max_len) {
  const char* sp = names;
  for (int i = 0; i < idx; i++) {
    sp = strchr(sp, '|');
    if (sp == NULL) return false;
    sp++;
  }
  const char* ep = strchr(sp, '|');
  int n = ep ? (ep - sp) : strlen(sp);
  if (n >= max_len) n = max_len - 1;
  memcpy(dest, sp, n);
  dest[n] = 0;
  return true;
}

static int enumIndex(const char* names, const char* val) {
  int idx = 0;
  const char* sp = names;
  int vlen = 0;
  while (val[vlen] && val[vlen] != ' ') vlen++;
  while (sp) {
    const char* ep = strchr(sp, '|');
    int n = ep ? (ep - sp) : strlen(sp);
    if (n == vlen && memcmp(sp, val, n) == 0) return idx;
    idx++;
    sp = ep ? ep + 1 : NULL;
  }
  if (val[0] >= '0' && val[0] <= '9') return atoi(val);   // numeric also accepted
  return -1;
}

bool ExtConfig::formatValue(const ExtField* f, char* dest, int max_len) const {
  const uint8_t* base = ((const uint8_t*)&p) + f->offset;
  if (f->secret) { StrHelper::strncpy(dest, "***", max_len); return true; }
  switch (f->type) {
    case EXT_BOOL: snprintf(dest, max_len, "%s", *base ? "on" : "off"); break;
    case EXT_U8:   snprintf(dest, max_len, "%u", (unsigned)*base); break;
    case EXT_I8:   snprintf(dest, max_len, "%d", (int)*(const int8_t*)base); break;
    case EXT_U16:  { uint16_t v; memcpy(&v, base, 2); snprintf(dest, max_len, "%u", (unsigned)v); } break;
    case EXT_F32:  {
      float v; memcpy(&v, base, 4);
      int whole = (int)v;
      int frac = abs((int)((v - whole) * 100.0f + (v >= 0 ? 0.5f : -0.5f)));
      if (frac >= 100) { whole += (v >= 0 ? 1 : -1); frac -= 100; }
      if (v < 0 && whole == 0) snprintf(dest, max_len, "-0.%02d", frac);
      else snprintf(dest, max_len, "%d.%02d", whole, frac);
    } break;
    case EXT_STR:  snprintf(dest, max_len, "%s", (const char*)base); break;
    case EXT_ENUM: if (!enumName(f->enum_names, *base, dest, max_len)) snprintf(dest, max_len, "%u", (unsigned)*base); break;
    default: return false;
  }
  return true;
}

bool ExtConfig::parseValue(const ExtField* f, const char* src, char* err) {
  uint8_t* base = ((uint8_t*)&p) + f->offset;
  while (*src == ' ') src++;
  if (*src == 0 && f->type != EXT_STR) { strcpy(err, "Err - value missing"); return false; }
  switch (f->type) {
    case EXT_BOOL:
      if (memcmp(src, "on", 2) == 0 || src[0] == '1') *base = 1;
      else if (memcmp(src, "off", 3) == 0 || src[0] == '0') *base = 0;
      else { strcpy(err, "Err - on|off"); return false; }
      break;
    case EXT_ENUM: {
      int idx = enumIndex(f->enum_names, src);
      if (idx < (int)f->minv || idx > (int)f->maxv) { sprintf(err, "Err - %s", f->enum_names); return false; }
      *base = (uint8_t)idx;
    } break;
    case EXT_STR: {
      int max = (int)f->maxv;
      if ((int)strlen(src) >= max) { sprintf(err, "Err - max %d chars", max - 1); return false; }
      StrHelper::strncpy((char*)base, src, max);
    } break;
    default: {
      float v = atof(src);
      if (v < f->minv || v > f->maxv) {
        sprintf(err, "Err - range %d..%d", (int)f->minv, (int)f->maxv);
        return false;
      }
      if (f->type == EXT_U8) *base = (uint8_t)v;
      else if (f->type == EXT_I8) *(int8_t*)base = (int8_t)v;
      else if (f->type == EXT_U16) { uint16_t u = (uint16_t)v; memcpy(base, &u, 2); }
      else if (f->type == EXT_F32) memcpy(base, &v, 4);
    } break;
  }
  return true;
}

bool ExtConfig::handleCommand(FILESYSTEM* fs, const char* cmd, char* reply, bool& changed) {
  changed = false;
  if (memcmp(cmd, "get ", 4) == 0) {
    int klen;
    const ExtField* f = findField(&cmd[4], klen);
    if (f == NULL || cmd[4 + klen] != 0) return false;   // not ours
    char val[72];
    formatValue(f, val, sizeof(val));
    snprintf(reply, 160, "> %s", val);
    return true;
  }
  if (memcmp(cmd, "set ", 4) == 0) {
    int klen;
    const ExtField* f = findField(&cmd[4], klen);
    if (f == NULL) return false;   // not ours
    if (cmd[4 + klen] != ' ' && f->type != EXT_STR) { strcpy(reply, "Err - value missing"); return true; }
    const char* val = cmd[4 + klen] ? &cmd[5 + klen] : "";
    if (parseValue(f, val, reply)) {
      save(fs);
      changed = true;
      strcpy(reply, "OK");
    }
    return true;
  }
  if (strcmp(cmd, "ext reset") == 0) {
    setDefaults();
    save(fs);
    changed = true;
    strcpy(reply, "OK - ext settings reset to defaults");
    return true;
  }
  // "ext dump [start]": compact key=value list; replies are limited to ~160 chars (remote CLI),
  // so it pages: the reply ends with "+N" when more fields follow, continue with "ext dump N".
  if (strcmp(cmd, "ext") == 0 || memcmp(cmd, "ext dump", 8) == 0) {
    int start = 0;
    if (memcmp(cmd, "ext dump ", 9) == 0) start = atoi(&cmd[9]);
    char* dp = reply;
    int room = 150;
    int i = start;
    for (; i < NUM_EXT_FIELDS; i++) {
      char val[72];
      formatValue(&EXT_FIELDS[i], val, sizeof(val));
      char item[100];
      int n = snprintf(item, sizeof(item), "%s%s=%s", (dp == reply) ? "" : " ", EXT_FIELDS[i].key, val);
      if (n >= room) break;
      memcpy(dp, item, n + 1);
      dp += n;
      room -= n;
    }
    if (i < NUM_EXT_FIELDS) sprintf(dp, " +%d", i);
    return true;
  }
  return false;
}

#endif
