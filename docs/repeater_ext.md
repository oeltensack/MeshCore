# Repeater extensions (REPEATER_EXT)

Optional additions to `simple_repeater` (and two companion options). Everything is behind
build flags, and on a `*_repeater_ext` build every extension is **off by default**, so the node
behaves like stock firmware until configured. Settings are stored in `/ext_prefs`, separate from
the stock prefs, so you can flash stock firmware back at any time.

All commands work on the serial console and over the remote admin CLI.
Replies are limited to ~160 characters; long lists page with `+N` (continue with `<cmd> N`).

| Build env | Board |
|---|---|
| `RAK_4631_repeater_ext` | RAK4631 |
| `SenseCap_Solar_repeater_ext` | Seeed SenseCAP Solar P1 |
| `SenseCap_Solar_repeater_ext_nvmc` | same, with flash driver fix for units whose SoftDevice hangs on writes (USB updates only) |
| `Heltec_v3_repeater_ext` | Heltec V3 |
| `Heltec_v3_repeater_mqtt` | Heltec V3 + MQTT observer over WiFi |
| `Heltec_v3_companion_radio_ble_ext`, `Xiao_nrf52_companion_radio_ble_ext` | companion with multi-scope send |
| `Xiao_nrf52_companion_mobile`, `Heltec_v3_companion_mobile` | companion, mobile station mode |

## Settings in general

```
ext                 all ext settings (paged: ext dump 12)
get <key>           one value
set <key> <value>   change (saved immediately)
ext reset           all ext settings back to defaults
do <cmd>; <cmd>     several commands in one round trip, e.g.  do set echo on; set echo.count 2
profile bridge|local|solar|stock
```

## Radio: collision avoidance

| Key | Default | Meaning |
|---|---|---|
| `txd.mode` | `stock` | `snr`: weakly received floods are forwarded first (far from the previous hop, most new coverage), strong ones later. `adaptive`: like `snr`, window stretched by channel load and neighbour count |
| `txd.snrweight` | 60 | % of the window ordered by SNR, the rest stays random |
| `txd.loadmax` | 2.5 | max window stretch in `adaptive` |
| `echo` | off | drop our queued flood copy once neighbours repeated it |
| `echo.snr` | 3 | one echo at/above this SNR (dB) is enough |
| `echo.count` | 2 | ... or this many echoes at any SNR |

Only echoes from the same or a later hop count. Direct-routed packets are never dropped.
`ext stats` / `radio.ext`: load, stretch factor, neighbours, echoes, suppressed copies.

Do not enable `echo` on a node that is the only link to an area (long-range bridge): use `profile bridge`.

## Telemetry

| Command | |
|---|---|
| `telem` | battery mV/%, external power, solar charging, MCU temperature, uptime, noise floor, channel load |
| `nstats [n]` | per neighbour (last hop): packets, SNR min/avg/max, RSSI avg, minutes since last heard |
| `nstats reset` | clear |
| `set telem.ext on` | add battery %, external power and solar charging to LPP telemetry |

## Operation

| Key / command | Default | |
|---|---|---|
| `wdt` | off | hardware watchdog (nRF52 WDT, ESP32 task WDT). Turning it off needs a reboot |
| `wdt.secs` | 60 | timeout |
| `reboot.hours` | 0 | reboot after N hours uptime, when idle |
| `rxstall.mins` | 0 | reboot if nothing was received for N minutes |
| `sys` | | watchdog state, last RX, reset reason |

### MQTT observer (ESP32, `Heltec_v3_repeater_mqtt`)

```
set wifi.ssid MyWifi
set wifi.pass secret
set mqtt.host 192.168.1.10
set mqtt.port 1883
set mqtt.user observer        (optional)
set mqtt.pass secret          (optional)
set mqtt.iata FRA
set mqtt on
mqtt                          status
set repeat off                pure observer, no forwarding (optional)
```

Topics: `meshcore/<IATA>/<PUBKEY>/packets` (one JSON per packet, meshcoretomqtt field names,
`raw` = full packet hex) and `meshcore/<IATA>/<PUBKEY>/status` (retained, LWT offline).
`set mqtt.tx on` also publishes own transmissions (`direction: tx`). Plain MQTT, no TLS.

## Repeater filters

| Key / command | Default | |
|---|---|---|
| `hashfilter add\|del <XX> [XX..]`, `hashfilter clear`, `hashfilter` | empty | list of 1-byte path hashes |
| `hf.mode` | `off` | `block`: don't forward on a match, `allow`: forward only on a match (zero-hop packets always pass) |
| `hf.match` | `last` | `last` = the repeater we heard, `first` = first repeater in the path, `any` = anywhere in the path |
| `regionhops <region\|*> <n\|off>` | | max path length per region (`*` = unscoped) |
| `rate.limit` | 0 | max forwarded floods per source per minute |
| `advert.throttle` | 0 | forward flood adverts of one node at most every N minutes |
| `fwd.minsnr` | -99 (off) | don't forward floods received below this SNR |
| `seen.scoped` | off | forget packets dropped for an unknown scope, so a copy in an allowed scope still passes |
| `filters` | | counters per filter |

Filters apply to flood packets only; direct routes are untouched.

### Scope bridge

```
region put rhein-main  (and allow flood for it, as usual)
scopebridge add oberhessen rhein-main
scopebridge add oberhessen frankfurt
scopebridge                  list
set sb.maxhops 8
```

A flood arriving in scope `oberhessen` is forwarded as usual and additionally re-sent with the
transport code of `rhein-main` (and the other way round). Payload unchanged, so receivers see one
message; loops end at the duplicate check. Only messages, requests/responses, paths and acks are
bridged, no adverts. The copy is sent before our own forward.

Limitation: repeaters mark a packet as seen before they check its scope. A repeater on the far
side that already heard the original (unknown scope) drops the bridged copy as a duplicate. The
bridge works where the two networks don't hear each other directly, which is the case it is for.
On own repeaters `seen.scoped on` removes that limitation.

### Solar mode

| Key | Default | |
|---|---|---|
| `solar` | off | battery dependent behaviour (ignored on external power) |
| `solar.save` | 3500 | mV, below: TX power capped at `solar.txmax`, no own adverts, no advert forwarding, one echo suppresses |
| `solar.crit` | 3300 | mV, 3 readings below: no flood forwarding (direct only) |
| `solar.txmax` | 14 | dBm cap in save mode |
| `solar.sleep` | off | nRF52: deep sleep at critical voltage, wakes when recharged |

### Role profiles

| Profile | Use | Sets |
|---|---|---|
| `bridge` | long-range bridge on a high site | txd snr, echo off, txdelay 1.2 (local repeaters go first) |
| `local` | node in a dense area | txd adaptive, echo on (3 dB / 2), txdelay 0.4 |
| `solar` | solar/battery node | txd adaptive, echo on, solar on, txdelay 0.7 |
| `stock` | back to upstream behaviour | radio and filter settings to defaults, txdelay 0.5 |

## Companion options

**Multi-scope send** (`EXTRA_FLOOD_SCOPES="rhein-main,frankfurt"`, build flag): channel messages and
DMs sent by flood are repeated once per extra scope. Because duplicate detection ignores the scope,
each copy carries a slightly different payload: channel messages use timestamp+n (a receiver that
gets both shows the message twice), DMs a different attempt number (looks like a retry). The app
only tracks the ACK of the first copy.

**Mobile station** (`MOBILE_STATION`): auto TX power from link margin (full power after silence or
a send timeout), zero-hop advert after moving 1 km, flood advert after 10 km (at most hourly), no
extra adverts while parked, battery save/critical stages, position written to flash at most every
30 min, CAD on. Parameters: `examples/companion_radio/MobileStation.h`.
