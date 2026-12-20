// GNSS position for boards with an NMEA receiver on Serial1 (RAK1910).
//
// The parser part has no Arduino dependency so it can be tested on a host.

#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

namespace GPS {

  struct Position {
    int32_t lat_e7 = 0;       // degrees * 1e7, north positive
    int32_t lon_e7 = 0;       // degrees * 1e7, east positive
    int32_t alt_dm = 0;       // decimetres above mean sea level
    uint32_t date = 0;        // UTC, ddmmyy; 0 until the receiver knows it
    uint32_t time = 0;        // UTC, hhmmss
    uint16_t hdop_x100 = 9999;
    uint8_t sats = 0;
  };

  // Decimal number scaled by 10^digits, without floating point.
  inline int32_t parse_scaled(const char* s, uint8_t digits) {
    bool negative = (*s == '-');
    if (negative) ++s;
    int32_t value = 0;
    while (*s >= '0' && *s <= '9') value = value * 10 + (*s++ - '0');
    if (*s == '.') ++s;
    while (digits--) value = value * 10 + ((*s >= '0' && *s <= '9') ? (*s++ - '0') : 0);
    return negative ? -value : value;
  }

  // NMEA (d)ddmm.mmmm plus hemisphere to degrees * 1e7.
  inline bool parse_coordinate(const char* s, const char* hemisphere, int32_t limit_deg, int32_t& out) {
    const char* dot = strchr(s, '.');
    int whole = dot ? (int)(dot - s) : (int)strlen(s);
    if (whole < 3 || whole > 5 || !*hemisphere) return false;
    int32_t degrees = 0;
    for (int i = 0; i < whole - 2; ++i) degrees = degrees * 10 + (s[i] - '0');
    int64_t minutes_e5 = parse_scaled(s + whole - 2, 5);
    int64_t value = (int64_t)degrees * 10000000 + (minutes_e5 * 100 + 30) / 60;
    if (value > (int64_t)limit_deg * 10000000) return false;
    out = (int32_t)((*hemisphere == 'S' || *hemisphere == 'W') ? -value : value);
    return true;
  }

  class NmeaParser {
  public:
    Position position;        // last reported position
    bool fixed = false;       // the latest GGA sentence had a fix
    uint8_t sats = 0;         // satellites in use, also without a fix
    uint32_t sentences = 0;   // sentences with a valid checksum
    uint32_t rejected = 0;    // sentences with a bad checksum

    // Returns true when the character completes a new position.
    bool feed(char c) {
      if (c == '$') { _len = 0; _active = true; return false; }
      if (!_active) return false;
      if (c == '\r' || c == '\n') { _active = false; _buf[_len] = 0; return sentence(); }
      if (_len >= sizeof(_buf) - 1) { _active = false; return false; }
      _buf[_len++] = c;
      return false;
    }

  private:
    static int hex(char c) {
      if (c >= '0' && c <= '9') return c - '0';
      if (c >= 'A' && c <= 'F') return c - 'A' + 10;
      if (c >= 'a' && c <= 'f') return c - 'a' + 10;
      return -1;
    }

    bool sentence() {
      char* star = strchr(_buf, '*');
      uint8_t sum = 0;
      for (char* p = _buf; p != star && *p; ++p) sum ^= (uint8_t)*p;
      if (!star || hex(star[1]) < 0 || hex(star[2]) < 0 || sum != (hex(star[1]) << 4 | hex(star[2]))) { ++rejected; return false; }
      *star = 0;
      ++sentences;

      const char* f[16];
      uint8_t n = 0;
      f[n++] = _buf;
      for (char* p = _buf; *p && n < 16; ++p) if (*p == ',') { *p = 0; f[n++] = p + 1; }
      if (strlen(f[0]) != 5) return false;

      // The talker prefix depends on the constellations in use (GP, GN, GL)
      if (strcmp(f[0] + 2, "RMC") == 0 && n >= 10) {
        if (f[2][0] == 'A' && strlen(f[9]) == 6) _date = (uint32_t)parse_scaled(f[9], 0);
        return false;
      }
      if (strcmp(f[0] + 2, "GGA") != 0 || n < 10) return false;

      sats = (uint8_t)parse_scaled(f[7], 0);
      fixed = f[6][0] > '0' && f[6][0] <= '5';
      Position next;
      if (!fixed || !parse_coordinate(f[2], f[3], 90, next.lat_e7) || !parse_coordinate(f[4], f[5], 180, next.lon_e7)) {
        fixed = false;
        return false;
      }
      next.sats = sats;
      next.hdop_x100 = *f[8] ? (uint16_t)parse_scaled(f[8], 2) : 9999;
      next.alt_dm = parse_scaled(f[9], 1);
      next.time = (uint32_t)parse_scaled(f[1], 0);
      next.date = _date;
      position = next;
      return true;
    }

    char _buf[96];
    uint8_t _len = 0;
    bool _active = false;
    uint32_t _date = 0;
  };

  // Binary UBX frames from u-blox receivers, read alongside the NMEA text.
  class UbxReader {
  public:
    uint8_t cls = 0, id = 0;
    uint16_t len = 0;                         // full payload length
    uint8_t payload[160];                     // first bytes of the payload
    uint32_t frames = 0, rejected = 0;

    // Returns true when the byte completes a frame with a valid checksum.
    bool feed(uint8_t c) {
      switch (_state) {
        case 0: _state = (c == 0xB5) ? 1 : 0; return false;
        case 1: _state = (c == 0x62) ? 2 : (c == 0xB5 ? 1 : 0); return false;
        case 2: cls = c; _a = c; _b = _a; _state = 3; return false;
        case 3: id = c; sum(c); _state = 4; return false;
        case 4: len = c; sum(c); _state = 5; return false;
        case 5: len |= (uint16_t)c << 8; sum(c); _pos = 0;
          if (len > 1024) { _state = 0; ++rejected; return false; }
          _state = len ? 6 : 7; return false;
        case 6: if (_pos < sizeof(payload)) payload[_pos] = c; sum(c);
          if (++_pos >= len) _state = 7; return false;
        case 7: _state = (c == _a) ? 8 : 0; if (!_state) ++rejected; return false;
        case 8: _state = 0;
          if (c != _b) { ++rejected; return false; }
          ++frames; return true;
      }
      _state = 0;
      return false;
    }

    // Frame bytes for a command, checksum included; returns its length.
    static size_t frame(uint8_t cls, uint8_t id, const uint8_t* data, uint16_t n, uint8_t* out) {
      out[0] = 0xB5; out[1] = 0x62; out[2] = cls; out[3] = id; out[4] = (uint8_t)n; out[5] = (uint8_t)(n >> 8);
      if (n) memcpy(out + 6, data, n);
      uint8_t a = 0, b = 0;
      for (size_t i = 2; i < 6 + (size_t)n; ++i) { a += out[i]; b += a; }
      out[6 + n] = a; out[7 + n] = b;
      return 8 + n;
    }

  private:
    void sum(uint8_t c) { _a += c; _b += _a; }
    uint8_t _state = 0, _a = 0, _b = 0;
    uint16_t _pos = 0;
  };

  // Good enough to store, or to judge movement by.
  inline bool is_good(const Position& p) { return p.sats >= 5 && p.hdop_x100 <= 300; }

  inline float distance_m(const Position& a, const Position& b) {
    const float m_per_unit = 0.0111319f;
    float dlat = (float)(a.lat_e7 - b.lat_e7) * m_per_unit;
    int64_t dlon_e7 = (int64_t)a.lon_e7 - b.lon_e7;
    if (dlon_e7 > 1800000000LL) dlon_e7 -= 3600000000LL;
    if (dlon_e7 < -1800000000LL) dlon_e7 += 3600000000LL;
    float dlon = (float)dlon_e7 * m_per_unit * cosf((float)a.lat_e7 * 1e-7f * 0.01745329f);
    return sqrtf(dlat * dlat + dlon * dlon);
  }

  // Six character Maidenhead locator.
  inline void grid(const Position& p, char out[7]) {
    int64_t lon = (int64_t)p.lon_e7 + 1800000000LL;
    int64_t lat = (int64_t)p.lat_e7 + 900000000LL;
    if (lon >= 3600000000LL) lon = 3599999999LL;
    if (lat >= 1800000000LL) lat = 1799999999LL;
    out[0] = 'A' + lon / 200000000; lon %= 200000000;
    out[1] = 'A' + lat / 100000000; lat %= 100000000;
    out[2] = '0' + lon / 20000000;  lon %= 20000000;
    out[3] = '0' + lat / 10000000;  lat %= 10000000;
    out[4] = 'a' + lon * 24 / 20000000;
    out[5] = 'a' + lat * 24 / 10000000;
    out[6] = 0;
  }

  inline void format_e7(int32_t value, char* out, size_t size) {
    uint32_t v = value < 0 ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
    v = (v + 5) / 10;
    snprintf(out, size, "%s%lu.%06lu", value < 0 ? "-" : "", (unsigned long)(v / 1000000), (unsigned long)(v % 1000000));
  }

}

#ifdef ARDUINO

#include <Arduino.h>
#include <string>
#include <microReticulum/Bytes.h>
#include <microReticulum/Log.h>
#include <microReticulum/Reticulum.h>
#include <microReticulum/Utilities/OS.h>
#ifdef GPS_POWER_CYCLE
#include <SPI.h>
#include <Adafruit_FlashTransport.h>   // transport only: Adafruit_SPIFlash.h clashes with File
#endif

namespace GPS {

  // Flash writes are limited to real movement and an occasional refresh
  const float SAVE_DISTANCE_M = 100;
  const uint32_t SAVE_MIN_MS = 5UL * 60 * 1000;
  const uint32_t SAVE_REFRESH_MS = 6UL * 60 * 60 * 1000;
  const uint32_t FIX_STALE_MS = 10000;

#ifdef GPS_DUTY_CYCLE
  // The receiver sleeps in backup mode between fixes. It keeps its clock and
  // satellite data there, so waking takes seconds to a minute.
  const uint32_t SLEEP_INTERVAL_MS = 6UL * 60 * 60 * 1000;
  const uint32_t ACQUIRE_TIMEOUT_MS = 10UL * 60 * 1000;   // sleep anyway without a good fix
  const uint32_t PAGE_HOLD_MS = 3UL * 60 * 1000;          // stay awake after a page view
  const uint32_t SLEEP_CHECK_MS = 5000;                   // data after this means the sleep command failed,
  const uint32_t SLEEP_FAIL_WINDOW_MS = 60000;            // until this; later data means it woke up
#endif

  struct Stored {
    uint32_t magic;
    Position position;
  };
  const uint32_t STORED_MAGIC = 0x31535047;   // "GPS1"

  inline NmeaParser parser;
  inline UbxReader ubx;
  inline bool detected = false;               // NMEA seen since boot
  inline bool version_known = false;
  inline bool ubx_heard = false;               // any UBX reply, so commands do reach it
  inline uint8_t version_polls = 0;
  inline uint32_t version_poll_ms = 0;
  const uint32_t VERSION_RETRY_MS = 10000;
  const uint8_t VERSION_POLLS = 3;

  inline void send_ubx(uint8_t cls, uint8_t id, const uint8_t* data, uint16_t n) {
    uint8_t out[32];
    size_t size = UbxReader::frame(cls, id, data, n, out);
    Serial1.write(out, size);
    Serial1.flush();
  }

  // Asks for UBX-MON-VER; an answer proves the RAK can talk to the receiver
  inline void poll_version() {
    send_ubx(0x0A, 0x04, nullptr, 0);
    ++version_polls;
    version_poll_ms = millis();
  }

  inline void handle_ubx() {
    ubx_heard = true;
    if (ubx.cls == 0x0A && ubx.id == 0x04 && ubx.len >= 40) {
      char sw[31], hw[11];
      memcpy(sw, ubx.payload, 30); sw[30] = 0;
      memcpy(hw, ubx.payload + 30, 10); hw[10] = 0;
      version_known = true;
      INFOF("GPS answered version request: software \"%s\", hardware \"%s\"", sw, hw);
      // Extensions (protocol version etc.), 30 bytes each
      for (uint16_t at = 40; at + 30 <= ubx.len && at + 30 <= sizeof(ubx.payload); at += 30) {
        char ext[31];
        memcpy(ext, ubx.payload + at, 30); ext[30] = 0;
        INFOF("GPS version extension: \"%s\"", ext);
      }
    }
    else if (ubx.cls == 0x05 && ubx.len >= 2) {
      INFOF("GPS %s for command class 0x%02X id 0x%02X", ubx.id == 0x01 ? "accepted (ACK)" : "rejected (NAK)", ubx.payload[0], ubx.payload[1]);
    }
    else INFOF("GPS sent UBX message class 0x%02X id 0x%02X, %u bytes", ubx.cls, ubx.id, (unsigned)ubx.len);
  }
  inline Position last, home;
  inline bool has_last = false, has_home = false;
  inline bool live = false;                   // last is from this boot
  inline uint32_t last_ms = 0, saved_ms = 0;
  inline Position saved;
  inline bool has_saved = false;

#ifdef GPS_DUTY_CYCLE
  inline bool duty = true;                    // cleared if the receiver will not sleep
  inline bool asleep = false;
  inline uint32_t awake_ms = 0, asleep_ms = 0;
  inline bool hold = false;                   // a page view keeps it awake until hold_until_ms
  inline uint32_t hold_until_ms = 0;
  inline uint8_t sleep_failures = 0;
  inline uint32_t sleep_data = 0;             // sentences seen since the sleep command

  inline bool held() {
    if (hold && (int32_t)(millis() - hold_until_ms) >= 0) hold = false;
    return hold;
  }

#ifdef GPS_POWER_CYCLE
  // The GPS is switched off with WB_IO2 (3V3_S). The RAK15001 storage chip
  // should not be on that rail; its JEDEC ID is read straight from the chip
  // after every switch-off to make sure it still answers.
  inline uint32_t storage_id_at_boot = 0;

  inline uint32_t storage_id() {
    static Adafruit_FlashTransport_SPI transport(SS, SPI);
    static bool begun = false;
    if (!begun) { transport.begin(); begun = true; }
    uint8_t id[3] = { 0, 0, 0 };
    transport.readCommand(0x9F, id, 3);
    return (uint32_t)id[0] << 16 | (uint32_t)id[1] << 8 | id[2];
  }

  inline bool storage_id_valid(uint32_t id) { return id != 0 && id != 0xFFFFFF; }

  inline void power_on() {
    digitalWrite(WB_IO2, HIGH);
    Serial1.begin(9600);
  }

  inline void power_off() {
    Serial1.end();
    pinMode(PIN_SERIAL1_TX, INPUT);           // don't feed the unpowered receiver
    digitalWrite(WB_IO2, LOW);
  }
#endif

  // UBX-RXM-PMREQ: backup mode for duration_ms, then the receiver wakes itself
  inline void send_backup(uint32_t duration_ms) {
    uint8_t data[8] = { (uint8_t)duration_ms, (uint8_t)(duration_ms >> 8), (uint8_t)(duration_ms >> 16), (uint8_t)(duration_ms >> 24),
      0x02, 0x00, 0x00, 0x00 };
    send_ubx(0x02, 0x41, data, sizeof(data));
  }

  inline void sleep(const char* reason) {
#ifdef GPS_POWER_CYCLE
    power_off();
    asleep = true;
    asleep_ms = millis();
    delay(200);                               // let the rail discharge
    uint32_t id = storage_id();
    if (storage_id_valid(storage_id_at_boot) && id != storage_id_at_boot) {
      power_on();
      delay(50);
      uint32_t back = storage_id();
      duty = asleep = false;
      WARNINGF("Storage chip stopped answering with GPS power off (ID 0x%06lX, was 0x%06lX); GPS power restored (ID 0x%06lX), leaving GPS on",
        (unsigned long)id, (unsigned long)storage_id_at_boot, (unsigned long)back);
      return;
    }
    INFOF("GPS powered off for %lu min (%s); storage chip still answers (ID 0x%06lX)", (unsigned long)(SLEEP_INTERVAL_MS / 60000), reason, (unsigned long)id);
#else
    // Longer than our own timer, so the firmware always wakes it first
    send_backup(SLEEP_INTERVAL_MS + 2UL * 60 * 1000);
    asleep = true;
    asleep_ms = millis();
    sleep_data = 0;
    INFOF("GPS sleeping for %lu min (%s)", (unsigned long)(SLEEP_INTERVAL_MS / 60000), reason);
#endif
  }

  inline void wake(const char* reason) {
#ifdef GPS_POWER_CYCLE
    power_on();
    asleep = false;
    awake_ms = millis();
    INFOF("GPS powered on (%s)", reason);
    return;
#endif
    // Activity on its serial input wakes the receiver early, where supported;
    // otherwise it wakes by itself when its backup period ends.
    uint8_t ff[8];
    memset(ff, 0xFF, sizeof(ff));
    Serial1.write(ff, sizeof(ff));
    asleep = false;
    awake_ms = millis();
    INFOF("GPS waking (%s)", reason);
  }


  inline uint32_t sleep_remaining_ms() {
    uint32_t elapsed = millis() - asleep_ms;
    return elapsed >= SLEEP_INTERVAL_MS ? 0 : SLEEP_INTERVAL_MS - elapsed;
  }
#endif

  inline std::string path(const char* name) { return std::string(RNS::Reticulum::storagepath()) + "/" + name; }

  inline bool load(const char* name, Position& p) {
    std::string file = path(name);
    if (!RNS::Utilities::OS::file_exists(file.c_str())) return false;
    RNS::Bytes data;
    if (RNS::Utilities::OS::read_file(file.c_str(), data) != sizeof(Stored)) return false;
    Stored stored;
    memcpy((void*)&stored, data.data(), sizeof(stored));
    if (stored.magic != STORED_MAGIC) return false;
    p = stored.position;
    return true;
  }

  inline bool store(const char* name, const Position& p) {
    Stored stored;
    memset((void*)&stored, 0, sizeof(stored));
    stored.magic = STORED_MAGIC;
    stored.position = p;
    RNS::Bytes data((const uint8_t*)&stored, sizeof(stored));
    if (RNS::Utilities::OS::write_file(path(name).c_str(), data) == sizeof(stored)) return true;
    WARNINGF("Could not store %s", name);
    return false;
  }

  // Call once the filesystem is ready.
  inline void init() {
    pinMode(WB_IO2, OUTPUT);                  // powers the sensor slots
    digitalWrite(WB_IO2, HIGH);
    Serial1.begin(9600);
    has_saved = has_last = load("gps_last", last);
    saved = last;
    has_home = load("gps_home", home);
    INFOF("GPS started, last position %s, home %s", has_last ? "loaded" : "unknown", has_home ? "loaded" : "unset");
#ifdef GPS_DUTY_CYCLE
    awake_ms = millis();
#endif
#ifdef GPS_POWER_CYCLE
    storage_id_at_boot = storage_id();
    if (storage_id_valid(storage_id_at_boot)) INFOF("Storage chip ID 0x%06lX, checked again whenever the GPS is switched off", (unsigned long)storage_id_at_boot);
    else INFO("No external storage chip answers; GPS power can be switched freely");
#endif
  }

  inline bool set_home() {
    if (!live || millis() - last_ms > FIX_STALE_MS || !is_good(last)) return false;
    if (!store("gps_home", last)) return false;
    home = last;
    has_home = true;
    return true;
  }

  inline void loop() {
    bool updated = false;
    uint32_t before = parser.sentences;
    while (Serial1.available()) {
      int c = Serial1.read();
      if (ubx.feed((uint8_t)c)) handle_ubx();
      updated |= parser.feed((char)c);
    }
    if (!detected && parser.sentences) { detected = true; INFO("GPS receiver detected"); poll_version(); }
    if (detected && !version_known && version_polls && millis() - version_poll_ms > VERSION_RETRY_MS) {
      if (version_polls < VERSION_POLLS) poll_version();
      else {
        version_polls = 0;
        if (ubx_heard) WARNING("GPS replies to commands but rejected the version request; it may not be a u-blox receiver");
        else WARNING("GPS did not answer version request; commands may not reach it");
      }
    }

#ifdef GPS_DUTY_CYCLE
    uint32_t now = millis();
#ifdef GPS_POWER_CYCLE
    if (asleep) {
      if (sleep_remaining_ms() == 0) wake("interval");
      return;
    }
#endif
    if (asleep) {
      uint32_t heard = parser.sentences - before;
      if (heard && now - asleep_ms >= SLEEP_FAIL_WINDOW_MS) {
        wake("receiver woke by itself");
      } else {
        if (now - asleep_ms > SLEEP_CHECK_MS) sleep_data += heard;
        if (sleep_data > 5) {
          // Still talking shortly after the command: the receiver ignored it
          if (++sleep_failures >= 3) {
            duty = asleep = false;
            WARNING("GPS does not enter backup mode, leaving it on");
          } else {
            WARNING("GPS did not enter backup mode, retrying");
            sleep("retry");
          }
          return;
        }
        if (sleep_remaining_ms() == 0) { sleep_failures = 0; wake("interval"); }
        return;
      }
    }
    if (!updated) {
      if (duty && now - awake_ms > ACQUIRE_TIMEOUT_MS && !held()) sleep("no good fix");
      return;
    }
#else
    if (!updated) return;
#endif

    if (!live) INFOF("GPS has a fix, %u satellites", parser.position.sats);
    // Keep a good stored position over a poor first fix
    if (!is_good(parser.position) && has_last && !live) return;
    last = parser.position;
    has_last = live = true;
    last_ms = millis();
    if (!is_good(last)) return;

    if (!has_home && last.date) set_home();   // first good fix becomes home
    uint32_t since = last_ms - saved_ms;
#ifdef GPS_DUTY_CYCLE
    bool done = duty && !held();
    bool keep = !has_saved || since > SAVE_REFRESH_MS || (since > SAVE_MIN_MS && distance_m(last, saved) > SAVE_DISTANCE_M);
    // One fix per wake: keep it if it moved or the stored one is old
    if (done) keep = !has_saved || since > SAVE_REFRESH_MS || (since > SAVE_MIN_MS && distance_m(last, saved) > SAVE_DISTANCE_M) || since > SLEEP_INTERVAL_MS / 2;
    if (keep) {
#else
    if (!has_saved || since > SAVE_REFRESH_MS || (since > SAVE_MIN_MS && distance_m(last, saved) > SAVE_DISTANCE_M)) {
#endif
      saved_ms = last_ms;
      if (store("gps_last", last)) { saved = last; has_saved = true; }
    }
#ifdef GPS_DUTY_CYCLE
    if (done) sleep("fix");
#endif
  }

  inline void add_position(RNS::Bytes& content, const char* label, const Position& p) {
    char lat[16], lon[16], locator[7], line[160];
    format_e7(p.lat_e7, lat, sizeof(lat));
    format_e7(p.lon_e7, lon, sizeof(lon));
    grid(p, locator);
    snprintf(line, sizeof(line), "%s: %s, %s\n%s grid: %s\n%s altitude: %ld m\n", label, lat, lon, label, locator, label, (long)(p.alt_dm / 10));
    content << line;
    if (p.date) {
      snprintf(line, sizeof(line), "%s time: 20%02lu-%02lu-%02lu %02lu:%02lu:%02lu UTC\n", label,
        (unsigned long)(p.date % 100), (unsigned long)(p.date / 100 % 100), (unsigned long)(p.date / 10000),
        (unsigned long)(p.time / 10000), (unsigned long)(p.time / 100 % 100), (unsigned long)(p.time % 100));
      content << line;
    }
  }

  inline RNS::Bytes page(bool home_requested) {
    char line[120];
    RNS::Bytes content = "> Location\n\n";
    if (home_requested) content << (set_home() ? "Home set to the current position.\n\n" : "Home not changed: no good GPS fix right now.\n\n");

#ifdef GPS_DUTY_CYCLE
    hold = true;
    hold_until_ms = millis() + PAGE_HOLD_MS;
    if (asleep) {
      uint32_t next_min = (sleep_remaining_ms() + 59999) / 60000;
      wake("page");
      snprintf(line, sizeof(line), "Status: was asleep (next check in %lu min), waking now. Reload in a minute for a live fix.\n", (unsigned long)next_min);
      content << line;
    } else
#endif
    if (!parser.sentences) content << "Status: no data from GPS receiver\n";
    else if (live && millis() - last_ms <= FIX_STALE_MS) content << "Status: fix\n";
    else content << "Status: no fix\n";
    snprintf(line, sizeof(line), "Satellites: %u\n", parser.sats);
    content << line;

    if (has_last) {
      if (live) snprintf(line, sizeof(line), "Age: %lu s\n", (unsigned long)((millis() - last_ms) / 1000));
      else snprintf(line, sizeof(line), "Age: stored before last restart\n");
      content << line;
      add_position(content, "Position", last);
    }
    else content << "Position: unknown\n";

    if (has_home) {
      if (has_last) {
        snprintf(line, sizeof(line), "Moved: %ld m from home\n", (long)distance_m(last, home));
        content << line;
      }
      add_position(content, "Home", home);
    }
    snprintf(line, sizeof(line), "NMEA: %lu ok, %lu bad\n", (unsigned long)parser.sentences, (unsigned long)parser.rejected);
    content << line;
    content << "\n`!`[Set home to current position`:/page/location.mu`c=sethome]`\n";
    return content;
  }

}

#endif
