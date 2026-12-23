/* zNmeaOut.ino - NMEA output on a serial (RS232) line for a third-party display, monitor or rate controller.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   Written 2026 for customfordfan. The sentences, their field formats, the heading order, the mode indicator and the rule
   "a sentence still waiting to go out is not built again" follow GPS_Out (github.com/SK21/GPS_Out, GPL v3), which it replaces.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// zNmeaOut.ino
// README "NMEA output to a third-party device". GGA, VTG, RMC, ZDA and GSA.
//
// Position: the program's roll-corrected one (PGN 100, UDP 8888), or the receiver's own (rs232Cfg.rollComp = 0).
// A sentence goes out only when a NEW position has come, at most as often as its rate says: never a position twice.
// Fix quality, satellites, HDOP, altitude, age, time and speed: the receiver's, all from one epoch (nmeaOutOnEpoch).
// Date: the receiver has it, but not in GGA / VTG. A u-blox is asked UBX-NAV-TIMEUTC, a Unicore's date is in the header of
// its HWSTATUSA answer (asked for the temperature anyway), and a ZDA or RMC the receiver sends by itself is taken too.
// Until it is known RMC has an empty date and ZDA is not sent.
// Satellites used and PDOP / VDOP, for GSA: asked every 10 s (u-blox: UBX-NAV-SAT and UBX-NAV-DOP; a Unicore: GPGSA), or
// taken from the GSA the receiver sends by itself. Not known: 12 stand-in numbers, 01 to 12.
//
// Sending never makes loop() wait: a timer interrupt puts the bits on the pin, about 0.1 us of work each. It does not
// use SoftwareSerial (its write() waits for every bit with the interrupts off) and, on pin 14, not Serial3 either: a
// serial port has one baud rate for both directions, and Serial3 receives the XBee radio's corrections on pin 15.

// ---------------------------------------------------------------- the transmitter (8N1, idle high)
#define NOUT_TX_SIZE   1024                       // a power of two; all five sentences are about 400 bytes
static IntervalTimer     noutTimer;
static bool              noutTimerOn  = false;
static bool              noutTimerBad = false;    // no free hardware timer (4 on the chip, none other in use here)
static uint8_t           noutBuf[NOUT_TX_SIZE];
static volatile uint32_t noutPut = 0, noutGot = 0;    // bytes queued / taken since start-up (the difference: waiting)
static volatile uint16_t noutShift = 0;
static volatile uint8_t  noutBits  = 0;           // bits of this byte still to go (start, 8 data, stop)
static uint8_t           noutGpio  = 255;         // the pin in use, 255 = off
static uint32_t          noutBaud  = 0;

// Every bit time, from the timer interrupt
static void noutBitIsr()
{
    if (!noutBits)
    {
        if (noutGot == noutPut) return;           // nothing waiting: the line stays high
        noutShift = (uint16_t)((noutBuf[noutGot % NOUT_TX_SIZE] << 1) | 0x200);    // start 0, 8 data, stop 1
        noutGot = noutGot + 1;
        noutBits = 10;
    }
    digitalWriteFast(noutGpio, noutShift & 1);
    noutShift = noutShift >> 1;
    noutBits = noutBits - 1;
}

static uint32_t noutWaiting() { return noutPut - noutGot; }

static void noutTimerStop()
{
    if (noutTimerOn) noutTimer.end();
    noutTimerOn = false;
}

// All of the text or nothing: never half a sentence
static bool noutWrite(const char* s, size_t n)
{
    if (noutGpio == 255 || n > NOUT_TX_SIZE - noutWaiting()) return false;
    uint32_t p = noutPut;
    for (size_t i = 0; i < n; i++) noutBuf[p++ % NOUT_TX_SIZE] = (uint8_t)s[i];
    noutPut = p;                                  // the interrupt sees the bytes only now
    if (!noutTimerOn)
    {
        noutTimer.priority(16);                   // before the serial ports (64): a late bit is a wrong bit
        noutTimerOn  = noutTimer.begin(noutBitIsr, 1000000.0f / (float)noutBaud);
        noutTimerBad = !noutTimerOn;
        if (!noutTimerOn) noutGot = noutPut;      // forget it, try again with the next one
    }
    return noutTimerOn;
}

// The pin and the baud rate of the settings, at once when they change
void nmeaOutApplyPort()
{
    static const uint8_t PINS[] = {A12, A13, A14, 14};     // rs232Cfg.txPin
    const uint8_t gpio = rs232Cfg.enable ? PINS[rs232Cfg.txPin & 3] : 255;
    if (gpio == noutGpio && (gpio == 255 || noutBaud == rs232Cfg.baud)) return;
    noutTimerStop();
    noutBits = 0;
    noutGot  = noutPut;                           // what was waiting is dropped
    if (noutGpio != 255 && noutGpio != gpio) pinMode(noutGpio, INPUT_PULLUP);    // the old pin: idle level, not driven
    noutGpio = gpio;
    noutBaud = rs232Cfg.baud;
    if (gpio != 255)
    {
        // On pin 14 this takes only the pin from Serial3: its receiver (pin 15, the radio) stays at 115200
        pinMode(gpio, OUTPUT);
        digitalWrite(gpio, HIGH);
    }
}

// ---------------------------------------------------------------- the date
#define DAY_CS         8640000L                   // a day in hundredths of a second
#define NOUT_DAY_MIN   20454L                     // 1 Jan 2026: a receiver with no fix yet gives an old date
#define NOUT_DAY_MAX   47482L                     // 1 Jan 2100
static long     noutDay   = 0;                    // days since 1 Jan 1970 (UTC), 0 = not known
static int32_t  noutDayCs = 0;                    // the time of day it was true at
static uint32_t noutDayMs = 0;                    // ... and millis() then
static uint32_t noutAskMs = 0;                    // UBX-NAV-TIMEUTC last asked
static bool     noutAsked = false;

static long daysFromCivil(int y, int m, int d)    // Howard Hinnant's algorithm (public domain), for years after 1970
{
    y -= m <= 2;
    const int era = y / 400, yoe = y - era * 400;
    const int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    return era * 146097L + (yoe * 365L + yoe / 4 - yoe / 100 + doy) - 719468L;
}

static void civilFromDays(long z, int& y, int& m, int& d)
{
    z += 719468L;
    const long era = z / 146097L, doe = z - era * 146097L;
    const long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
    d = (int)(doy - (153 * mp + 2) / 5 + 1);
    m = (int)(mp < 10 ? mp + 3 : mp - 9);
    y = (int)(yoe + era * 400) + (m <= 2);
}

// "hhmmss.ss" -> hundredths of a second since midnight, -1 = none
static int32_t noutTimeCs(const char* t)
{
    if (strlen(t) < 6 || t[0] == '-') return -1;
    const int32_t v = (int32_t)lround(atof(t) * 100.0);        // hhmmssss
    return ((v / 1000000) * 3600 + (v / 10000 % 100) * 60) * 100 + v % 10000;
}

static void noutDateSet(long day, int32_t cs)
{
    if (day < NOUT_DAY_MIN || day >= NOUT_DAY_MAX || cs < 0 || cs > DAY_CS + 100) return;
    noutDay   = day;
    noutDayCs = cs;
    noutDayMs = millis();
}

// The date at a time of day, within 12 h of the last one known: it turns at midnight by itself
static long noutDateAt(int32_t cs)
{
    if (!noutDay || cs < 0) return noutDay;
    const int32_t d = cs - noutDayCs;
    return noutDay + (d < -DAY_CS / 2 ? 1 : d > DAY_CS / 2 ? -1 : 0);
}

static bool civilOk(int y, int m, int d) { return y >= 2026 && y < 2100 && m >= 1 && m <= 12 && d >= 1 && d <= 31; }

// Ask a u-blox for its date now? (receiverLoop, zReceiver.ino): every 10 s until it is known, then every 10 minutes
bool nmeaOutAskDate(uint32_t now)
{
    if (!rs232Cfg.enable || (!rs232Cfg.hzRMC && !rs232Cfg.hzZDA)) return false;
    return !noutAsked || now - noutAskMs >= (noutDay ? 600000UL : 10000UL);
}
void nmeaOutDateAsked(uint32_t now) { noutAskMs = now; noutAsked = true; }

// UBX-NAV-TIMEUTC: year (12-13), month, day, hour, minute, second, valid (19; bit 2 = UTC known)
FLASHMEM void nmeaOutUbxTime(const uint8_t* p, uint16_t len)
{
    if (len < 20 || !(p[19] & 0x04)) return;
    const int y = p[12] | (p[13] << 8);
    if (civilOk(y, p[14], p[15])) noutDateSet(daysFromCivil(y, p[14], p[15]), (p[16] * 3600L + p[17] * 60L + p[18]) * 100L);
}

// A Unicore's answer, its checksum already checked: "#HWSTATUSA,71,GPS,FINE,2444,241114900,0,0,18,13;..." - the GPS week
// and the milliseconds in it, and 18 the leap seconds GPS time is ahead of UTC
FLASHMEM void nmeaOutUnicoreTime(const char* line)
{
    char h[100];
    strncpy(h, line, sizeof(h) - 1);
    h[sizeof(h) - 1] = '\0';
    char* end = strchr(h, ';');
    if (!end) return;
    *end = '\0';
    char* f[9] = {};
    uint8_t n = 0;
    for (char* p = h; p && n < 9; n++)
    {
        f[n] = p;
        p = strchr(p, ',');
        if (p) *p++ = '\0';
    }
    if (n < 9 || strcmp(f[2], "GPS") || !strncmp(f[3], "UNKNOWN", 7)) return;
    const long week = atol(f[4]), leap = atol(f[8]);
    if (week < 2400 || week > 6300 || leap < 0 || leap > 60) return;
    long day  = 3657L + week * 7L;                // GPS week 0: 6 Jan 1980
    long secs = (long)(strtoul(f[5], nullptr, 10) / 1000UL) - leap;
    if (secs < 0) { secs += 86400L; day--; }
    noutDateSet(day + secs / 86400L, (int32_t)(secs % 86400L) * 100L);
}

// ---------------------------------------------------------------- the satellites used
#define NOUT_SATS_ASK_MS   10000                  // they change slowly
#define NOUT_SATS_OLD_MS   30000                  // not heard for longer: stand-ins again
#define NOUT_SATS_GAP_MS   30                     // the GSA lines of one epoch come together, one per constellation
#define NOUT_SATS_TRIES    3                      // unanswered this often: asked only every 10 minutes
struct NoutSats
{
    uint32_t gps, glo;                            // bit 0 = GPS 1 / GLONASS slot 1 (65 in NMEA)
    float    pdop, vdop;                          // 0 = not known
};
static NoutSats noutSats = {}, noutSatsIn = {};   // the last whole set; the one coming in (GSA lines)
static uint32_t noutSatsMs = 0, noutSatsInMs = 0; // when (0 = never / nothing coming in)
static uint32_t noutSatsAskMs = 0;
static uint8_t  noutSatsAsks  = 0;                // questions without an answer
static bool     noutDopNext   = false;            // u-blox: NAV-SAT asked, NAV-DOP is next

// What to ask the receiver now (receiverLoop, zReceiver.ino): 0 nothing, 1 the satellites, 2 the DOPs (u-blox only)
uint8_t nmeaOutAskSats(uint32_t now, bool ublox)
{
    if (!rs232Cfg.enable || !rs232Cfg.hzGSA) return 0;
    if (ublox && noutDopNext) return 2;
    if (noutSatsAskMs && now - noutSatsAskMs < (noutSatsAsks < NOUT_SATS_TRIES ? NOUT_SATS_ASK_MS : 600000UL)) return 0;
    return 1;
}
void nmeaOutSatsAsked(uint32_t now, uint8_t what, bool ublox)
{
    noutDopNext = ublox && what == 1;
    if (what != 1) return;
    noutSatsAskMs = msStamp(now);
    if (noutSatsAsks < 255) noutSatsAsks++;
}
// A Unicore's answer to the question above is not one of the sentences it is set to send (zHandlers.ino)
bool nmeaOutSatsQuiet() { return noutSatsAskMs && millis() - noutSatsAskMs < 2000; }

// UBX-NAV-SAT: count (5), then from 8 on 12 bytes a satellite: constellation (0 GPS, 6 GLONASS), number, ...,
// flags (8; bit 3 = used)
FLASHMEM void nmeaOutUbxSats(const uint8_t* p, uint16_t len)
{
    if (len < 8) return;
    noutSats.gps = noutSats.glo = 0;
    for (uint16_t i = 0, o = 8; i < p[5] && o + 12 <= len; i++, o += 12)
    {
        if (!(p[o + 8] & 0x08) || p[o + 1] < 1 || p[o + 1] > 32) continue;    // GLONASS 255: number not known yet
        const uint32_t bit = 1UL << (p[o + 1] - 1);
        if (p[o] == 0) noutSats.gps |= bit;
        else if (p[o] == 6) noutSats.glo |= bit;
    }
    noutSatsMs   = msStamp(millis());
    noutSatsAsks = 0;
}

// UBX-NAV-DOP: hundredths, PDOP (6) and VDOP (10)
FLASHMEM void nmeaOutUbxDop(const uint8_t* p, uint16_t len)
{
    if (len < 18) return;
    noutSats.pdop = (p[6]  | (p[7]  << 8)) / 100.0f;
    noutSats.vdop = (p[10] | (p[11] << 8)) / 100.0f;
}

// The GSA lines that came in are a whole set once the next one is late
static void noutSatsDone(uint32_t now)
{
    if (!noutSatsInMs || now - noutSatsInMs < NOUT_SATS_GAP_MS) return;
    noutSats     = noutSatsIn;
    noutSatsMs   = noutSatsInMs;
    noutSatsInMs = 0;
    noutSatsIn   = {};
}

// A GSA line from the receiver. Whose satellites: the constellation number at the end (NMEA 4.10: 1 GPS, 2 GLONASS),
// else the talker; without either, the numbers say it (GPS 1-32, GLONASS 65-96)
FLASHMEM static void noutGsaLine(const char* l)
{
    char f[19][8] = {};
    uint8_t k = 0, n = 0;
    for (const char* p = l; *p && *p != '*' && k < 19; p++)
    {
        if (*p == ',') { k++; n = 0; }
        else if (n < sizeof(f[0]) - 1) f[k][n++] = *p;
    }
    if (k < 17) return;
    const uint32_t now = millis();
    noutSatsDone(now);
    const char sys = f[18][0] ? f[18][0] : l[2] == 'P' ? '1' : l[2] == 'L' ? '2' : l[2] == 'N' ? '0' : '9';
    for (uint8_t i = 3; i < 15; i++)
    {
        const int id = atoi(f[i]);
        if (id >= 1 && id <= 32 && (sys == '0' || sys == '1')) noutSatsIn.gps |= 1UL << (id - 1);
        if (id >= 65 && id <= 96 && sys <= '2')                noutSatsIn.glo |= 1UL << (id - 65);
    }
    noutSatsIn.pdop = atof(f[15]);
    noutSatsIn.vdop = atof(f[17]);
    noutSatsInMs    = msStamp(now);
    noutSatsAsks    = 0;
}

// The receiver's satellites are known: the page says so, and GSA has them
static bool noutSatsReal(uint32_t now)
{
    noutSatsDone(now);
    return noutSatsMs && now - noutSatsMs < NOUT_SATS_OLD_MS && (noutSats.gps || (!rs232Cfg.talkerGP && noutSats.glo));
}

// Every good line from the receiver (rawNmeaTee, zHandlers.ino): the date of a ZDA or an RMC, the satellites of a GSA
void nmeaOutRxLine(const char* l)
{
    if (l[0] == '$' && !strncmp(l + 3, "GSA,", 4)) { noutGsaLine(l); return; }
    const bool zda = !strncmp(l + 3, "ZDA,", 4);
    if (l[0] != '$' || (!zda && strncmp(l + 3, "RMC,", 4))) return;
    char f[10][12] = {};
    uint8_t k = 0, n = 0;
    for (const char* p = l; *p && *p != '*' && k < 10; p++)
    {
        if (*p == ',') { k++; n = 0; }
        else if (n < sizeof(f[0]) - 1) f[k][n++] = *p;
    }
    int y, m, d;
    if (zda) { d = atoi(f[2]); m = atoi(f[3]); y = atoi(f[4]); }
    else
    {
        if (f[2][0] != 'A' || strlen(f[9]) != 6) return;
        const long v = atol(f[9]);                // ddmmyy
        d = v / 10000; m = v / 100 % 100; y = 2000 + v % 100;
    }
    if (civilOk(y, m, d)) noutDateSet(daysFromCivil(y, m, d), noutTimeCs(f[1]));
}

// ---------------------------------------------------------------- what is known
#define NOUT_FIX_MS    2000                       // the receiver silent for longer: its data is not used (no fix)
#define NOUT_PGN_MS    1000                       // the page says the corrected position is missing after this long

struct NoutFix                                    // one epoch of the receiver
{
    uint32_t ms;                                  // when (millis), if seen
    char     time[12];
    int32_t  cs;                                  // the same time, hundredths of a second (-1 = none)
    uint8_t  q;                                   // GGA fix quality
    char     sats[6], station[8];
    float    hdop, alt, geoid, age, kmh;
    double   lat, lon;
    bool     dual;                                // the two-antenna heading is valid
    float    dualHdg;
};
static NoutFix  noutFix  = {};
static bool     noutSeen = false;                 // an epoch has come
static float    noutTrack = -1.0f;                // the last GPS track while moving, kept at a stop (-1 = never moved)

static double   noutCorLat = 0, noutCorLon = 0;   // the program's corrected position (PGN 100)
static float    noutCorHdg = -1.0f;               // its heading, -1 = none
static uint32_t noutCorMs  = 0;
static bool     noutCorSeen = false;
static bool     noutNew     = false;              // a new position to send

enum : uint8_t { NOUT_GGA, NOUT_VTG, NOUT_RMC, NOUT_ZDA, NOUT_GSA, NOUT_TYPES };
static uint32_t noutLastMs[NOUT_TYPES] = {};      // when it was last due
static uint32_t noutEnd[NOUT_TYPES]    = {};      // noutPut after its last sentence
static uint32_t noutSent = 0, noutSentMs = 0;     // sentences queued, the last one's time
static uint32_t noutSkipped = 0, noutSkipMs = 0;  // left out: the one before was still going out (baud rate too low)
static char     noutGgaLast[160] = "";            // the last GGA, for the page

// PGN 100 from the program (programPacket, Autosteer.ino): longitude, latitude (double, degrees) and, in the longer
// form, the heading (double, degrees). As GPS_Out: both lengths (16 and 24 data bytes), a heading of 361 or more = none
void nmeaOutOnCorrectedPgn(const uint8_t* pkt, int got)
{
    if (got < 22 || pkt[4] < 16 || got != pkt[4] + 6) return;
    uint8_t sum = 0;
    for (int i = 2; i < got - 1; i++) sum += pkt[i];
    if (sum != pkt[got - 1]) return;

    double lat, lon, hdg = 1000.0;
    memcpy(&lon, pkt + 5,  8);
    memcpy(&lat, pkt + 13, 8);
    if (pkt[4] >= 24) memcpy(&hdg, pkt + 21, 8);
    if (!isfinite(lat) || !isfinite(lon) || fabs(lat) > 90.0 || fabs(lon) > 180.0 || (lat == 0.0 && lon == 0.0)) return;

    noutCorLat  = lat;
    noutCorLon  = lon;
    noutCorHdg  = isfinite(hdg) && hdg > -360.0 && hdg < 361.0 ? wrap360((float)hdg) : -1.0f;
    noutCorMs   = millis();
    noutCorSeen = true;
    if (rs232Cfg.rollComp) noutNew = true;
}

// Once per epoch of the receiver, after it went to the program (gnssProcess, zHandlers.ino): kept as one set, so a GGA
// that has come in since does not put its time on the position of the epoch before. track: "" = none
void nmeaOutOnEpoch(const char* track)
{
    NoutFix& f = noutFix;
    f.ms = millis();
    strcpy(f.time, strlen(fixTime) >= 6 && fixTime[0] != '-' ? fixTime : "");
    f.cs = noutTimeCs(f.time);
    f.q  = posCount > 0 && fixQuality[0] >= '1' && fixQuality[0] <= '8' ? fixQuality[0] - '0' : 0;
    snprintf(f.sats, sizeof(f.sats), "%02d", constrain(atoi(numSats), 0, 99));
    strcpy(f.station, stationId[0] ? stationId : "0000");
    f.hdop    = HDOP[0] ? atof(HDOP) : 99.99f;
    f.alt     = atof(altitude);
    f.geoid   = atof(geoidSep);
    f.age     = atof(ageDGPS);
    f.kmh     = lastSpeedKmh;
    f.lat     = f.q ? posLatDeg[0] : 0;
    f.lon     = f.q ? posLonDeg[0] : 0;
    f.dual    = epochDual;
    f.dualHdg = dualHeading;
    if (track[0] && f.kmh >= 1.0f) noutTrack = wrap360(atof(track));   // slower, the track is only noise

    // the date goes on with the receiver's time; after an hour without it a midnight may have been missed
    if (noutDay && f.cs >= 0)
    {
        if (f.ms - noutDayMs > 3600000UL) { noutDay = 0; noutAsked = false; }
        else noutDateSet(noutDateAt(f.cs), f.cs);
    }
    noutSeen = true;
    if (!rs232Cfg.rollComp) noutNew = true;
}

// The heading, in GPS_Out's order: two antennas, the program's, the GPS track (kept while stopped). -1 = none
static float noutHeading(bool fixOk)
{
    if (fixOk && noutFix.dual) return noutFix.dualHdg;
    if (rs232Cfg.rollComp && noutCorHdg >= 0.0f) return noutCorHdg;
    return noutTrack;
}

// The NMEA 2.3 mode indicator, as GPS_Out: RTK fixed and float are D (R and F exist only in NMEA 4)
static char noutMode(uint8_t q)
{
    return q == 1 || q == 3 ? 'A' : q == 2 || q == 4 || q == 5 ? 'D' : q == 6 ? 'E' : q == 7 ? 'M' : q == 8 ? 'S' : 'N';
}

// ---------------------------------------------------------------- the sentences
// "ddmm.mmmmmmm,N" or "dddmm.mmmmmmm,W". Rounded in whole units of the last decimal first, so the minutes never
// read 60.0000000
FLASHMEM static void noutCoord(double deg, bool isLon, char* out, size_t outSize)
{
    const char hemi = isLon ? (deg < 0 ? 'W' : 'E') : (deg < 0 ? 'S' : 'N');
    int64_t scale = 1;
    for (uint8_t i = 0; i < rs232Cfg.precision; i++) scale *= 10;
    const int64_t u = llround(fabs(deg) * 60.0 * (double)scale);
    const int64_t mins = u / scale;
    snprintf(out, outSize, isLon ? "%03d%02d.%0*lu,%c" : "%02d%02d.%0*lu,%c", (int)(mins / 60), (int)(mins % 60),
             (int)rs232Cfg.precision, (unsigned long)(u % scale), hemi);
}

static void noutSentence(uint8_t type, const char* body)
{
    uint8_t cs = 0;
    for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
    char line[160];
    const int n = snprintf(line, sizeof(line), "$%s%s*%02X\r\n", rs232Cfg.talkerGP ? "GP" : "GN", body,
                           cs ^ 'G' ^ (rs232Cfg.talkerGP ? 'P' : 'N'));
    if (n <= 0 || n >= (int)sizeof(line) || !noutWrite(line, n)) return;
    noutEnd[type] = noutPut;
    noutSent++;
    noutSentMs = millis();
    if (type == NOUT_GGA) snprintf(noutGgaLast, sizeof(noutGgaLast), "%.*s", n - 2, line);    // without CR LF
}

// Is this sentence due with the position that has just come? The positions do not come to the millisecond: one up to
// 25 ms early counts (half the time between two positions of a receiver at 20 Hz, so 10 Hz takes every other one),
// and the next is counted from when this one was due, so the rate stays right.
static bool noutDue(uint8_t type, uint8_t hz, uint32_t now)
{
    if (!hz) return false;
    const uint32_t period = 1000u / hz, since = now - noutLastMs[type];
    if (noutLastMs[type] && since + 25 < period) return false;
    noutLastMs[type] = noutLastMs[type] && since < 2 * period ? noutLastMs[type] + period : msStamp(now);
    if ((int32_t)(noutGot - noutEnd[type]) < 0)   // the one before is still waiting: the next will be fresher
    {
        noutSkipped++;
        noutSkipMs = msStamp(now);
        return false;
    }
    return true;
}

FLASHMEM static void noutSendAll(uint32_t now)
{
    // With no answer from the receiver the program's position still goes out, marked "no fix": GGA quality 0, RMC V
    const bool     fixOk = noutSeen && now - noutFix.ms < NOUT_FIX_MS;
    static const NoutFix NONE = {0, "", -1, 0, "00", "0000", 99.99f, 0, 0, 0, 0, 0, 0, false, 0};
    const NoutFix& f = fixOk ? noutFix : NONE;
    const bool     cor = rs232Cfg.rollComp != 0;
    if (cor && !noutCorSeen) return;
    char pos[52] = ",,,";                         // no position: empty fields
    if (cor || f.q)
    {
        char a[24], o[24];
        noutCoord(cor ? noutCorLat : f.lat, false, a, sizeof(a));
        noutCoord(cor ? noutCorLon : f.lon, true,  o, sizeof(o));
        snprintf(pos, sizeof(pos), "%s,%s", a, o);
    }
    const float h = noutHeading(fixOk);
    char hdg[8] = "";
    if (h >= 0.0f) snprintf(hdg, sizeof(hdg), "%05.1f", h >= 359.95f ? 0.0f : h);
    const float knots = f.kmh / 1.852f;
    const char  mode  = noutMode(f.q);
    const long  day   = noutDateAt(f.cs);
    int y = 0, mo = 0, d = 0;
    if (day) civilFromDays(day, y, mo, d);
    char b[150];

    if (noutDue(NOUT_GGA, rs232Cfg.hzGGA, now))
    {
        snprintf(b, sizeof(b), "GGA,%s,%s,%u,%s,%.2f,%.3f,M,%.3f,M,%.1f,%s", f.time, pos, f.q, f.sats, f.hdop, f.alt, f.geoid, f.age, f.station);
        noutSentence(NOUT_GGA, b);
    }
    if (noutDue(NOUT_VTG, rs232Cfg.hzVTG, now))
    {
        snprintf(b, sizeof(b), "VTG,%s,T,%s,M,%05.1f,N,%05.1f,K,%c", hdg, hdg, knots, f.kmh, mode);
        noutSentence(NOUT_VTG, b);
    }
    if (noutDue(NOUT_RMC, rs232Cfg.hzRMC, now))
    {
        char date[24] = "";
        if (day && f.time[0]) snprintf(date, sizeof(date), "%02d%02d%02d", d, mo, y % 100);
        snprintf(b, sizeof(b), "RMC,%s,%c,%s,%05.1f,%s,%s,0.0,W,%c", f.time, f.q ? 'A' : 'V', pos, knots, hdg, date, mode);
        noutSentence(NOUT_RMC, b);
    }
    if (day && f.time[0] && noutDue(NOUT_ZDA, rs232Cfg.hzZDA, now))
    {
        snprintf(b, sizeof(b), "ZDA,%s,%02d,%02d,%04d,00,00", f.time, d, mo, y);
        noutSentence(NOUT_ZDA, b);
    }
    if (noutDue(NOUT_GSA, rs232Cfg.hzGSA, now))
    {
        // Twelve places: the GPS satellites used and, as "GN", then the GLONASS ones (GP means GPS alone). Galileo and
        // BeiDou have no numbers of their own in NMEA 2.3. Not known: 01 to 12 and 2 for the PDOP and VDOP, stand-ins
        // for a display that wants to see satellites (GPS_Out sends 01, 02, 03). No fix: none
        const bool real = noutSatsReal(now);
        const uint32_t set[2] = {real ? noutSats.gps : 0xFFFUL, real && !rs232Cfg.talkerGP ? noutSats.glo : 0};
        int n = snprintf(b, sizeof(b), "GSA,A,%c", f.q ? '3' : '1');
        uint8_t used = 0;
        for (uint8_t i = 0; f.q && i < 64 && used < 12; i++)
            if (set[i / 32] & (1UL << (i % 32))) { n += snprintf(b + n, sizeof(b) - n, ",%02d", i < 32 ? i + 1 : i + 33); used++; }
        for (; used < 12; used++) n += snprintf(b + n, sizeof(b) - n, ",");
        const bool dops = f.q && real;
        snprintf(b + n, sizeof(b) - n, ",%.2f,%.2f,%.2f", dops && noutSats.pdop > 0 ? noutSats.pdop : 2.0f, f.hdop,
                 dops && noutSats.vdop > 0 ? noutSats.vdop : 2.0f);
        noutSentence(NOUT_GSA, b);
    }
}

// Every pass of loop() (step 8). Never waits.
void nmeaOutLoop()
{
    nmeaOutApplyPort();
    if (noutTimerOn && !noutWaiting() && !noutBits) noutTimerStop();     // all sent: no interrupts until the next one
    if (!noutNew) return;
    noutNew = false;
    if (rs232Cfg.enable) noutSendAll(millis());
}

// For the page (/api/rs232): what it does now
FLASHMEM void nmeaOutJson(Json& j)
{
    const uint32_t now = millis();
    const bool fixOk = noutSeen && now - noutFix.ms < NOUT_FIX_MS;
    const bool corOk = noutCorSeen && now - noutCorMs < NOUT_PGN_MS;
    const char* st = !rs232Cfg.enable ? "off"
                   : noutTimerBad ? "timer"
                   : rs232Cfg.rollComp && implementMode() ? "implement"   // the program's PGN 100 is not taken there
                   : rs232Cfg.rollComp && !corOk ? "pgn100"
                   : !fixOk ? "receiver" : !noutFix.q ? "nofix" : "ok";
    const long day = noutDateAt(noutSeen ? noutFix.cs : -1);
    char date[24] = "";
    if (day) { int y, m, d; civilFromDays(day, y, m, d); snprintf(date, sizeof(date), "%04d-%02d-%02d", y, m, d); }
    j.obj("now");
    j.str("st", st);
    j.str("date", date);
    j.u("sent", noutSent);
    j.u("skipped", noutSkipped);
    j.bo("slow", noutSkipMs && now - noutSkipMs < 5000);
    j.bo("sats", noutSatsReal(now));              // GSA has the receiver's own satellite numbers
    j.str("gga", noutSent && now - noutSentMs < 5000 ? noutGgaLast : "");
    j.close();
}
