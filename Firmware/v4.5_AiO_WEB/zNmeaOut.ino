/* zNmeaOut.ino - RS232 NMEA output using AgOpenWeb's corrected position (PGN 100).
 *
 * Receives UDP port 8888 PGN 100 (0x80 0x81 0x7F 0x64, length byte 24, total 30 bytes):
 *   bytes  5..12: double longitude (deg, little-endian)
 *   bytes 13..20: double latitude  (deg, little-endian)
 *   bytes 21..28: double heading   (deg, little-endian, combined heading / direction of travel)
 *   byte      29: checksum (low 8 bits of sum of bytes 2..28)
 *
 * Speed, fix quality, time, sats, HDOP, altitude, geoid sep, DGPS age and station ID come
 * from the receiver's own sentences. Outputs GGA, VTG, RMC, ZDA, and GSA over either
 * SoftwareSerial (A12 / A13 / A14) or Serial3 (Pin 14 / TX3 for the XBee slot adapter).
 *
 * Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <SoftwareSerial.h>
#include <string.h>
#include <math.h>
#include <new>

static alignas(SoftwareSerial) uint8_t rs232SoftBuf[sizeof(SoftwareSerial)];
static SoftwareSerial* rs232Soft     = nullptr;
static Stream*         rs232Out      = nullptr;
static bool            rs232PortOpen = false;
static uint32_t        rs232OpenBaud = 0;
static uint8_t         rs232OpenPin  = 255;

// Latest corrected position from AgOpenWeb (PGN 100)
static const uint32_t AOW_CORR_FRESH_MS = 1000;
static double         aowLatDeg   = 0.0;
static double         aowLonDeg   = 0.0;
static double         aowHdgDeg   = 0.0;
static uint32_t       aowLastMs   = 0;
static bool           aowValid    = false;

static bool           nmeaHasFix  = false;
static uint32_t       lastGgaOutMs = 0;
static uint32_t       lastVtgOutMs = 0;
static uint32_t       lastRmcOutMs = 0;
static uint32_t       lastZdaOutMs = 0;
static uint32_t       lastGsaOutMs = 0;

void nmeaOutApplyPort()
{
    if (rs232Cfg.enable)
    {
        if (!rs232PortOpen || rs232OpenBaud != rs232Cfg.baud || rs232OpenPin != rs232Cfg.txPin)
        {
            if (rs232PortOpen)
            {
                if (rs232OpenPin == 3) Serial3.end();
                else if (rs232Soft) { rs232Soft->end(); rs232Soft = nullptr; }
            }
            if (rs232Cfg.txPin == 3)
            {
                Serial3.begin(rs232Cfg.baud);
                rs232Out = &Serial3;
            }
            else
            {
                const uint8_t txGpio = (rs232Cfg.txPin == 1) ? A13 : (rs232Cfg.txPin == 2) ? A14 : A12;
                const uint8_t rxGpio = (rs232Cfg.txPin == 1) ? A12 : A13;
                rs232Soft = new (rs232SoftBuf) SoftwareSerial(rxGpio, txGpio);
                rs232Soft->begin(rs232Cfg.baud);
                rs232Out = rs232Soft;
            }
            rs232PortOpen = true;
            rs232OpenBaud = rs232Cfg.baud;
            rs232OpenPin  = rs232Cfg.txPin;
        }
    }
    else if (rs232PortOpen)
    {
        if (rs232OpenPin == 3) Serial3.end();
        else if (rs232Soft) { rs232Soft->end(); rs232Soft = nullptr; }
        rs232Out      = nullptr;
        rs232PortOpen = false;
        rs232OpenBaud = 0;
        rs232OpenPin  = 255;
    }
}

// Called from Autosteer.ino programPacket() for UDP 8888 PGN 100 (0x64)
void nmeaOutOnCorrectedPgn(const uint8_t* pkt, int got)
{
    if (got != 30) return;
    if (pkt[0] != 0x80 || pkt[1] != 0x81 || pkt[2] != 0x7F || pkt[3] != 0x64 || pkt[4] != 24) return;

    uint8_t sum = 0;
    for (int i = 2; i <= 28; i++) sum = (uint8_t)(sum + pkt[i]);
    if (sum != pkt[29]) return;

    double lon = 0.0, lat = 0.0, hdg = 0.0;
    memcpy(&lon, pkt + 5,  8);
    memcpy(&lat, pkt + 13, 8);
    memcpy(&hdg, pkt + 21, 8);

    if (!isfinite(lat) || !isfinite(lon) || !isfinite(hdg)) return;
    if (fabs(lat) > 90.0 || fabs(lon) > 180.0) return;

    hdg = fmod(hdg, 360.0);
    if (hdg < 0.0) hdg += 360.0;

    aowLonDeg = lon;
    aowLatDeg = lat;
    aowHdgDeg = hdg;
    aowLastMs = millis();
    aowValid  = true;
}

// Called once per GNSS epoch from gnssProcess()
void nmeaOutOnEpoch(float /*rollDeg*/, float /*pitchDeg*/)
{
    nmeaHasFix = (posCount > 0 && fixQuality[0] != '0' && fixQuality[0] != '\0');
}

static void sendNmeaWithChecksum(const char* body)
{
    if (!rs232Out) return;
    uint8_t csum = 0;
    for (const char* p = body; *p; p++) csum ^= (uint8_t)*p;
    char tail[8];
    snprintf(tail, sizeof(tail), "*%02X\r\n", csum);
    rs232Out->print('$');
    rs232Out->print(body);
    rs232Out->print(tail);
}

static void formatNmeaCoord(double deg, bool isLon, uint8_t prec, char* out, size_t outSz, char& hemi)
{
    if (deg < 0.0) { hemi = isLon ? 'W' : 'S'; deg = -deg; }
    else           { hemi = isLon ? 'E' : 'N'; }

    const int d = (int)deg;
    const double mins = (deg - d) * 60.0;
    if (prec < 4) prec = 4;
    if (prec > 8) prec = 8;

    char fmt[20];
    snprintf(fmt, sizeof(fmt), isLon ? "%%03d%%0%d.%df" : "%%02d%%0%d.%df", prec + 3, prec);
    snprintf(out, outSz, fmt, d, mins);
}

static void sendRs232GGA(const char* talker, double latDeg, double lonDeg)
{
    char latStr[24], lonStr[24], latH, lonH;
    formatNmeaCoord(latDeg, false, rs232Cfg.precision, latStr, sizeof(latStr), latH);
    formatNmeaCoord(lonDeg, true,  rs232Cfg.precision, lonStr, sizeof(lonStr), lonH);

    char body[140];
    snprintf(body, sizeof(body), "%sGGA,%s,%s,%c,%s,%c,%s,%s,%s,%s,M,%s,M,%s,%s",
             talker,
             fixTime[0]    ? fixTime    : "000000.00",
             latStr, latH, lonStr, lonH,
             fixQuality[0] ? fixQuality : "0",
             numSats[0]    ? numSats    : "00",
             HDOP[0]       ? HDOP       : "1.0",
             altitude[0]   ? altitude   : "0.0",
             geoidSep[0]   ? geoidSep   : "0.0",
             ageDGPS, stationId);
    sendNmeaWithChecksum(body);
}

static void sendRs232VTG(const char* talker, double hdgDeg)
{
    const float kmh   = lastSpeedKmh;
    const float knots = kmh / 1.852f;
    const char  mode  = (fixQuality[0] == '4' || fixQuality[0] == '5') ? 'D' : (fixQuality[0] == '0' ? 'N' : 'A');

    char body[96];
    snprintf(body, sizeof(body), "%sVTG,%.2f,T,,M,%.3f,N,%.3f,K,%c",
             talker, hdgDeg, knots, kmh, mode);
    sendNmeaWithChecksum(body);
}

static void sendRs232RMC(const char* talker, double latDeg, double lonDeg, double hdgDeg)
{
    char latStr[24], lonStr[24], latH, lonH;
    formatNmeaCoord(latDeg, false, rs232Cfg.precision, latStr, sizeof(latStr), latH);
    formatNmeaCoord(lonDeg, true,  rs232Cfg.precision, lonStr, sizeof(lonStr), lonH);

    const float knots  = lastSpeedKmh / 1.852f;
    const char  status = nmeaHasFix ? 'A' : 'V';
    const char  mode   = (fixQuality[0] == '4' || fixQuality[0] == '5') ? 'D' : (fixQuality[0] == '0' ? 'N' : 'A');

    char body[140];
    snprintf(body, sizeof(body), "%sRMC,%s,%c,%s,%c,%s,%c,%.3f,%.2f,010126,,,%c",
             talker,
             fixTime[0] ? fixTime : "000000.00",
             status, latStr, latH, lonStr, lonH,
             knots, hdgDeg, mode);
    sendNmeaWithChecksum(body);
}

static void sendRs232ZDA(const char* talker)
{
    char body[64];
    snprintf(body, sizeof(body), "%sZDA,%s,01,01,2026,00,00",
             talker, fixTime[0] ? fixTime : "000000.00");
    sendNmeaWithChecksum(body);
}

static void sendRs232GSA(const char* talker)
{
    const float hdopVal = HDOP[0] ? atof(HDOP) : 1.0f;
    char body[96];
    snprintf(body, sizeof(body), "%sGSA,A,%c,01,02,03,04,05,06,07,08,09,10,11,12,2,%.2f,2",
             talker, nmeaHasFix ? '3' : '1', hdopVal);
    sendNmeaWithChecksum(body);
}

static bool hzDue(uint8_t hz, uint32_t& lastMs, uint32_t now)
{
    if (hz == 0) return false;
    const uint32_t periodMs = 1000u / hz;
    if ((uint32_t)(now - lastMs) < periodMs) return false;
    lastMs = now;
    return true;
}

// Called every loop() pass
void nmeaOutLoop()
{
    nmeaOutApplyPort();
    if (!rs232Cfg.enable) return;

    const uint32_t now = millis();
    double outLat, outLon, outHdg;

    if (rs232Cfg.rollComp)
    {
        // Do not fall back to raw fixes: if PGN 100 is missing/stale, output nothing.
        if (!aowValid || (uint32_t)(now - aowLastMs) >= AOW_CORR_FRESH_MS) return;
        outLat = aowLatDeg;
        outLon = aowLonDeg;
        outHdg = aowHdgDeg;
    }
    else
    {
        if (!nmeaHasFix) return;
        outLat = posLatDeg[0];
        outLon = posLonDeg[0];
        outHdg = dualActive ? (double)dualHeading : (double)lastOut;
    }

    const char* talker = rs232Cfg.talkerGP ? "GP" : "GN";

    if (hzDue(rs232Cfg.hzGGA, lastGgaOutMs, now)) sendRs232GGA(talker, outLat, outLon);
    if (hzDue(rs232Cfg.hzVTG, lastVtgOutMs, now)) sendRs232VTG(talker, outHdg);
    if (hzDue(rs232Cfg.hzRMC, lastRmcOutMs, now)) sendRs232RMC(talker, outLat, outLon, outHdg);
    if (hzDue(rs232Cfg.hzZDA, lastZdaOutMs, now)) sendRs232ZDA(talker);
    if (hzDue(rs232Cfg.hzGSA, lastGsaOutMs, now)) sendRs232GSA(talker);
}
