/* zImplementRx.ino - the implement's own receiver in the GPS2 slot of the tractor's module.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards (Micro and Standard).
   Written 2026 by Claude (Anthropic) for customfordfan, on renatorgr's AiO_WEB.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// README "The implement's receiver in the GPS2 slot". Settings, GPS2 port: the implement's receiver
// (cfg.xiaoOff == GPS2_IMPLEMENT, gps2ImplOn() in zDualF9P.ino). One module for both: the tractor's receiver in the
// GPS1 slot (with the IMU, as always) steers; the receiver in the GPS2 slot, its antenna(s) on the implement, gives
// the implement's own position for the implement steering, with no second board on the implement.
//  - Any receiver that fits the slot: an F9P (one antenna: $PANDA, heading 65535 and roll 0, so AgOpenWeb takes the
//    tractor's roll for it) or a UM982 with its two antennas ($PAOGI with the roll from its HPR, degrees, whenever
//    this epoch's HPR is good; else $PANDA as one antenna).
//  - Its sentences go to UDP 9990 (IMPLEMENT_PORT), exactly as a separate implement board's do (implementSend,
//    zImplement.ino), never to the program's 9999: the tractor's GPS stays the only one the program steers with.
//    No WORK field (the tractor module's own WORK input is the tractor's).
//  - The IMU is never used for it: it is on the tractor's board, so it is the tractor's.
//  - Corrections: everything the module passes to the tractor's receiver (NTRIP over UDP, the radio) goes to this
//    one too, on the slot's RX pin (Teensy TX2, gps2Rtcm). On both boards that pin is wired from the Teensy only:
//    the second F9P's moving-base line from GPS1 is not used (GPS1 gets the single settings, no RTCM out).
//  - Set up automatically, as the other receivers (unless Settings, Receiver set-up, is off): an F9P by the receiver
//    check (Single.txt, zRxCheck.ino); a UM982 found at another baud rate is set to 460800 by it too, and one that
//    sends no GGA or VTG at 10 Hz gets ConfigUM982D.txt and SAVECONFIG here, once per start, with autosteer off.

#define IRX_SEEN_MS      3000     // HPR / VTG waited for only if the receiver sent one this recently
#define IRX_LACK_MS      5000     // GGA and VTG lacking this long: the UM982 set-up (with nothing else running)
#define IRX_CMD_GAP_MS   120      // between two UM982 commands
#define IRX_SAVE_WAIT_MS 3000     // the SAVECONFIG answer

static char     irxTime[16], irxLat[20], irxNS[2], irxLon[20], irxEW[2], irxQ[4], irxSats[4], irxHdop[8], irxAlt[16], irxAge[12];
static char     irxKnots[16];
static bool     irxGgaPending = false, irxVtgHave = false;
static uint32_t irxGgaMs = 0, irxGgaLastMs = 0, irxVtgLastMs = 0, irxHprLastMs = 0;
static char     irxHprTime[16], irxHprHeading[16], irxHprRoll[16];
static int      irxHprQf = -1;
static uint32_t irxSent = 0, irxPaogi = 0, irxPanda = 0;      // sentences sent to 9990 since start-up
static uint8_t  irxLastKind = 0;                              // 0 none yet, 2 $PAOGI, 3 $PANDA
static uint8_t  irxLastQ = 0;                                 // the fix quality of the last one
static uint32_t irxGgaN = 0, irxVtgN = 0;                     // since the window's start
static uint32_t irxWinMs = 0;
static uint16_t irxGgaHz10 = 0, irxVtgHz10 = 0;               // Hz x 10 in the last whole window
static bool     irxUnicore = false;                           // a Unicore answer ($command,...) or HPR came: a UM982 (or UM98x)
static uint32_t irxLackSinceMs = 0;
static bool     irxAsked = false;                             // VERSIONA sent once to find out whether it is a Unicore
static uint8_t  irxUmStep = 0;                                // the UM982 set-up: 0 not yet, 1.. sending, 0xFE waiting for SAVECONFIG, 0xFF done
static uint32_t irxUmMs = 0;
static uint16_t irxUmOk = 0;                                  // "response: OK" answers
static bool     irxUmSaved = false;
static uint32_t irxRtcmBytes = 0, irxRtcmDrop = 0;

// a field of an NMEA line (0 = the type), copied without its checksum; "" when it is not there
static void irxField(const char* l, uint8_t i, char* out, size_t n)
{
    const char* p = l;
    for (uint8_t k = 0; k < i && p; k++) { p = strchr(p, ','); if (p) p++; }
    size_t m = 0;
    if (p) while (p[m] && p[m] != ',' && p[m] != '*' && m + 1 < n) m++;
    if (p) memcpy(out, p, m);
    out[m] = '\0';
}

static bool irxIs(const char* l, const char* type)            // "$GNGGA" -> "GGA", any talker
{
    return l[0] == '$' && strlen(l) > 6 && !strncmp(l + 3, type, 3) && l[6] == ',';
}

// The epoch out: $PAOGI with the implement's own roll when this epoch's HPR is good, else $PANDA (one antenna, or no
// heading this epoch): heading 65535 and roll 0, so AgOpenWeb takes the tractor's roll (README "Implement mode").
static void irxSend()
{
    irxGgaPending = false;
    const bool hprOk = irxHprQf >= 0 && !strcmp(irxHprTime, irxTime) &&
                       (irxHprQf == 4 || (irxHprQf == 5 && cfg.hprAcceptFloat)) && irxHprHeading[0] && irxHprRoll[0];
    char body[200], knots[16];
    dtostrf(irxVtgHave && irxKnots[0] ? atof(irxKnots) : 0.0f, 1, 3, knots);
    if (hprOk)
        snprintf(body, sizeof(body), "PAOGI,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,0.00,0",
                 irxTime, irxLat, irxNS, irxLon, irxEW, irxQ, irxSats, irxHdop, irxAlt, irxAge, knots, irxHprHeading, irxHprRoll);
    else
        snprintf(body, sizeof(body), "PANDA,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,65535,0,0,0",
                 irxTime, irxLat, irxNS, irxLon, irxEW, irxQ, irxSats, irxHdop, irxAlt, irxAge, knots);
    char line[220];
    uint8_t cs = 0;
    for (const char* p = body; *p; p++) cs ^= (uint8_t)*p;
    const int n = snprintf(line, sizeof(line), "$%s*%c%c\r\n", body, asciiHex[cs >> 4], asciiHex[cs & 0x0F]);
    if (n <= 0 || n >= (int)sizeof(line)) return;
    implementSend(line, (size_t)n);                           // UDP 9990 (zImplement.ino), never the program's 9999
    irxSent++;
    irxLastKind = hprOk ? 2 : 3;
    if (hprOk) irxPaogi++; else irxPanda++;
    irxLastQ = (uint8_t)atoi(irxQ);
    irxVtgHave = false;
}

// One NMEA line with a valid checksum from the receiver in the GPS2 slot (dualF9pProcess, zDualF9P.ino)
void implRxLine(const char* l)
{
    if (!gps2ImplOn()) return;
    const uint32_t now = millis();
    if (!strncmp(l, "$command,", 9))                          // a Unicore receiver's answer to a command
    {
        irxUnicore = true;
        if (strstr(l, "response: OK")) irxUmOk++;
        if (strstr(l, "SAVECONFIG") && strstr(l, "response: OK")) irxUmSaved = true;
        return;
    }
    if (irxIs(l, "GGA"))
    {
        if (irxGgaPending) irxSend();                         // the last epoch's VTG / HPR never came
        irxField(l, 1, irxTime, sizeof(irxTime));   irxField(l, 2, irxLat, sizeof(irxLat));
        irxField(l, 3, irxNS, sizeof(irxNS));       irxField(l, 4, irxLon, sizeof(irxLon));
        irxField(l, 5, irxEW, sizeof(irxEW));       irxField(l, 6, irxQ, sizeof(irxQ));
        irxField(l, 7, irxSats, sizeof(irxSats));   irxField(l, 8, irxHdop, sizeof(irxHdop));
        irxField(l, 9, irxAlt, sizeof(irxAlt));     irxField(l, 13, irxAge, sizeof(irxAge));
        if (!irxQ[0]) strcpy(irxQ, "0");
        irxGgaPending = true;
        irxGgaMs = now;
        irxGgaLastMs = msStamp(now);
        irxGgaN++;
    }
    else if (irxIs(l, "VTG"))
    {
        irxField(l, 5, irxKnots, sizeof(irxKnots));
        irxVtgHave = true;
        irxVtgLastMs = msStamp(now);
        irxVtgN++;
    }
    else if (irxIs(l, "HPR"))                                 // UM982: heading, pitch field = the implement's roll (antennas across it), QF
    {
        irxUnicore = true;
        irxField(l, 1, irxHprTime, sizeof(irxHprTime));
        irxField(l, 2, irxHprHeading, sizeof(irxHprHeading));
        irxField(l, 3, irxHprRoll, sizeof(irxHprRoll));
        char qf[4];
        irxField(l, 5, qf, sizeof(qf));
        irxHprQf = qf[0] ? atoi(qf) : -1;
        irxHprLastMs = msStamp(now);
    }
    else return;
    // all of the epoch here: out at once
    if (irxGgaPending)
    {
        const bool wantVtg = irxVtgLastMs && now - irxVtgLastMs < IRX_SEEN_MS;
        const bool wantHpr = irxHprLastMs && now - irxHprLastMs < IRX_SEEN_MS;
        if ((!wantVtg || irxVtgHave) && (!wantHpr || !strcmp(irxHprTime, irxTime))) irxSend();
    }
}

// The UM982 set-up commands, one at a time (ConfigUM982D.txt: its two antennas across the implement, as the tractor's)
static void irxUmLoop(uint32_t now)
{
    if (irxUmStep == 0 || irxUmStep == 0xFF) return;
    if (irxUmStep == 0xFE)
    {
        if (!irxUmSaved && now - irxUmMs < IRX_SAVE_WAIT_MS) return;
        irxUmStep = 0xFF;
        StatusLog.line("[status] GPS2 (implement's receiver): UM982 settings loaded, %u of %u commands answered OK, %s",
                       irxUmOk, rxCkUm982dCount() + 1, irxUmSaved ? "SAVECONFIG done" : "SAVECONFIG not confirmed");
        return;
    }
    if (now - irxUmMs < IRX_CMD_GAP_MS || rxCkBusy(RXCK_GPS2)) return;
    const uint8_t i = irxUmStep - 1;
    char cmd[64];
    const uint8_t total = rxCkUm982dCount();
    snprintf(cmd, sizeof(cmd), "%s\r\n", i < total ? rxCkUm982dCmd(i) : "SAVECONFIG");
    const int n = (int)strlen(cmd);
    if (Serial2.availableForWrite() < n) return;
    Serial2.write((const uint8_t*)cmd, n);
    irxUmMs = msStamp(now);
    irxUmStep = i < total ? (uint8_t)(irxUmStep + 1) : 0xFE;
}

// From dualF9pProcess (zDualF9P.ino), every loop while the GPS2 port is the implement's receiver
void implRxTick()
{
    const uint32_t now = millis();
    if (irxGgaPending && now - irxGgaMs >= cfg.epochWaitMs) irxSend();   // as the tractor's epoch (Settings)
    if (!irxWinMs || now - irxWinMs >= 2000)
    {
        if (irxWinMs) { irxGgaHz10 = (uint16_t)(irxGgaN * 10000UL / (now - irxWinMs)); irxVtgHz10 = (uint16_t)(irxVtgN * 10000UL / (now - irxWinMs)); }
        irxGgaN = irxVtgN = 0;
        irxWinMs = msStamp(now);
    }
    irxUmLoop(now);
    // a UM982 (not a u-blox receiver: the receiver check sets those up) talking at 460800 but without the GGA and VTG
    // at 10 Hz: the AgOpenGPS commands once per start, with autosteer off, unless the set-up is switched off
    const bool lacking = irxGgaHz10 < 80 || irxVtgHz10 < 80;
    if (!lacking || rxAutoOff || irxUmStep != 0 || watchdogTimer < WATCHDOG_THRESHOLD || rxCkGps2Ublox() || !irxGgaLastMs)
    {
        irxLackSinceMs = 0;
        return;
    }
    if (!irxLackSinceMs) { irxLackSinceMs = msStamp(now); return; }
    if (now - irxLackSinceMs < IRX_LACK_MS) return;
    if (!irxUnicore)                                          // not known yet: asked once (a Unicore answers "$command,VERSIONA,response: OK")
    {
        if (irxAsked || rxCkBusy(RXCK_GPS2)) return;
        static const char Q[] = "\r\nVERSIONA\r\n";
        if (Serial2.availableForWrite() < (int)sizeof(Q)) return;
        Serial2.write((const uint8_t*)Q, sizeof(Q) - 1);
        irxAsked = true;
        irxLackSinceMs = msStamp(now);                        // its answer, then another wait
        return;
    }
    irxUmStep = 1;
    irxUmOk = 0;
    irxUmSaved = false;
    irxUmMs = msStamp(now);
    StatusLog.line("[status] GPS2 (implement's receiver): a UM982 without GGA and VTG at 10 Hz - loading the AgOpenGPS commands "
                   "(ConfigUM982D.txt: %u commands) and SAVECONFIG automatically", rxCkUm982dCount());
}

// Corrections for the implement's receiver too (zUdpNtrip.ino, the radio in loop(), the XIAO never: its port is this
// one). Never while the receiver check has the port (its baud rate search), never blocking the loop: what the port
// cannot take now is counted and dropped (the next message of the same type comes a second later).
void gps2Rtcm(const uint8_t* d, size_t n)
{
    if (!gps2ImplOn() || rxCkOwns(RXCK_GPS2) || n == 0) return;
    if (Serial2.availableForWrite() < (int)n) { irxRtcmDrop += n; return; }
    Serial2.write(d, n);
    irxRtcmBytes += n;
}

// For /api/status (zWeb.ino)
FLASHMEM void implRxJson(Json& j, uint32_t now)
{
    j.obj("implRx");
    j.bo("on", gps2ImplOn());
    if (gps2ImplOn())
    {
        j.i("ggaAgo", irxGgaLastMs ? (long)((now - irxGgaLastMs) / 1000) : -1);
        j.num("ggaHz", irxGgaHz10 / 10.0, 1);
        j.num("vtgHz", irxVtgHz10 / 10.0, 1);
        j.bo("hpr", irxHprLastMs && now - irxHprLastMs < IRX_SEEN_MS);
        j.i("fix", irxLastQ);
        j.i("kind", irxLastKind);                     // 2 $PAOGI (its own roll), 3 $PANDA (the tractor's roll borrowed)
        j.u("sent", irxSent);
        j.u("paogi", irxPaogi);
        j.u("panda", irxPanda);
        j.bo("unicore", irxUnicore);
        j.i("umSetup", irxUmStep == 0 ? 0 : irxUmStep == 0xFF ? 2 : 1);   // 0 not done, 1 loading, 2 done
        j.num("rtcmKB", irxRtcmBytes / 1024.0, 1);
        j.u("rtcmDrop", irxRtcmDrop);
    }
    j.close();
}
