/* user_implement_rx.cpp - the implement's own receiver in the GPS2 slot of the tractor's module (customfordfan).
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for customfordfan, on renatorgr's harness.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Firmware README "The implement's receiver in the GPS2 slot": one board, the tractor's receiver and IMU in GPS1, the
// implement's receiver (an F9P, or a UM982 with its two antennas) in GPS2. Its positions go to UDP 9990 as a separate
// implement board's; the corrections reach it too; the tractor steers as before; the automatic set-up can be switched off.
#include "helpers.h"
#include <algorithm>

using namespace bench;
using namespace chk;

namespace {

bool nmeaSumOk(const std::string& s)
{
    const size_t star = s.find('*');
    if (s.size() < 6 || s[0] != '$' || star == std::string::npos || star + 3 > s.size()) return false;
    uint8_t x = 0;
    for (size_t i = 1; i < star; i++) x ^= (uint8_t)s[i];
    return strtoul(s.substr(star + 1, 2).c_str(), nullptr, 16) == x;
}

struct Seen { size_t n = 0, panda = 0, paogi = 0, bad = 0; std::string last; };
Seen seen9990(World& w, uint64_t sinceMs)
{
    Seen r;
    for (const auto& p : w.to9990)
    {
        if (p.ms < sinceMs) continue;
        const std::string l = p.line.substr(0, p.line.find('\r'));
        r.n++;
        r.last = l;
        if (!nmeaSumOk(l)) { r.bad++; continue; }
        if (!l.compare(0, 7, "$PANDA,")) r.panda++;
        else if (!l.compare(0, 7, "$PAOGI,")) r.paogi++;
        else r.bad++;
    }
    return r;
}

std::string field(const std::string& l, int i)
{
    size_t a = 0;
    for (int k = 0; k < i; k++) { a = l.find(',', a); if (a == std::string::npos) return ""; a++; }
    const size_t b = l.find_first_of(",*", a);
    return l.substr(a, b == std::string::npos ? std::string::npos : b - a);
}

// metres north of the bench's origin from a sentence's latitude (ddmm.mmmm, the bench's 39.5 deg N)
double northM(const std::string& l)
{
    const std::string s = field(l, 2);
    if (s.size() < 4) return NAN;
    const double deg = atof(s.substr(0, 2).c_str()) + atof(s.substr(2).c_str()) / 60.0;
    return (deg - 39.5) * 111320.0;
}

void fitImplementRx(World& w, Gnss kind, float behind)
{
    w.rx2.on = true;
    w.rx2.kind = kind;
    w.rx2.hpr = kind == Gnss::UM982;
    w.rx2.behindM = behind;
}

bool setPort(World& w, const char* body, Http& h)
{
    h = w.http("POST", "/api/settings", body);
    return h.code == 200;
}

} // namespace

SCENARIO(User::Careful, "careful-implement-rx-f9p", "An F9P in the GPS2 slot on the implement (Settings > GPS2 port: the implement's receiver), the tractor steers on its own receiver and IMU",
         { Kit::F9pIbt2, Kit::PumaCytron })
{
    World w(kit);
    fitImplementRx(w, Gnss::F9P, 6.0f);
    w.startUp();
    Http h;
    must("refuses-2", w.http("POST", "/api/settings", "xiaoOff=2").code == 400, "The page refuses a GPS2 port value it does not offer (2)");
    must("saved", setPort(w, "xiaoOff=3", h) && h.json["settings"]["xiaoOff"].num() == 3, "Saves the implement's receiver on the GPS2 port",
         fmt("HTTP %d %s", h.code, h.body.substr(0, 120).c_str()));
    w.run(4000);
    const uint64_t t0 = w.now();
    const uint32_t gga0 = w.aow.nmeaGga;
    w.run(5000);
    const Seen s = seen9990(w, t0);
    note("sentences", fmt("%zu to UDP 9990 in 5 s; last: %s", s.n, s.last.c_str()));
    must("panda-10hz", s.n >= 45 && s.n <= 55 && s.panda == s.n, "One $PANDA a fix from the implement's F9P to UDP 9990, 10 a second",
         fmt("%zu in 5 s, %zu $PANDA, %zu wrong", s.n, s.panda, s.bad));
    must("roll-borrowed", field(s.last, 12) == "65535" && field(s.last, 13) == "0" && field(s.last, 14) == "0",
         "Heading 65535 and roll 0: one antenna, no IMU of its own (AgOpenWeb takes the tractor's roll for it)", s.last);
    must("no-work-field", s.last.find(",W0*") == std::string::npos && s.last.find(",W1*") == std::string::npos, "No WORK field (the module's WORK input is the tractor's)", s.last);
    const double behind = w.tractor.y - northM(s.last);
    must("where-it-is", fabs(behind - 6.0) < 0.05, "The position is the implement receiver's own (6 m behind the tractor's antenna)", fmt("%.3f m behind", behind));
    must("tractor-gps", w.aow.nmeaGga - gga0 >= 45, "The tractor's own GPS still goes to AgOpenWeb at 10 Hz", fmt("%u GGA in 5 s", w.aow.nmeaGga - gga0));
    must("page", w.status()["implRx"]["on"].num() == 1 && w.status()["xiao"]["port"].num() == 3, "The page says the GPS2 slot is the implement's receiver");

    // the corrections reach both receivers
    const std::string mark = "RTCM-for-both-receivers-0123456789";
    for (int k = 0; k < 5; k++)
    {
        std::vector<uint8_t> c(300, 0x55);
        std::copy(mark.begin(), mark.end(), c.begin() + 10);
        w.aow.send(c, 2233);
        w.run(200);
    }
    must("rtcm-tractor", w.rx.fromModule.find(mark) != std::string::npos, "The corrections reach the tractor's receiver");
    must("rtcm-implement", w.rx2.fromModule.find(mark) != std::string::npos, "... and the implement's receiver in the GPS2 slot",
         fmt("%u bytes to it", w.rx2.bytesFromModule));

    // the tractor steers with its own receiver, the implement's beside it
    w.tractor.x = -0.5f;
    steerFor(w, 8, 20000);
    must("steers", w.engaged() && fabsf(w.tractor.x) < 0.10f, "The tractor steers on its line, the implement's receiver beside it",
         fmt("%s, %.2f m off the line", w.engaged() ? "steering" : "not steering", w.tractor.x));
    const Seen d = seen9990(w, w.now() - 5000);
    must("goes-on", d.n >= 45, "The implement's positions go on while steering", fmt("%zu in 5 s", d.n));
    engage(w, false);
    w.run(1000);

    // the setting survives a restart
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(6000);
    must("after-restart", seen9990(w, w.now() - 3000).n >= 25, "After a restart the implement's receiver is used again", fmt("%zu in 3 s", seen9990(w, w.now() - 3000).n));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-implement-rx-um982", "A UM982 with its two antennas in the GPS2 slot on the implement: the implement's own roll in $PAOGI, the tractor's IMU stays the tractor's",
         { Kit::F9pIbt2, Kit::Um982Keya })
{
    World w(kit);
    fitImplementRx(w, Gnss::UM982, 6.0f);
    w.rx2.rollDeg = 3.0f;                          // the drill on its own side slope
    w.tractor.rollDeg = -1.0f;
    w.startUp();
    Http h;
    must("saved", setPort(w, "xiaoOff=3", h), "Saves the implement's receiver on the GPS2 port", fmt("HTTP %d", h.code));
    w.run(4000);
    const Seen s = seen9990(w, w.now() - 3000);
    note("sentences", fmt("%zu to UDP 9990 in 3 s; last: %s", s.n, s.last.c_str()));
    must("paogi", s.n >= 27 && s.paogi == s.n, "One $PAOGI a fix (the UM982's dual-antenna heading good)", fmt("%zu, %zu $PAOGI", s.n, s.paogi));
    must("own-roll", fabs(atof(field(s.last, 13).c_str()) - 3.0) < 0.01, "The roll is the implement's own (3.00), not the tractor's or its IMU's (-1)", s.last);
    must("no-commands", w.rx2.cmds.empty(), "A UM982 that already sends GGA, VTG and HPR at 10 Hz is left as it is", fmt("%zu commands", w.rx2.cmds.size()));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-implement-rx-um982-fresh", "A UM982 fresh from the box in the GPS2 slot (no VTG, no HPR at 460800): set up automatically once, then $PAOGI",
         { Kit::F9pIbt2 })
{
    World w(kit);
    fitImplementRx(w, Gnss::UM982, 6.0f);
    w.rx2.vtg = false;
    w.rx2.hpr = false;
    w.startUp();
    Http h;
    must("saved", setPort(w, "xiaoOff=3", h), "Saves the implement's receiver on the GPS2 port");
    w.run(30000);
    std::string list;
    for (const auto& c : w.rx2.cmds) list += (list.empty() ? "" : " | ") + c;
    note("commands", list.substr(0, 400));
    must("loaded", w.rx2.vtg && w.rx2.hpr && w.rx2.saved, "Loads the AgOpenGPS commands (VTG and HPR on) and saves them in the receiver",
         fmt("%zu commands", w.rx2.cmds.size()));
    tell("says", w.aio.logHas("GPS2 (implement's receiver): UM982 settings loaded"), "Says so in its messages", w.aio.logLine("implement's receiver"));
    const Seen s = seen9990(w, w.now() - 3000);
    must("paogi", s.n >= 27 && s.paogi == s.n, "Then one $PAOGI a fix", fmt("%zu, %zu $PAOGI; last %s", s.n, s.paogi, s.last.c_str()));
    const size_t n0 = w.rx2.cmds.size();
    w.run(20000);
    must("once", w.rx2.cmds.size() == n0, "Only once", fmt("%zu more commands", w.rx2.cmds.size() - n0));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-receiver-setup-off", "Switches the automatic receiver set-up off, a UM982 fresh from the box in the GPS2 slot: nothing is sent to it, also after a restart; Restore defaults puts it back on",
         { Kit::F9pIbt2 })
{
    World w(kit);
    fitImplementRx(w, Gnss::UM982, 6.0f);
    w.rx2.vtg = false;
    w.rx2.hpr = false;
    w.startUp();
    Http h;
    must("saved", setPort(w, "xiaoOff=3&rxAutoOff=1", h) && h.json["settings"]["rxAutoOff"].num() == 1, "Saves the set-up switched off",
         h.body.substr(0, 160));
    w.run(500);
    tell("says", w.aio.logHas("Automatic receiver set-up OFF"), "Says so in its messages", w.aio.logLine("receiver set-up"));
    w.run(30000);
    must("untouched", w.rx2.cmds.empty() && !w.rx2.vtg, "Nothing sent to the receiver", fmt("%zu commands", w.rx2.cmds.size()));
    const Seen s = seen9990(w, w.now() - 3000);
    must("still-used", s.n >= 27, "Its positions still go to UDP 9990, as it sends them", fmt("%zu in 3 s", s.n));
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(30000);
    must("kept", w.status()["xiao"].has("port") && w.rx2.cmds.empty(), "After a restart the switch is still off: nothing sent", fmt("%zu commands", w.rx2.cmds.size()));
    Http d;
    setPort(w, "defaults=1", d);
    must("defaults-on", d.json["settings"]["rxAutoOff"].num() == 0, "Restore defaults puts the set-up back on", d.body.substr(0, 160));
    reportRules(w);
}
