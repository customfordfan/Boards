/* user_nmea_out.cpp - the NMEA output to a third-party device (customfordfan), read bit by bit from the module's pin.
   Part of the Teensy test harness (folder Tests/Teensy_AiO of the Boards repository).
   Written 2026 by Claude (Anthropic) for customfordfan, on renatorgr's harness.
   The history of changes is in the README changelog and in the git log.
   Licence: GNU General Public License v3 or later (file COPYING), WITHOUT ANY WARRANTY.
   SPDX-License-Identifier: GPL-3.0-or-later
*/
// Firmware README "NMEA output to a third-party device". A pretend display on the pin decodes the serial line at its baud
// rate from the pin's level changes; AgOpenWeb sends its corrected position (PGN 100) after each position it gets.
#include "helpers.h"
#include <set>

using namespace bench;
using namespace chk;

namespace {

const uint8_t PIN_A12 = 26, PIN_A13 = 27, PIN_14 = 14;

std::vector<std::string> split(const std::string& l)
{
    std::vector<std::string> f(1);
    for (char c : l.substr(0, l.find('*'))) { if (c == ',') f.emplace_back(); else f.back() += c; }
    return f;
}

struct Got { uint64_t ms; std::string line; std::vector<std::string> f; };

// The device's receiver: the pin's level over time, sampled in the middle of each bit
struct Display
{
    World& w;
    uint8_t pin;
    uint32_t baud;
    std::vector<std::pair<uint64_t, uint8_t>> ev;
    Display(World& world, uint8_t p, uint32_t b) : w(world), pin(p), baud(b)
    {
        w.aio.dev.onPin = [this](uint8_t q) { if (q == pin) ev.push_back({ fake::clockUs, w.aio.dev.level[pin] }); };
    }
    ~Display() { w.aio.dev.onPin = nullptr; }
    void clear() { ev.clear(); }
    size_t framing = 0, badSum = 0, junk = 0;
    std::vector<Got> read()
    {
        framing = badSum = junk = 0;
        std::vector<Got> out;
        const double bit = 1e6 / baud;
        std::string cur;
        size_t i = 0;
        uint8_t level = 1;
        while (i < ev.size())
        {
            if (!(level == 1 && ev[i].second == 0)) { level = ev[i].second; i++; continue; }
            const double t0 = (double)ev[i].first;
            if (t0 + 10 * bit > (double)fake::clockUs) break;       // still coming in
            level = 0; i++;
            uint8_t b = 0;
            bool stop = false;
            for (int k = 1; k <= 9; k++)
            {
                const double at = t0 + (k + 0.5) * bit;
                while (i < ev.size() && (double)ev[i].first <= at) level = ev[i++].second;
                if (k <= 8) b |= level << (k - 1); else stop = level;
            }
            if (!stop) { framing++; continue; }
            if (b == '\n')
            {
                const size_t s = cur.find('*');
                uint8_t x = 0;
                for (size_t k = 1; k < cur.size() && k < s; k++) x ^= (uint8_t)cur[k];
                if (cur.empty() || cur[0] != '$' || s == std::string::npos || cur.size() != s + 4 || cur.back() != '\r') junk++;
                else if (strtoul(cur.substr(s + 1, 2).c_str(), nullptr, 16) != x) badSum++;
                else { cur.pop_back(); out.push_back({ (uint64_t)(t0 / 1000), cur, split(cur) }); }
                cur.clear();
            }
            else cur += (char)b;
        }
        return out;
    }
    std::string health() const { return fmt("%zu framing errors, %zu bad checksums, %zu broken lines", framing, badSum, junk); }
    bool ok() const { return !framing && !badSum && !junk; }
};

std::vector<Got> only(const std::vector<Got>& g, const char* type)
{
    std::vector<Got> r;
    for (const auto& x : g) if (x.line.compare(3, 3, type) == 0) r.push_back(x);
    return r;
}

double degOf(const std::string& v, const std::string& h, int d)
{
    if (v.size() < 6) return NAN;
    const double x = atof(v.substr(0, d).c_str()) + atof(v.substr(d).c_str()) / 60.0;
    return h == "S" || h == "W" ? -x : x;
}

std::vector<uint8_t> pgn100(double lat, double lon, double hdg, bool longForm = true)
{
    std::vector<uint8_t> d(longForm ? 24 : 16);
    memcpy(&d[0], &lon, 8);
    memcpy(&d[8], &lat, 8);
    if (longForm) memcpy(&d[16], &hdg, 8);
    return pgn(100, d);
}

// AgOpenWeb with "Send corrected position" on: 12 ms after each epoch of the receiver
struct Corrected
{
    bool on = true, longForm = true;
    double lat = 0, lon = -8.0, hdg = 123.4, fixedLat = NAN;
    uint32_t seen = 0;
    uint64_t at = 0;
    uint32_t sent = 0;
};
void agOpenWebSends(World& w, Corrected& c)
{
    w.watchers.push_back([&w, &c]
    {
        if (w.rx.epochs != c.seen) { c.seen = w.rx.epochs; c.at = w.now() + 12; }
        if (!c.at || w.now() < c.at) return;
        c.at = 0;
        if (!c.on) return;
        c.lat = std::isnan(c.fixedLat) ? 39.6 + w.tractor.y / 111320.0 : c.fixedLat;     // 0.1 degree off the receiver's: told apart
        w.aow.send(pgn100(c.lat, c.lon, c.hdg, c.longForm));
        c.sent++;
    });
}

Http set(World& w, const std::string& body) { return w.http("POST", "/api/rs232", body); }
std::string state(World& w) { return w.http("GET", "/api/rs232").json["now"]["st"].str(); }

const char* ALL = "enable=1&txPin=0&baud=38400&talkerGP=1&precision=7&rollComp=1&hzGGA=10&hzVTG=10&hzRMC=5&hzZDA=1&hzGSA=1";

} // namespace

SCENARIO(User::Careful, "careful-nmea-out", "NMEA output to a display on A12 at 38400, AgOpenWeb's corrected position, while the tractor steers",
         { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.rx.identifies = true;
    Corrected c;
    agOpenWebSends(w, c);
    w.startUp();
    w.run(12000);                                   // the date is asked every 10 s
    Display d(w, PIN_A12, 38400);
    const Http h = set(w, ALL);
    must("saved", h.code == 200 && h.json["rs232"]["enable"].num() == 1 && h.json["rs232"]["hzRMC"].num() == 5, "The page saves its settings", h.body.substr(0, 200));
    w.tractor.x = -0.4f;
    steerFor(w, 8, 12000);                          // (the date of a u-blox: asked once the output is on)
    d.clear();
    w.run(150);
    d.clear();
    w.aio.resetLoopMax();
    const uint32_t drop0 = w.aio.dev.serial[7].rxDropped;
    w.run(10000);
    const uint64_t loopMax = w.aio.loopMaxUs;
    auto g = d.read();
    if (!g.empty() && d.junk == 1) d.junk = 0;      // the listening began inside a line
    const auto gga = only(g, "GGA"), vtg = only(g, "VTG"), rmc = only(g, "RMC"), zda = only(g, "ZDA"), gsa = only(g, "GSA");
    for (const auto* t : { &gga, &vtg, &rmc, &zda, &gsa }) if (!t->empty()) note("sentence", t->back().line);
    must("line-clean", d.ok(), "Every byte and checksum read right by the display", d.health());
    must("rates", gga.size() >= 98 && gga.size() <= 101 && vtg.size() >= 98 && vtg.size() <= 101 && rmc.size() >= 49 && rmc.size() <= 51 && zda.size() >= 9 &&
                  zda.size() <= 11 && gsa.size() >= 9 && gsa.size() <= 11, "Each sentence at its own rate (10, 10, 5, 1, 1 a second)",
         fmt("in 10 s: GGA %zu VTG %zu RMC %zu ZDA %zu GSA %zu", gga.size(), vtg.size(), rmc.size(), zda.size(), gsa.size()));
    if (gga.empty() || vtg.empty() || rmc.empty() || zda.empty() || gsa.empty()) return;
    std::set<std::string> times;
    for (const auto& x : gga) times.insert(x.f[1]);
    must("no-repeats", times.size() == gga.size(), "No position sent twice: each GGA has its own time", fmt("%zu times in %zu GGA", times.size(), gga.size()));
    must("fields", gga.back().f.size() == 15 && vtg.back().f.size() == 10 && rmc.back().f.size() == 13 && zda.back().f.size() == 7 && gsa.back().f.size() == 18,
         "The fields of NMEA 2.3, as GPS_Out", fmt("%zu %zu %zu %zu %zu", gga.back().f.size(), vtg.back().f.size(), rmc.back().f.size(), zda.back().f.size(), gsa.back().f.size()));
    const double lat = degOf(gga.back().f[2], gga.back().f[3], 2), lon = degOf(gga.back().f[4], gga.back().f[5], 3);
    must("corrected", fabs(lat - c.lat) < 1e-6 && fabs(lon + 8.0) < 1e-9, "The position is AgOpenWeb's corrected one", fmt("%.8f %.8f, sent %.8f", lat, lon, c.lat));
    // the time belongs to the position: AgOpenWeb's answer to the epoch of that time
    const double secs = atof(gga.back().f[1].substr(4).c_str());
    must("time", fabs(fmod(w.now() / 1000.0, 60.0) - secs) < 0.25, "With the time of its own epoch", gga.back().f[1] + fmt(", now %.2f s", fmod(w.now() / 1000.0, 60.0)));
    must("date", rmc.back().f[9] == "231226" && zda.back().f[2] == "23" && zda.back().f[3] == "12" && zda.back().f[4] == "2026", "The receiver's date in RMC and ZDA",
         rmc.back().line + " " + zda.back().line);
    must("mode", vtg.back().f[9] == "D" && rmc.back().f[12] == "D" && rmc.back().f[2] == "A", "Mode D with RTK (NMEA 2.3)");
    const double hdg = atof(vtg.back().f[1].c_str());
    must("heading", w.ki.gnss == Gnss::UM982 ? fabs(remainder(hdg - w.tractor.headingDeg, 360)) < 1 : fabs(hdg - 123.4) < 0.11,
         "The heading: the two antennas', else AgOpenWeb's", vtg.back().line);
    must("speed", fabs(atof(vtg.back().f[7].c_str()) - 8.0) < 0.11 && fabs(atof(vtg.back().f[5].c_str()) - 4.3) < 0.11, "The speed in km/h and knots", vtg.back().line);
    must("loop", loopMax < 5000, "The loop never waits for the serial line", fmt("longest pass %.2f ms", loopMax / 1000.0));
    must("gps-in", w.aio.dev.serial[7].rxDropped == drop0, "No byte of the receiver lost");
    must("steers", w.engaged() && fabsf(w.tractor.x) < 0.15f, "The tractor steers on its line meanwhile", fmt("%.2f m off", w.tractor.x));
    must("gsa-real", gsa.back().line.compare(0, 45, "$GPGSA,A,3,02,05,07,13,15,18,20,29,30,,,,1.35") == 0 && gsa.back().f[17].compare(0, 4, "1.14") == 0 &&
                     w.http("GET", "/api/rs232").json["now"]["sats"].b, "GSA: the GPS satellites the receiver uses, its PDOP and VDOP", gsa.back().line);
    engage(w, false);
    w.run(500);

    c.on = false;
    w.run(300);
    d.clear();
    w.run(3000);
    must("silent-without-100", d.read().empty() && state(w) == "pgn100", "No corrected position: nothing sent, and the page says why", state(w));
    c.on = true;
    w.run(500);
    must("back", state(w) == "ok", "Goes on when it is back", state(w));

    // the settings survive a restart (they were lost at every one: a checksum that counted itself)
    w.http("POST", "/api/reboot", "");
    w.runUntil([&] { return w.aio.boots == 2; }, 6000);
    w.run(9000);
    d.clear();
    w.run(2000);
    const size_t after = only(d.read(), "GGA").size();
    const Http h2 = w.http("GET", "/api/rs232");
    must("kept", after >= 18 && h2.json["rs232"]["hzRMC"].num() == 5 && h2.json["rs232"]["baud"].num() == 38400, "After a restart it sends again with the same settings",
         fmt("%zu GGA in 2 s, ", after) + h2.body.substr(0, 160));
    set(w, "enable=0");
    w.run(100);
    d.clear();
    w.run(1000);
    must("off", d.ev.empty() && state(w) == "off", "Off: the pin is quiet");
    reportRules(w);
}

SCENARIO(User::Careful, "careful-nmea-out-raw", "NMEA output with the receiver's own position: standing, driving, losing the fix, the receiver unplugged", { Kit::F9pIbt2, Kit::Um982Keya })
{
    World w(kit);
    w.rx.identifies = true;
    w.startUp();
    Display d(w, PIN_A13, 115200);
    set(w, "enable=1&txPin=1&baud=115200&talkerGP=0&precision=8&rollComp=0&hzGGA=10&hzVTG=10&hzRMC=10&hzZDA=0&hzGSA=10");
    const bool dual = w.ki.gnss == Gnss::UM982;
    w.run(1000);
    auto g = d.read();
    auto vtg = only(g, "VTG");
    must("clean-115200", d.ok() && g.size() >= 36, "Clean at 115200 baud too", d.health() + fmt(", %zu lines", g.size()));
    must("no-heading-yet", !vtg.empty() && (dual ? vtg.back().f[1] == "000.0" : vtg.back().f[1].empty()), "One antenna that never moved: no heading, not a made-up one",
         vtg.empty() ? "" : vtg.back().line);
    w.tractor.headingDeg = 90;
    w.tractor.kmh = 6;
    w.run(3000);
    w.tractor.kmh = 0;
    w.run(1500);
    d.clear();
    w.run(1000);
    g = d.read();
    vtg = only(g, "VTG");
    auto gga = only(g, "GGA");
    must("heading-kept", !vtg.empty() && fabs(atof(vtg.back().f[1].c_str()) - 90) < 0.6 && vtg.back().f[1].size() == 5, "Stopped: the last heading stays", vtg.empty() ? "" : vtg.back().line);
    must("raw", !gga.empty() && gga.back().line.compare(0, 6, "$GNGGA") == 0 && fabs(degOf(gga.back().f[2], gga.back().f[3], 2) - (39.5 + w.tractor.y / 111320.0)) < 1e-7,
         "The receiver's own position, 8 decimals", gga.empty() ? "" : gga.back().line);
    w.run(12000);
    d.clear();
    w.run(1000);
    auto gsa = only(d.read(), "GSA");
    must("gsa-gn", !gsa.empty() && gsa.back().line.compare(0, 52, "$GNGSA,A,3,02,05,07,13,15,18,20,29,30,65,72,73,1.35,") == 0,
         "GSA as GN: GPS, then GLONASS, 12 at most", gsa.empty() ? "" : gsa.back().line);
    w.rx.gps.clear();                               // no answer any more
    w.run(45000);
    d.clear();
    w.run(1000);
    gsa = only(d.read(), "GSA");
    must("gsa-unknown", !gsa.empty() && gsa.back().line.compare(0, 54, "$GNGSA,A,3,01,02,03,04,05,06,07,08,09,10,11,12,2.00,0.") == 0 &&
                        !w.http("GET", "/api/rs232").json["now"]["sats"].b, "Satellites not known: 01 to 12, and the page says so", gsa.empty() ? "" : gsa.back().line);
    w.rx.fix = '0';
    w.run(400);
    d.clear();
    w.run(1000);
    g = d.read();
    gga = only(g, "GGA");
    auto rmc = only(g, "RMC");
    vtg = only(g, "VTG");
    must("no-fix", !gga.empty() && gga.back().f[6] == "0" && gga.back().f[2].empty() && rmc.back().f[2] == "V" && rmc.back().f[12] == "N" && vtg.back().f[9] == "N" && state(w) == "nofix",
         "Fix lost: said in every sentence (GGA 0, RMC V, mode N)", gga.empty() ? "nothing sent" : gga.back().line + " " + rmc.back().line);
    w.rx.fix = '4';
    w.run(1000);
    w.rx.on = false;
    w.run(500);
    d.clear();
    w.run(3000);
    must("unplugged", d.read().empty() && state(w) == "receiver", "The receiver unplugged: its last position is not repeated for ever as if it were good", state(w));
    reportRules(w);
}

SCENARIO(User::Careful, "careful-nmea-out-pin14", "NMEA output on pin 14 at 9600 with an XBee radio's corrections coming in on the same socket", { Kit::PumaCytron })
{
    World w(kit);
    Corrected c;
    agOpenWebSends(w, c);
    w.startUp();
    Display d(w, PIN_14, 9600);
    set(w, "enable=1&txPin=3&baud=9600&hzGGA=5&hzVTG=1&hzRMC=0&hzZDA=0&hzGSA=0");
    auto radio = [&](const char* mark)
    {
        w.rx.fromModule.clear();
        for (const char* p = mark; *p; p++) w.aio.dev.serial[3].put((uint8_t)*p);
        w.run(300);
        return w.rx.fromModule.find(mark) != std::string::npos;
    };
    w.run(500);
    must("radio-baud", w.aio.dev.serial[3].baud == 115200, "The radio's port stays at 115200", fmt("%u", w.aio.dev.serial[3].baud));
    must("radio-in", radio("CORRECTIONS-FROM-THE-RADIO-1"), "The radio's corrections still reach the receiver");
    w.run(1000);
    d.clear();
    w.run(4000);
    auto g = d.read();
    if (d.junk == 1) d.junk = 0;
    must("sends", d.ok() && only(g, "GGA").size() >= 19 && only(g, "GGA").size() <= 21, "The display on pin 14 reads 5 GGA a second at 9600", fmt("%zu, ", only(g, "GGA").size()) + d.health());
    set(w, "enable=0");
    w.run(200);
    must("radio-after-off", w.aio.dev.serial[3].baud == 115200 && radio("CORRECTIONS-FROM-THE-RADIO-2"), "Switched off again: the radio still works");
    reportRules(w);
}

SCENARIO(User::WrongSettings, "nmea-out-too-slow", "NMEA output at 4800 baud with every sentence at 10 a second: more than the line can carry, while steering", { Kit::PumaCytron })
{
    World w(kit);
    w.rx.identifies = true;
    Corrected c;
    agOpenWebSends(w, c);
    w.startUp();
    w.run(12000);
    Display d(w, PIN_A12, 4800);
    set(w, "enable=1&baud=4800&hzGGA=10&hzVTG=10&hzRMC=10&hzZDA=10&hzGSA=10");
    steerFor(w, 8, 5000);
    w.aio.resetLoopMax();
    w.run(10000);
    const uint64_t loopMax = w.aio.loopMaxUs;
    auto g = d.read();
    must("whole-lines", d.ok() && g.size() > 50, "Whole sentences are left out, none is cut", d.health() + fmt(", %zu lines", g.size()));
    must("each-kind", only(g, "GGA").size() > 10 && only(g, "GSA").size() > 10, "Every kind still gets its turn", fmt("GGA %zu GSA %zu", only(g, "GGA").size(), only(g, "GSA").size()));
    // how old a GGA is when the display has read it
    const auto gga = only(g, "GGA");
    double age = 0;
    for (const auto& x : gga)
    {
        const double t = atof(x.f[1].substr(4).c_str());
        double a = fmod(x.ms / 1000.0, 60.0) - t;
        if (a < -30) a += 60;
        age = std::max(age, a);
    }
    must("fresh", age < 1.3, "The backlog does not grow: a sentence is never much older than one round of the line", fmt("oldest %.2f s", age));
    must("loop", loopMax < 5000, "The loop does not wait", fmt("%.2f ms", loopMax / 1000.0));
    must("steers", w.engaged(), "The tractor steers on");
    tell("said", w.http("GET", "/api/rs232").json["now"]["slow"].b, "The page says the baud rate is too low");
    for (const char* bad : { "hzGGA=15", "hzGGA=50", "hzVTG=3", "baud=12345", "txPin=4", "precision=9" })
        must(std::string("refuses-") + bad, set(w, bad).code == 400, std::string("Refuses ") + bad);
    engage(w, false);
    w.run(200);
    reportRules(w);
}

SCENARIO(User::Careful, "careful-nmea-out-20hz", "NMEA output with a receiver set to 20 Hz: every position at 20, every other one at 10, no repeats", { Kit::PumaCytron })
{
    World w(kit);
    w.rx.rateHz = 20;
    w.startUp();
    Display d(w, PIN_A12, 115200);
    auto spacing = [&](const char* hz, size_t want, long stepCs)
    {
        set(w, std::string("enable=1&rollComp=0&baud=115200&hzVTG=0&hzRMC=0&hzZDA=0&hzGSA=0&hzGGA=") + hz);
        w.run(1000);
        d.clear();
        w.run(5000);
        const auto gga = only(d.read(), "GGA");
        size_t uneven = 0;
        for (size_t i = 1; i < gga.size(); i++)
        {
            const double a = atof(gga[i - 1].f[1].substr(4).c_str()), b = atof(gga[i].f[1].substr(4).c_str());
            if (lround((b < a ? b + 60 - a : b - a) * 100) != stepCs) uneven++;
        }
        must(std::string("rate-") + hz, gga.size() + 2 >= want && gga.size() <= want + 2, std::string("GGA at ") + hz + " Hz", fmt("%zu in 5 s", gga.size()));
        must(std::string("even-") + hz, uneven == 0, "Each one a new position, evenly spaced", fmt("%zu uneven", uneven));
    };
    spacing("20", 100, 5);
    spacing("10", 50, 10);
    spacing("5", 25, 20);
    w.rx.rateHz = 10;
    spacing("20", 50, 10);                          // a receiver at 10 Hz: 10, not repeated
    reportRules(w);
}

SCENARIO(User::FieldFailures, "nmea-out-midnight", "NMEA output over midnight UTC on New Year's Eve, a minute edge in the position, AgOpenGPS's short PGN 100", { Kit::PumaCytron, Kit::F9pIbt2 })
{
    World w(kit);
    w.rx.identifies = true;
    w.rx.day = 20818;                               // 31 Dec 2026
    w.rx.todMs = 86400000 - 40000;                  // midnight 40 s from now
    Corrected c;
    c.longForm = false;
    c.fixedLat = 39.0 + (59.0 + 0.99999999) / 60.0; // rounds up to the next minute, and with it the next degree
    agOpenWebSends(w, c);
    w.startUp();
    Display d(w, PIN_A12, 38400);
    set(w, "enable=1&precision=6&hzGGA=1&hzVTG=1&hzRMC=10&hzZDA=10&hzGSA=0");
    w.runUntil([&] { return w.now() >= 38000; }, 60000);
    d.clear();
    w.run(4000);
    auto g = d.read();
    const auto rmc = only(g, "RMC"), zda = only(g, "ZDA"), gga = only(g, "GGA");
    size_t before = 0, after = 0, wrong = 0;
    for (const auto& x : rmc) { const bool old = x.f[1][0] == '2'; (old ? before : after)++; if (x.f[9] != (old ? "311226" : "010127")) wrong++; }
    for (const auto& x : zda) { const bool old = x.f[1][0] == '2'; if (x.f[4] != (old ? "2026" : "2027") || x.f[3] != (old ? "12" : "01") || x.f[2] != (old ? "31" : "01")) wrong++; }
    must("turns", before > 5 && after > 5 && !wrong, "The date turns with the time, on the same sentence", fmt("%zu before, %zu after, %zu wrong; ", before, after, wrong) + (rmc.empty() ? "" : rmc.back().line));
    must("minutes", !gga.empty() && gga.back().f[2] == "4000.000000", "Minutes never read 60.000000", gga.empty() ? "" : gga.back().line);
    const auto vtg = only(g, "VTG");
    must("short-100", !gga.empty() && !vtg.empty() && vtg.back().f[1] != "123.4", "The short PGN 100 (no heading) is taken too", vtg.empty() ? "" : vtg.back().line);
    reportRules(w);
}

SCENARIO(User::FieldFailures, "nmea-out-no-date", "NMEA output with a receiver that never says its date, and with no receiver at all", { Kit::F9pIbt2 })
{
    World w(kit);
    Corrected c;
    agOpenWebSends(w, c);
    w.startUp();
    Display d(w, PIN_A12, 38400);
    set(w, "enable=1&hzRMC=1&hzZDA=1");
    w.run(3000);
    auto g = d.read();
    const auto rmc = only(g, "RMC");
    must("no-made-up-date", !rmc.empty() && rmc.back().f[9].empty() && only(g, "ZDA").empty(), "No date known: RMC without one, no ZDA; never a made-up date", rmc.empty() ? "" : rmc.back().line);
    w.rx.on = false;
    w.run(3000);
    d.clear();
    w.aow.send(pgn100(39.6, -8.0, 10));
    w.run(300);
    g = d.read();
    const auto gga = only(g, "GGA");
    must("no-receiver", gga.size() == 1 && gga.back().f[6] == "0" && gga.back().f[1].empty(), "The program's position with the receiver gone is marked not valid, not with its last fix",
         gga.empty() ? "nothing" : gga.back().line);
    // damaged and wrong packets
    auto bad = pgn100(39.6, -8.0, 10);
    bad.back()++;
    d.clear();
    w.aow.send(bad);
    w.aow.send(pgn100(NAN, -8.0, 10));
    w.aow.send(pgn100(95, -8.0, 10));
    w.aow.send(pgn100(0, 0, 0));
    w.run(300);
    must("bad-100", d.read().empty(), "A damaged PGN 100 or an impossible position is dropped");
    reportRules(w);
}
