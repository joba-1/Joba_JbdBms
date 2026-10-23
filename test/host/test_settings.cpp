#include <map>
#include <vector>
#include <functional>
#include <string.h>
#include <stdio.h>
#include <jbdbms.h>
#pragma pack()   // the library header leaves pack(2) active
#include <string.h>
#include <stdio.h>

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); failures++; } } while (0)

static std::vector<uint8_t> frame(uint8_t cmd, uint8_t status, const std::vector<uint8_t> &data) {
    std::vector<uint8_t> f = {0xdd, cmd, status, (uint8_t)data.size()};
    f.insert(f.end(), data.begin(), data.end());
    uint16_t crc = 0; crc -= status; crc -= data.size(); for (uint8_t b : data) crc -= b;
    f.push_back(crc >> 8); f.push_back(crc & 0xff); f.push_back(0x77);
    return f;
}

// A BMS that answers like the protocol documents say
struct FakeBms {
    Stream s;
    bool factory = false;
    int exits = 0, enters = 0;
    int failReadsFrom = -1;               // answer 0x80 for the Nth settings read and later
    int settingsReads = 0;
    bool dropExitReplies = false;         // swallow the first exit replies (lost answers)
    int exitDrops = 0;
    bool needPassword = false;
    bool passwordOk = false;
    std::map<uint8_t, std::vector<uint8_t>> regs;
    std::vector<uint8_t> statusReply;     // reply to 0x03 (oversize test)
    std::vector<uint8_t> log;             // registers written, in order

    FakeBms() {
        auto u16 = [&](uint8_t r, uint16_t v) { regs[r] = { (uint8_t)(v >> 8), (uint8_t)v }; };
        u16(0x10, 27200); u16(0x11, 27200); u16(0x12, 3650); u16(0x32, 3350); u16(0x33, 3320); u16(0x34, 3290);
        u16(0x35, 3250); u16(0x13, 2800); u16(0x14, 10);
        u16(0x20, 1480); u16(0x21, 1440); u16(0x22, 900); u16(0x23, 1000);
        u16(0x24, 3700); u16(0x25, 3500); u16(0x26, 2500); u16(0x27, 2700);
        u16(0x36, 3900); u16(0x37, 2300);
        regs[0x3d] = {2, 3}; regs[0x3c] = {4, 5}; regs[0x39] = {0x80 | 0x10, 9};
        u16(0x28, 3000); u16(0x29, (uint16_t)-3500);
        regs[0x3e] = {2, 5}; regs[0x3f] = {6, 7};
        u16(0x18, 3331); u16(0x19, 3281); u16(0x1a, 2731); u16(0x1b, 2781);
        u16(0x1c, 3331); u16(0x1d, 3281); u16(0x1e, 2531); u16(0x1f, 2581);
        u16(0x2a, 3400); u16(0x2b, 20); u16(0x2c, 10); u16(0x2d, 0x0d); u16(0x2e, 3); u16(0x2f, 4);
        s.onFrame = [this](const std::vector<uint8_t> &f) { handle(f); };
    }

    void reply(uint8_t cmd, uint8_t status, const std::vector<uint8_t> &data) {
        auto r = frame(cmd, status, data); s.rx.insert(s.rx.end(), r.begin(), r.end());
    }

    void handle(const std::vector<uint8_t> &f) {
        uint8_t dir = f[1], reg = f[2], len = f[3];
        std::vector<uint8_t> data(f.begin() + 4, f.begin() + 4 + len);
        if (dir == 0x5a) {
            log.push_back(reg);
            if (reg == 0x06) { passwordOk = (len == 7 && data[0] == 6 && data[1] == 'a'); reply(reg, passwordOk ? 0 : 0x80, {}); return; }
            if (reg == 0x00) {
                if (needPassword && !passwordOk) return reply(reg, 0x80, {});
                factory = len == 2 && data[0] == 0x56 && data[1] == 0x78; enters++; return reply(reg, factory ? 0 : 0x80, {});
            }
            if (reg == 0x01) {
                exits++;
                if (dropExitReplies && exitDrops++ < 2) { factory = false; return; }   // done, but the answer is lost
                bool save = len == 2 && data[0] == 0x28;
                CHECK(!save);                       // the library must never ask for a save
                factory = false; return reply(reg, 0, {});
            }
            return reply(reg, 0x80, {});
        }
        if (reg == 0x03 && !statusReply.empty()) { reply(3, 0, statusReply); return; }
        auto it = regs.find(reg);
        if (it == regs.end() || !factory) return reply(reg, 0x80, {});
        if (failReadsFrom >= 0 && settingsReads++ >= failReadsFrom) return reply(reg, 0x80, {});
        reply(reg, 0, it->second);
    }
};

int main() {
    // 1. all settings, factory mode left again, nothing saved
    {
        FakeBms b; JbdBms bms(b.s);
        JbdBms::Settings_t st;
        CHECK(bms.getSettings(st));
        CHECK(!b.factory && !bms.inFactory() && b.enters == 1 && b.exits == 1);
        CHECK(st.cellUvp == 2500 && st.cellUvpRelease == 2700 && st.packUvp == 900 && st.packUvpRelease == 1000);
        CHECK(st.cellOvp == 3700 && st.cellOvpRelease == 3500 && st.cellUvpHigh == 2300);
        CHECK(st.cellUvpDelay == 2 && st.cellOvpDelay == 3 && st.packUvpDelay == 4 && st.packOvpDelay == 5);
        CHECK(st.highDelays == 0x90 && st.shortCircuitRelease == 9);
        CHECK(st.chargeOcp == 3000 && st.dischargeOcp == -3500);
        CHECK(st.chargeOcpDelay == 2 && st.chargeOcpRelease == 5 && st.dischargeOcpDelay == 6 && st.dischargeOcpRelease == 7);
        CHECK(st.chargeOvertemp == 3331 && st.dischargeUndertempRelease == 2581);
        CHECK(st.designCapacity == 27200 && st.cellVoltage0 == 2800 && st.cellVoltage100 == 3650);
        CHECK(st.balanceStart == 3400 && st.shuntResistance == 10 && st.functionConfig == 0x0d && st.cells == 4);
        printf("1 settings ok\n");
    }
    // 2. read error in the middle: false, but factory mode is left
    {
        FakeBms b; b.failReadsFrom = 7; JbdBms bms(b.s);
        JbdBms::Settings_t st;
        CHECK(!bms.getSettings(st));
        CHECK(!b.factory && b.exits == 1);
        printf("2 error path ok\n");
    }
    // 3. lost answers to the exit command: retried until it was seen
    {
        FakeBms b; b.dropExitReplies = true; JbdBms bms(b.s);
        JbdBms::Settings_t st;
        CHECK(bms.getSettings(st));
        CHECK(!b.factory && b.exits == 3);
        printf("3 exit retry ok (%d exits)\n", b.exits);
    }
    // 4. the BMS refuses to enter: still tries to leave, returns false
    {
        FakeBms b; b.needPassword = true; JbdBms bms(b.s);
        JbdBms::Settings_t st;
        CHECK(!bms.getSettings(st));
        CHECK(b.exits >= 1 && !b.factory);
        // with the password it works
        FakeBms c; c.needPassword = true; JbdBms bms2(c.s);
        const uint8_t pw[6] = { 'a','b','c','d','e','f' };
        CHECK(bms2.getSettings(st, pw));
        printf("4 password ok\n");
    }
    // 5. reads outside factory mode fail like on the device
    {
        FakeBms b; JbdBms bms(b.s);
        uint8_t d[8]; size_t n = 0;
        CHECK(!bms.readRegister(0x26, d, sizeof(d), &n));
        printf("5 outside factory ok\n");
    }
    // 6. oversized reply: no write beyond the buffer, rest read, next command works
    {
        FakeBms b; JbdBms bms(b.s);
        b.statusReply.assign(60, 0x11);                       // Status_t holds 40 bytes
        struct { JbdBms::Status_t st; uint8_t canary[64]; } m;
        memset(&m, 0xa5, sizeof(m));
        CHECK(!bms.getStatus(m.st));
        bool intact = true; for (uint8_t c : m.canary) intact &= (c == 0xa5);
        CHECK(intact);
        CHECK(b.s.rxpos == b.s.rx.size());                    // reply fully consumed
        b.statusReply.clear();
        uint8_t d[4]; size_t n = 0;
        b.factory = true;
        CHECK(bms.readRegister(0x26, d, sizeof(d), &n) && n == 2 && d[0] == 0x09 && d[1] == 0xc4);
        printf("6 oversize ok\n");
    }
    printf(failures ? "FAILURES: %d\n" : "ALL OK\n", failures);
    return failures != 0;
}
