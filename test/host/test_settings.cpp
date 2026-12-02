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
    std::map<uint8_t, std::vector<uint8_t>> regs;      // EEPROM
    std::map<uint8_t, std::vector<uint8_t>> pending;   // RAM changes of the factory session, saved with 0x2828
    std::vector<uint8_t> statusReply;     // reply to 0x03 (oversize test)
    std::vector<uint8_t> log;             // registers written, in order
    std::vector<uint8_t> settingsWrites;  // settings registers written (not 0/1/6)
    int saves = 0;                        // exits with 0x2828
    int failWriteReg = -1;                // answer 0x80 to writes of this register
    int corruptWriteReg = -1;             // store another value than written (a flaky EEPROM)
    int dropSaveReplies = 0;              // swallow this many replies to the saving exit (it is saved anyway)
    bool failFinalEnter = false;          // refuse to enter factory mode the 2nd time (the verification session)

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
                enters++;
                if (failFinalEnter && enters >= 2) return reply(reg, 0x80, {});
                factory = len == 2 && data[0] == 0x56 && data[1] == 0x78; pending.clear(); return reply(reg, factory ? 0 : 0x80, {});
            }
            if (reg == 0x01) {
                exits++;
                if (dropExitReplies && exitDrops++ < 2) { factory = false; return; }   // done, but the answer is lost
                bool save = len == 2 && data[0] == 0x28 && data[1] == 0x28;
                if (save) {
                    saves++;
                    for (auto &kv : pending) regs[kv.first] = kv.second;
                    if (dropSaveReplies > 0) { dropSaveReplies--; pending.clear(); factory = false; return; }
                }
                pending.clear();
                factory = false; return reply(reg, 0, {});
            }
            if (factory && regs.count(reg) && len == 2 && (int)reg != failWriteReg) {
                settingsWrites.push_back(reg);
                pending[reg] = ((int)reg == corruptWriteReg) ? std::vector<uint8_t>{ data[0], (uint8_t)(data[1] ^ 1) } : data;
                return reply(reg, 0, {});
            }
            return reply(reg, 0x80, {});
        }
        if (reg == 0x03 && !statusReply.empty()) { reply(3, 0, statusReply); return; }
        auto it = regs.find(reg);
        if (it == regs.end() || !factory) return reply(reg, 0x80, {});
        if (failReadsFrom >= 0 && settingsReads++ >= failReadsFrom) return reply(reg, 0x80, {});
        auto p = pending.find(reg);
        reply(reg, 0, p != pending.end() ? p->second : it->second);
    }
};

// Edit callbacks for setSettings()
struct Edit { uint16_t cellUvp = 0, cellUvpRelease = 0; int delay = -1; bool touchCells = false; bool abort = false; int calls = 0; };
static bool edit(const JbdBms::Settings_t &cur, JbdBms::Settings_t &want, void *ctx) {
    Edit *e = (Edit *)ctx; e->calls++;
    (void)cur;
    if (e->abort) return false;
    if (e->cellUvp) want.cellUvp = e->cellUvp;
    if (e->cellUvpRelease) want.cellUvpRelease = e->cellUvpRelease;
    if (e->delay >= 0) want.cellUvpDelay = (uint8_t)e->delay;
    if (e->touchCells) want.cells = 8;
    return true;
}

int main() {
    // 1. all settings, factory mode left again, nothing saved
    {
        FakeBms b; JbdBms bms(b.s);
        JbdBms::Settings_t st;
        CHECK(bms.getSettings(st));
        CHECK(!b.factory && !bms.inFactory() && b.enters == 1 && b.exits == 1 && b.saves == 0 && b.settingsWrites.empty());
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

    // 7. change two protection levels: only these two registers are written, saved once, read back fresh
    {
        FakeBms b; JbdBms bms(b.s); Edit e; e.cellUvp = 2950; e.cellUvpRelease = 3200;
        JbdBms::Settings_t res;
        CHECK(bms.setSettings(edit, &e, &res) == JbdBms::SET_OK);
        CHECK(b.settingsWrites.size() == 2 && b.settingsWrites[0] == 0x26 && b.settingsWrites[1] == 0x27);
        CHECK(b.saves == 1 && !b.factory && !bms.inFactory());
        CHECK(b.regs[0x26][0] == 0x0b && b.regs[0x26][1] == 0x86);        // 2950 = 0x0b86 stored in the EEPROM
        CHECK(res.cellUvp == 2950 && res.cellUvpRelease == 3200 && res.cellUvpHigh == 2300 && res.packUvp == 900);
        CHECK(b.enters == 2);                                              // edit session and verification session
        printf("7 set two levels ok\n");
    }
    // 8. a byte register: both bytes are written, the neighbour keeps its value
    {
        FakeBms b; JbdBms bms(b.s); Edit e; e.delay = 5;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_OK);
        CHECK(b.settingsWrites.size() == 1 && b.settingsWrites[0] == 0x3d);
        CHECK(b.regs[0x3d][0] == 5 && b.regs[0x3d][1] == 3);               // cellOvpDelay (3) untouched
        printf("8 byte register ok\n");
    }
    // 9. nothing to change: no write, no save, factory mode left
    {
        FakeBms b; JbdBms bms(b.s); Edit e; e.cellUvp = 2500;               // same as now
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_NOCHANGE);
        CHECK(b.settingsWrites.empty() && b.saves == 0 && !b.factory && b.exits == 1);
        printf("9 no change ok\n");
    }
    // 10. the edit says no
    {
        FakeBms b; JbdBms bms(b.s); Edit e; e.abort = true;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_ABORTED && e.calls == 1);
        CHECK(b.settingsWrites.empty() && b.saves == 0 && !b.factory);
        CHECK(bms.setSettings(NULL, NULL) == JbdBms::SET_ABORTED);          // no callback: nothing happens
        printf("10 abort ok\n");
    }
    // 11. a register that is not a protection limit: refused before anything is written, even with a good change in it
    {
        FakeBms b; JbdBms bms(b.s); Edit e; e.cellUvp = 2950; e.touchCells = true;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_REFUSED);
        CHECK(b.settingsWrites.empty() && b.saves == 0 && !b.factory);
        CHECK(b.regs[0x26][0] == 0x09 && b.regs[0x2f][1] == 4);
        printf("11 refused ok\n");
    }
    // 12. the BMS rejects the second write: nothing saved, factory mode left, EEPROM unchanged
    {
        FakeBms b; b.failWriteReg = 0x27; JbdBms bms(b.s); Edit e; e.cellUvp = 2950; e.cellUvpRelease = 3200;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_IO_ERROR);
        CHECK(b.saves == 0 && !b.factory && b.regs[0x26][0] == 0x09 && b.regs[0x27][0] == 0x0a);
        printf("12 write error ok\n");
    }
    // 13. a register reads back different from what was written: nothing saved
    {
        FakeBms b; b.corruptWriteReg = 0x26; JbdBms bms(b.s); Edit e; e.cellUvp = 2950;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_VERIFY_ERROR);
        CHECK(b.saves == 0 && !b.factory && b.regs[0x26][0] == 0x09 && b.regs[0x26][1] == 0xc4);
        printf("13 verify error ok\n");
    }
    // 14. lost answers to the saving exit: saved anyway, the fresh read confirms it
    {
        FakeBms b; b.dropSaveReplies = 1; JbdBms bms(b.s); Edit e; e.cellUvp = 2950;
        JbdBms::Settings_t res;
        CHECK(bms.setSettings(edit, &e, &res) == JbdBms::SET_OK);
        CHECK(res.cellUvp == 2950 && !b.factory && b.saves >= 1);
        printf("14 lost save answer ok (%d saves)\n", b.saves);
    }
    // 15. the verification session cannot be entered: saved but not confirmed is an error, never a silent ok
    {
        FakeBms b; b.failFinalEnter = true; JbdBms bms(b.s); Edit e; e.cellUvp = 2950;
        CHECK(bms.setSettings(edit, &e) == JbdBms::SET_IO_ERROR);
        CHECK(!b.factory);
        printf("15 unconfirmed save ok\n");
    }
    // 16. outside factory mode a settings write fails like on the device
    {
        FakeBms b; JbdBms bms(b.s);
        CHECK(!bms.writeRegister(0x26, 0x0b, 0x86) && b.regs[0x26][0] == 0x09);
        printf("16 write outside factory ok\n");
    }
    printf(failures ? "FAILURES: %d\n" : "ALL OK\n", failures);
    return failures != 0;
}
