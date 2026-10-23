#include <vector>
#include <jbdbms.h>
#pragma pack()   // the library header leaves pack(2) active
#include <string.h>
#include <stdio.h>

static std::vector<uint8_t> frame(uint8_t cmd, uint8_t status, const std::vector<uint8_t> &data) {
    std::vector<uint8_t> f = {0xdd, cmd, status, (uint8_t)data.size()};
    f.insert(f.end(), data.begin(), data.end());
    uint16_t crc = 0; crc -= status; crc -= data.size(); for (uint8_t b : data) crc -= b;
    f.push_back(crc >> 8); f.push_back(crc & 0xff); f.push_back(0x77);
    return f;
}

static bool status(int ntcs, int cells) {
    // 4S example of the PDF layout: 23 bytes + 2 per NTC
    std::vector<uint8_t> d = {0x05,0x3a, 0x00,0x00, 0x2a,0xf8, 0x2a,0xf8, 0,2, 0x20,0x78, 0,0, 0,0, 0,0, 0x10, 87, 3, (uint8_t)cells, (uint8_t)ntcs};
    for (int i = 0; i < ntcs; i++) { d.push_back(0x0b); d.push_back(0x98 + i); }
    Stream s; s.rx = frame(3, 0, d);
    JbdBms bms(s);
    JbdBms::Status_t st = {0};
    bool rc = bms.getStatus(st);
    printf("status ntcs=%d len=%zu -> %s", ntcs, d.size(), rc ? "ok" : "FAIL");
    if (rc) printf(" (V=%u cells=%u ntcs=%u)", st.voltage, st.cells, st.ntcs);
    puts("");
    return rc;
}

static bool cells(int n) {
    std::vector<uint8_t> d;
    for (int i = 0; i < n; i++) { d.push_back(0x0c); d.push_back(0x80 + i); }
    Stream s; s.rx = frame(4, 0, d);
    JbdBms bms(s);
    JbdBms::Cells_t c = {0};
    bool rc = bms.getCells(c);
    printf("cells n=%d len=%d -> %s\n", n, n * 2, rc ? "ok" : "FAIL");
    return rc;
}

int main() {
    bool ok = true;
    ok &= status(2, 4);    // 27 bytes
    ok &= status(3, 4);    // 29 bytes
    ok &= status(4, 4);    // 31 bytes, the PDF's own example size
    ok &= cells(4);        // 8 bytes
    ok &= cells(15);       // 30 bytes
    ok &= cells(16);       // 32 bytes
    printf(ok ? "ALL OK\n" : "SOME FAILED\n");
    return ok ? 0 : 1;
}
