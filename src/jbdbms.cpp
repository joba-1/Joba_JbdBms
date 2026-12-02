#include <jbdbms.h>

#include <stddef.h>
#include <string.h>


// Longest data block the device sends: 32 cell voltages of 2 bytes each
static const uint8_t maxData = 64;


// Debug

static void hex( const char *label, const uint8_t *data, size_t length ) {
    Serial.printf("%s:", label);
    while( length-- ) {
        Serial.printf(" %02x", *(data++));
    }
    Serial.println();
}


// Basic methods

JbdBms::JbdBms( Stream &serial, uint32_t *prev, uint8_t command_delay_ms ) 
    : _serial(serial), _delay(command_delay_ms), _prev(prev), _dir_pin(-1) {
    if (!_prev) {
        _prev = &_prev_local;
    }
}

void JbdBms::begin( int dir_pin ) {
    _dir_pin = dir_pin;
    if( _dir_pin >= 0 ) {
        pinMode(_dir_pin, OUTPUT);
        digitalWrite(_dir_pin, LOW);  // read mode (default)
    }
}

bool JbdBms::execute( request_header_t &header, uint8_t *command, uint8_t *result, size_t resultSize ) {
    uint16_t crc;
    uint8_t stop = 0x77;

    if( !prepareCmd(header, command, crc) ) {
        return false;
    }

    uint32_t remaining = _delay - (millis() - *_prev);
    if( remaining <= _delay ) {
        delay(remaining);
    }

    if( _dir_pin >= 0 ) {
        digitalWrite(_dir_pin, HIGH);  // write mode
    }

    _serial.flush();  // make sure read buffer is empty
    bool rc = (_serial.write((uint8_t *)&header, sizeof(header)) == sizeof(header))
           && (_serial.write(command, header.length) == header.length)
           && (_serial.write((uint8_t *)&crc, sizeof(crc)) == sizeof(crc))
           && (_serial.write(&stop, sizeof(stop)) == sizeof(stop));
    _serial.flush();  // wait until write is done 

    if( _dir_pin >= 0 ) {
        digitalWrite(_dir_pin, LOW);  // read mode (default)
    }

    if( rc ) {
        response_header_t header = {0};
        rc = (_serial.readBytes((uint8_t *)&header, sizeof(header)) == sizeof(header))
          && (header.start == 0xdd && header.length <= maxData);
        if( rc ) {
            _length = header.length;
            if( header.length && (!result || header.length > resultSize) ) {
                // does not fit: read the rest of the reply (data, crc, stop) so the next command starts clean
                uint8_t skip;
                for( size_t n = header.length + 3; n && _serial.readBytes(&skip, 1) == 1; n-- )
                    ;
                rc = false;
            }
            else {
                rc = (header.length == 0 || _serial.readBytes(result, header.length) == header.length)
                  && (_serial.readBytes((uint8_t *)&crc, sizeof(crc)) == sizeof(crc))
                  && (_serial.readBytes(&stop, sizeof(stop)) == sizeof(stop))
                  && isValid(header, result, crc)
                  && header.returncode == 0;
            }
        }
    }

    *_prev = millis();

    return rc;
}


// public Get-Commands

bool JbdBms::getStatus( Status_t &data ) {
    request_header_t header = { 0, READ, STATUS, 0 };
    bool rc = execute(header, 0, (uint8_t *)&data, sizeof(data));
    swap(&data.voltage);
    swap((uint16_t *)&data.current);
    swap(&data.remainingCapacity);
    swap(&data.nominalCapacity);
    swap(&data.cycles);
    swap(&data.productionDate);
    swap(&data.balanceLow);
    swap(&data.balanceHigh);
    swap(&data.fault);
    return rc;
}
    
bool JbdBms::getCells( Cells_t &data ) {
    request_header_t header = { 0, READ, CELLS, 0 };
    bool rc = execute(header, 0, (uint8_t *)&data, sizeof(data));
    for (size_t i = 0; i < sizeof(data.voltages)/sizeof(*data.voltages); i++) {
        swap(&data.voltages[i]);
    }
    return rc;
}
    
bool JbdBms::getHardware( Hardware_t &data ) {
    request_header_t header = { 0, READ, HARDWARE, 0 };
    return execute(header, 0, (uint8_t *)&data, sizeof(data));
}


// public Set-Command

bool JbdBms::setMosfetStatus( mosfet_t status ) {
    request_header_t header = { 0, WRITE, MOSFET, 2 };
    uint8_t status_inv = ~status & MOSFET_BOTH;  // invert status pins
    uint8_t mosfetStatus[] = { 0, status_inv };
    return execute(header, mosfetStatus, 0);
}


// Settings (factory mode)

// One 16 bit big endian value, or two bytes, per register. writable: protection limits only. Capacity, state of
// charge table, balancer, shunt, NTC and cell configuration are read-only here: a wrong value there does not
// protect the pack, it blinds the BMS.
static_assert(sizeof(JbdBms::Settings_t) < 256, "Reg.offset is a byte");

namespace {
enum kind_t { U16, BYTES };
struct Reg { uint8_t reg; uint8_t kind; uint8_t writable; uint8_t offset; };
#define REG(r, k, w, f) { r, k, w, (uint8_t)offsetof(JbdBms::Settings_t, f) }
const Reg regTable[] = {
    REG(0x10, U16,   0, designCapacity),
    REG(0x11, U16,   0, cycleCapacity),
    REG(0x12, U16,   0, cellVoltage100),
    REG(0x32, U16,   0, cellVoltage80),
    REG(0x33, U16,   0, cellVoltage60),
    REG(0x34, U16,   0, cellVoltage40),
    REG(0x35, U16,   0, cellVoltage20),
    REG(0x13, U16,   0, cellVoltage0),
    REG(0x14, U16,   0, selfDischarge),
    REG(0x20, U16,   1, packOvp),
    REG(0x21, U16,   1, packOvpRelease),
    REG(0x22, U16,   1, packUvp),
    REG(0x23, U16,   1, packUvpRelease),
    REG(0x24, U16,   1, cellOvp),
    REG(0x25, U16,   1, cellOvpRelease),
    REG(0x26, U16,   1, cellUvp),
    REG(0x27, U16,   1, cellUvpRelease),
    REG(0x36, U16,   1, cellOvpHigh),
    REG(0x37, U16,   1, cellUvpHigh),
    REG(0x3d, BYTES, 1, cellUvpDelay),        // cellUvpDelay, cellOvpDelay
    REG(0x3c, BYTES, 1, packUvpDelay),        // packUvpDelay, packOvpDelay
    REG(0x39, BYTES, 1, highDelays),          // highDelays, shortCircuitRelease
    REG(0x28, U16,   1, chargeOcp),
    REG(0x29, U16,   1, dischargeOcp),
    REG(0x3e, BYTES, 1, chargeOcpDelay),      // chargeOcpDelay, chargeOcpRelease
    REG(0x3f, BYTES, 1, dischargeOcpDelay),   // dischargeOcpDelay, dischargeOcpRelease
    REG(0x18, U16,   1, chargeOvertemp),
    REG(0x19, U16,   1, chargeOvertempRelease),
    REG(0x1a, U16,   1, chargeUndertemp),
    REG(0x1b, U16,   1, chargeUndertempRelease),
    REG(0x1c, U16,   1, dischargeOvertemp),
    REG(0x1d, U16,   1, dischargeOvertempRelease),
    REG(0x1e, U16,   1, dischargeUndertemp),
    REG(0x1f, U16,   1, dischargeUndertempRelease),
    REG(0x2a, U16,   0, balanceStart),
    REG(0x2b, U16,   0, balanceWindow),
    REG(0x2c, U16,   0, shuntResistance),
    REG(0x2d, U16,   0, functionConfig),
    REG(0x2e, U16,   0, ntcConfig),
    REG(0x2f, U16,   0, cells),
};
#undef REG
const size_t regCount = sizeof(regTable) / sizeof(*regTable);

// The two bytes the BMS stores for a register, as they travel on the bus (big endian for 16 bit values)
void regBytes( const Reg &r, const JbdBms::Settings_t &data, uint8_t out[2] ) {
    const uint8_t *src = (const uint8_t *)&data + r.offset;
    if( r.kind == U16 ) {
        uint16_t value;
        memcpy(&value, src, sizeof(value));
        out[0] = value >> 8;
        out[1] = value & 0xff;
    }
    else {
        out[0] = src[0];
        out[1] = src[1];
    }
}
}  // namespace

bool JbdBms::enterFactory( const uint8_t *password ) {
    if( password ) {
        uint8_t pw[7] = { 6 };  // length byte first, like a string register
        memcpy(&pw[1], password, 6);
        request_header_t header = { 0, WRITE, PASSWORD, sizeof(pw) };
        if( !execute(header, pw, 0) ) {
            return false;
        }
    }
    uint8_t magic[] = { 0x56, 0x78 };
    request_header_t header = { 0, WRITE, FACTORY, sizeof(magic) };
    _factory = execute(header, magic, 0);
    return _factory;
}

bool JbdBms::exitFactory( bool save ) {
    uint8_t arg[] = { 0, 0 };  // 0x0000 leaves without saving
    if( save ) {
        arg[0] = arg[1] = 0x28;  // 0x2828 writes the settings to the EEPROM: only setSettings() does that
    }
    request_header_t header = { 0, WRITE, EXIT_FACTORY, sizeof(arg) };
    bool rc = execute(header, arg, 0);
    if( rc ) {
        _factory = false;
    }
    return rc;
}

bool JbdBms::leaveFactory( bool save ) {
    // maybe only the answer to a command was lost: ask again
    for( int attempt = 0; attempt < 3; attempt++ ) {
        if( exitFactory(save) ) {
            return true;
        }
    }
    return false;
}

bool JbdBms::readRegister( uint8_t reg, uint8_t *data, size_t size, size_t *length ) {
    request_header_t header = { 0, READ, reg, 0 };
    _length = 0;
    bool rc = execute(header, 0, data, size);
    if( length ) {
        *length = _length;
    }
    return rc;
}

bool JbdBms::writeRegister( uint8_t reg, uint8_t hi, uint8_t lo ) {
    uint8_t value[] = { hi, lo };
    request_header_t header = { 0, WRITE, reg, sizeof(value) };
    return execute(header, value, 0);
}

bool JbdBms::readAll( Settings_t &data ) {
    memset(&data, 0, sizeof(data));
    for( size_t i = 0; i < regCount; i++ ) {
        uint8_t reply[maxData];
        size_t length = 0;
        if( !readRegister(regTable[i].reg, reply, sizeof(reply), &length) || length != 2 ) {
            return false;
        }
        uint8_t *dst = (uint8_t *)&data + regTable[i].offset;
        if( regTable[i].kind == U16 ) {
            uint16_t value = (uint16_t)reply[0] << 8 | reply[1];
            memcpy(dst, &value, sizeof(value));
        }
        else {
            dst[0] = reply[0];
            dst[1] = reply[1];
        }
    }
    return true;
}

bool JbdBms::getSettings( Settings_t &data, const uint8_t *password ) {
    bool rc = enterFactory(password) && readAll(data);
    // always leave factory mode, also after errors (maybe only the answer to the enter command was lost)
    bool left = leaveFactory(false);
    return rc && left;
}

JbdBms::setresult_t JbdBms::setSettings( SettingsEdit edit, void *ctx, Settings_t *result, const uint8_t *password ) {
    Settings_t current, wanted;
    uint8_t changed[regCount];   // indexes into regTable
    size_t nChanged = 0;

    // 1. read everything, ask for the change, decide what to write. Nothing is written before the checks pass.
    if( !enterFactory(password) ) {
        leaveFactory(false);
        return SET_IO_ERROR;
    }
    if( !readAll(current) ) {
        leaveFactory(false);
        return SET_IO_ERROR;
    }
    wanted = current;
    if( !edit || !edit(current, wanted, ctx) ) {
        leaveFactory(false);
        return SET_ABORTED;
    }
    for( size_t i = 0; i < regCount; i++ ) {
        uint8_t a[2], b[2];
        regBytes(regTable[i], current, a);
        regBytes(regTable[i], wanted, b);
        if( memcmp(a, b, sizeof(a)) ) {
            if( !regTable[i].writable ) {
                leaveFactory(false);
                return SET_REFUSED;
            }
            changed[nChanged++] = (uint8_t)i;
        }
    }
    if( !nChanged ) {
        leaveFactory(false);
        return SET_NOCHANGE;
    }

    // 2. write and read back, still in RAM
    for( size_t n = 0; n < nChanged; n++ ) {
        const Reg &r = regTable[changed[n]];
        uint8_t want[2];
        regBytes(r, wanted, want);
        if( !writeRegister(r.reg, want[0], want[1]) ) {
            leaveFactory(false);
            return SET_IO_ERROR;
        }
    }
    for( size_t n = 0; n < nChanged; n++ ) {
        const Reg &r = regTable[changed[n]];
        uint8_t want[2], got[maxData];
        size_t length = 0;
        regBytes(r, wanted, want);
        if( !readRegister(r.reg, got, sizeof(got), &length) || length != 2 ) {
            leaveFactory(false);
            return SET_IO_ERROR;
        }
        if( memcmp(want, got, sizeof(want)) ) {
            leaveFactory(false);
            return SET_VERIFY_ERROR;
        }
    }

    // 3. save, then look again from a fresh factory session. Whatever the answer to the save was, the fresh
    // read decides; "ok" needs both: the BMS confirmed the save and the values read back as wanted.
    bool saved = leaveFactory(true);
    Settings_t after;
    bool read = enterFactory(password) && readAll(after);
    leaveFactory(false);
    if( !read ) {
        return SET_IO_ERROR;   // maybe saved, not confirmed
    }
    if( result ) {
        *result = after;
    }
    for( size_t n = 0; n < nChanged; n++ ) {
        const Reg &r = regTable[changed[n]];
        uint8_t want[2], got[2];
        regBytes(r, wanted, want);
        regBytes(r, after, got);
        if( memcmp(want, got, sizeof(want)) ) {
            return saved ? SET_VERIFY_ERROR : SET_IO_ERROR;
        }
    }
    return saved ? SET_OK : SET_IO_ERROR;   // not confirmed: the values look right, but may only be in RAM
}


// Private Stuff (used internally, not by library user)

// Calculate 16-bit crc of request
// Return crc (0 on error)
uint16_t JbdBms::genRequestCrc( request_header_t &header, uint8_t *data ) {
    return genCrc(header.command, header.length, data);
}

// Calculate 16-bit crc of response
// Return crc (0 on error)
uint16_t JbdBms::genResponseCrc( response_header_t &header, uint8_t *data ) {
    return genCrc(header.returncode, header.length, data);
}

uint16_t JbdBms::genCrc( uint8_t byte, uint8_t len, uint8_t *data ) {
    uint16_t crc = 0;

    if( len <= maxData && (len == 0 || data)) {
        crc -= byte;
        crc -= len;
        while( len-- ) {
            crc -= *(data++);
        }
    }

    return swap(&crc);
}

// Check crc of result
// Return true if calculated and stored crc match 
bool JbdBms::isValid( response_header_t &header, uint8_t *data, uint16_t crc ) {
    return genResponseCrc(header, data) == crc;
}

// Set start and crc bytes of command
// Return length of command or 0 on errors
bool JbdBms::prepareCmd( request_header_t &header, uint8_t *data, uint16_t &crc ) {
    header.start = 0xdd;
    crc = genRequestCrc(header, data);
    return crc != 0;
}


// Convert balance bits to string
// WARNING: not thread safe: returns shared buffer
const char *JbdBms::balance( const Status_t &data ) {
    static char balanceStr[33];

    char *balancePtr = balanceStr;
    uint32_t balanceBits = (uint32_t)data.balanceHigh << 16 | data.balanceLow;
    size_t cell = (data.cells < sizeof(balanceStr)) ? data.cells : sizeof(balanceStr) - 1;
    while(cell--) {
        *(balancePtr++) = (balanceBits & 1) ? '1' : '0';
        balanceBits >>= 1;
    }
    *balancePtr = '\0';

    return balanceStr;
}
