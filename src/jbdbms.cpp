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

bool JbdBms::exitFactory() {
    uint8_t zero[] = { 0, 0 };  // 0x2828 would write the settings to the EEPROM: never done here
    request_header_t header = { 0, WRITE, EXIT_FACTORY, sizeof(zero) };
    bool rc = execute(header, zero, 0);
    if( rc ) {
        _factory = false;
    }
    return rc;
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

bool JbdBms::getSettings( Settings_t &data, const uint8_t *password ) {
    // one 16 bit big endian value, or two bytes, per register
    enum kind_t { U16, BYTES };
    static const struct { uint8_t reg; uint8_t kind; uint8_t offset; } table[] = {
        { 0x10, U16, offsetof(Settings_t, designCapacity) },
        { 0x11, U16, offsetof(Settings_t, cycleCapacity) },
        { 0x12, U16, offsetof(Settings_t, cellVoltage100) },
        { 0x32, U16, offsetof(Settings_t, cellVoltage80) },
        { 0x33, U16, offsetof(Settings_t, cellVoltage60) },
        { 0x34, U16, offsetof(Settings_t, cellVoltage40) },
        { 0x35, U16, offsetof(Settings_t, cellVoltage20) },
        { 0x13, U16, offsetof(Settings_t, cellVoltage0) },
        { 0x14, U16, offsetof(Settings_t, selfDischarge) },
        { 0x20, U16, offsetof(Settings_t, packOvp) },
        { 0x21, U16, offsetof(Settings_t, packOvpRelease) },
        { 0x22, U16, offsetof(Settings_t, packUvp) },
        { 0x23, U16, offsetof(Settings_t, packUvpRelease) },
        { 0x24, U16, offsetof(Settings_t, cellOvp) },
        { 0x25, U16, offsetof(Settings_t, cellOvpRelease) },
        { 0x26, U16, offsetof(Settings_t, cellUvp) },
        { 0x27, U16, offsetof(Settings_t, cellUvpRelease) },
        { 0x36, U16, offsetof(Settings_t, cellOvpHigh) },
        { 0x37, U16, offsetof(Settings_t, cellUvpHigh) },
        { 0x3d, BYTES, offsetof(Settings_t, cellUvpDelay) },
        { 0x3c, BYTES, offsetof(Settings_t, packUvpDelay) },
        { 0x39, BYTES, offsetof(Settings_t, highDelays) },
        { 0x28, U16, offsetof(Settings_t, chargeOcp) },
        { 0x29, U16, offsetof(Settings_t, dischargeOcp) },
        { 0x3e, BYTES, offsetof(Settings_t, chargeOcpDelay) },
        { 0x3f, BYTES, offsetof(Settings_t, dischargeOcpDelay) },
        { 0x18, U16, offsetof(Settings_t, chargeOvertemp) },
        { 0x19, U16, offsetof(Settings_t, chargeOvertempRelease) },
        { 0x1a, U16, offsetof(Settings_t, chargeUndertemp) },
        { 0x1b, U16, offsetof(Settings_t, chargeUndertempRelease) },
        { 0x1c, U16, offsetof(Settings_t, dischargeOvertemp) },
        { 0x1d, U16, offsetof(Settings_t, dischargeOvertempRelease) },
        { 0x1e, U16, offsetof(Settings_t, dischargeUndertemp) },
        { 0x1f, U16, offsetof(Settings_t, dischargeUndertempRelease) },
        { 0x2a, U16, offsetof(Settings_t, balanceStart) },
        { 0x2b, U16, offsetof(Settings_t, balanceWindow) },
        { 0x2c, U16, offsetof(Settings_t, shuntResistance) },
        { 0x2d, U16, offsetof(Settings_t, functionConfig) },
        { 0x2e, U16, offsetof(Settings_t, ntcConfig) },
        { 0x2f, U16, offsetof(Settings_t, cells) },
    };

    memset(&data, 0, sizeof(data));
    bool rc = enterFactory(password);
    for( size_t i = 0; rc && i < sizeof(table) / sizeof(*table); i++ ) {
        uint8_t reply[maxData];
        size_t length = 0;
        rc = readRegister(table[i].reg, reply, sizeof(reply), &length) && length == 2;
        if( rc ) {
            uint8_t *dst = (uint8_t *)&data + table[i].offset;
            if( table[i].kind == U16 ) {
                uint16_t value = (uint16_t)reply[0] << 8 | reply[1];
                memcpy(dst, &value, sizeof(value));
            }
            else {
                dst[0] = reply[0];
                dst[1] = reply[1];
            }
        }
    }

    // always leave factory mode, also after errors (maybe only the answer to the enter command was lost)
    bool left = false;
    for( int attempt = 0; attempt < 3 && !left; attempt++ ) {
        left = exitFactory();
    }
    return rc && left;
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
