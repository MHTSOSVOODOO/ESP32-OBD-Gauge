/*
 * Transport.h — byte pipe to the ELM327: Wi-Fi (TCP), Bluetooth SPP or Demo
 * ---------------------------------------------------------------------------
 * connect() may block (it runs inside the OBD task, never on the UI core).
 * ---------------------------------------------------------------------------
 */
#pragma once
#include <Arduino.h>
#include "Config.h"
#include "Settings.h"

class Transport {
public:
    virtual ~Transport() {}
    virtual const char* name() const = 0;
    virtual bool   connect(uint32_t timeoutMs) = 0;
    virtual void   disconnect() = 0;
    virtual bool   connected() = 0;
    virtual int    available() = 0;
    virtual int    read() = 0;
    virtual size_t write(const uint8_t* data, size_t len) = 0;
    // Short human-readable detail for the status screen ("192.168.0.10:35000").
    virtual String detail() { return String(); }
    // Last connect error, if any.
    const char* error() const { return _err; }
protected:
    void setError(const char* e) { strlcpy(_err, e, sizeof _err); }
    char _err[48] = "";
};

// Factory: builds the transport selected in gSettings.link.
Transport* transportCreate(uint8_t link);
