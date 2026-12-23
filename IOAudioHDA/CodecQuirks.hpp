//
//  CodecQuirks.hpp
//  IOAudioHDA
//
//  Codec specific fixes, kept away from the generic parser so that a verb
//  sequence written for one laptop never leaks into the codec graph walk.
//
//  One table entry per codec, matched on the codec vendor ID. Adding a machine
//  means adding one verb array and one row, nothing else.
//
//  Copyright (c) 2026 chris1111. All rights reserved.
//

#ifndef IOAudioHDA_CodecQuirks_hpp
#define IOAudioHDA_CodecQuirks_hpp

#include <stdint.h>

namespace quirks {

// The two shapes a HD Audio verb can take.
enum Width : uint8_t {
    kWidth8  = 0,   // 12-bit verb,  8-bit payload -> IOAudioHDAController::sendVerb()
    kWidth16 = 1,   //  4-bit verb, 16-bit payload -> IOAudioHDAController::sendVerb16()
};

struct Verb {
    uint8_t  node;
    uint16_t verb;
    uint16_t payload;
    uint8_t  width;
};

struct CodecQuirk {
    uint16_t    vendor;     // codec vendor, e.g. 0x10ec (Realtek)
    uint16_t    device;     // codec device, e.g. 0x0256
    uint32_t    subsystem;  // subsystem ID the row is for, 0 = any machine with this codec
    const char *name;       // "ALC256"
    const char *note;       // what it fixes, shown in the log and the IORegistry
    const Verb *verbs;
    uint32_t    count;
    // Pin whose state the watchdog keeps an eye on, 0 if this quirk needs no guard.
    // The guard only acts while the driver has that pin routed as the microphone, so it
    // never fights the routing: it restores what something else cleared.
    uint8_t     watchPin;
};

// Returns the entry matching a codec (vendor, device, subsystem), or nullptr.
const CodecQuirk *find(uint32_t vendorID, uint32_t subsystemID);

} // namespace quirks

#endif
