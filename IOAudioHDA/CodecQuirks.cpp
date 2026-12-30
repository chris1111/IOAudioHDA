//
//  CodecQuirks.cpp
//  IOAudioHDA
//
//  Codec specific fixes: one table entry per codec, applied once the widget graph
//  is known and before the output and input paths are planned.
//
//  Nothing here is needed by the generic parser. A quirk only carries the vendor
//  specific writes that the firmware of a particular laptop does not do itself.
//
//  The "guard" half of this file replaces the userspace watchdog that ComboJackMini
//  runs: that daemon re-sends the pin state every 3 ms (usleep(3000)), which in the
//  kernel would keep the codec's immediate command interface busy for nothing. Here
//  the state is written once and then checked on the jack timer (4 times a second),
//  and rewritten only when something else has cleared it.
//
//  Copyright (c) 2026 chris1111. All rights reserved.
//

#include "IOAudioHDAController.hpp"
#include "HDARegisters.hpp"
#include "CodecQuirks.hpp"

#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>

#define LOG(fmt, ...) IOLog("IOAudioHDA: " fmt "\n", ##__VA_ARGS__)

namespace {

// A configuration default is written as four byte verbs (0x71C to 0x71F). The bytes are
// collected so that the cached copy of the widget is updated too: the path planner reads
// codec->widgets[i].config, not the codec.
struct PendingConfig {
    uint8_t  node;
    uint32_t value;
};

constexpr uint32_t kMaxPendingConfig = 4;

} // namespace

namespace quirks {

// ---------------------------------------------------------------------------
// Realtek ALC256 / ALC257 — laptop 3.5 mm combo jack (headphone + headset mic)
//
// 0x45 is the Realtek coefficient that says how the jack is wired (CTIA against
// OMTP) and whether it carries a headset microphone. 0x5089 is the value for this
// family; other machines answer to 0x0089, 0xd489 or 0xd429, which is exactly why
// the writes live in a per-codec table and not in a vendor-wide default.
//
// 0x19 is the microphone side of the jack. 0x707 is SET_PIN_WIDGET_CONTROL and 0x24
// is IN (0x20) | VREF (0x04): the same write ComboJackMini sends every 3 ms.
//
// The commented block rewrites 0x19 as "Mic In, 1/8 inch" for firmware that declares
// the jack as a line output. Enable it only when the report shows that 0x19 is not an
// input capable pin: otherwise the headphone side of the jack is lost.
// ---------------------------------------------------------------------------
static const Verb kALC256ComboJack[] = {
    { 0x20, hda::kVerbSetCoefIndex, 0x45,   kWidth8  },   // select coefficient 45h
    { 0x20, hda::kVerbSetProcCoef,  0x5089, kWidth16 },   // CTIA combo jack, headset microphone

    // 0x19 declared as "Mic In, 1/8 inch jack" (0x01A19030). Dell and most other vendors ship
    // this pin as "None / Speaker" (0x411111f0), which the path planner rightly ignores: a pin
    // whose configuration default is not a jack microphone is never offered as an input. The
    // rewrite is sent unconditionally, on every start and after every wake: a codec reset drops
    // it, and the cached copy cannot be trusted to decide.
    { 0x19, hda::kVerbSetConfigDefault0 + 0, 0x30, kWidth8 },
    { 0x19, hda::kVerbSetConfigDefault0 + 1, 0x90, kWidth8 },
    { 0x19, hda::kVerbSetConfigDefault0 + 2, 0xA1, kWidth8 },
    { 0x19, hda::kVerbSetConfigDefault0 + 3, 0x01, kWidth8 },

    { 0x19, hda::kVerbSetPinControl, hda::kPinControlIn | hda::kPinControlVRef80, kWidth8 },
};

// One row per codec. Never a vendor wide default: the same vendor ships codecs that
// need opposite values, and a wrong write here is silent, not loud. A row with a subsystem
// ID applies to that machine only, which is what a configuration default rewrite needs:
// the same ALC256 is wired differently from one laptop model to the next.
static const CodecQuirk kTable[] = {
    { 0x10ec, 0x0256, 0x10280816, "ALC256", "combo jack: headset microphone",
      kALC256ComboJack, sizeof(kALC256ComboJack) / sizeof(kALC256ComboJack[0]), 0x19 },

    // Templates for the next codec, same shape, nothing else to touch. Subsystem 0 matches
    // any machine: only use it for writes that are true of the codec itself, never for a
    // pin configuration default.
    //
    // { 0x10ec, 0x0257, 0, "ALC257", "combo jack: headset microphone",
    //   kALC257ComboJack, sizeof(kALC257ComboJack) / sizeof(kALC257ComboJack[0]), 0x19 },
    // { 0x10ec, 0x0287, 0, "ALC287", "speaker amplifier", ... },
    // { 0x14f1, 0x2008, 0, "CX8200", "microphone boost", ... },
};

const CodecQuirk *find(uint32_t vendorID, uint32_t subsystemID) {
    if (!vendorID) return nullptr;
    const uint16_t vendor = static_cast<uint16_t>((vendorID >> 16) & 0xFFFF);
    const uint16_t device = static_cast<uint16_t>(vendorID & 0xFFFF);
    for (uint32_t i = 0; i < sizeof(kTable) / sizeof(kTable[0]); i++) {
        if (kTable[i].vendor != vendor || kTable[i].device != device) continue;
        if (kTable[i].subsystem && kTable[i].subsystem != subsystemID) continue;
        return &kTable[i];
    }
    return nullptr;
}

} // namespace quirks

void IOAudioHDAController::applyCodecQuirks(hda::Codec *codec) {
    if (!codec || !registers || !verbLock) return;

    char dummy[8];
    if (PE_parse_boot_argn("-iahdaquirkoff", dummy, sizeof(dummy))) {
        LOG("codec quirks disabled by -iahdaquirkoff");
        return;
    }

    const quirks::CodecQuirk *quirk = quirks::find(codec->vendorID, codec->subsystemID);
    if (!quirk) return;

    PendingConfig pending[kMaxPendingConfig] {};
    uint32_t numPending = 0;
    uint32_t applied = 0;

    LOG("codec #%u 0x%08x %s: %s", codec->address, codec->vendorID, quirk->name, quirk->note);

    for (uint32_t i = 0; i < quirk->count; i++) {
        const quirks::Verb &verb = quirk->verbs[i];

        // Configuration default bytes: collected, sent as they are, and applied to the
        // cached widget below.
        if (verb.verb >= hda::kVerbSetConfigDefault0 && verb.verb <= hda::kVerbSetConfigDefault0 + 3) {
            const uint32_t index = verb.verb - hda::kVerbSetConfigDefault0;
            uint32_t slot = 0;
            while (slot < numPending && pending[slot].node != verb.node) slot++;
            if (slot == numPending) {
                if (numPending == kMaxPendingConfig) continue;
                pending[numPending].node = verb.node;
                pending[numPending].value = 0;
                numPending++;
            }
            pending[slot].value |= (static_cast<uint32_t>(verb.payload) & 0xFF) << (index * 8);
            continue;   // written below, once all four bytes are known
        }

        // A pin write only makes sense when the codec really has that pin as an input.
        if (verb.verb == hda::kVerbSetPinControl) {
            const hda::Widget *pin = hda::findWidget(codec, verb.node);
            if (!pin || pin->type != hda::kWidgetPin) {
                LOG("  pin 0x%02x: no such pin, write skipped", verb.node);
                continue;
            }
            if (!(pin->pinCaps & hda::kPinCapsInput)) {
                LOG("  pin 0x%02x: not input capable (caps 0x%08x), write skipped", verb.node, pin->pinCaps);
                continue;
            }
        }

        const bool ok = (verb.width == quirks::kWidth16)
            ? sendVerb16(codec->address, verb.node, verb.verb, verb.payload)
            : sendVerb(codec->address, verb.node, verb.verb, verb.payload, nullptr);
        if (ok) {
            applied++;
        } else {
            LOG("  verb 0x%03x on node 0x%02x was not acknowledged", verb.verb, verb.node);
        }
    }

    // The planner reads the cached configuration default, so a rewritten pin has to be updated
    // there as well, not only in the codec.
    for (uint32_t i = 0; i < numPending; i++) {
        hda::Widget *pin = nullptr;
        for (uint32_t w = 0; w < codec->numWidgets; w++) {
            if (codec->widgets[w].node == pending[i].node) { pin = &codec->widgets[w]; break; }
        }
        if (!pin) {
            LOG("  pin 0x%02x: no such pin, configuration default skipped", pending[i].node);
            continue;
        }
        // Written at every start and after every wake: the codec loses it in a reset, while the
        // cached copy above does not, so the cache can never be used to decide.
        const uint32_t oldConfig = pin->config;
        for (uint32_t byte = 0; byte < 4; byte++) {
            const uint32_t value = (pending[i].value >> (byte * 8)) & 0xFF;
            sendVerb(codec->address, pin->node, hda::kVerbSetConfigDefault0 + byte, value, nullptr);
        }
        pin->config = pending[i].value;   // what the path planner reads from now on
        applied++;
        LOG("  pin 0x%02x: configuration default 0x%08x -> 0x%08x", pin->node, oldConfig, pin->config);
    }

    if (quirk->watchPin) {
        quirkVendorID = codec->vendorID;
        quirkWatchPin = quirk->watchPin;
        quirkWatchControl = static_cast<uint8_t>(hda::kPinControlIn | hda::kPinControlVRef80);
        quirkLearnControl = true;
        quirkWarned = false;
    }

    setProperty("IOAudioHDAQuirk", quirk->name);
    LOG("codec #%u: %u of %u quirk verbs applied", codec->address, applied, quirk->count);
}

// The guard. Called from the jack timer: cheap, reads one byte from the codec and only
// writes when the state the quirk set is gone. This is what keeps the headset microphone
// alive across a codec reset, a power transition or anything else that clears the pin.
void IOAudioHDAController::checkCodecQuirks() {
    if (!quirkWatchPin || !registers || !verbLock) return;

    hda::Codec *codec = nullptr;
    for (uint32_t i = 0; i < numCodecs && i < hda::kMaxCodecs; i++) {
        if (codecs[i] && codecs[i]->vendorID == quirkVendorID) {
            codec = codecs[i];
            break;
        }
    }
    if (!codec) return;

    // Only guard the pin while the driver really routes it as the microphone: otherwise
    // the routing is the owner of that pin and the guard must keep out of the way.
    if (!micSwitch || micJackPath.pin != quirkWatchPin) {
        if (!quirkWarned) {
            quirkWarned = true;
            LOG("quirk: pin 0x%02x is not routed as a microphone (the codec declares it as "
                "something else); enable the configuration default rewrite in CodecQuirks.cpp",
                quirkWatchPin);
        }
        return;
    }

    uint32_t control = 0;
    if (!sendVerb(codec->address, quirkWatchPin, hda::kVerbGetPinControl, 0, &control)) return;

    // The quirk writes what the HDA spec asks for, but some codecs come back with a
    // different value right after the write because the hardware keeps the low bits.
    // Guarding a value the codec will never hold means rewriting the pin on every tick,
    // so take what the codec actually kept the first time round and guard that instead.
    if (quirkLearnControl) {
        quirkLearnControl = false;
        quirkWatchControl = static_cast<uint8_t>(control & 0xFF);
        LOG("quirk: pin 0x%02x holds 0x%02x after the write, guarding that state",
            quirkWatchPin, quirkWatchControl);
    }

    if (static_cast<uint8_t>(control & 0xFF) == quirkWatchControl) return;

    LOG("quirk: pin 0x%02x control is 0x%02x instead of 0x%02x, restored",
        quirkWatchPin, control & 0xFF, quirkWatchControl);
    sendVerb(codec->address, quirkWatchPin, hda::kVerbSetPinControl, quirkWatchControl, nullptr);
}
