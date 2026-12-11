# patch_midi_lib.py -- pre-script: DIN MIDI parser resync in the Teensy framework's
# FortySevenEffects MIDI library.
#
# Without it, one byte lost on the DIN wire leaves the parser out of phase: a stray
# F7 opens a fake SysEx and every later F0 closes it. With it, a status byte ends
# any unfinished message (MIDI 1.0) and a stray EOX is dropped.
#
# Idempotent, in place, like patch_usb_core.py: safe on every build and self-heals
# after a framework update. Fails the build if the anchors are gone, so a library
# update can never silently drop the fix.
Import("env")
import os

fw = env.PioPlatform().get_package_dir("framework-arduinoteensy") or ""
path = os.path.join(fw, "libraries", "MIDI", "src", "MIDI.hpp")
MARK = "SuperOS local fix"

A1 = """    if (extracted == Undefined_FD)
        return (Settings::Use1ByteParsing) ? false : parse();

"""
B1 = A1 + """    // SuperOS local fix: a status byte (other than real-time, or the EOX that ends
    // a SysEx) ends any unfinished message, per MIDI 1.0 (tools/patch_midi_lib.py).
    if (mPendingMessageIndex != 0 && extracted >= 0x80 && extracted < Clock &&
        !(extracted == SystemExclusiveEnd &&
          (mPendingMessage[0] == SystemExclusiveStart || mPendingMessage[0] == SystemExclusiveEnd)))
        resetInput();

"""
A2 = """            case SystemExclusiveStart:
            case SystemExclusiveEnd:
                // The message can be any length"""
B2 = """            case SystemExclusiveEnd:
                // SuperOS local fix: an EOX with no SysEx open is stray; drop it.
                resetInput();
                return false;

            case SystemExclusiveStart:
                // The message can be any length"""

with open(path) as f:
    text = f.read()
if MARK not in text:
    if text.count(A1) != 1 or text.count(A2) != 1:
        raise SystemExit("patch_midi_lib: anchors not found in %s; port the resync fix by hand" % path)
    text = text.replace(A1, B1).replace(A2, B2)
    with open(path, "w") as f:
        f.write(text)
    print("patch_midi_lib: DIN parser resync applied to %s" % path)
