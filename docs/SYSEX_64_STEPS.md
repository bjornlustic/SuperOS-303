# SysEx at 64 steps (FRAM build)

The v1.2b FRAM build (`-DSUPEROS_FRAM`, env `combined-norom`, version
`1.0.0-beta-fram64+<commit>`) runs MAX_STEPS = 64 per section. The internal-flash
builds stay at 32. Same opcodes, same framing; every per-step array doubles, so
the blobs grow and the step arguments run 0..63. This is the reference for
host-side codecs. Sizes for the 32-step firmware are given in brackets.

All messages are `F0 7D <cmd> ... F7`. "Body" below is everything between F0
and F7, starting with 7D.

## Telling a 64-step 303 from a 32-step one

1. **The 0x11 pattern reply length (authoritative).** Body = 5 + packed + 1.
   64 steps: packed 124, body 130 (message 132 bytes). 32 steps: packed 69,
   body 75 (message 77). Raw size N from packed P: N + ceil(N/7) = P, so 124 ->
   108, 69 -> 60; MAX_STEPS = (N - 12) * 2 / 3 (108 -> 64, 60 -> 32).
2. The 0x21 config reply ends in the version string: `1.0.0-beta-fram64...`
   on this build, `1.0.0-beta-fram...` (no `64`) on the 32-step FRAM build.
3. 0x50 (below) exists only on this build and later; older firmware ignores it
   (no reply, no ack).

Decide from (1) and size every other blob from MAX_STEPS.

## 7-bit packing and checksum (unchanged)

Raw bytes are packed in chunks of 7: one MSB byte (bit b = bit 7 of raw byte b
of the chunk), then the 7 bytes with bit 7 cleared; the last chunk is shorter.
Packed length = N + ceil(N/7). `xor` = XOR of all N raw bytes, sent as
`<xor & 0x7F> <xor >> 7>`.

| Blob | raw 64 [32] | packed 64 [32] |
|---|---|---|
| pattern | 108 [60] | 124 [69] |
| probability table | 192 [96] | 220 [110] |
| filter-CV lane | 147 [75] | 168 [86] |
| poly (variation 3) | 227 [115] | 260 [132] |

## Pattern blob (108 bytes)

| Bytes | Field |
|---|---|
| 0..63 | `pitch[64]`, NOTE-event indexed (slot K = the K-th NOTE step in time order). bits 3:0 semitone 0..12 (12 = high C key), bits 5:4 octave 0..3, bit 6 accent, bit 7 slide; 0xFF = empty slot |
| 64..79 | `time[16]`, 2 bits per step, 4 steps per byte, step s at byte 64 + s/4, bits 2*(s%4): 0 REST, 1 NOTE, 2 TIE |
| 80 | bits 2:0 direction (0 fwd, 1 rev, 2 ping-pong, 3 random, 4 half-random, 5 brownian), bit 3 triplet, bits 5:4 time scale (0 normal, 1 half, 2 double) |
| 81 | scale mask, low 8 bits |
| 82 | bit 7 scale enabled, bits 3:0 scale mask high 4 bits (raw 0 = unset = all 12) |
| 83 | bit 0 A/B link (A section only) |
| 84..86 | stored chain (length + four 4-bit slots) |
| 87..88 | free |
| 89 | transpose, signed int8 -24..+24 |
| 90 | engine select, 0 |
| 91 | length 1..64 (1..48 in triplet mode). 0 = never written (empty slot) |
| 92..107 | `ratchet[16]`, 2 bits per step like time: 0 none, 2 = 2x, 3 = 3x |

[32 steps: pitch 0..31, time 32..39, metadata 40..51 with length at 51,
ratchet 52..59.] Steps 33..64 of a pattern migrated from a 32-step 303 are
REST with no pitch, ratchet, probability or filter CV; its length is unchanged.

## Probability table (192 bytes)

3 bytes per step, step s at 3s: b0 = accent level bits 3:0, slide level bits
7:4; b1 = down (-12) level bits 3:0, up level bits 7:4; b2 bit 0 = up is +24
(else +12). Levels 0 off, 1..13 (13 = always). All zero = unarmed.

## Filter-CV lane (147 bytes)

| Bytes 64 [32] | Field |
|---|---|
| 0..63 [0..31] | CV per step, 0 = unset (pattern default) |
| 64..127 [32..63] | keytrack per step, 0 = unset |
| 128..143 [64..71] | 2 bits per step: bit 0 enabled, bit 1 glide |
| 144 [72] | pattern default CV |
| 145 [73] | pattern default keytrack |
| 146 [74] | floor (0 reads as 54) |

## Poly blob, variation 3 (227 bytes)

| Bytes 64 [32] | Field |
|---|---|
| 0..191 [0..95] | 64 chords x 3 bytes: four 6-bit voices packed LSB first (0x3F = empty voice) |
| 192..207 [96..103] | time, 2 bits per step |
| 208..215 [104..107] | accent bit per chord |
| 216..223 [108..111] | slide bit per chord |
| 224 [112] | chord count |
| 225 [113] | direction |
| 226 [114] | length 1..64 |

## Messages whose size or range changed

| Cmd | Dir | Body | 64-step change |
|---|---|---|---|
| 0x10 | host -> 303 | `7D 10 <pat 0..15> [<var 0..2>]` | none (knob's group) |
| 0x11 | 303 -> host | `7D 11 <pat> <xor lo> <xor hi> <packed 124> <var>` | blob 108 / 124 |
| 0x12 | host -> 303 | `7D 12 <pat> <xor lo> <xor hi> <packed 124> [<var>]` | blob 108 / 124; length byte 1..64 or ack 2 |
| 0x13 | host -> 303 | `7D 13` | sixteen 0x11 (variation 1), 130-byte bodies |
| 0x15 | 303 -> host | `7D 15 <pat> <step 0..63> <group>` | step 0..63 |
| 0x16 | both | `7D 16 <pat> <step 0..63> <pitch & 7F> <pitch >> 7> <time> [<var>]` | step 0..63 (bits 5:0) |
| 0x18 | both | `7D 18 <pat> <len 1..64> [<var>]` | len 1..64; a triplet pattern clamps to 48 |
| 0x19 | host -> 303 | `7D 19 <pat> <step 0..63> <lock>` | step 0..63 |
| 0x25 | 303 -> host | `7D 25 <pat> <xor lo> <xor hi> <packed 260>` | blob 227 / 260 |
| 0x26 | host -> 303 | `7D 26 <pat> <xor lo> <xor hi> <packed 260>` | blob 227 / 260 |
| 0x27 | host -> 303 | `7D 27 <pat> <step 0..63> <v0> <v1> <v2> <v3> <time> <flags>` | step 0..63 |
| 0x28 | both | `7D 28 <pat> <step 0..63> <count 0/2/3>` | step 0..63 |
| 0x2B | both | `7D 2B <pat> <step 0..63> <b0 & 7F> <b1 & 7F> <b2 & 7F> <msbs>` | step 0..63 (bits 5:0; a host parser masking 0x1F reads steps 32..63 as 0..31) |
| 0x2C | host -> 303 | `7D 2C <pat>` | none |
| 0x2D | both | `7D 2D <pat> <xor lo> <xor hi> <packed 220>` | table 192 / 220 |
| 0x3A | host -> 303 | `7D 3A <pat>` | none |
| 0x3D | both | `7D 3D <pat> <xor lo> <xor hi> <packed 168>` | lane 147 / 168 |
| 0x3E | both | `7D 3E <pat> <step 0..63 or 7F> <cv> <kt> <flags>` | step 0..63 |
| 0x2E | host -> 303 | `7D 2E <pat> <lane> <density> <seed lo> <seed hi>` | acts within the pattern's length, up to 64 |

The inbound buffers (DIN and USB) hold the largest message, the 267-byte 0x26.
Slow transports should still pace bulk writes on the 0x14 ack.

## New: 0x50 / 0x51, read any group

0x10 / 0x2C / 0x3A answer for the group the knob is on. 0x50 reads a slot in
any group, from RAM if it is the knob's group (unsaved edits included), else
from the FRAM store (or a buffered unsaved edit for that slot).

Request: `F0 7D 50 <group 0..3> <pat 0..15> <what> F7`

| what | Data |
|---|---|
| 0 | variation 1 pattern (108) |
| 1 | variation 2 pattern (108) |
| 2 | variation 3: the mono pattern (108), or the poly blob (227) if that slot's variation 3 is poly |
| 3 | probability table (192) |
| 4 | filter-CV lane (147) |

Reply: `F0 7D 51 <group> <pat> <what> <xor lo> <xor hi> <packed raw> F7`. `what`
echoes the request, except a poly variation 3 answers `what = 5` with the
227-byte poly blob. The raw size follows from `what` (and MAX_STEPS). A bad
group, pat or what is answered `F0 7D 14 02 F7`. A never-written slot reads as a
pattern of length 0 (pitch all 0xFF, everything else 0); prob and filter CV
read as all zero (floor 54). The reply goes to whichever transport has sent
SysEx, like every other reply.

`pat` 0..15 is the slot in the group: 0..7 patterns 1..8 section A, 8..15 the
same patterns' section B. A whole backup is 4 groups x 16 slots x what 0..4 =
320 requests; pace them on the replies (the TX ring holds 512 bytes, about one
poly reply).

## Store migration on first boot (what a host sees)

The first boot of this firmware on a 303 that ran `1.0.0-beta-fram` (settings
signature `superOS-s32b`, or the older `superOS-s32a`) converts the FRAM store
in place before the panel comes up: every group, slot and variation, poly,
probability, filter CV, tracks and settings (MIDI channel, clock, thru,
var2/var3 channels, LED, SysEx enables). The 32-step store stays on the FRAM
untouched as a fallback; reflashing `1.0.0-beta-fram` finds it as it was. Edits
made on the 64-step firmware are not carried back. A blank or unrecognised
store formats.
