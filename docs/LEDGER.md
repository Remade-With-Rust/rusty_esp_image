# rusty_esp_image — ledger

Every number this package quotes lives here with the run that produced it.

## Correctness gates (host, 2026-09-01, I0)

| Gate | Result |
|---|---|
| `jpeg::probe` reads width, height, components and the progressive flag back from JPEGs encoded by `rusty_jpeg` 0.3 — baseline and progressive, RGB and grayscale, at 16×8, 160×120, 320×240 and 99×33 | pass, 16 images |
| `jpeg::probe` on hand-built headers (APP0 then SOF0 / SOF2), and rejection of non-JPEG, truncated, SOS-before-SOF and DNL (zero height) inputs | pass |
| `jpeg::find_eoi` trims trailing DMA padding to the EOI marker | pass |
| `ops` kernels against hand vectors: RGB565 pack/unpack extremes and round trip; BT.601 YUV points (gray, white, black, red, blue); YUYV → RGB888 / RGB565 / Gray8; 2× downscale gray and RGB565; crop; rotate 90° and 180° | pass |
| `FramePool`: acquire to exhaustion without blocking, commit, validated frame view, double-release refused, oversize commit refused | pass |
| `TestPattern`: deterministic across instances, marker row advances per frame, timestamps advance by `1/fps`, unsupported formats and small buffers refused | pass |
| `Sccb` over a fake I²C device: 8-bit and 16-bit register addressing, apply with delay steps reaching the caller's clock, probe on 1-byte (OV2640) and 2-byte (OV5640) product ids; the full OV2640 init table and OV5640 default table apply without error | pass |
| `sensor`: every product id round-trips; every descriptor agrees with its id; tables non-empty and bank-selected / 16-bit as expected | pass |
| `riscv32imac-unknown-none-elf` with `--no-default-features` and with `--features alloc` | compile |
| clippy `-D warnings`, all targets; `cargo fmt --check` | clean |

Unit tests: **17 pass**.

## Sizes

| Date | Quantity | Value | Method |
|---|---|---|---|
| 2026-09-01 | OV2640 register tables (7 tables) | **302 steps** | converter over esp32-camera `ov2640_settings.h` @ `202df95d7b1d`; terminators dropped |
| 2026-09-01 | OV5640 register tables (9 tables, incl. gamma and AWB) | **216 steps** (writes + delay steps) | converter over `ov5640_settings.h` @ same commit |

## J1 host half (2026-09-01)

`rusty_esp_image-esp` gained the Track A backend `idf::IdfCamera` (esp32-camera
behind `ImageSource`: init from a `CameraPins` + `Mode`, one copy per frame out
of the driver's PSRAM buffer, orientation control, deinit on drop) and the pin
maps `XIAO_ESP32S3_SENSE` and `AI_THINKER_ESP32_CAM`. It compiles only in an
ESP-IDF firmware build; the host gate (check, clippy, riscv32 both rungs) stays
green with the feature off.

**First Track A build (2026-09-01, this machine):** `IdfCamera` compiles for
`xtensa-esp32s3-espidf` against ESP-IDF v5.5.1 and esp32-camera **2.1.7**
(pulled by the IDF component manager, with `espressif/esp_jpeg` ^1.3.1 as its
dependency; pinned in the firmware's `components_esp32s3.lock`), through the
`esp_idf_sys::camera` bindings module. The union fields `pin_sccb_sda` /
`pin_sccb_scl` and `fb_count: usize` are as the bindings name them. Not run:
the sensor has not been powered yet.

## Not yet measured

- Kernel throughput per chip; the PIE ceiling probes (I5).

## The no-panic gate (host, 2026-09-02)

Every parser that takes bytes from a wire, a store or a bus must return an
error on bad input, never panic — the house rule made a test:
`tests/no_panic.rs` feeds each one random inputs from an LCG (the same corpus
on every machine) and mutations of a valid encoding (bit flips, overwrites,
truncation, extension, insertion, removal), under `catch_unwind` so a failure
names the parser and prints the input.

| covered | result |
|---|---|
| `jpeg::probe`, `find_eoi`, `is_jpeg` (40 000: marker-biased random bytes and mutations of a minimal baseline JPEG) | no finding |

## JPEG encoding on the chip: `jpeg::encode` over rusty_jpeg 0.4 (host, 2026-09-03)

`rusty_jpeg` 0.4 is `no_std` + `alloc` with a caller-owned output
(`SliceWriter`) and packed YUYV input, which is what a camera pipeline on a
chip needed; `jpeg::encode` (feature `jpeg`) is the family's use of it: a
raw frame (YUYV as delivered, RGB888/BGR888/RGBA8888, Gray8) into a buffer
the caller sized with `max_bytes`, a baseline JPEG with the standard tables
out.

| gate | result |
|---|---|
| `cargo test --workspace --features rusty_esp_image-core/jpeg` | **18 pass** (3 new: colour bars round-trip through the house decoder with a mean error of 7 at quality 85 — the bars are all hard edges; a YUYV gray ramp coded as delivered comes back with its luma; the refusals name their reason: `BufferTooSmall { needed: max_bytes }`, `InvalidGeometry`, `Unsupported` for planar) |
| `image-core --no-default-features --features jpeg` | riscv32imac, riscv32imafc and `xtensa-esp32s3-none-elf` (esp toolchain, `build-std=core,alloc`): pass |
| `cargo clippy`, `cargo deny` | clean |
| the probe's oracle (`real_jpegs_from_the_house_encoder`) on 0.4 | pass, unchanged |

## I1 on the board: frame rate, the driver's counters, and a starved pool (2026-09-06)

`firmware/xiao-s3-sense-idf-capture` on a Seeed XIAO ESP32-S3 Sense, Track A
(ESP-IDF v5.5.1, esp32-camera 2.x), QVGA JPEG at quality 12 out of PSRAM.
No network: the row's quantities are the camera's, and a radio would only add
a variable. The sensor answered as an OV3660 (this board ships either that or
an OV2640; the board record says so).

Method line: `board=xiao-esp32s3-sense geometry=320x240 format=jpeg quality=12
metric=in-process-us secs_per_arm=5 arms=6 warmup=3-frames-discarded
work=frames-and-bytes-counted null_floor=not-established`. One arm per cell,
no ABBA: this is a cost and behaviour table for a part with no twin, not an
A/B, and nothing here is a speed claim about anything but this camera at this
geometry.

Six arms: three pool sizes crossed with two consumers. A pool only runs dry
when something downstream is slower than the sensor, so the second consumer
sleeps 60 ms after each grab — longer than any frame period this sensor
produces — to make that happen rather than hope for it.

| `fb_count` | consumer | frames | fps | mean JPEG | `no_frame` | `empty_frames` | `too_small` |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | none | 70 | **13.882** | 3 719 B | 0 | 0 | 0 |
| 1 | 60 ms | 69 | 13.618 | 3 723 B | 0 | 0 | 0 |
| 2 | none | 139 | **27.764** | 3 718 B | 0 | 0 | 0 |
| 2 | 60 ms | 82 | 16.278 | 3 717 B | 0 | 0 | 0 |
| 3 | none | 139 | **27.764** | 3 716 B | 0 | 0 | 0 |
| 3 | 60 ms | 82 | 16.277 | 3 715 B | 0 | 0 | 0 |

### Three findings, and the third changes what a firmware should watch

**One buffer costs exactly half the frame rate.** 13.882 against 27.764 is a
factor of 2.000003 computed from the raw counts. With a single buffer the driver cannot fill the next frame
while the caller holds the current one, so it misses every second frame the
sensor produces. This is not a subtle penalty and it is invisible in any
counter.

**The third buffer buys nothing.** `fb_count` 2 and 3 measured 27.764 fps
both times, from 139 frames each, over 5 006 479 and 5 006 483 us — the two
elapsed times agree to 0.8 parts per million. Two buffers already decouple
the sensor from the consumer at this rate, so a streaming firmware should ask
for two and keep the third frame buffer's PSRAM. The generated projects
already pass 2 (`IdfCamera::init(&pins, &mode, 2)`); this is the measurement
that says they are right.

**Pool exhaustion does not appear in any counter.** Every arm reports
`no_frame` = `empty_frames` = `too_small` = 0, and `attempts` equals `frames`
in all six — 581 grabs, not one failure. `esp_camera_fb_get` **blocks** until
a buffer is ready rather than returning null, so a starved pool is never an
error on this driver. It is only ever a lower frame rate.

That is worth stating plainly because the row was written expecting the
opposite: **a firmware watching `no_frame` to detect a starved pool will
watch forever.** The signal is the rate. The counters earn their place by
proving the failures are absent — which is what makes the fps number mean
what it says — not by being the alarm.

The slow-consumer column confirms the mechanism from the other side. At
60 ms per frame a consumer cannot exceed 16.67 fps whatever the camera does;
`fb_count` 2 and 3 both measured 16.28, so the pool hands over as fast as the
consumer will take and the camera is no longer the limit. `fb_count` 1
measured 13.6, barely below its own 13.9 ceiling, because at 72 ms per frame
its own wait already hides a 60 ms sleep.

### The counters this needed, and why they were split

`CaptureStats` replaces a single public `empty_frames` field. The driver has
three distinct failures and they used to be one number, which made a starved
pool indistinguishable from a broken sensor:

- `no_frame` — `esp_camera_fb_get` returned null; nothing to hand over.
- `empty_frames` — a buffer arrived with zero length or a null pointer.
- `too_small` — the frame did not fit the caller's slot.

Plus `frames` and `bytes`, so a rate is derived from an exact count rather
than being the only thing measured. The frame slot is 96 KB against a
3.7 KB frame, so a non-zero `too_small` would mean something real.

### The oracle

The board's own frame count is a self-metric. `tools/decode-jpeg-dump.py`
reassembles frames from the serial dump and hands them to ffprobe and ffmpeg:

| frame | announced | arrived | SOI/EOI | ffprobe | ffmpeg |
|---|---:|---:|---|---|---|
| 0 (seq 10) | 3 721 | 3 721 | intact | mjpeg 320x240 yuvj422p | decoded, crc 0x5ddad35f |
| 1 (seq 11) | 3 734 | 3 734 | intact | mjpeg 320x240 yuvj422p | decoded, crc 0xab1d795f |
| 2 (seq 12) | 3 698 | 3 698 | intact | mjpeg 320x240 yuvj422p | decoded, crc 0xe76d99b9 |

3 of 3 survived every check. Both tools run because they answer different
questions: ffprobe reads a truncated frame's header happily, and only a full
decode catches a short buffer. The three checksums differ, so these are three
different pictures rather than one frame repeated — and the decoded image is
the room's ceiling fan, which is where the board was pointing.

Sequence numbers 10, 11, 12 are consecutive: no drops between them.

### What is not measured here

Frame rate over Wi-Fi, which is V1's row and needs an access point this bench
does not have. The number above is what the camera can produce, and it is the
ceiling any transport works under.

## Instruction counts: the cutter, the coded rows and the camera engine (host, 2026-12-26, revised 12-30)

One bench source, two exact counters: RV32IMAC instructions (the C6's ISA, in
an emulator) and x86-64 under callgrind, fat LTO, inside a marked region;
fixtures are built outside it, and an FNV of every output plus the work counts
is printed as the anchor and never moved. The DVP camera is an ESP32-S3 part,
whose compiler the counter does not run: RV32 stands in for it. Nothing here
is a time, and nothing ran on a board. Camera firmwares are built at `s`; the
sketch host is x86-64 at 3.

| instrument (main -> here) | s | z | 3 |
|---|---:|---:|---:|
| cutter: six QVGA pictures of 4 KB, zero padding, RV32 | 254,174 -> 91,749 | 260,601 -> 101,313 | 253,643 -> 90,859 |
| cutter: three VGA pictures of 32 KB | 610,231 -> 217,766 | 624,273 -> 231,937 | 607,133 -> 216,267 |
| cutter: small random pieces, `FF` padding, restarts, slot too small | 777,248 -> 443,256 | 790,551 -> 528,814 | 770,237 -> 449,206 |
| cutter: three QVGA pictures of 15 KB | 463,522 -> 146,148 | 473,878 -> 153,583 | 463,133 -> 145,262 |
| cutter: QVGA pictures that start off a word boundary of the ring | 332,156 -> 219,578 | 341,310 -> 239,890 | 330,060 -> 218,408 |
| camera task: poll every 2 ms, 40 pictures (`dvp.rs` over a model of the HAL) | 1,193,586 -> 515,953 | 1,213,365 -> 575,554 | 1,180,915 -> 504,705 |
| JPEG of YUYV and Gray8 | 26,025,539 -> 25,352,164 | 30,439,671 -> 29,615,367 | 23,485,124 -> 22,893,336 |
| JPEG of RGB, three qualities | 26,320,454 -> 24,698,672 | 33,713,019 -> 33,146,312 | 23,658,110 -> 22,506,139 |
| start of both sensors, bus model included | 69,862 -> 39,924 | 97,073 -> 72,598 | 62,009 -> 40,557 |

x86-64 at 3, main -> here: the cutter 167,717 -> 90,502, 364,283 -> 220,947,
466,972 -> 400,498 and 300,730 -> 144,747 (same order as above); the pattern
alone 2,153,288 -> 910,110; the pattern coded through this crate 17,604,902 ->
16,427,682; JPEG of YUYV and Gray8 16,809,089 -> 16,056,296; of RGB 16,687,088
-> 15,842,329; the start of both sensors 62,650 -> 39,652.

Going the wrong way, step by step (RV32 at `s` unless said; every row above is
still below main):

- Pictures that start off a word boundary: the one-pass copy cost them 7 %, its
  head 0.1 to 0.4 % and the padding test 0.9 %. The cutter now asks about the
  alignment before it copies: -4 % for them, up to +2.1 % for the aligned
  pictures an OV3660 sends in its 6,144-byte blocks.
- Small smooth pictures (2.4 KB, the camera engine's fixtures): the sleeping
  walk cost them 0.7 to 1.6 %, the stuffed pair inside the word loop 2.2 to
  3.9 % (3 % at level 3).
- The word loop by itself, before stuffed pairs stayed in it: QVGA +3 to +4 %
  at `z` and up to +5.7 % at 3.
- Padding in sixteens costs the stream with `FF` padding 0.6 to 1.0 %.
- The panic fix for a slot under two bytes: 0 to +0.3 % at `s`, not the "within
  135 instructions" its commit says.
- x86-64 at 3 (no x86-64 product runs the cutter): the first two cutter steps
  alone cost 10 to 15 %; the later ones more than pay it back.
- The page that polls every 1 ms paid 0.06 % at 3 for the clock change.

Wins by vein, each its own commit with its own counts:

- **Searching a byte at a time.** `FF` is looked for a word at a time; padding,
  which is zeros, sixteen bytes at a time.
- **Reading a run twice.** The run is stored as it is searched; its head and its
  last clean word are too.
- **Steps that change nothing.** A stuffed `FF 00` is one step of the cutter;
  the end-of-image walk sleeps through entropy-coded data; a word whose `FF`s
  are all stuffed is stored like any other and does not leave the word loop.
- **The camera engine's own overhead.** A poll does not call `start`; a grab
  reads the clock twice less (the timestamp is the reading taken a few
  instructions earlier).
- **What a hot path keeps in registers.** The word loop is a function of its
  own; a poll does not set up the frame a restart needs.
- One win alone: the bars of `TestPattern` as runs, -0.26 % of the sketch
  host's coded frame.

Kept, and not counted as wins:

- The sensor start: a register write builds its bytes once (69,862 -> 43,669),
  a table is written in one frame (-> 39,924). Those counts are over a bus that
  only hashes its bytes. On the chip each write waits for the I2C driver: an
  OV3660 start took 235 ms at 400 kHz; at 240 MHz the 13,605 and 2,220
  instructions saved are about 0.02 % and 0.004 % of that.
- `TestPattern` doubling itself down the frame: -26 % of the pattern alone,
  -0.09 % of a coded frame.
- The encoder's rows (a Gray8 row handed over whole; RGB to Y'CbCr in four
  products, checked for all 2^24 colours). They are 3 to 6 % of a coded frame,
  but only `encode_packed` and `encode_frame` have them, and their one caller,
  `rusty_esp_video-core`'s JPEG stage, runs in no firmware today. The sketch
  host calls the encoder directly and gains nothing from them.

### Bugs

- `Cutter::feed` panicked on a slot under two bytes. Fixed; test seen to panic.
- `ops::crop` of YUYV from an odd `x` swapped Cb and Cr and said `Ok`. Fixed to
  `InvalidGeometry`; test seen to fail.
- **Fixed 2026-12-30:** `jpeg::encode::max_bytes` said it always holds the
  JPEG. It did not: noise at quality 100 took 364,407 bytes (RGB888) and 393,478 (YUYV) of a
  QVGA frame against its 234,496, YUYV already 241,379 at quality 95, and a
  1x4000 picture passes it at quality 80. The encoder then answers
  `BufferTooSmall { needed }` with the size the caller already gave. It is now
  the coder's own bound for each block, so a caller that sizes a buffer with it
  allocates more than before. Test `max_bytes_holds_the_worst_picture`.
- **Fixed 2026-12-30:** the `jpeg` feature needs Rust 1.87 (`rusty_jpeg` says
  so) and the crate declared 1.85; it declares 1.87.
- **Fixed 2026-12-30:** `pie-s3` did not build for the ESP32-S3: the copy of a
  run called `rusty_esp_dsp-esp`'s `copy_until_ff`, which no release has. The
  copy is now `scan::copy_past_stuffed` on every target. The padding search
  stays behind `skip_no_ff` in such a build.

### Tried and not taken

- One clock reading for the whole piece in `grab` (stall watches and
  timestamp): camera task +0.2 % at `s`, awkward +1.9 %.
- The stall test in microseconds, to save a 64-bit division: 0 at every level;
  the compiler had done it.
- Skipping the chroma of odd rows and columns at 4:2:0: wrong. The encoder
  averages each 2x2 box, it does not pick a sample.
- `FrameSize::from_dimensions` as a match: -106 instructions a camera start
  (0.24 % at `s`); not worth a second copy of the size table.
- The slot fix as an early `continue`: +1.0 % of the camera task at `s`.
- The alignment asked through the two word views, one test instead of two: up
  to 5 % worse than asking the pointers (VGA 291,114 -> 301,753).
- The word loop one word a trip with stuffed pairs in it: VGA 302,221 against
  228,347 in fours.
- RGB to Y'CbCr in lanes the compiler can vectorise: x86-64 at 3 -2.9 % and
  -3.8 %, but x86-64 at `s` +14.3 % and +17.6 % and RV32 +0.5 to +0.65 %.
  Out of line it was slower than the scalar form at 3 as well.
- `FF` tested in sixteen bytes a trip: 111,341 -> 220,179 at `s` (QVGA); the
  wider loop is worth 1.5 % only on VGA at 3. Padding in 32-byte steps on top
  of it: -0.9 % on QVGA, +1.3 % where the padding is `FF`.
- Letting the end-of-image walk wait for the next header marker: +0.05 to
  +0.2 %; the test costs what the walk did.
