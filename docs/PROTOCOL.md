# Camera service protocol

The copied camera service implements protocol version `26` on TCP port `5001`
and a line-oriented control endpoint on TCP port `5002`. This document records
only the interface required to keep existing clients compatible.

Send `VERSION\n` on port 5001. A compatible server replies:

```text
OK CUSTOM_CAMERA 26
```

Image commands and their binary responses include:

| Command | Response | Purpose |
| --- | --- | --- |
| `SENSOR GET` | text | Active physical crop, binning, and output dimensions |
| `SENSOR SET X Y W H B` | text, after transition | Select sensor crop and binning |
| `SENSOR PREVIEW` | text, after transition | Select the built-in preview geometry |
| `CAPTURE_CURRENT SEQ [SETTLE]` | `ORT1` | One packed RAW10 frame |
| `CAPTURE_THUMB SEQ X Y SETTLE W H` | `OTH1` | One little-endian gray16 thumbnail |
| `CAPTURE_COARSE SEQ W H [GRAY16\|RAW10]` | `OTH1` or `ORT1` | One coarse full-sensor thumbnail; omitted format defaults to GRAY16 |
| `CAPTURE_GLOBAL SEQ W H [GRAY16\|RAW10]` | `OTH1` or `ORT1` | One low-bandwidth full-field thumbnail using native 4x4 binning and 2x sensor scaling; omitted format defaults to GRAY16 |
| `STREAM_EYES SEQ LX LY RX RY W H [FRAMES [EVERY CW CH]]` | `ORE1`, optionally `OTH1` and `OTM1` | Paired RAW10 eye stream used by the existing tracker |
| `FRAME_META_CAPS` | text | Unleased: `OK FRAME_META_CAPS 1 EXPOSURE_LADDER 1` |
| `FRAME_META 1`, then `STREAM_EYES`, `STREAM_REGIONS` or `CAPTURE_CURRENT` | `OK FRAME_META 1`, then version-2 packets | Per-connection opt-in to 128-byte headers |
| `QUIT` | none | Close the client connection |

The control endpoint accepts one line-oriented command per TCP connection:

| Command | Purpose |
| --- | --- |
| `PING` | Check the VCM/control endpoint |
| `FOCUS GET` | Read the current 0..1023 VCM position |
| `FOCUS STATUS` | Read target, estimated readback, settled state, remaining time, and generation |
| `FOCUS SET P` | Set an absolute host-bounded VCM position |
| `FOCUS STEP D` | Apply a signed host-bounded VCM step |
| `EXPOSURE GET` | Read coarse exposure lines and frame length (ladder mode adds `REAL_LINES` and `REAL_GAIN`) |
| `EXPOSURE SET L [G]` | Set coarse exposure lines and extend frame length when required; optional analogue gain code `G` |
| `EXPOSURE STEP D [G]` | Apply a signed exposure-line step; optional analogue gain code `G` |
| `EXPOSURE_MODE LADDER\|DIRECT` | Opt into or out of the gain ladder for the current lease |
| `ROI SET LX LY RX RY W H` | Set absolute left/right eye regions used by the host tracking loop |

Focus commands expose the actuator control surface used by a host autofocus
loop; the camera service does not claim to implement an autofocus algorithm.
Mutating focus and eye ROI is disabled while the sensor is in binned
acquisition mode.

Binary image packets begin with a 64-byte little-endian header:

```text
0x00  char[4] magic: ORT1, OTH1, ORE1, or OTM1
0x04  u16     packet version (1)
0x06  u16     header bytes (64)
0x08  u32/i32 status, or 1-based eye region id for ORE1
0x0c  u32     format (1=packed RAW10 LE40, 3=gray16, 4=telemetry)
0x10  u64     sequence
0x18  u64     timestamp_ns
0x20  u32     sensor_x
0x24  u32     sensor_y
0x28  u32     width
0x2c  u32     height
0x30  u32     stride
0x34  u32     payload_bytes
0x38  u32     pixel format / bit depth
0x3c  u32     settle or plane count
```

The web proof client runs on the user's computer and connects to this TCP
service on the camera. It checks the version before every capture and uses
`SENSOR GET` plus `CAPTURE_THUMB`; it does not alter camera geometry. The full
eye tracker remains compatible because the copied server retains the unchanged
`STREAM_EYES` and `ORE1` implementation.

`CAPTURE_GLOBAL` covers the complete 8000x6000 photosite array while emitting
only 1000x750 RAW10 over CSI/DMA. `GRAY16` phase-safely averages 2x2 Bayer
cells into the requested dimensions (up to 1000x750); dimensions above 500x375
are compatibility resampling and do not contain additional sensor detail.
`RAW10` returns packed LE40 Bayer data in an `ORT1` packet. A native
1000x750 RAW10 request preserves the scaled-sensor payload sample-for-sample;
smaller requests select proportional 2x2 source cells without mixing CFA
phases. RAW10 widths must be divisible by four and heights must be even.
The temporary 4x4 mode converts the currently active fine-stream exposure
through the two modes' line lengths, preserving physical integration time and
analog gain before restoring that same fine exposure. It does not substitute a
fixed preview exposure.

## Opt-in live region transactions, extension version 1

The base protocol stays at 26. `REGION_CAPS` on the data port returns
`OK REGION_CAPS 1`. Existing `STREAM_EYES` sessions remain paired and emit no
new packet types. Opt in with this exact 15-field line:

```text
STREAM_REGIONS 1 SESSION SEQ MASK LX LY RX RY W H FRAMES EVERY CW CH
```

`SESSION` is a nonzero u64, strictly increasing across sessions during this
service process's lifetime (a host Unix-nanosecond session token is suitable).
`MASK` is 1 for left, 2 for right, or 3 for both. Zero is rejected. The initial
applied generation is zero. The remaining arguments retain `STREAM_EYES`
semantics; use `0 0 0` for disabled context. Coordinates are absolute native
photosites. Inactive coordinates are remembered but neither validated nor
cropped nor transmitted. Reintroducing an eye requires a later valid request.

On the control port, enqueue one atomic band/membership/ROI transaction:

```text
REGION SET 1 SESSION GEN X Y MASK LX LY RX RY W H
OK REGION QUEUED SESSION GEN
```

The response acknowledges queuing only. A stale session, non-increasing
generation, outstanding pending transaction, invalid active rectangle, or
invalid band returns `ERR ...`. Request storage is bounded to one pending
transaction. Session retirement clears pending work. The control line is at
most 512 bytes, with a two-second input deadline. Legacy `ROI SET` is rejected
during an opted-in session. Focus stays available. Exposure group-hold writes
are serialized with region application.

Only aligned origin changes of the current same-size native 1x1 band are
permitted. Its dimensions and receiver graph remain resident. The stream owner
commits sensor origin under group hold between delivered source sets, verifies
the register state, drains at most two queued buffers and consumes the existing
two settling exposures. It then publishes the new band and active membership
together. A failed transition attempts the previous origin, closes the stream
without an applied acknowledgement, and terminates the service if rollback
also fails. This path never silently rebuilds the sensor graph or rewrites
focus, gain, or exposure registers. Applied geometry is retained in both the
shared mode and base configuration after stream exit or a later write error.

Each opted-in source set starts with `ORG1`, then optional `OTH1`, then exactly
the active `ORE1` packets in ascending eye-ID order. `ORG1` uses the standard
64-byte header: version 1, status 0, format 4, sequence/timestamp shared by the
following eye/context packets, band origin and physical dimensions, stride 0,
payload size 48, pixel format and settle 0. Its little-endian payload is:

| Byte offset | Type | Meaning |
| --- | --- | --- |
| 0 | u64 | Session |
| 8 | u64 | Applied generation (unchanged between transactions) |
| 16 | u32 | Active eye mask |
| 20, 24 | u32 each | Absolute left x, y |
| 28, 32 | u32 each | Absolute right x, y |
| 36, 40 | u32 each | Eye width, height |
| 44 | u32 | Transition buffers discarded since previous delivered set (0–4) |

Sequence increments include explicitly discarded transition buffers, so the
next source-set delta is `1 + discarded`. They cannot account for exposures
the receiver never enqueued. Timestamps preserve the existing camera service
clock: wall-clock nanoseconds sampled after acquisition/extraction, not sensor
hardware exposure timestamps. No reconnect or sequence reset occurs for a
successful transaction. `ORG1` associates delivered pixels with a
register-attested origin after the retained settling policy. Register readback
does not independently attest which origin produced a queued DMA buffer:
same-size old-origin frames have the same dimensions and pixel format. The
two-frame settling rule therefore remains a hardware-tested assumption to
recheck for this extension, not a measured physical exposure boundary or a
zero-frame-loss claim.

## Frame metadata, packet version 2

A client opts in per data connection: send `FRAME_META 1`, wait for
`OK FRAME_META 1`, then send one of `STREAM_EYES`, `STREAM_REGIONS` or
`CAPTURE_CURRENT`. Any other command after the opt-in gets
`ERR FRAME_META applies to STREAM_EYES, STREAM_REGIONS and CAPTURE_CURRENT`.
`FRAME_META_CAPS` (unleased, like `REGION_CAPS`) advertises the extension.
Without the opt-in every packet stays byte-identical version 1 (64 bytes).
`OTM1` telemetry stays version 1 on an opted-in connection; `ORT1`, `ORG1`,
`OTH1` and `ORE1` become version 2. There is no checksum.

Version 2 keeps bytes 0x00..0x3F unchanged except packet version (2) and
header bytes (128), and adds, little-endian:

```text
0x40  u32  flags (below)
0x44  u32  exposure_counter: bumped by every EXPOSURE SET/STEP and by every
           geometry retune that writes a different exposure
0x48  u16  exposure_lines in effect for this frame
0x4a  u16  frame_length in effect (the sensor uses max(frame_length, lines + 48))
0x4c  u16  analogue gain code (SMIA 0x0204)
0x4e  u16  digital gain (0x020E, 0x0100 = 1x)
0x50  u32  line_time_ns
0x54  u32  sensor frame count (0x0005 extended over its 1..254 wrap)
0x58  u64  exposure_start_ns of the packet's first row (worked out, below)
0x60  u16  focus readback (VCM registers 0x03/0x04)
0x62  u16  focus target
0x64  u32  focus command counter; bit 31 = settled
0x68  u16  black level (0x0008 DATA_PEDESTAL)
0x6a  u16  CFA phase of the packet's first pixel, relative to the read-out
           window origin: low byte (sensor_x - window_x) % 4, high byte
           (sensor_y - window_y) % 4
0x6c  u32  region generation
0x70  u32  readout: binning | scale << 8 | resolution << 16
0x74  u16  correction state: bit0 0x0B04 BLC, bit1 0x0B05 mapped couplet,
           bit2 0x0B06 single defect, bit3 0x0B08 dynamic couplet
0x76  u16  ladder equivalent lines (0 when the ladder is off)
0x78  8 bytes reserved, zero
```

Flags: bit 0 exposure from sensor, 1 frame length from sensor, 2 analogue
gain from sensor, 3 digital gain from sensor, 4 line time from sensor,
5 frame counter from hardware, 6 exposure start from sensor, 7 focus from
VCM, 8 black level from sensor, 9 correction state from sensor, 16 ladder
active, 17 exposure change pending (this frame may still carry the previous
exposure). Clear "from sensor" bits mean the value is worked out by the
service. On the PW203 today the flags read 0x3A8: digital gain, black level
and correction state are read from the sensor at each mode change, the frame
counter is read per buffer, and focus is read back from the VCM; exposure,
frame length, gain and exposure start are worked out.

Register names and addresses follow the SMIA/CCS definitions in
`drivers/media/i2c/smiapp/smiapp-reg-defs.h` of the infinity6c kernel tree
(OpenIPC linux, commit d17f67f1). Values read on the camera (read-only):
pedestal 0x0008 = 64, pixel order 0x0006 = 1 (RGGB), digital gain 0x020E =
0x0100, digital gain limits 0x0100..0xFFFF, correction registers
0x0B04/05/06/08 = 1/1/1/0 (state 0x7), analogue gain limits 0..1008 step 1,
coarse integration minimum 1, maximum margin 0x1006 = 48 lines, external
clock 24 MHz. The service reads these registers and never writes black
level or correction state.

### Where the values come from

Embedded data is not available. The sensor's frame format descriptors
(0x0040..) list 2 embedded rows ahead of the image, but the VIF buffer is
exactly stride x height (5760000 = 10000 x 576 in 1x1, 3840000 = 2560 x 1500
in 4x4), so the rows do not reach memory. The MI_SYS buffer info carries no
usable timestamp (offset 0 is zero) and its sequence at offset 0x14 counts
delivered buffers, not sensor frames.

The "in effect" values are therefore worked out from the frame counter
(0x0005, which counts 1..254 and wraps 254 -> 1) and a latch measured on the
camera: an exposure released under group hold (0x0104) first shows in the
frame 3 counts after the counter read right after the release. Releases late
in a frame latched one frame later; the service now defers a release that
would fall in the last 2 ms of the band readout (band height x line time
after a prompt dequeue) until the counter advances. Measured on 60
random-phase steps between 650 and 1000 lines (STREAM_EYES 256x128 crops,
brightness ratio 1.52 per step): 60/60 stamps matched the pixels. A buffer
whose dequeue had to wait is "fresh" and takes the counter value at dequeue;
a buffer that was already queued is taken as one frame earlier.

Line time, measured from frame intervals: 34.049 us in 1x1 (median of 1446
intervals at frame length 700), 7.258 us in 4x4 (100 frames at frame length
15661). With 1000 lines at frame length 1001, frames ran 35.65 ms: the sensor
extends the frame to lines + 48, and the stamped frame length is that value.

`exposure_start_ns` is worked out: dequeue wall time, less the frames the
buffer waited, less the band readout (height x line time), less the exposure
lines x line time; each crop adds its row offset x line time. It is an
estimate on the camera's wall clock, not a hardware timestamp.

Black level: frames at 1 line and gain 0 average 64.002 codes over the 1x1
band; signal above 64 against exposure lines is linear with an intercept of
about 0.2 codes. At gain 994 and 1008 the 1-line mean rises to 64.21 and
64.47.

CFA: the sensor is quad Bayer, and the mosaic restarts at the read-out
window origin, not at absolute sensor row 0. Relative to the window origin
the 2x2 same-colour blocks by (y % 4, x % 4) are R at (0-1, 0-1), G at
(0-1, 2-3) and (2-3, 0-1), B at (2-3, 2-3), matching 0x0006 = 1. Measured
at 2800 lines, gain 994, same static scene: over a full 8000x6000 capture
stitched from windows at y = 0, 576, ..., 5424 (all multiples of 4) the two
G sites agree to 1 % across bright tiles; a window at y = 3250 (2 rows off
that grid) also starts on red rows (site means above black 18.6 R, 15.9 and
16.3 G, 4.6 B by window-relative position), where absolute phase would put
red on its rows 2-3. Eye and region crops take their phase from their
offset inside the window.

### Analogue gain argument

`EXPOSURE SET L G` and `EXPOSURE STEP D G` write the gain code under the same
group hold as the lines, clamped to 0..1008, bump the exposure counter, and
reply `OK EXPOSURE L FRAME_LENGTH F GAIN G` with the clamped code. Without
`G` the reply and behaviour are unchanged and the gain read back stays.

### GAIN

Measured on the PW203 on 2026-12-13 with a static, dark evening room (no
uniform target): 1x1 band at origin 0,2712, columns 1000..6999, 10 frames per
setting at 20000 lines (0.68 s) and 10 dark frames at 1 line, per gain code.
Signal is the mean above the 1-line black; the photon transfer slope K is
the fit of temporal variance against mean (var = rn^2 + K x mean) per quad
site, unclipped pixels only.

| code | 1024/(1024-code) | measured signal ratio | K green (codes/e) | read noise (codes) | read noise (e) | e at full scale (959 codes) |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | 1.00 | 1.00 | 0.150 | 0.72 | 4.8 | 6400 |
| 256 | 1.33 | 1.34 | 0.167 | 0.82 | 4.9 | 5740 |
| 512 | 2.00 | 1.98 | 0.245 | 1.03 | 4.2 | 3920 |
| 768 | 4.00 | 3.98 | 0.479 | 1.62 | 3.4 | 2000 |
| 896 | 8.00 | 7.98 | 0.775 | 2.78 | 3.6 | 1240 |
| 960 | 16.0 | 15.99 | 1.93 | 5.17 | 2.7 | 496 |
| 994 | 34.1 | 33.63 | 7.24 | 10.51 | 1.45 | 133 |
| 1008 | 64.0 | 62.22 | 12.7 | 19.06 | 1.50 | 76 |

The signal follows 1024/(1024-code) within 1.5 % up to code 994 and 2.8 % at
1008. At code 994 K is 7.5 (Gr), 7.0 (Gb), 6.6 (R) and 5.7 (B) codes/e; the
corpus value GAIN_REAL=5.9 (Stargate frames/slice/fanout.env) sits inside
that spread, and RN_REAL=8.5..11 codes brackets the measured 10.5. K does not
scale with the gain law across the range (K / law is about 0.12 for codes
256..960 and about 0.20 for 994 and 1008); the cause is not known, so the
electron figures at 994 and above carry that uncertainty. The low-gain rows
rest on 3..30 codes of signal. The clip point is 1023 codes; full well was
not reached in this scene, so the "e at full scale" column is the 10-bit
range divided by K, not a full-well measurement.

Maximum usable gain: 994. Read noise in electrons stops improving above it
(1.45 e at 994, 1.50 e at 1008) while the range halves.

### Gain ladder

`EXPOSURE_MODE LADDER` (control port, current lease only; a new lease always
starts `DIRECT`) makes `EXPOSURE SET/STEP` values "equivalent lines" at the
reference gain code 994. For a request R the service takes
L = min(R x gain(994) / gain(G_min), B), picks the lowest gain code G with
L x gain(G) >= R x gain(994) (G between G_min and 994), then re-rounds L so
L x gain(G) is closest to R x gain(994); once G reaches 994, L exceeds B.
Both registers go under one group hold with frame length max(base, L + 48). Replies echo both:
`OK EXPOSURE R FRAME_LENGTH F REAL_LINES L REAL_GAIN G`; an explicit gain
argument is refused in ladder mode. Version-2 packets stamp the real L and G,
set flag bit 16 and carry R at 0x76.

B = 1400 lines and G_min = code 0 are UNSOURCED choices. At 34.049 us per
line B is 47.7 ms of exposure (motion blur budget) and a frame length of at
least 1448 lines, about 20.3 fps, against about 42 fps at today's frame
length 700. Examples measured on the camera: R = 650 -> L 1387, G 960;
R = 20 -> L 683, G 0; R = 5000 -> L 5000, G 994.

### Known limitation

A `SENSOR SET` after an exposure change that altered the frame length is
handled as a geometry retune, and `Sensor::prepare_geometry_live` writes the
mode's base exposure, frame length and gain (`camera-service/src/main.rs`,
the 0x0202/0x0340/0x0204 writes in `prepare_geometry_live`; present since
`5508096`). The control thread keeps its own value, so `EXPOSURE GET` can
disagree with the sensor afterwards. Version-2 stamps follow the sensor and
the retune bumps the exposure counter.

## Pending hardware validation procedure

This is a proposed test sequence, not a record of tests already performed.
Run only after explicitly scheduling an isolated camera-service trial. Record
the service build identity, current sensor mode, focus status, exposure/frame
length, test session, source packets and control-send/queue/applied times.
Keep any evidence under `/mnt/bulk_data/buttercup-eye-tracking`, outside this
source repository.

1. On a static textured target, independently capture settled references for
   two aligned, overlapping origins of the same native band. Select eye-sized
   rectangles with distinct vertical landmarks; constant or repetitive image
   content cannot distinguish a mislabeled old-origin exposure.
2. Start one opted-in connection and acquire a paired baseline. Alternate
   between the two origins for a bounded set of moves, awaiting applied
   metadata after every queued request. Compare each first delivered crop to
   both independently settled references using phase-preserving RAW10 data.
   An origin assertion based only on packet coordinates is insufficient.
3. Repeat the move while evicting one eye whose remembered rectangle is outside
   the new band. Require only the surviving eye ID, then restore the old band
   and both-eye membership in one later generation. Repeat with opposite eye
   membership. A retained last image must not become a new eye observation.
4. Require stable session/connection identity, increasing source timestamps,
   sequence delta `1 + discarded`, matching source keys on every associated
   context/eye packet, and unchanging geometry within an applied generation.
   Count delivered sets separately from discarded buffers. Report queue-to-
   application time and last-old-to-first-new arrival gap independently.
5. Repeat at nominal and representative longer allowed integration times.
   Budget the remaining old exposure, two settling acquisitions, one first
   usable exposure, and measured command/write overhead. Enqueued buffers
   usually drain without an exposure wait, but that is not a timing guarantee.
   A fixed one-second deadline cannot establish correct long-exposure behavior.
   Use one bounded, generation-specific allowance; retain missing-active-eye
   and ordinary-stream cadence checks outside it.
6. Read focus status and exposure before and after moves; require unchanged
   targets and physical integration settings. Exercise duplicate generation,
   retired session, invalid active rectangle and busy requests; none may
   produce an applied generation. Close the data connection after queueing and
   after application, then reconcile `SENSOR GET` and valid membership before
   restarting. A queued reply alone never establishes the final applied band.

I2C/receiver failure injection remains a separate recoverable-hardware gate.
Software-injected rollback tests establish control flow only; do not induce a
device fault by arbitrary register writes or by unloading a live provider.

Hardware-independent service tests require no vendor link libraries:

```sh
CARGO_TARGET_DIR=/path/outside/repository cargo test --offline --manifest-path camera-service/Cargo.toml
```

## Standard-port sessions and priority leases (session extension 1)

Coordination and data share TCP 5001. The former dedicated demand/presence port
5003 is removed. `SESSION_CAPS` advertises session version and motion limits;
`SESSION 1` starts a persistent `podbay.event.v1` JSONL session. See
[CLIENT_SESSIONS.md](CLIENT_SESSIONS.md) for ownership and handover semantics.

`REQUEST <u16>` queues a numeric priority (higher first, FIFO among equals).
`RELEASE` withdraws the request. An idle session causes no sensor reads. A
`lease_granted` event provides session, epoch and unpredictable credential;
revocation closes all bound data/control sockets, invalidates the credential,
and retains the displaced request in the priority queue. New grants follow
hardware quiescence. A grant does not select a sensor mode.

Only the current owner can request `MODE none|presence|smart-roi` and
`MOTION ON|OFF`. Mode events contain effective/applied mode, generation,
applied_generation, motion_enabled and fault. Hardware use requires matching
applied generation and no fault. Every capture/control socket first sends
`LEASE <session> <epoch> <credential>` and waits for `OK LEASE`. This includes
administrative `SHUTDOWN`. Metadata VERSION/SESSION_CAPS/REGION_CAPS remain
unleased. The actuator port remains 5002 and uses the same credential.

Motion can be enabled only in an applied configuration within the advertised
limits: 128x96 minimum, 3,000,000 output pixels maximum, known rate at most 15fps,
and 45,000,000 output pixels/second maximum. An active motion gate rejects
incompatible MODE and SENSOR SET/PREVIEW transitions and transient scan/coarse
retunes. Standby is always allowed. Revocation clears the gate. The proven
presence preset is full-field native 2000x1500, 4x4 binning, with working analogue
gain and physical integration preserved. Camera-side processing only compares
64x48 sparse Bayer-cell averages about once per second. Sensor streaming rate
is separate from comparison rate.

Motion JSONL events retain the historical event name `presence`, but only carry
scene_change, generation, sequence, sensor_timestamp_ns and bounded validity.
They never assert person/seat occupancy. Missing/non-advancing frames are unknown;
a still person may produce scene_change=absent. Comparison resets retain the
stream's monotonically increasing sequence.

Authenticated native image commands work in the currently applied geometry:

- `SNAPSHOT sequence width height`: one OTH1 gray16 packet.
- `FEED sequence width height frames interval_ms`: 1..60 OTH1 packets, successive
  sequence numbers, 200..2000ms interval. A client can cancel by closing its socket.

Output must fit the source and contain at most 307200 pixels. Payloads contain
10-bit native-derived Bayer-cell averages in little-endian u16 containers, with
camera acquisition-clock timestamps (not verified hardware exposure timestamps).
No JPEG or sensor retune occurs. Motion comparison
continues during feeds; lease revocation interrupts both the feed and its wait.

The external host provider runs MediaPipe after motion opens the gate, continues
fresh inference while following a person even without motion, and returns to
motion-only operation after repeated unknown results. No-detection is unknown,
not assumed absence. The host applies exposure normalization to an inference
copy; native transport is unchanged. Sensor crop zoom and focus control share
the ordinary authenticated client API. Host UPC ownership is still required
whenever a local Throne runtime exists.

Sensor-rate admission uses the higher of the nominal rate and the fastest of
consecutive source-frame intervals measured during activation/reconfiguration.
Mode events expose this conservative bound as `sensor.fps_bound`. Exposure
changes update the bound using their frame-length ratio. Motion enablement
serializes with control transactions. While motion is enabled, sensor readout
timing changes require disabling it first; exposure changes cannot shorten the
frame period. `MODE none` clears the motion gate as well as stopping reads.
