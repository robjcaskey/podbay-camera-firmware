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
| `QUIT` | none | Close the client connection |

The control endpoint accepts one line-oriented command per TCP connection:

| Command | Purpose |
| --- | --- |
| `PING` | Check the VCM/control endpoint |
| `FOCUS GET` | Read the current 0..1023 VCM position |
| `FOCUS STATUS` | Read target, estimated readback, settled state, remaining time, and generation |
| `FOCUS SET P` | Set an absolute host-bounded VCM position |
| `FOCUS STEP D` | Apply a signed host-bounded VCM step |
| `EXPOSURE GET` | Read coarse exposure lines and frame length |
| `EXPOSURE SET L` | Set coarse exposure lines and extend frame length when required |
| `EXPOSURE STEP D` | Apply a signed exposure-line step |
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
