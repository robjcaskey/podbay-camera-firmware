# Unified client sessions and priority leases

The protocol uses the standard data endpoint, TCP 5001. There is no
separate presence endpoint. Camera client priority is independent of sensor
mode and application identity. A presence provider ordinarily requests priority
10; an interactive tracking client ordinarily requests 100. Arbitrary unsigned
16-bit priorities are supported, with higher numbers first and FIFO ordering
among equal priorities.

A connection beginning with `SESSION 1` becomes a JSONL coordination session.
It initially owns nothing and causes no sensor reads. `REQUEST <priority>` enters
the control queue; `RELEASE` withdraws it without closing the session. Closing a
session also withdraws its request. Preemption keeps the displaced request in
the queue so it can regain control later. Equal-priority clients do not preempt
each other.

A `lease_revoked` event invalidates the previous credential immediately. Bound
capture/control sockets are closed. A new `lease_granted` event is sent only at
a hardware quiescence boundary, after previously admitted operations finish.
The grant includes the session ID, a monotonically increasing lease epoch and
an unpredictable credential. Every capture or control connection must first
send `LEASE <session> <epoch> <credential>` and receive `OK LEASE`. Old credentials
cannot authorize another command, including after the original client regains
control. Discovery/version queries are permitted without a lease.

Only the current lease holder can issue `MODE none|presence|smart-roi` through
its coordination session. Priority does not automatically choose a sensor mode.
A client regaining control explicitly requests its desired mode and waits for
the matching applied generation before using the sensor. No queued owner means
no sensor reads. Losing ownership invalidates cached comparisons and applied
client settings; clients restore required settings after regaining control.

Presence clients use the same authenticated capture and actuator commands as
tracking clients. Low-resolution RAW-derived gray16 snapshots/feeds are suitable
for host MediaPipe. Zoom is an explicit sensor crop; autofocus is a bounded
client-side loop using focus control and fresh frames. JPEG is unnecessary.
The pre-existing actuator endpoint (5002) uses the same lease credential. It is
not a separate presence API.

Host cooperation and camera enforcement serve different roles. Both clients
discover the local Throne/UPC runtime and announce the existing three-second
handover intent there. Metadata/coordination sessions may queue camera priority
before obtaining the local camera lock; sensor operations require both the host
lock (when that runtime exists) and a live camera-issued lease. This lets waiting
interactive clients already be visible to the camera arbiter at release time.
If a local runtime exists but is invalid/stale, clients refuse uncoordinated
camera operation. A missing local runtime permits standalone camera arbitration.

The external Podbay provider owns Podbay networking, MediaPipe, zoom and
client autofocus. Throne core retains device-independent publication, discovery
and continuity policy. Buttercup keeps its mandatory socket boundary and fresh
source-evidence publication while tracking; it does not run a duplicate idle
presence detector.

Validation includes loopback protocol tests and real-camera checks for queued
preemption, stream cancellation, stale capture/control credential rejection,
mode requests after regain, no-sensor idle, MediaPipe inference from native
snapshots/feeds, zoom/focus control, and cooperative Buttercup handover. Deployment validation is recorded separately; a successful host fixture does not
establish real camera behavior.

## Motion gate and host presence

The camera only reports motion/scene change. The external provider runs MediaPipe
on the host after the motion gate opens. Lack of motion is never translated
into an absent person, and user location must not be assumed during validation.
Once following a person, the provider must continue obtaining fresh evidence
until its host-side policy can return to gated operation; cached detections
remain bounded by their original source age.

Motion enablement is lease-scoped and must pass an explicit advertised capture
budget: at least 128x96, at most 3,000,000 output pixels, at most 15 fps, and at
most 45,000,000 output pixels/second. Unknown frame rate is not admissible. The
proven full-field 2000x1500/10fps binned mode fits. Enabling motion in an
incompatible applied mode is rejected. Changing to incompatible geometry or
frame rate while motion is enabled is rejected; this applies to every capture
configuration path, not only the top-level MODE command. Standby remains allowed.
Revocation disables the outgoing lease's motion gate before granting control
to the next client. The budget does not depend on client priority or identity.

Sensor-rate admission uses the higher of the nominal rate and the fastest of
consecutive source-frame intervals measured during activation/reconfiguration.
Mode events expose this conservative bound as `sensor.fps_bound`. Exposure
changes update the bound using their frame-length ratio. Motion enablement
serializes with control transactions. While motion is enabled, sensor readout
timing changes require disabling it first; exposure changes cannot shorten the
frame period. `MODE none` clears the motion gate as well as stopping reads.

Presence activation drains queued frames and measures delivered cadence. If the
nominal 10 fps setting delivers faster frames, it lengthens the physical sensor
frame period while preserving integration and gain, then remeasures. Readiness
requires a measured bound of at most 10 fps; the general motion admission ceiling
remains 15 fps. This bounds sensor work, not just motion-comparison frequency.

The historical wire name `sensor_timestamp_ns` describes the camera acquisition
clock in this implementation, not a verified hardware exposure timestamp.
Queued frames are discarded before fresh snapshots and motion comparisons.

## Deployment validation (2026-10-03)

The deployed camera passed native snapshot/feed, binned crop/focus, incompatible
mode rejection in both directions, stale-credential fencing on both ports,
priority/FIFO handover, interrupted feed, and idle standby checks. Feed preemption
completed in 0.389 seconds in that run. Native payload values remained within
0..1023. Host MediaPipe produced fresh person observations through the external
provider; this validates the pipeline, not accuracy against labeled occupancy.
The optional host autofocus search is disabled by default and has not received
separate live accuracy validation. Camera deployment is RAM-only; a camera reboot
restores stock firmware.

After the final cadence correction, two real Buttercup clients also passed the
queued handover check: presence → standby → smart-roi → standby → smart-roi →
standby → presence, with no background resumption between interactive clients.
The first client acquired in 1483 ms; the second acquired in 3022 ms including
its wait for the first client's deliberate hold.
