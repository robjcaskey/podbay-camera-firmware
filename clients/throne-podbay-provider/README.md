# External Podbay presence client

Build outside the source tree with `CARGO_TARGET_DIR=/path/outside/repo cargo build
--release --manifest-path clients/throne-podbay-provider/Cargo.toml`.
Run `throne-podbay-provider 192.168.88.10:5001 podbay-network-camera`.
This requires the unified session firmware; it does not use the retired port 5003.

The provider is independently built Rust code depending only on serde_json.
It uses the installed, camera-independent `throne-control-client` and
`throne-vision-worker` executables through bounded stdio protocols. It never
imports a Throne checkout or adds Podbay parsing to Throne core. Override their
paths with PODBAY_CONTROL_EXEC and PODBAY_VISION_EXEC.

Throne selects it with PRESENCE_PROVIDER_EXEC and a JSON PRESENCE_PROVIDER_ARGS
array. The provider requests camera priority 10, discovers UPC through the generic
helper, waits for both leases, explicitly selects presence mode, and enables the
camera motion gate. Buttercup ordinarily requests priority 100. Camera events
trigger processing; heartbeat timers do not poll for or renew presence evidence.

Quiet motion-only operation never starts MediaPipe. Motion opens host inference
from native 500x375 gray10 snapshots. Detected people continue to receive fresh
inference while still; three missing detections return to motion gating and are
reported unknown, not absent. Startup/handover clears tracking. A revoked remote
lease or invalid local ownership prevents further captures/publication. The
helper acknowledges a requested three-second handover before asking this client
to yield. Capture stops before the host lock is released.

Host configuration:

- MEDIAPIPE_POSE_LIBRARY / MEDIAPIPE_POSE_MODEL: installed MediaPipe assets.
- MEDIAPIPE_SEAT_ROI: normalized operator region (left,top,right,bottom).
- PODBAY_SEAT_CONFIRMED=true: allow seat occupancy from that configured region.
  Otherwise seat evidence remains unknown; person detection is still published.
- PODBAY_PRESENCE_CROP=x,y,width,height: optional physical crop at 4x4 binning.
- PODBAY_PRESENCE_FOCUS=0..1023: optional lens position restored after each grant.
- PODBAY_PRESENCE_AUTOFOCUS=true: optional bounded five-position host contrast
  autofocus after the first motion trigger of a lease. Disabled by default.

The camera enforces motion admission on crop changes. Native snapshots/feeds
and sensor/actuator commands use the same lease prelude. No JPEG is used. The
provider publishes generic throne.provider.v1 JSONL; consumers can be tiny socket
or pipe clients without capture, MediaPipe, or camera-specific code.

`tests/provider_e2e.py` uses a private UPC root, fake TCP camera, real generic
ownership helper, and deterministic inference fixture. It checks idle gating,
still-person tracking, unknown backoff, revocation/regrant, and withdrawal.

### Coarse motion-gate diagnostics

The provider emits `throne.gate-debug.v1` JSON once per minute to stderr (the
Throne journal), and optionally to `PODBAY_GATE_LOG`. The JSONL file rotates at
2 MiB and retains one backup. No images, landmarks, credentials, or identity
are logged. Counts include motion/quiet/unknown events, skipped inference,
completed inference calls and their host roundtrip wall time, person/no-person
results, and probes initiated while not tracking a person. Gated/tracking time
is measured with a monotonic clock. `repeated_motion_probes_without_person`
flags at least ten failed gate probes in a minute with >=80% unsuccessful probes.
This flag is diagnostic; it does not claim the scene contains shadows.

`inference_wall_pct` measures time awaiting the vision worker, not CPU utilization
or how long the worker remains loaded. `gated_probe_wall_pct` compares that time
for untracked probes against gated time. No-person results and time since a
positive detection are not confirmed absence. Separate labeled away intervals
are needed to establish performance while the user is actually away.

On this host, `python3 ~/throne/scripts/gate_report.py --since-minutes 60` reports
aggregate call counts/duty and separately groups minutes with no person results.
The persistent log is `~/.local/state/throne/gate-debug.jsonl`.

After three consecutive no-person results, sustained motion is retried at most
once per ten seconds, driven only by incoming motion events. A quiet event
re-arms the next motion trigger immediately; positive person detection resumes
normal still-person tracking. Lease/mode reset clears retry history. In an
always-changing scene this deliberately trades up to ten seconds of return
latency for bounded false-trigger work. This is not an absence classification.
The first measured pre-backoff minute had 50 motion-triggered inferences, zero
person results, zero skipped checks, and 1.48% inference roundtrip wall time.

## Shared transport

Camera sessions now use `throne-client` with its `podbay` feature from
`../../../throne/crates/throne-client`; keep the sibling Throne checkout available
when building. Provider motion/MediaPipe policy remains local. No native inference
or OpenCV dependency is introduced by the shared transport. See that crate's README
for the two-lease host/device contract and loopback protocol tests.
