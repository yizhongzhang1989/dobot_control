# Native curve paths

`native_curve_path` is advertised only by the updated manager adapter. It is
software support for the four-axis MovL/Arc protocol, not a firmware-version or
physical-performance certification. The baseline line-path API is unchanged.

## ROS transaction API

Use `preview_cartesian_path` with `native_segments`: 2–1,024 objects containing
`positions` (four joint coordinates in SI), integer `speed` and `acceleration`
in 1–100, `cp` (0 or 100), and optional `via` (four joint coordinates). A segment
with via is native Arc. Yaw, elbow branch, vertical-plane arcs, continuous joint
workspace and tangent CP=100 joins are checked for the entire path. The last
segment must have CP=0. Optional `native_start` freezes the shared geometry
origin; the driver independently checks it against the measured hold before
preview and execution. Preview never sends motion.

Execute the returned token through `movel(curve_id=plan_id)`. Renew the existing
path heartbeat with `movel(curve_pulse={id, cursor, stamp_ns})`. The M1 ROS client
provides `preview_curves`, `submit_curves` and `pulse_curves`. Old drivers reject
this capability; there is no fallback, automatic enable, or motion on import.

The firmware payload is a bounded double array authenticated with the existing
launch key, driver challenge, expiry and cancellation generation. It is data,
not a new source of authority. Planning, queue validation, capability discovery
and the signed payload share one path-capacity constant. The maximum respects
the existing 256 KiB ROS request envelope; firmware lookahead is a separate
16-command bound. Capability discovery also honors the actually loaded manager;
legacy managers without a capacity field remain advertised at 512 segments.
The generic hardware plugin must be built with
bounded-array schema support. Parameter callbacks cannot send motion; the
claimed manager write loop is the only sender.

The parameter callback authenticates and stages the request; the existing
preflight worker validates the entire geometry before preparing any firmware
command. It rechecks the same task, expiry, stop generation, measured start and
source before sending. This keeps long path validation from blocking manager
state publication. Cancellation during validation cannot install a later plan
or replay a stopped request.

## Runtime and evidence

One TCP_NODELAY socket has FIFO echoes, bounded lookahead of 16 primitives,
a 0.4-second deadline for the next FIFO reply and no retries. Firmware accepts
queued commands serially, so all outstanding commands do not share one batch
deadline. The manager refills from measured geometric
progress, without endpoint-idle waits or Sync within the running path. Stop,
watchdog and recovery retain the existing ResetRobot queue fence. Closing the
socket is not a confirmed physical stop. No worker sends queued commands.

The 30004 reader validates the submitted corridor and stores actual endpoint
samples and observed rate sets. It does not infer arrivals from ACKs, elapsed
time or commands. `curve_feedback.records` includes endpoint observations,
residuals and `measured_speeds` with `identity_source=measured_geometry`. The
firmware does not report an executing primitive ID. Missing observations stay
missing. Progress cannot cross an unobserved CP=0 feature, even when a future
arc is geometrically closer. Records retain measured coordinate extrema, frame
gaps and endpoint finite-difference velocity with its sample interval. CP=100
join samples are not certified stops. Runtime snapshots carry at most the last
64 segments plus the current and next records, with an absolute `record_offset`.
The application accumulates each record in order for the existing cursor API;
a missed window aborts instead of silently dropping evidence. The write loop
reads only the current segment, not a copy of the full history. Firmware lookahead
remains 16 primitives regardless of total path capacity.

Live application state exposes `motion` / `last_motion` path summaries with
`completed_count`; it does not repeatedly broadcast their `completed` arrays.
The complete records remain available through motion-result queries and the
path cursor API. This also keeps state publication bounded after a long path
finishes, when the full result is retained in history.

## Verification boundary

Unit and local-socket tests cover the geometry, signed payload, FIFO replies,
admission withdrawal and queue cancellation. `tests/dds_curve.py` uses only a
127.0.0.1 synthetic firmware with the real ROS manager and application. It tests
completion, explicit stop, heartbeat loss, and both 21-segment and 601-segment
feature routes whose 100/100 commands exceed the initial lookahead. The long
route includes 120 feature endpoints and the final return. A separate 1,024-arc
case checks ROS payload capacity, admission, queue start and cancellation;
it does not claim full-route completion at that boundary. Unit tests also
withdraw stop generation, expiry and control during deferred geometry checks.
The fixture is not a firmware
acceleration model or proof of hardware blending. The portable dashboard ROS
test also exercises path selection, preview invalidation and persistence.

On 2026-12-24 the M1 Pro completed a 24-feature, 121-primitive hardware route
at both 10/10 and 100/100 SpeedL/AccL. Driver motion durations were 69.31 s and
25.14 s respectively. All feature endpoints and the return had actual endpoint
observations; all 96 CP=100 joins had nonzero measured through-velocity. At
100/100 the 23 sampled crests were within 0.017 mm of the original lift height
in encoder-derived Z. Both runs ended idle with stop confirmed and control
released. Initial attempts exposed and fixed batch-ACK deadlines and geometric
identity jumping past an unobserved reversal.

The firmware rate fields also report the global default 50 alongside inline
ratios. Records preserve the observed sets; they are not a per-primitive
executing ID or a certification of instantaneous physical speed. Encoder-based
path observations do not certify external TCP accuracy, contact force, collision
clearance or a replacement robot/firmware/setup. Recheck those on the actual setup.
