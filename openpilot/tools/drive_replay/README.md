# drive_replay

Local developer tool: play one recorded segment's road video in a laptop browser and see, at the same
playback position, vehicle speed, lead presence/distance, the planner's requested acceleration and the
controller's acceleration command.

```
python -m openpilot.tools.drive_replay.drive_replay /path/to/<route>--<n>          # serve on 127.0.0.1:8765
python -m openpilot.tools.drive_replay.drive_replay /path/to/<route>--<n> --port 0 # any free port
python -m openpilot.tools.drive_replay.drive_replay /path/to/<route>--<n> --at 0 30 59.9  # print values, no server
```

Open the printed `http://127.0.0.1:<port>/` URL. The video stage has a toggleable HUD (speed, lead) and a
bottom bar with play/pause, time, a seek slider, playback rate and an event-marker rail. The right column
(stacked below the video on narrow screens) shows the values at the playhead plus two views:

- **Events**: recorded alert text changes (`selfdriveState.alertText1/2`), longitudinal control
  active/inactive and lead acquired/lost. A transition is only listed between two consecutive available
  frames; repeated identical samples count once, and nothing is inferred across unavailable/unmatched frames.
  Click an entry or a rail marker to seek to that frame.
- **Graphs**: speed (mph), lead distance (m), and planner request vs controller command (m/s²). Lines break
  at unavailable, unmatched, no-lead and inactive-command frames; missing data is never drawn as zero.
  Click, drag or use the arrow keys on a graph to seek.

Everything follows one playback clock (the video), in both directions. With **Sync unavailable**, no values,
events or graph data are shown. The page loosely follows the layout of CarrotPilot's replay screen; no
CarrotPilot code or assets are included.

## C4 mode

```
python -m openpilot.tools.drive_replay.drive_replay --c4            # 127.0.0.1:8765, drives read over `ssh c4`
python -m openpilot.tools.drive_replay.drive_replay --c4 --port 0
```

Uses the already-configured `ssh c4` alias (non-interactive, `BatchMode=yes`). The page lists completed drives
on the C4, newest first, each with its stored segments in numeric order. Pick a drive (the newest is preselected)
and press **Play drive** (or Play). Segments with `rlog.lock` or `qcamera.ts.lock` (still being written), no
`qcamera.ts` or no log are not listed. Playback auto-advances to the next stored segment of the same drive (gaps
in numbering are skipped) and stops at the end of the drive; it never continues into another drive. Prev/next and
the segment selector stay inside the selected drive and keep the current play/pause state; speed and HUD settings
persist. Changing segment clears the previous values, events and graphs immediately, and late responses for an
older selection are ignored. Choosing another drive in the dropdown stops the current one at once (no further
loading, playback or auto-advance) and leaves Play drive ready for the new choice. Retry appears for an
unreachable C4, an unavailable segment, or a C4 that is not parked.

Next-segment preload: when a segment starts playing and the same drive has a next stored segment, the page sends
one `HEAD` for that segment's telemetry. The server prepares it into RAM (no JSON is sent to the browser), so the
rollover usually starts without waiting for the C4. A rollover that arrives while that preparation is still
running joins it. The preload is cancelled on any segment or drive change, never crosses into another drive, and
its failure does not affect the playing segment.

What runs on the C4: each request is one SSH session with the fixed command
`env PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/data/openpilot /usr/local/venv/bin/python -B -`; the program on stdin is
`remote_agent.py` plus one generated call carrying the validated request as JSON. It only reads
`/data/media/0/realdata` and `/data/params/d/IsOffroad`, writes nothing, and runs at `nice 10`. Parked guard: log
decoding and video reads run only when `IsOffroad` contains exactly `1` (what manager writes while parked). Driving
(`0`), a missing param or any other content refuses them; drives are still listed, with the page showing the
not-parked state. Each request checks again, so a car that starts mid-session is refused from then on. Route and
segment are checked against the
loggerd name format on both sides, and the segment must be a real directory (not a symlink) directly inside
`realdata`.

What crosses to the laptop: the logs are decoded on the C4, and only the extracted samples listed under
*Values* (plus the `qNarrowRoadEncodeIdx` frame timestamps) are sent back. Raw `rlog`/`qlog` bytes never leave
the C4. `qcamera.ts` (capped at 64 MiB) is copied into a private directory under `/dev/shm` (memory-backed tmpfs,
checked at startup; there is no disk fallback), remuxed to MP4 there, and the `.ts` is deleted. Only one segment
is prepared from the C4 at a time, and at most two segment workspaces exist in total, counting the one being
prepared and any still being streamed. The least recently used segment that nothing is reading is deleted to make
room; if both are busy, preparation waits up to 30 s and then reports busy (HTTP 503). Concurrent requests for the
same segment share one preparation; a failed one removes its partial files and the next request simply retries. Everything under `/dev/shm` is removed when the tool exits. The same exact PTS/encode-index check
as local mode is applied to every segment.

## Inputs (local mode)

One segment directory containing `qcamera.ts` and a log. `rlog.zst` is preferred; `qlog.zst` works but
its samples are decimated, so more positions show as unavailable. Inputs are opened read-only. The video is
remuxed (stream copy, no re-encode) with `ffmpeg` into a temporary directory that is deleted on exit.
`fcamera.hevc` is not supported in this version.

## Values

| Row | Field | Unit |
|---|---|---|
| Vehicle speed | `carState.vEgo` | mph |
| Lead | `radarState.leadOne.present`, `.dRel` | m |
| Planner requested accel | `longitudinalPlan.aTarget` | m/s² |
| Controller command | `carControl.actuators.accel` (only when `carControl.longActive`) | m/s² |
| Alert (events only) | `selfdriveState.alertText1` + `alertText2`, `""` = no alert | text |

Neither acceleration row is measured acceleration.

## Time alignment

loggerd writes each `qcamera.ts` packet with PTS = `qNarrowRoadEncodeIdx.timestampEof` (µs → 1/90000 s)
and logs one `qNarrowRoadEncodeIdx` event per written packet. The tool matches every raw TS packet PTS to the
valid encode index entry whose EOF converts to the same PTS (mod 2^33, ±1 tick for rounding); no other clock
offset is accepted, and index events with `valid` false are ignored. It also checks that the remuxed MP4 keeps
the TS frame spacing; the MP4's normalized start (media time 0) is separate from the nonzero source PTS.
Each browser frame then carries its EOF time on the log monotonic clock.
If fewer than 90% of frames match, or the remux timing differs, the page shows **Sync unavailable** and
withholds all values. A single unmatched frame shows no values.

For each frame the page shows the newest sample of each service with `logMonoTime <= frame EOF`. A newest
sample that is invalid (`event.valid` false, non-finite value), older than 2.5 expected periods for the log
type (+50 ms), or absent is shown as unavailable with the reason and age. Values are precomputed per frame,
so seeking backwards shows that frame's values immediately; nothing is carried over.

## Scope

Binds to 127.0.0.1 and serves only fixed paths, all `no-store`: `/` and `/mode.json`, plus `/video.mp4`
(HTTP Range for seeking) and `/telemetry.json` in local mode, or `/api/drives` and
`/api/clip/<route>/<segment>/{telemetry.json,video.mp4}` in C4 mode.
Requests with another `Host` header are refused. Runs only `ffprobe` and `ffmpeg`; starts no openpilot processes.

Tests: `pytest openpilot/tools/drive_replay/tests`
