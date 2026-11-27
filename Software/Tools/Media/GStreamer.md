# GStreamer

GStreamer is a multimedia framework for connecting capture, processing, encoding, and playback in a **pipeline**. A camera can feed a live preview and a recording from the same capture stream. The hard part is deciding what happens when one consumer is slower than the camera: should the preview fall behind, should recording lose frames, or should capture block?

---

## ⚙️ Follow one frame

| Stage | GStreamer object | What crosses the boundary |
|---|---|---|
| Capture | `v4l2src` on Linux | A `GstBuffer` with payload memory and usually a presentation timestamp (PTS). One buffer is not universally one frame, but it is in the raw-video example below. |
| Agree on a format | Source and sink **pads** | Capabilities (**caps**) describe acceptable media types, formats, dimensions, frame rates, and sometimes memory types. Negotiation selects concrete caps for a link. |
| Split | `tee` | Both branches can initially reference the same buffer. A split does not imply a pixel copy or a new thread for each branch. |
| Decouple | `queue` on each branch | The downstream side runs on a separate streaming thread. A finite queue absorbs bursts, not a permanent throughput deficit. |
| Preview | `videoconvert` → `autovideosink` | A converter can produce a different raw format; a display sink presents against the pipeline clock when synchronization is enabled. |
| Record | `jpegenc` → `matroskamux` → `filesink` | The encoder produces JPEG images, the muxer packages them with timing into a container, and the file sink writes bytes. |

The **bus** carries messages such as errors, end-of-stream (EOS), and state changes to the application. It is not the link that carries pixels. Caps describe what the buffers mean; compatible pixel formats alone do not establish that an end-to-end path is zero-copy.

---

## 🧪 A preview and recording without a camera

Run this in a new scratch directory: `clip.mkv` is an output file. The source produces 60 raw frames at 30 frames/s. The first branch uses `fakesink` in place of a display so the same experiment works headless; the second writes an actual Motion JPEG recording.

```sh
gst-launch-1.0 -e videotestsrc is-live=true num-buffers=60 ! \
  'video/x-raw,format=I420,width=320,height=240,framerate=30/1' ! tee name=t \
  t. ! queue max-size-buffers=2 max-size-bytes=0 max-size-time=0 leaky=downstream ! \
       fakesink sync=false \
  t. ! queue ! jpegenc ! matroskamux ! filesink location=clip.mkv

ffprobe -v error -select_streams v:0 -count_frames \
  -show_entries stream=codec_name,width,height,nb_read_frames -of default=nw=1 clip.mkv
```

On GStreamer 1.24.2 the pipeline reached EOS, and `ffprobe` decoded **60 MJPEG frames at 320 × 240**. That checks the recording branch all the way through muxing and decoding, rather than just checking that `clip.mkv` exists.

`tee name=t` names the splitter; each `t.` requests a different output pad. The **preview** queue discards the oldest queued buffer if a third arrives before it can drain. Setting the byte and time limits to zero disables those limits, not the two-buffer limit. The **recording** queue blocks rather than deliberately dropping. On a desktop replace `fakesink sync=false` with `videoconvert ! autovideosink` to see the preview. The headless sink exercises the branch, not the display or its latency.

On Linux, first inspect `v4l2-ctl --list-formats-ext -d /dev/video0`. Replace `videotestsrc …` with `v4l2src device=/dev/video0` **and select a mode the device actually advertises**. A camera advertising MJPEG at the desired rate produces `image/jpeg`; decode before a raw preview, or mux the JPEG directly on the recording branch. Forcing `video/x-raw` there does not decode it. See [[V4L2]], [[v4l2-ctl]], and [[LibArgus]] for different capture interfaces.

---

## 🔎 Diagnose by the first failing boundary

| Symptom | First check | What the result tells you |
|---|---|---|
| `no element` | `gst-inspect-1.0 jpegenc` (repeat for the named element) | The factory is unavailable in this process's plugin registry; this is not a video-format problem. |
| `could not link` or `not-negotiated` | Use `gst-launch-1.0 -v …` and inspect pad templates with `gst-inspect-1.0`. | A caps filter restricts formats; it cannot transform bytes. Use `videoconvert` for compatible raw conversions, a decoder for encoded input, `videoscale` for dimensions. |
| One image, then nothing | Add `-m` to see bus messages; check whether the pipeline ever reaches `PLAYING`. | A non-live pipeline can be waiting for a sink to preroll. A branch dropping every buffer before its sink is a different fault from a queue filling during playback. |
| Both branches stall during recording | Check free space, encoder throughput, and the recording queue. | Once a non-leaky queue fills, pushing into it blocks the tee. A leaky **preview** queue alone cannot protect capture from a stalled **recording** branch. |
| Preview shows old frames | Check queue limits, sink synchronization and decoder/display buffering. | Dropping oldest raw frames favors freshness. It cannot remove latency accumulated before the queue. Dropping interdependent compressed frames can damage decoding. |
| File exists but cannot be opened | Check for EOS or an error before teardown; inspect the file with [[ffprobe]]. | Closing a file descriptor does not guarantee the muxer wrote the container's final metadata. `-e` asks the launcher to send EOS on Ctrl-C; it cannot help after a hard kill. |

**Queue budgeting:** at 30 frames/s, six queued frames represent about 200 ms of media, not a bound on end-to-end latency. If a lossless recording branch sustains only 25 frames/s, backlog grows by roughly five frames/s while capture continues at 30. A larger queue buys time. Sustained operation requires faster processing, a lower input rate, or an explicit drop policy.

---

## 🛠️ From experiment to application

- `gst-launch-1.0` is for reproducing a pipeline. In an application, build elements or use `gst_parse_launch()`, watch the bus, report the originating element on error, and release the pipeline by transitioning to `NULL`.
- `NULL → READY → PAUSED → PLAYING` separates resource acquisition, preparation/preroll, and running. Live sources do not preroll like file sources. Treat asynchronous state changes as transitions rather than assuming a successful state request means a frame was displayed.
- For a graceful recording stop, send EOS, wait for EOS on the bus **or handle an error**, then set `NULL`. An application using `appsink` must keep pulling samples or explicitly bound its buffering; moving a slow consumer into application code does not remove backpressure.
- Start diagnosis with `GST_DEBUG=2`; narrow to a category such as `GST_DEBUG=GST_CAPS:5` for negotiation. Check the installed version with `gst-launch-1.0 --version` and inspect the element locally before copying properties from newer documentation.

---

## 🔀 Which interface fits?

| Interface | Best fit | What it does not supply on its own |
|---|---|---|
| GStreamer | Long-lived pipelines, camera fan-out, and media applications with bus-driven lifecycle | A universal queue, drop, or shutdown policy |
| [[ffmpeg]] | Inspectable batch transcodes and scripted capture/filter/mux jobs | The GStreamer pad, plugin, and bus APIs; its filter graphs use a different model |
| [[V4L2]] | Negotiate formats and acquire buffers from a Linux video device | A full decoder, recorder, or display pipeline |
| [[OpenCV]] | Do vision computation on frames in an application | Automatic control of every capture or display buffer behind the selected backend |
| [[VLC]] | Play a file or stream and inspect end-user playback | A test of the exact capture caps, branch queues, or encoders in your application |

---

## 📚 References

- [Upstream launcher manual](https://gstreamer.freedesktop.org/documentation/tools/gst-launch.html) — pipeline syntax, diagnostics, and EOS handling.
- [tee](https://gstreamer.freedesktop.org/documentation/coreelements/tee.html) and [queue](https://gstreamer.freedesktop.org/documentation/coreelements/queue.html) — request pads, streaming threads, limits, and leak direction.
- [Upstream discussion: one branch blocking another](https://discourse.gstreamer.org/t/how-to-prevent-one-branch-of-a-tee-from-blocking-the-other-branches/1369) — why startup preroll and sustained backpressure need different fixes.
- [GStreamer 1.24 release notes](https://gstreamer.freedesktop.org/releases/1.24/) — version-specific changes including DMA-BUF format modifiers; consult the series matching the runtime.
