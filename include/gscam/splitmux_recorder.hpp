// Copyright 2026 SAR-Eye
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef GSCAM__SPLITMUX_RECORDER_HPP_
#define GSCAM__SPLITMUX_RECORDER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>

extern "C" {
#include "gst/gst.h"
}

namespace gscam
{

// Starts and stops the recording branch of a running pipeline (`... ! tee ! queue !
// splitmuxsink`) without touching the rest of it, so the live image keeps flowing.
//
// The splitmuxsink stays in the pipeline with its state locked: while idle it is in
// NULL and a probe on its input drops the encoded stream. start() brings it up and lets
// data through from the next keyframe, stop() sends it an EOS so the mp4 is finalized,
// then puts it back to NULL. Nothing is re-encoded; the files hold the camera's stream.
class SplitmuxRecorder
{
public:
  SplitmuxRecorder() = default;
  ~SplitmuxRecorder();
  SplitmuxRecorder(const SplitmuxRecorder &) = delete;
  SplitmuxRecorder & operator=(const SplitmuxRecorder &) = delete;

  // Finds the splitmuxsink of a freshly built (not yet PLAYING) pipeline and takes it
  // over. Returns false if the pipeline has none.
  bool attach(GstElement * pipeline, int64_t time_offset_ns, const std::string & suffix);
  // Releases the pipeline before it is torn down. Finalizes a running recording.
  void detach();

  // Records into `path` (created if missing) until stop(). Call once the pipeline is
  // PLAYING. Returns false with `error` set if it cannot start.
  bool start(const std::string & path, std::string & error);
  // Finalizes the current file. Blocks until the muxer has written it (or a timeout).
  void stop();

  bool is_attached() const {return splitmux_ != nullptr;}
  bool is_recording() const {return state_ != State::kIdle;}

  // Filled by the format-location callback, read through the context pointer.
  struct NamingContext
  {
    int64_t time_offset_ns;
    std::string path;
    std::string suffix;
  };

private:
  enum class State { kIdle, kArmed, kRecording, kStopping, kFinalizing };

  static GstPadProbeReturn on_data_probe(GstPad * pad, GstPadProbeInfo * info, gpointer self);
  static GstBusSyncReply on_bus_message(GstBus * bus, GstMessage * message, gpointer self);
  GstPadProbeReturn handle_buffer(GstPad * pad, GstBuffer * buffer);
  void forward_sticky_events(GstPad * src_pad);
  void stop_locked();
  void renew_sink_pad();

  GstElement * pipeline_ = nullptr;
  GstElement * splitmux_ = nullptr;
  GstPad * sink_pad_ = nullptr;   // splitmuxsink input
  GstPad * src_pad_ = nullptr;    // upstream pad feeding it, carries the probe
  gulong probe_id_ = 0;
  NamingContext * naming_ = nullptr;  // owned by the signal closure

  std::atomic<State> state_{State::kIdle};
  std::mutex mutex_;              // start/stop/detach against each other
  std::mutex finalize_mutex_;
  std::condition_variable finalized_cv_;
  bool is_finalized_ = false;
};

}  // namespace gscam

#endif  // GSCAM__SPLITMUX_RECORDER_HPP_
