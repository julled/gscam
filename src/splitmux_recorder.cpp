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

#include "gscam/splitmux_recorder.hpp"

#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>

namespace
{

// How long stop() waits for the next frame to carry the EOS, before sending it itself
// (no frame comes when the camera stream has stalled).
constexpr auto kNextFrameTimeout = std::chrono::seconds(2);
// How long the muxer gets to write the file after the EOS.
constexpr auto kFinalizeTimeout = std::chrono::seconds(5);

std::string build_segment_path(
  const gscam::SplitmuxRecorder::NamingContext & ctx, GstClockTime base_time, GstBuffer * buffer)
{
  const int64_t absolute_ns =
    static_cast<int64_t>(GST_BUFFER_PTS(buffer)) +
    static_cast<int64_t>(base_time) +
    ctx.time_offset_ns;

  const auto time_point = std::chrono::system_clock::time_point(
    std::chrono::nanoseconds(
      absolute_ns));
  std::time_t seconds = std::chrono::system_clock::to_time_t(time_point);
  std::tm tm_time;
  localtime_r(&seconds, &tm_time);

  std::ostringstream os;
  os << ctx.path;
  if (!ctx.path.empty() && ctx.path.back() != '/') {
    os << '/';
  }
  os << std::put_time(&tm_time, "%Y-%m-%d-%H-%M-%S") << '_' << absolute_ns;
  if (!ctx.suffix.empty()) {
    os << '_' << ctx.suffix;
  }
  os << ".mp4";
  return os.str();
}

// Names each file after the ROS time of its first frame, which is what the replay
// matches the videos to the bag clock by. splitmuxsink frees the returned name.
gchar * format_location_full_cb(
  GstElement * splitmux, guint, GstSample * first_sample, gpointer udata)
{
  if (first_sample == nullptr) {
    g_printerr("splitmuxsink format-location-full: no first sample provided\n");
    return nullptr;
  }
  GstBuffer * buffer = gst_sample_get_buffer(first_sample);
  if (buffer == nullptr || !GST_BUFFER_PTS_IS_VALID(buffer)) {
    g_printerr("splitmuxsink format-location-full: invalid buffer timestamp\n");
    return nullptr;
  }
  const auto * ctx = static_cast<gscam::SplitmuxRecorder::NamingContext *>(udata);
  const auto location = build_segment_path(*ctx, gst_element_get_base_time(splitmux), buffer);
  g_print("splitmuxsink: writing segment to %s\n", location.c_str());
  return g_strdup(location.c_str());
}

GstElement * find_splitmuxsink(GstElement * pipeline)
{
  if (!GST_IS_BIN(pipeline)) {
    return nullptr;
  }
  GstIterator * iterator = gst_bin_iterate_recurse(GST_BIN(pipeline));
  GValue item = G_VALUE_INIT;
  GstElement * found = nullptr;
  while (found == nullptr && gst_iterator_next(iterator, &item) == GST_ITERATOR_OK) {
    GstElement * element = GST_ELEMENT(g_value_get_object(&item));
    GstElementFactory * factory = gst_element_get_factory(element);
    if (factory != nullptr &&
      std::string(gst_plugin_feature_get_name(GST_PLUGIN_FEATURE(factory))) == "splitmuxsink")
    {
      found = GST_ELEMENT(gst_object_ref(element));
    }
    g_value_unset(&item);
  }
  gst_iterator_free(iterator);
  return found;
}

GstPad * first_sink_pad(GstElement * element)
{
  GstIterator * iterator = gst_element_iterate_sink_pads(element);
  GValue item = G_VALUE_INIT;
  GstPad * pad = nullptr;
  if (gst_iterator_next(iterator, &item) == GST_ITERATOR_OK) {
    pad = GST_PAD(gst_object_ref(g_value_get_object(&item)));
    g_value_unset(&item);
  }
  gst_iterator_free(iterator);
  return pad;
}

// splitmuxsink keeps the last file's name on its file sink, which opens (and truncates)
// it again when the element next starts. Point it somewhere harmless; the first frame
// of the next recording names the real file.
void forget_last_location(GstElement * splitmux)
{
  GstIterator * iterator = gst_bin_iterate_sinks(GST_BIN(splitmux));
  GValue item = G_VALUE_INIT;
  while (gst_iterator_next(iterator, &item) == GST_ITERATOR_OK) {
    GObject * sink = G_OBJECT(g_value_get_object(&item));
    if (g_object_class_find_property(G_OBJECT_GET_CLASS(sink), "location") != nullptr) {
      g_object_set(sink, "location", "/dev/null", NULL);
    }
    g_value_unset(&item);
  }
  gst_iterator_free(iterator);
}

bool is_keyframe(GstBuffer * buffer)
{
  return buffer != nullptr && !GST_BUFFER_FLAG_IS_SET(buffer, GST_BUFFER_FLAG_DELTA_UNIT);
}

}  // namespace

namespace gscam
{

SplitmuxRecorder::~SplitmuxRecorder()
{
  detach();
}

bool SplitmuxRecorder::attach(
  GstElement * pipeline, int64_t time_offset_ns, const std::string & suffix)
{
  std::lock_guard<std::mutex> lock(mutex_);
  GstElement * splitmux = find_splitmuxsink(pipeline);
  if (splitmux == nullptr) {
    return false;
  }
  GstPad * sink_pad = first_sink_pad(splitmux);
  GstPad * src_pad = sink_pad ? gst_pad_get_peer(sink_pad) : nullptr;
  if (src_pad == nullptr) {
    g_printerr("gscam: splitmuxsink is not linked, recording unavailable\n");
    if (sink_pad) {
      gst_object_unref(sink_pad);
    }
    gst_object_unref(splitmux);
    return false;
  }

  pipeline_ = pipeline;
  splitmux_ = splitmux;
  sink_pad_ = sink_pad;
  src_pad_ = src_pad;
  state_ = State::kIdle;

  // Locked, the pipeline's state changes pass it by: it stays in NULL until start(),
  // and a pipeline that is not live does not wait for it to preroll.
  gst_element_set_locked_state(splitmux_, TRUE);
  gst_element_set_state(splitmux_, GST_STATE_NULL);

  naming_ = new NamingContext{time_offset_ns, "", suffix};
  g_signal_connect_data(
    splitmux_, "format-location-full", G_CALLBACK(format_location_full_cb), naming_,
    [](gpointer data, GClosure *) {delete static_cast<NamingContext *>(data);},
    static_cast<GConnectFlags>(0));

  probe_id_ = gst_pad_add_probe(
    src_pad_,
    static_cast<GstPadProbeType>(
      GST_PAD_PROBE_TYPE_BUFFER | GST_PAD_PROBE_TYPE_BUFFER_LIST |
      GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM),
    &SplitmuxRecorder::on_data_probe, this, nullptr);

  GstBus * bus = gst_element_get_bus(pipeline_);
  gst_bus_set_sync_handler(bus, &SplitmuxRecorder::on_bus_message, this, nullptr);
  gst_object_unref(bus);
  return true;
}

void SplitmuxRecorder::detach()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (splitmux_ == nullptr) {
    return;
  }
  if (state_ != State::kIdle) {
    stop_locked();
  }
  gst_pad_remove_probe(src_pad_, probe_id_);
  GstBus * bus = gst_element_get_bus(pipeline_);
  gst_bus_set_sync_handler(bus, nullptr, nullptr, nullptr);
  gst_object_unref(bus);

  gst_element_set_state(splitmux_, GST_STATE_NULL);
  gst_object_unref(src_pad_);
  gst_clear_object(&sink_pad_);
  gst_object_unref(splitmux_);
  pipeline_ = nullptr;
  splitmux_ = nullptr;
  src_pad_ = nullptr;
  naming_ = nullptr;  // freed with the signal closure, when the pipeline goes
  probe_id_ = 0;
}

bool SplitmuxRecorder::start(const std::string & path, std::string & error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (splitmux_ == nullptr) {
    error = "the pipeline has no splitmuxsink";
    return false;
  }
  if (state_ != State::kIdle) {
    error = "already recording";
    return false;
  }
  if (sink_pad_ == nullptr || !gst_pad_is_linked(sink_pad_)) {
    error = "splitmuxsink is not linked";
    return false;
  }
  std::error_code ec;
  std::filesystem::create_directories(path, ec);
  if (!std::filesystem::is_directory(path, ec)) {
    error = "cannot create recording directory '" + path + "'";
    return false;
  }
  GstClock * clock = gst_element_get_clock(pipeline_);
  if (clock == nullptr) {
    error = "the pipeline is not running yet";
    return false;
  }
  naming_->path = path;
  {
    std::lock_guard<std::mutex> finalize_lock(finalize_mutex_);
    is_finalized_ = false;
  }

  // A locked element misses what the pipeline hands its children on PLAYING; give it
  // the same clock and base time, so its timestamps (and the file names) match.
  gst_element_set_clock(splitmux_, clock);
  gst_object_unref(clock);
  gst_element_set_base_time(splitmux_, gst_element_get_base_time(pipeline_));
  gst_element_set_start_time(splitmux_, GST_CLOCK_TIME_NONE);
  if (gst_element_set_state(splitmux_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    gst_element_set_state(splitmux_, GST_STATE_NULL);
    error = "splitmuxsink failed to start";
    return false;
  }
  state_ = State::kArmed;
  return true;
}

void SplitmuxRecorder::stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (splitmux_ != nullptr && state_ != State::kIdle) {
    stop_locked();
  }
}

void SplitmuxRecorder::stop_locked()
{
  // The EOS goes out from the streaming thread with the next frame, so it cannot
  // overtake a frame still on its way into the muxer.
  State expected = State::kArmed;
  if (state_.compare_exchange_strong(expected, State::kIdle)) {
    // Nothing reached the muxer yet, there is no file to finalize.
    gst_element_set_state(splitmux_, GST_STATE_NULL);
    return;
  }
  expected = State::kRecording;
  state_.compare_exchange_strong(expected, State::kStopping);  // else the stream ended

  std::unique_lock<std::mutex> lock(finalize_mutex_);
  if (!finalized_cv_.wait_for(lock, kNextFrameTimeout, [this] {return is_finalized_;})) {
    expected = State::kStopping;
    if (state_.compare_exchange_strong(expected, State::kFinalizing)) {
      gst_pad_send_event(sink_pad_, gst_event_new_eos());
    }
    if (!finalized_cv_.wait_for(lock, kFinalizeTimeout, [this] {return is_finalized_;})) {
      g_printerr("gscam: recording was not finalized in time, the last file may be broken\n");
    }
  }
  lock.unlock();
  gst_element_set_state(splitmux_, GST_STATE_NULL);
  forget_last_location(splitmux_);
  renew_sink_pad();
  state_ = State::kIdle;
}

// splitmuxsink never forgets that a pad had an EOS: it would write the next recording as
// one last fragment that is not split any more. A new pad starts clean.
void SplitmuxRecorder::renew_sink_pad()
{
  GstPadTemplate * pad_template = gst_pad_get_pad_template(sink_pad_);
  gst_pad_unlink(src_pad_, sink_pad_);  // the probe drops what comes meanwhile
  gst_element_release_request_pad(splitmux_, sink_pad_);
  gst_object_unref(sink_pad_);
  sink_pad_ = gst_element_request_pad(splitmux_, pad_template, nullptr, nullptr);
  gst_object_unref(pad_template);
  if (sink_pad_ == nullptr || gst_pad_link(src_pad_, sink_pad_) != GST_PAD_LINK_OK) {
    g_printerr("gscam: splitmuxsink could not be linked again, no further recording\n");
  }
}

GstPadProbeReturn SplitmuxRecorder::on_data_probe(
  GstPad * pad, GstPadProbeInfo * info, gpointer self)
{
  auto * recorder = static_cast<SplitmuxRecorder *>(self);
  if (GST_PAD_PROBE_INFO_TYPE(info) & GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM) {
    if (recorder->state_ != State::kRecording) {
      return GST_PAD_PROBE_DROP;
    }
    if (GST_EVENT_TYPE(GST_PAD_PROBE_INFO_EVENT(info)) == GST_EVENT_EOS) {
      recorder->state_ = State::kFinalizing;  // the stream ended, the muxer closes the file
    }
    return GST_PAD_PROBE_OK;
  }
  GstBuffer * buffer = nullptr;
  if (GST_PAD_PROBE_INFO_TYPE(info) & GST_PAD_PROBE_TYPE_BUFFER_LIST) {
    GstBufferList * list = GST_PAD_PROBE_INFO_BUFFER_LIST(info);
    buffer = gst_buffer_list_length(list) > 0 ? gst_buffer_list_get(list, 0) : nullptr;
  } else {
    buffer = GST_PAD_PROBE_INFO_BUFFER(info);
  }
  return recorder->handle_buffer(pad, buffer);
}

GstPadProbeReturn SplitmuxRecorder::handle_buffer(GstPad * pad, GstBuffer * buffer)
{
  // Compare-and-swap throughout: stop() changes the state from another thread.
  State state = state_.load();
  switch (state) {
    case State::kArmed:
      // A file has to start on a keyframe to be decodable.
      if (!is_keyframe(buffer) || !state_.compare_exchange_strong(state, State::kRecording)) {
        return GST_PAD_PROBE_DROP;
      }
      forward_sticky_events(pad);
      return GST_PAD_PROBE_OK;
    case State::kRecording:
      return GST_PAD_PROBE_OK;
    case State::kStopping:
      if (state_.compare_exchange_strong(state, State::kFinalizing)) {
        gst_pad_send_event(sink_pad_, gst_event_new_eos());
      }
      return GST_PAD_PROBE_DROP;
    default:
      return GST_PAD_PROBE_DROP;
  }
}

// The muxer was in NULL when the stream announced its caps and segment; replay them.
void SplitmuxRecorder::forward_sticky_events(GstPad * src_pad)
{
  gst_pad_sticky_events_foreach(
    src_pad,
    [](GstPad *, GstEvent ** event, gpointer self) -> gboolean {
      if (GST_EVENT_TYPE(*event) != GST_EVENT_EOS) {
        gst_pad_send_event(
          static_cast<SplitmuxRecorder *>(self)->sink_pad_, gst_event_ref(*event));
      }
      return TRUE;
    },
    this);
}

GstBusSyncReply SplitmuxRecorder::on_bus_message(GstBus *, GstMessage * message, gpointer self)
{
  auto * recorder = static_cast<SplitmuxRecorder *>(self);
  if (recorder->state_ != State::kFinalizing) {
    return GST_BUS_PASS;
  }
  GstObject * source = GST_MESSAGE_SRC(message);
  const bool is_from_splitmux = source == GST_OBJECT(recorder->splitmux_) ||
    gst_object_has_as_ancestor(source, GST_OBJECT(recorder->splitmux_));
  if (!is_from_splitmux) {
    return GST_BUS_PASS;
  }
  const GstStructure * structure = gst_message_get_structure(message);
  const bool is_closed = GST_MESSAGE_TYPE(message) == GST_MESSAGE_EOS ||
    (GST_MESSAGE_TYPE(message) == GST_MESSAGE_ELEMENT && structure != nullptr &&
    gst_structure_has_name(structure, "splitmuxsink-fragment-closed"));
  if (is_closed) {
    std::lock_guard<std::mutex> lock(recorder->finalize_mutex_);
    recorder->is_finalized_ = true;
    recorder->finalized_cv_.notify_all();
  }
  return GST_BUS_PASS;
}

}  // namespace gscam
