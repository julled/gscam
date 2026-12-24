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

#include <gst/gst.h>

#include <chrono>
#include <filesystem>
#include <string>
#include <thread>

#include "gscam/splitmux_recorder.hpp"
#include "gtest/gtest.h"

namespace
{

constexpr char kPipeline[] =
  "videotestsrc is-live=true ! video/x-raw,width=64,height=48,framerate=20/1 ! "
  "avenc_mpeg4 gop-size=2 max-bframes=0 ! mpeg4videoparse ! tee name=t "
  "t. ! queue ! splitmuxsink max-size-time=500000000 t. ! queue ! fakesink";

int count_finished_files(const std::filesystem::path & folder)
{
  int count = 0;
  for (const auto & file : std::filesystem::directory_iterator(folder)) {
    count += file.file_size() > 0;
  }
  return count;
}

}  // namespace

// Switched on again, a recording went on in one file that was never split.
TEST(SplitmuxRecorderTest, every_recording_is_split)  // NOLINT
{
  gst_init(nullptr, nullptr);
  GstElement * pipeline = gst_parse_launch_full(
    kPipeline, nullptr, GST_PARSE_FLAG_FATAL_ERRORS, nullptr);
  if (pipeline == nullptr) {
    GTEST_SKIP() << "GStreamer plugins missing";
  }
  const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
  const auto root = std::filesystem::temp_directory_path() / ("gscam_test_" + std::to_string(now));
  gscam::SplitmuxRecorder recorder;
  ASSERT_TRUE(recorder.attach(pipeline, 0, "rgb"));
  gst_element_set_state(pipeline, GST_STATE_PLAYING);
  gst_element_get_state(pipeline, nullptr, nullptr, 5 * GST_SECOND);

  for (int i = 0; i < 3; ++i) {
    const auto folder = root / std::to_string(i);
    std::string error;
    ASSERT_TRUE(recorder.start(folder.string(), error)) << error;
    std::this_thread::sleep_for(std::chrono::milliseconds(2200));
    recorder.stop();
    EXPECT_GE(count_finished_files(folder), 4) << "recording " << i;
  }

  recorder.detach();
  gst_element_set_state(pipeline, GST_STATE_NULL);
  gst_object_unref(pipeline);
  std::filesystem::remove_all(root);
}
