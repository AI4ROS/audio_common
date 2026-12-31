// MIT License
//
// Copyright (c) 2026 Miguel Ángel González Santamarta
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#ifndef AUDIO_COMMON__STT_NODE_HPP_
#define AUDIO_COMMON__STT_NODE_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
#include <pocketsphinx.h>
#else
#include <pocketsphinx/pocketsphinx.h>
#include <sphinxbase/cmd_ln.h>
#endif

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "audio_common_dsp/resampler.hpp"
#include "audio_common_msgs/action/stt.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "audio_common_msgs/msg/grammar_config.hpp"
#include "audio_common_msgs/msg/transcription.hpp"

namespace audio_common_speech {

/**
 * @brief Simple ROS 2 speech-to-text node backed by PocketSphinx.
 *
 * The node listens to @c audio_common_msgs/msg/AudioStamped messages on the
 * @c audio topic while an @c audio_common_msgs/action/STT goal is active.
 * Audio is converted to mono 16 kHz 16-bit PCM, fed to PocketSphinx, and the
 * resulting hypothesis is returned when PocketSphinx detects the end of the
 * utterance.
 *
 * @par ROS 2 Parameters
 * - `model_path` (string, default
 *   `/usr/share/pocketsphinx/model/en-us`): PocketSphinx model directory. It
 *   must contain `en-us/`, `en-us.lm.bin`, and `cmudict-en-us.dict`.
 *
 * @par Subscriptions
 * - `audio` (audio_common_msgs/msg/AudioStamped, SensorDataQoS)
 *
 * @par Action Server
 * - `listen` (audio_common_msgs/action/STT)
 */
class SttNode : public rclcpp::Node {
public:
  /// Convenience alias for the STT action type.
  using STT = audio_common_msgs::action::STT;

  /// Convenience alias for the goal-handle type used by the action server.
  using GoalHandleSTT = rclcpp_action::ServerGoalHandle<STT>;

  SttNode();

  ~SttNode() override;

private:
  /// PocketSphinx model directory.
  std::string model_path_;

  /// PocketSphinx configuration owned by the decoder.
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  ps_config_t *config_{nullptr};
#else
  cmd_ln_t *config_{nullptr};
#endif

  /// PocketSphinx decoder.
  ps_decoder_t *ps_{nullptr};

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  /// Endpointer used to segment speech utterances.
  ps_endpointer_t *endpointer_{nullptr};

  /// Buffered PCM samples waiting for a full endpointer frame.
  std::vector<int16_t> frame_buffer_;
#endif

  /// Name of the default language-model search.
  std::string default_search_name_;

  /// True when a JSGF search is currently active.
  bool grammar_active_{false};

  /// Subscription to the audio topic.
  rclcpp::Subscription<audio_common_msgs::msg::AudioStamped>::SharedPtr
      audio_sub_;

  /// Action server for listening requests.
  rclcpp_action::Server<STT>::SharedPtr action_server_;

  /// Mutex protecting the active goal handle.
  std::mutex goal_mutex_;

  /// Currently active goal handle.
  std::shared_ptr<GoalHandleSTT> goal_handle_;

  /// Worker thread executing the active STT goal.
  std::thread worker_;

  /// Mutex protecting all decoder and active-goal state.
  std::mutex state_mutex_;

  /// Condition variable signaled when an utterance completes or is canceled.
  std::condition_variable state_cv_;

  /// True while the audio subscription is feeding the decoder.
  bool listening_{false};

  /// True when PocketSphinx has seen speech in the current utterance.
  bool speech_started_{false};

  /// True when a transcription result is available.
  bool transcription_complete_{false};

  /// True when cancellation was requested for the active goal.
  bool cancel_requested_{false};

  /// True when the node is shutting down.
  bool stop_requested_{false};

  /// True when PocketSphinx is currently inside an utterance.
  bool decoder_active_{false};

  /// True when PocketSphinx failed while processing the active goal.
  bool processing_failed_{false};

  /// Number of samples fed to PocketSphinx for the active goal.
  std::size_t processed_samples_{0};

  /// Input sample rate of the current audio stream, or 0 when unset.
  int input_rate_{0};

  /// Streaming resampler for the active goal.
  audio_common_dsp::Resampler resampler_;

  /// Start time of the active goal.
  std::chrono::steady_clock::time_point start_time_;

  /// Latest completed transcription for the active goal.
  audio_common_msgs::msg::Transcription transcription_msg_;

  /// Initializes the PocketSphinx decoder.
  bool initialize_decoder();

  /// Activates a JSGF grammar for the active goal.
  bool set_jsgf_grammar(const audio_common_msgs::msg::GrammarConfig &config);

  /// Switches back to the default language-model search.
  void restore_default_search();

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  /// Creates a fresh endpointer and clears buffered audio for a new goal.
  bool reset_endpointer();
#endif

  /// Finalizes the transcript from the latest hypothesis.
  void complete_transcription(const char *hyp);

  /// Trims leading and trailing whitespace.
  static std::string trim(const std::string &text);

  /// Handles incoming audio data.
  void
  audio_callback(const audio_common_msgs::msg::AudioStamped::SharedPtr msg);

  /// Decides whether to accept a new STT goal.
  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &uuid,
              std::shared_ptr<const STT::Goal> goal);

  /// Accepts cancellation of the active STT goal.
  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoalHandleSTT> goal_handle);

  /// Starts execution of an accepted STT goal.
  void handle_accepted(const std::shared_ptr<GoalHandleSTT> goal_handle);

  /// Waits for utterance completion or cancellation.
  void execute_callback(const std::shared_ptr<GoalHandleSTT> goal_handle);
};

} // namespace audio_common_speech

#endif // AUDIO_COMMON__STT_NODE_HPP_
