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

#include "audio_common_speech/stt_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
#include <pocketsphinx.h>
#else
#include <pocketsphinx/ps_search.h>
#include <sphinxbase/jsgf.h>
#endif

#include "audio_common_dsp/audio_converter.hpp"
#include "audio_common_msgs/action/stt.hpp"
#include "audio_common_msgs/msg/audio_stamped.hpp"
#include "audio_common_msgs/msg/grammar_config.hpp"
#include "audio_common_msgs/msg/transcription.hpp"

namespace audio_common_speech {

using std::placeholders::_1;
using std::placeholders::_2;

namespace {

constexpr int kSampleRate = 16000;
constexpr const char *kDefaultModelPath = "/usr/share/pocketsphinx/model/en-us";
constexpr const char *kGrammarSearchName = "jsgf_grammar";

bool is_supported_language(const std::string &language) {
  return language.empty() || language == "en" || language == "en-us";
}

} // namespace

SttNode::SttNode() : Node("stt_node") {

  this->declare_parameter<std::string>("model_path", kDefaultModelPath);
  this->model_path_ = this->get_parameter("model_path").as_string();

  if (!this->initialize_decoder()) {
    throw std::runtime_error(
        "Failed to initialize PocketSphinx decoder from model_path '" +
        this->model_path_ + "'");
  }

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  const char *default_search = ps_current_search(this->ps_);
#else
  const char *default_search = ps_get_search(this->ps_);
#endif
  if (default_search != nullptr) {
    this->default_search_name_ = default_search;
  }

  this->audio_sub_ =
      this->create_subscription<audio_common_msgs::msg::AudioStamped>(
          "audio", rclcpp::SensorDataQoS(),
          std::bind(&SttNode::audio_callback, this, _1));

  this->action_server_ = rclcpp_action::create_server<STT>(
      this, "listen", std::bind(&SttNode::handle_goal, this, _1, _2),
      std::bind(&SttNode::handle_cancel, this, _1),
      std::bind(&SttNode::handle_accepted, this, _1));

  RCLCPP_INFO(this->get_logger(), "STT node started");
}

SttNode::~SttNode() {
  {
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    this->stop_requested_ = true;
    this->listening_ = false;
  }
  this->state_cv_.notify_all();

  if (this->worker_.joinable()) {
    this->worker_.join();
  }

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  if (this->endpointer_ != nullptr) {
    ps_endpointer_free(this->endpointer_);
    this->endpointer_ = nullptr;
  }
#endif
  if (this->ps_ != nullptr) {
    ps_free(this->ps_);
    this->ps_ = nullptr;
  }
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  if (this->config_ != nullptr) {
    ps_config_free(this->config_);
    this->config_ = nullptr;
  }
#else
  if (this->config_ != nullptr) {
    cmd_ln_free_r(this->config_);
    this->config_ = nullptr;
  }
#endif
}

bool SttNode::initialize_decoder() {
  std::string hmm_path = this->model_path_ + "/en-us";
  std::string lm_path = this->model_path_ + "/en-us.lm.bin";
  std::string dict_path = this->model_path_ + "/cmudict-en-us.dict";

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  this->config_ = ps_config_init(nullptr);
  if (this->config_ == nullptr) {
    return false;
  }
  if (ps_config_set_str(this->config_, "hmm", hmm_path.c_str()) == nullptr ||
      ps_config_set_str(this->config_, "lm", lm_path.c_str()) == nullptr ||
      ps_config_set_str(this->config_, "dict", dict_path.c_str()) == nullptr ||
      ps_config_set_int(this->config_, "samprate", kSampleRate) == nullptr ||
      ps_config_set_str(this->config_, "logfn", "/dev/null") == nullptr) {
    ps_config_free(this->config_);
    this->config_ = nullptr;
    return false;
  }
#else
  this->config_ =
      cmd_ln_init(nullptr, ps_args(), TRUE, "-hmm", hmm_path.c_str(), "-lm",
                  lm_path.c_str(), "-dict", dict_path.c_str(), "-samprate",
                  "16000", "-logfn", "/dev/null", nullptr);
  if (this->config_ == nullptr) {
    return false;
  }
#endif

  this->ps_ = ps_init(this->config_);
  if (this->ps_ == nullptr) {
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
    ps_config_free(this->config_);
#else
    cmd_ln_free_r(this->config_);
#endif
    this->config_ = nullptr;
    return false;
  }

  return true;
}

bool SttNode::set_jsgf_grammar(
    const audio_common_msgs::msg::GrammarConfig &config) {

  if (this->ps_ == nullptr || config.grammar.empty()) {
    return false;
  }

  jsgf_t *jsgf = jsgf_parse_string(config.grammar.c_str(), nullptr);
  if (jsgf == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Failed to parse JSGF grammar");
    return false;
  }

  jsgf_rule_t *rule = nullptr;
  std::string requested_rule = this->trim(config.start_rule);
  if (requested_rule.empty()) {
    rule = jsgf_get_public_rule(jsgf);
  } else {
    if (requested_rule.size() >= 2 && requested_rule.front() == '<' &&
        requested_rule.back() == '>') {
      requested_rule = requested_rule.substr(1, requested_rule.size() - 2);
    }
    rule = jsgf_get_rule(jsgf, requested_rule.c_str());
    if (rule == nullptr) {
      const char *grammar_name = jsgf_grammar_name(jsgf);
      if (grammar_name != nullptr) {
        const std::string qualified =
            std::string(grammar_name) + "." + requested_rule;
        rule = jsgf_get_rule(jsgf, qualified.c_str());
      }
    }
  }

  if (rule == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "JSGF start rule '%s' was not found",
                 config.start_rule.c_str());
    jsgf_grammar_free(jsgf);
    return false;
  }

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  const double lw = ps_config_float(ps_get_config(this->ps_), "lw");
#else
  const double lw = cmd_ln_float_r(ps_get_config(this->ps_), "-lw");
#endif
  fsg_model_t *fsg = jsgf_build_fsg(jsgf, rule, ps_get_logmath(this->ps_),
                                    static_cast<float32>(lw));
  jsgf_grammar_free(jsgf);
  if (fsg == nullptr) {
    RCLCPP_ERROR(this->get_logger(), "Failed to build FSG from JSGF grammar");
    return false;
  }

  if (this->grammar_active_) {
    this->restore_default_search();
  }
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  ps_remove_search(this->ps_, kGrammarSearchName);

  if (ps_add_fsg(this->ps_, kGrammarSearchName, fsg) < 0) {
    fsg_model_free(fsg);
    RCLCPP_ERROR(this->get_logger(), "Failed to install JSGF grammar search");
    return false;
  }
  fsg_model_free(fsg);

  if (ps_activate_search(this->ps_, kGrammarSearchName) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to activate JSGF grammar search");
    return false;
  }
#else
  ps_unset_search(this->ps_, kGrammarSearchName);

  if (ps_set_fsg(this->ps_, kGrammarSearchName, fsg) < 0) {
    fsg_model_free(fsg);
    RCLCPP_ERROR(this->get_logger(), "Failed to install JSGF grammar search");
    return false;
  }
  fsg_model_free(fsg);

  if (ps_set_search(this->ps_, kGrammarSearchName) < 0) {
    RCLCPP_ERROR(this->get_logger(), "Failed to activate JSGF grammar search");
    return false;
  }
#endif

  this->grammar_active_ = true;
  return true;
}

void SttNode::restore_default_search() {
  if (this->ps_ == nullptr || !this->grammar_active_) {
    return;
  }

  if (!this->default_search_name_.empty()) {
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
    if (ps_activate_search(this->ps_, this->default_search_name_.c_str()) < 0) {
#else
    if (ps_set_search(this->ps_, this->default_search_name_.c_str()) < 0) {
#endif
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to restore default PocketSphinx search '%s'",
                   this->default_search_name_.c_str());
    }
  }
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  ps_remove_search(this->ps_, kGrammarSearchName);
#else
  ps_unset_search(this->ps_, kGrammarSearchName);
#endif
  this->grammar_active_ = false;
}

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
bool SttNode::reset_endpointer() {
  if (this->endpointer_ != nullptr) {
    ps_endpointer_free(this->endpointer_);
    this->endpointer_ = nullptr;
  }
  this->endpointer_ =
      ps_endpointer_init(0.0, 0.0, PS_VAD_LOOSE, kSampleRate, 0.0);
  this->frame_buffer_.clear();
  return this->endpointer_ != nullptr;
}
#endif

void SttNode::complete_transcription(const char *hyp) {
  this->transcription_msg_.text = this->trim(hyp != nullptr ? hyp : "");
  this->transcription_msg_.language = "en";
  this->transcription_msg_.audio_time =
      static_cast<float>(this->processed_samples_) /
      static_cast<float>(kSampleRate);
  this->transcription_msg_.transcription_time =
      std::chrono::duration<float>(std::chrono::steady_clock::now() -
                                   this->start_time_)
          .count();

  RCLCPP_INFO(this->get_logger(), "Text heard: %s",
              this->transcription_msg_.text.c_str());

  this->transcription_complete_ = true;
  this->listening_ = false;
  this->state_cv_.notify_all();
}

std::string SttNode::trim(const std::string &text) {
  const auto start = text.find_first_not_of(" \t\n\r");
  if (start == std::string::npos) {
    return "";
  }
  const auto end = text.find_last_not_of(" \t\n\r");
  return text.substr(start, end - start + 1);
}

void SttNode::audio_callback(
    const audio_common_msgs::msg::AudioStamped::SharedPtr msg) {

  if (msg->audio.info.channels <= 0 || msg->audio.info.rate <= 0) {
    return;
  }

  std::vector<float> mono;
  try {
    mono = audio_common_dsp::AudioConverter::to_mono_float(
        msg->audio.audio_data, msg->audio.info.format,
        msg->audio.info.channels);
  } catch (const std::exception &e) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Dropping invalid audio message: %s", e.what());
    return;
  }

  std::lock_guard<std::mutex> lock(this->state_mutex_);
  if (!this->listening_ || this->ps_ == nullptr) {
    return;
  }

  if (this->input_rate_ != msg->audio.info.rate) {
    this->resampler_.reset();
    this->input_rate_ = msg->audio.info.rate;
  }

  std::vector<float> samples;
  if (this->input_rate_ == kSampleRate) {
    samples = std::move(mono);
  } else {
    try {
      samples = this->resampler_.process(mono, this->input_rate_, kSampleRate);
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Failed to resample audio: %s", e.what());
      return;
    }
  }

  if (samples.empty()) {
    return;
  }

  std::vector<int16_t> pcm(samples.size());
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const float sample = std::max(-1.0f, std::min(1.0f, samples[i]));
    pcm[i] = static_cast<int16_t>(std::lrint(sample * 32767.0f));
  }

#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
  this->processed_samples_ += samples.size();
  this->frame_buffer_.insert(this->frame_buffer_.end(), pcm.begin(), pcm.end());

  const std::size_t frame_size = ps_endpointer_frame_size(this->endpointer_);
  std::size_t offset = 0;

  while (this->listening_ &&
         this->frame_buffer_.size() - offset >= frame_size) {
    const bool was_in_speech = ps_endpointer_in_speech(this->endpointer_) != 0;
    const int16_t *speech = ps_endpointer_process(
        this->endpointer_, this->frame_buffer_.data() + offset);
    offset += frame_size;

    if (speech == nullptr) {
      continue;
    }

    if (!was_in_speech) {
      if (ps_start_utt(this->ps_) < 0) {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to start PocketSphinx utterance");
        this->processing_failed_ = true;
        this->transcription_complete_ = true;
        this->listening_ = false;
        this->state_cv_.notify_all();
        break;
      }
      this->decoder_active_ = true;
      this->speech_started_ = true;
    }

    if (ps_process_raw(this->ps_, speech, frame_size, FALSE, FALSE) < 0) {
      RCLCPP_ERROR(this->get_logger(), "PocketSphinx processing failed");
      this->processing_failed_ = true;
      this->transcription_complete_ = true;
      this->listening_ = false;
      this->state_cv_.notify_all();
      break;
    }

    if (!ps_endpointer_in_speech(this->endpointer_)) {
      ps_end_utt(this->ps_);
      this->decoder_active_ = false;
      int32 score = 0;
      const char *hyp = ps_get_hyp(this->ps_, &score);
      this->complete_transcription(hyp);
      break;
    }
  }

  if (offset > 0) {
    this->frame_buffer_.erase(this->frame_buffer_.begin(),
                              this->frame_buffer_.begin() + offset);
  }
  if (!this->listening_) {
    this->frame_buffer_.clear();
  }
#else
  if (ps_process_raw(this->ps_, pcm.data(), pcm.size(), FALSE, FALSE) < 0) {
    RCLCPP_ERROR(this->get_logger(), "PocketSphinx processing failed");
    this->processing_failed_ = true;
    this->transcription_complete_ = true;
    this->listening_ = false;
    this->state_cv_.notify_all();
    return;
  }

  this->processed_samples_ += samples.size();

  const bool in_speech = ps_get_in_speech(this->ps_) != 0;
  if (in_speech) {
    this->speech_started_ = true;
  }

  if (this->speech_started_ && !in_speech) {
    ps_end_utt(this->ps_);
    this->decoder_active_ = false;

    int32 score = 0;
    const char *hyp = ps_get_hyp(this->ps_, &score);
    this->complete_transcription(hyp);
  }
#endif
}

rclcpp_action::GoalResponse
SttNode::handle_goal(const rclcpp_action::GoalUUID &uuid,
                     std::shared_ptr<const STT::Goal> goal) {
  (void)uuid;

  std::lock_guard<std::mutex> lock(this->goal_mutex_);
  if (this->goal_handle_ != nullptr && this->goal_handle_->is_active()) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!is_supported_language(goal->language)) {
    RCLCPP_WARN(this->get_logger(),
                "Unsupported language '%s' for PocketSphinx English model",
                goal->language.c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
SttNode::handle_cancel(const std::shared_ptr<GoalHandleSTT> goal_handle) {
  (void)goal_handle;

  RCLCPP_INFO(this->get_logger(), "Canceling STT...");
  {
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    this->cancel_requested_ = true;
    this->listening_ = false;
  }
  this->state_cv_.notify_all();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SttNode::handle_accepted(
    const std::shared_ptr<GoalHandleSTT> goal_handle) {

  if (this->worker_.joinable()) {
    this->worker_.join();
  }

  {
    std::lock_guard<std::mutex> lock(this->state_mutex_);
    this->transcription_msg_ = audio_common_msgs::msg::Transcription();
    this->speech_started_ = false;
    this->transcription_complete_ = false;
    this->cancel_requested_ = false;
    this->processing_failed_ = false;
    this->processed_samples_ = 0;
    this->input_rate_ = 0;
    this->resampler_.reset();
    this->start_time_ = std::chrono::steady_clock::now();

    if (!goal_handle->get_goal()->grammar_config.grammar.empty() &&
        !this->set_jsgf_grammar(goal_handle->get_goal()->grammar_config)) {
      this->processing_failed_ = true;
      this->transcription_complete_ = true;
      this->decoder_active_ = false;
      this->listening_ = false;

    } else {
#ifdef AUDIO_COMMON_SPEECH_POCKETSPHINX5
      this->decoder_active_ = false;
      this->listening_ = this->ps_ != nullptr && this->reset_endpointer();
      if (!this->listening_) {
        this->processing_failed_ = true;
        this->transcription_complete_ = true;
      }
#else
      this->decoder_active_ =
          this->ps_ != nullptr && ps_start_utt(this->ps_) == 0;
      if (!this->decoder_active_) {
        this->processing_failed_ = true;
        this->transcription_complete_ = true;
      }
      this->listening_ = this->decoder_active_;
#endif
    }
  }

  {
    std::lock_guard<std::mutex> lock(this->goal_mutex_);
    this->goal_handle_ = goal_handle;
  }

  this->worker_ = std::thread(&SttNode::execute_callback, this, goal_handle);
}

void SttNode::execute_callback(
    const std::shared_ptr<GoalHandleSTT> goal_handle) {

  auto result = std::make_shared<STT::Result>();

  std::unique_lock<std::mutex> lock(this->state_mutex_);
  this->state_cv_.wait(lock, [this]() {
    return this->transcription_complete_ || this->cancel_requested_ ||
           this->stop_requested_;
  });

  this->listening_ = false;
  if (this->decoder_active_ && this->ps_ != nullptr) {
    ps_end_utt(this->ps_);
    this->decoder_active_ = false;
  }
  this->restore_default_search();

  bool cancelled = this->cancel_requested_;
  const bool stopped = this->stop_requested_;
  const bool failed = this->processing_failed_;
  auto transcription = this->transcription_msg_;
  lock.unlock();

  cancelled = cancelled || goal_handle->is_canceling();

  if (!goal_handle->is_active()) {
    return;
  }

  if (cancelled) {
    goal_handle->canceled(result);
  } else if (stopped || failed) {
    goal_handle->abort(result);
  } else {
    result->transcription = transcription;
    goal_handle->succeed(result);
  }
}

} // namespace audio_common_speech
