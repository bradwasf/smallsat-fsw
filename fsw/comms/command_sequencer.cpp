#include "fsw/comms/command_sequencer.hpp"

namespace fsw {

namespace {

constexpr std::uint64_t kMicrosPerMilli = 1000U;

[[nodiscard]] bool is_sequence_control(std::uint16_t opcode) {
    return opcode == dict::cmd::SeqClear::kOpcode || opcode == dict::cmd::SeqAppend::kOpcode ||
           opcode == dict::cmd::SeqStart::kOpcode || opcode == dict::cmd::SeqAbort::kOpcode;
}

}

Status CommandSequencer::append(const dict::cmd::SeqAppend& command) {
    if (state_ == dict::SeqState::kRunning) {
        return Error::kNotAllowed;
    }
    const dict::CommandDescriptor* descriptor = dict::find_command(command.opcode);
    if (descriptor == nullptr || is_sequence_control(command.opcode) || command.arg_len != descriptor->arg_size ||
        command.arg_len > command.args.size()) {
        return Error::kInvalidArgument;
    }
    SequenceEntry entry{};
    entry.time_type = static_cast<dict::SeqTimeType>(command.time_type);
    entry.time_ms = command.time_ms;
    entry.opcode = command.opcode;
    entry.arg_size = command.arg_len;
    entry.args = command.args;
    return entries_.push_back(entry);
}

void CommandSequencer::clear() {
    entries_.clear();
    state_ = dict::SeqState::kIdle;
    next_ = 0;
    completed_ = false;
}

Status CommandSequencer::start(std::uint64_t now_us) {
    if (entries_.empty()) {
        return Error::kEmpty;
    }
    if (state_ == dict::SeqState::kRunning) {
        return Error::kNotAllowed;
    }
    state_ = dict::SeqState::kRunning;
    next_ = 0;
    reference_us_ = now_us;
    completed_ = false;
    return kOk;
}

std::uint8_t CommandSequencer::abort() {
    state_ = dict::SeqState::kIdle;
    return next_;
}

Result<SequenceEntry> CommandSequencer::poll(std::uint64_t now_us) {
    if (state_ != dict::SeqState::kRunning || next_ >= entries_.size()) {
        return Error::kEmpty;
    }
    const SequenceEntry& entry = entries_[next_];
    const std::uint64_t offset_us = static_cast<std::uint64_t>(entry.time_ms) * kMicrosPerMilli;
    const std::uint64_t due_us =
        entry.time_type == dict::SeqTimeType::kAbsolute ? offset_us : reference_us_ + offset_us;
    if (now_us < due_us) {
        return Error::kEmpty;
    }
    reference_us_ = now_us;
    ++next_;
    if (next_ >= entries_.size()) {
        state_ = dict::SeqState::kIdle;
        completed_ = true;
    }
    return entry;
}

bool CommandSequencer::take_completed() {
    const bool completed = completed_;
    completed_ = false;
    return completed;
}

}
