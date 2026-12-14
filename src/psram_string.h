#pragma once
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <string.h>
#include <memory>
#include <utility>

// Large exports must never fall back to scarce internal/DMA RAM. Fixed capacity,
// sticky failure, move-only ownership: a partial JSON can never be published.
class PsramString {
 public:
  class ScratchRow;
  PsramString() = default;
  ~PsramString() { free(data_); }
  PsramString(const PsramString&) = delete;
  PsramString& operator=(const PsramString&) = delete;
  PsramString(PsramString&& s) noexcept { swap(s); }
  PsramString& operator=(PsramString&& s) noexcept { swap(s); return *this; }
  bool reserve(size_t capacity) {
    if (data_) return capacity <= capacity_;
    data_ = static_cast<char*>(heap_caps_malloc(capacity + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!data_) { fail("reserve"); return false; }
    capacity_ = capacity; data_[0] = 0; return true;
  }
  void clear() {
    length_ = 0; failure_ = nullptr;
    if (data_) data_[0] = 0;
  }
  PsramString& operator+=(const char* s) { append(s, strlen(s)); return *this; }
  PsramString& operator+=(const String& s) { append(s.c_str(), s.length()); return *this; }
  void append(const char* s, size_t n) {
    if (failure_) return;
    if (!data_) { fail("reserve"); return; }
    if (n > capacity_ - length_) { fail("capacity"); return; }
    memcpy(data_ + length_, s, n); length_ += n; data_[length_] = 0;
    checkpoint();
  }
  // Export owner only, outside application locks; disabled for other users.
  using Progress = void (*)(void*, size_t);
  void setProgress(Progress progress, void* context = nullptr) {
    progress_ = progress; progress_context_ = context;
  }
  // Formatting or rejecting an optional row may consume time without appending bytes.
  void checkpoint() const { if (progress_) progress_(progress_context_, length_); }
  size_t length() const { return length_; }
  // The owner may borrow unused storage only while the string remains sealed.
  void* unusedTail(size_t bytes, size_t alignment) {
    if (!ok() || !bytes || !alignment || (alignment & (alignment - 1))) return nullptr;
    void* cursor = data_ + length_ + 1;  // preserve the published NUL as well
    size_t space = capacity_ - length_;
    return std::align(alignment, bytes, cursor, space);
  }
  const char* c_str() const { return data_ ? data_ : ""; }
  bool ok() const { return data_ && !failure_; }
  const char* failureReason() const { return failure_ ? failure_ : (data_ ? nullptr : "reserve"); }
  // Callers use string literals. Preserve the first error through cleanup and footer appends.
  void fail(const char* reason = "build") { if (!failure_) failure_ = reason; }
 private:
  void swap(PsramString& s) {
    std::swap(data_, s.data_); std::swap(length_, s.length_);
    std::swap(capacity_, s.capacity_); std::swap(failure_, s.failure_);
    std::swap(progress_, s.progress_); std::swap(progress_context_, s.progress_context_);
  }
  char* data_ = nullptr;
  size_t length_ = 0, capacity_ = 0;
  const char* failure_ = nullptr;
  Progress progress_ = nullptr;
  void* progress_context_ = nullptr;
};

// One export owner, before sealing. Reserve the high end of its existing
// allocation for a temporary row, excluding it from ALL appends to the
// growing JSON. Each string retains a separate NUL, even at exact capacity.
class PsramString::ScratchRow {
 public:
  ScratchRow(PsramString& out, size_t bytes) : out_(out), original_(out.capacity_) {
    if (!out.ok() || bytes >= original_ - out.length_) {
      out.fail("foot_row_space");
      return;
    }
    out.capacity_ -= bytes + 1;
    row_.data_ = out.data_ + out.capacity_ + 1;
    row_.capacity_ = bytes;
    row_.clear();
  }
  ~ScratchRow() {
    row_.data_ = nullptr;  // The allocation belongs to out_.
    out_.capacity_ = original_;
  }
  ScratchRow(const ScratchRow&) = delete;
  ScratchRow& operator=(const ScratchRow&) = delete;
  void clear() { row_.clear(); }
  bool ok() const { return row_.ok(); }
  const char* c_str() const { return row_.c_str(); }
  void operator+=(const char* s) { row_ += s; }
  void operator+=(const String& s) { row_ += s; }
 private:
  PsramString& out_;
  const size_t original_;
  PsramString row_;
};
