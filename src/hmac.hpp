#pragma once

#include <stddef.h>
#include <stdint.h>
#include <mbedtls/md.h>

// Adapted from Hardly-Working/code/src/hmac.hpp. Wire format:
// payload || HMAC-SHA256(key, payload || current 32-byte salt).
// Use from one task only; a successful verification consumes the salt.
class HmacValidator
{
public:
  static constexpr size_t HashSize = 32;
  HmacValidator();
  ~HmacValidator();
  HmacValidator(const HmacValidator &) = delete;
  HmacValidator &operator=(const HmacValidator &) = delete;

  bool begin(const uint8_t *key, size_t keyLength);
  bool verifyCommand(const uint8_t *command, size_t length);
  bool ready() const { return ready_; }
  const uint8_t *salt() const { return salt_; }

private:
  mbedtls_md_context_t context_;
  bool ready_ = false;
  uint8_t salt_[HashSize] = {};
};
