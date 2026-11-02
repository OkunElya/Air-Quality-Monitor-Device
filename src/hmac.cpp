#include "hmac.hpp"
#include <esp_system.h>

HmacValidator::HmacValidator() { mbedtls_md_init(&context_); }
HmacValidator::~HmacValidator() { mbedtls_md_free(&context_); }

bool HmacValidator::begin(const uint8_t *key, size_t keyLength)
{
  ready_ = false;
  mbedtls_md_free(&context_);
  mbedtls_md_init(&context_);
  if (!key || !keyLength) return false;
  const auto *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (!info || mbedtls_md_setup(&context_, info, 1) != 0 ||
      mbedtls_md_hmac_starts(&context_, key, keyLength) != 0)
  {
    mbedtls_md_free(&context_);
    mbedtls_md_init(&context_);
    return false;
  }
  esp_fill_random(salt_, sizeof(salt_));
  ready_ = true;
  return true;
}

bool HmacValidator::verifyCommand(const uint8_t *command, size_t length)
{
  if (!ready_ || !command || length <= HashSize) return false;
  const size_t payloadLength = length - HashSize;
  uint8_t hash[HashSize];
  // Stream the two parts rather than allocating a packet-sized buffer.
  if (mbedtls_md_hmac_reset(&context_) != 0 ||
      mbedtls_md_hmac_update(&context_, command, payloadLength) != 0 ||
      mbedtls_md_hmac_update(&context_, salt_, sizeof(salt_)) != 0 ||
      mbedtls_md_hmac_finish(&context_, hash) != 0)
    return false;

  // Compare every byte, including on mismatch.
  volatile uint8_t difference = 0;
  for (size_t i = 0; i < HashSize; ++i)
    difference |= hash[i] ^ command[payloadLength + i];
  if (difference) return false;

  esp_fill_random(salt_, sizeof(salt_));
  return true;
}
