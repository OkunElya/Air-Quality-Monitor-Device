#include "hmac.hpp"
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

static uint8_t randomByte = 0;
static bool failFinish = false;

void esp_fill_random(void *buffer, size_t length)
{
  auto *bytes = static_cast<uint8_t *>(buffer);
  for (size_t i = 0; i < length; ++i) bytes[i] = randomByte++;
}

extern "C" int __real_mbedtls_md_hmac_finish(mbedtls_md_context_t *, unsigned char *);
extern "C" int __wrap_mbedtls_md_hmac_finish(mbedtls_md_context_t *context, unsigned char *output)
{
  return failFinish ? -1 : __real_mbedtls_md_hmac_finish(context, output);
}

static std::vector<uint8_t> decode(const char *hex)
{
  std::vector<uint8_t> bytes;
  for (; *hex; hex += 2)
  {
    unsigned value;
    assert(std::sscanf(hex, "%2x", &value) == 1);
    bytes.push_back(static_cast<uint8_t>(value));
  }
  return bytes;
}

int main()
{
  // Golden packets generated independently with Python's hmac.digest().
  const auto first = decode("010153f7c87562f7a9f5c33bea5b1b82ca6fb3a8cb1a54f68f9891ef3002921eaeea");
  const auto second = decode("04020a11c801068084827fe6aae6d7c515218def006c69f631c943776732ff9d956f");
  const uint8_t key[] = "test-secret";
  HmacValidator validator;
  assert(!validator.verifyCommand(first.data(), first.size()));
  assert(!validator.begin(nullptr, 10));
  assert(!validator.begin(key, 0));
  assert(validator.begin(key, sizeof(key) - 1));
  assert(validator.ready());
  std::array<uint8_t, 32> salt;
  std::memcpy(salt.data(), validator.salt(), salt.size());
  for (size_t i = 0; i < salt.size(); ++i) assert(salt[i] == i);

  // Truncation and missing payloads must never authenticate.
  assert(!validator.verifyCommand(nullptr, first.size()));
  for (size_t length = 0; length < first.size(); ++length)
    assert(!validator.verifyCommand(first.data(), length));

  // Changes to either the payload or any signature byte are rejected.
  for (size_t i = 0; i < first.size(); ++i)
  {
    auto changed = first;
    changed[i] ^= 1;
    assert(!validator.verifyCommand(changed.data(), changed.size()));
    assert(std::memcmp(salt.data(), validator.salt(), salt.size()) == 0);
  }

  // A crypto backend error must fail closed and leave the salt usable.
  failFinish = true;
  assert(!validator.verifyCommand(first.data(), first.size()));
  assert(std::memcmp(salt.data(), validator.salt(), salt.size()) == 0);
  failFinish = false;

  assert(validator.verifyCommand(first.data(), first.size()));
  assert(std::memcmp(salt.data(), validator.salt(), salt.size()) != 0);
  assert(!validator.verifyCommand(first.data(), first.size())); // Replay.
  assert(validator.verifyCommand(second.data(), second.size()));
  assert(!validator.verifyCommand(second.data(), second.size()));

  // Reinitialization clears an earlier key; an empty key disables validation.
  assert(!validator.begin(key, 0));
  assert(!validator.ready());
  assert(!validator.verifyCommand(first.data(), first.size()));
  std::puts("HMAC tests passed");
}
