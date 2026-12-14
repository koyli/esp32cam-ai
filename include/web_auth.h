#pragma once

#include <Arduino.h>

// The camera's web password, set on the board (the setup page asks for one with
// the first network) rather than compiled in. Kept in NVS as a salted
// PBKDF2-SHA256 hash. Forgetting the last network can clear it; otherwise only
// erasing the flash does (an ordinary USB flash keeps NVS).

constexpr size_t kWebPassMin = 8;
constexpr size_t kWebPassMax = 63;

bool webAuthSet();                        // a password has been set
bool webAuthCheck(const String& pass);    // false (after a pause) if wrong or none set
// Checks an "Authorization: Basic ..." header value; the user name is ignored.
bool webAuthCheckBasic(const String& header_value);
bool webAuthSetPassword(const String& pass);  // false if its length is out of range
void webAuthClear();
