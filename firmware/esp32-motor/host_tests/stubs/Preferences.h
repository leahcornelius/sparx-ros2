// The board's saved settings. The simulation keeps only the one that is used.
#pragma once
#include <stddef.h>

class Preferences {
 public:
  bool begin(const char* name, bool readOnly);
  bool getBool(const char* key, bool otherwise);
  size_t putBool(const char* key, bool value);
  void end();

 private:
  bool readOnly_ = true;
};
