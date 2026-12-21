#pragma once
#include <stdint.h>

// Hash small tiles of an 8-bit sprite, then transfer only changed horizontal
// runs. A few KB of fingerprints avoids another full-screen framebuffer.
template<int Width, int Height> class DirtyTiles {
 public:
  void invalidate() { valid_ = false; }
  template<typename Push> void present(const uint8_t* pixels, int stride, Push push) {
    if (!pixels || stride < Width) { valid_ = false; return; }
    for (int row = 0; row < kRows; ++row) {
      const int y = row * 16;
      const int height = Height - y < 16 ? Height - y : 16;
      int run = -1;
      for (int col = 0; col <= kColumns; ++col) {
        bool changed = false;
        if (col < kColumns) {
          const int x = col * 32;
          const int width = Width - x < 32 ? Width - x : 32;
          uint64_t hash = 14695981039346656037ULL;
          for (int dy = 0; dy < height; ++dy)
            for (int dx = 0; dx < width; ++dx)
              hash = (hash ^ pixels[(y + dy) * stride + x + dx]) * 1099511628211ULL;
          const int index = row * kColumns + col;
          changed = !valid_ || hashes_[index] != hash; hashes_[index] = hash;
        }
        if (changed && run < 0) run = col * 32;
        if (!changed && run >= 0) {
          const int end = col * 32 < Width ? col * 32 : Width;
          push(run, y, end - run, height); run = -1;
        }
      }
    }
    valid_ = true;
  }
 private:
  static constexpr int kColumns = (Width + 31) / 32, kRows = (Height + 15) / 16;
  uint64_t hashes_[kColumns * kRows]{};
  bool valid_ = false;
};
