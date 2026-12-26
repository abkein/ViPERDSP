# ViPERDSP

ViPERDSP is a standalone audio processing library that provides various audio effects and enhancements. It can be integrated into different applications and platforms to enhance audio quality and provide a better listening experience.

## Dynamic EQ detection

Each band selects a stereo-linked detector. Broadband (0) uses the input to the band.
Band-linked (1) uses a unity-peak band-pass at the application frequency and Q.
Custom (2) cascades fourth-order Butterworth high-pass and low-pass sections with
independent cutoffs. The audio path still uses only the chosen peak or shelf filter.
An invalid range or a cutoff at or above Nyquist bypasses the affected band.

The indexed integer parameters are `0x102A9` (mode), `0x102AA` (lower Hz) and `0x102AB`
(upper Hz). A full snapshot appends ten `DynamicEqDetectorParams` records after the
original bands. Older snapshots restore the Broadband defaults. The decoder also accepts
Android 2.1.2 layouts without separate master output gains, using unity gain for each channel.

### Host regression test

The following example uses GCC. The extra includes supply standard declarations missing
from several existing translation units on Linux.

```sh
cmake -S . -B build/host -DBUILD_TESTING=ON \
  -DCMAKE_C_FLAGS=-ffat-lto-objects \
  -DCMAKE_CXX_FLAGS="-include cstdint -include cstring -include cmath -ffat-lto-objects"
cmake --build build/host -j4
ctest --test-dir build/host -V
```

## Credits and Legal Notice

- **Original work**: Zhuhang and ViPER520 (ViPER4Android)
- **Reverse engineering**: [Martmists](https://github.com/Martmists-GH), [Iscle](https://github.com/iscle) and [likelikeslike](https://github.com/likelikeslike) ([AndroidAudioMods/ViPERFX_RE](https://github.com/AndroidAudioMods/ViPERFX_RE) and [likelikeslike/ViPERFX_RE](https://github.com/likelikeslike/ViPERFX_RE))

This is reverse-engineered code. The original intellectual property belongs to Zhuhang and ViPER520. The [AndroidAudioMods/ViPERFX_RE](https://github.com/AndroidAudioMods/ViPERFX_RE) project carries no license and it treated as All Rights Reserved. This project is provided for personal use only. It must not be used for any commercial purpose.
