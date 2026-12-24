# vidclean

Zero-dependency C++17 lossless video framing and container cleaner (`vidclean_lib` + CLI `vidclean`). Part of the [chisel](https://github.com/Snesnopic/chisel) ecosystem.

## What it does (100% lossless — no pixel decoding or re-encoding)

- **H.264 / AVC framing** (ISOBMFF `avc1`/`avc2`/`avc3`/`avc4` & Annex-B):
  - Strips `filler_data` NAL units (`nal_unit_type == 12`).
  - Strips SEI `filler_payload` (`payloadType == 3`, with full RBSP unescape/re-escape while preserving all other SEI messages including `user_data_unregistered`, closed captions, HDR metadata, and timing SEI).
  - Strips redundant `AUD` (`nal_unit_type == 9`) in ISOBMFF (opt-in `--strip-annexb-aud` for raw Annex-B).
  - Strips redundant in-band SPS/PPS identical to `avcC` in `avc1`/`avc2` (never `avc3`/`avc4`, and automatically halts on any mid-stream parameter set change).
- **H.265 / HEVC framing** (ISOBMFF `hvc1`/`hev1` & Annex-B):
  - Strips `FD_NUT` filler NAL units (`nal_unit_type == 38`).
  - Strips prefix/suffix SEI `filler_payload` (`payloadType == 3`).
  - Strips redundant `AUD_NUT` (`nal_unit_type == 35`) in ISOBMFF.
  - Strips redundant in-band VPS/SPS/PPS identical to `hvcC` in `hvc1` (never `hev1`, halts on mid-stream changes).
- **AV1 framing** (ISOBMFF `av01`):
  - Strips `OBU_PADDING` (`obu_type == 15`) and `OBU_TEMPORAL_DELIMITER` (`obu_type == 2`).
  - Re-encodes non-minimal LEB128 `obu_size` fields to minimal byte width.
- **ISOBMFF (`.mp4`, `.mov`, `.m4v`, `.3gp`):**
  - Defragments fMP4 (`moof`/`traf`/`trun` → single fast-start `moov` + `mdat`), rebuilding `stts`, `ctts` (v0/v1), `stss`, `sdtp` (when non-trivial dependency flags are present), `stsc`, `stsz`, `stco`/`co64`, durations, and indefinite `elst` entries while preserving all tracks and metadata.
  - Strips empty or all-zero `free`/`skip`/`wide` boxes (preserving non-zero camera metadata in `free`/`skip`) and safely compacts all-zero or stale-`moov`/`moof` unreferenced byte gaps in `mdat` (never touching non-zero camera gaps or PCM tracks with QuickTime `stsz=1` mismatches).
  - Refuses DRM (`enca`/`encv`/`saio`/`pssh`/`senc`/`sinf`), `iloc`, QuickTime `cmov`/`rmra`, C2PA manifests, camera absolute-offset boxes (`gps `), `hint` tracks, external `dref`, ambiguous short `elst` in fMP4, `emsg`/`prft`/unknown fragment boxes, and read-only or hard-linked replacement targets, leaving originals untouched.
- **MPEG-TS (`.ts`):**
  - Strips 188-byte NULL stuffing packets (`PID == 0x1FFF`), validating `0x47` sync across the entire file. (192-byte BDAV/M2TS and truncated streams are skipped with a diagnostic warning.)
- **HRD CBR note:**
  - Removing filler NALs/SEI filler leaves every decoded pixel and timestamp bit-exact, but a bitstream that declares `cbr_flag = 1` in its SPS VUI HRD parameters will no longer match its constant HRD bitrate; use `--no-strip-filler` if strict broadcast/HRD CBR conformance is required.

## Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Usage

```bash
vidclean input.mp4 output.mp4
vidclean -v input.ts                 # atomic in-place clean
vidclean --verify orig.mp4 out.mp4   # built-in lossless verification
```

## License

MIT
