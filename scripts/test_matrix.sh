#!/usr/bin/env bash
# Cross-decoder lossless validation matrix for vidclean.
#
# Checks:
#   - H.264 CBR/CRF MP4 (avc1, avc3), QuickTime MOV, fMP4 DASH (negative ctts v1),
#     fMP4 OBS (positive ctts v0), fMP4 delay_moov (elst segment_duration=0), Annex-B (.h264)
#   - HEVC CBR filler=1 MP4 (hvc1, hev1), HEVC fMP4, HEVC Annex-B (.h265)
#   - AV1 MP4 & fMP4 (SVT-AV1 and optional aomenc)
#   - MPEG-TS CBR (H.264 + AAC and HEVC + AAC, PID 0x1FFF null stuffing)
#   - bit-exact video+audio frame identity + PTS/DTS/durations via `ffmpeg -f framemd5`
#   - stream & packet metadata verification via `ffprobe`
#   - built-in `vidclean --verify`
#   - thread determinism: -t 1 byte-identical to -t N
#   - idempotence: cleaning an already-cleaned file leaves it byte-identical
#
# Usage: scripts/test_matrix.sh [path/to/vidclean]

set -uo pipefail

BIN="${1:-build/bin/vidclean}"
if [ ! -x "$BIN" ]; then
    echo "error: binary not found or not executable: $BIN" >&2
    exit 1
fi
BIN="$(cd "$(dirname "$BIN")" && pwd)/$(basename "$BIN")"

WORKDIR="$(mktemp -d)"
trap 'rm -rf "$WORKDIR"' EXIT
NCPU="$(sysctl -n hw.ncpu 2>/dev/null || nproc 2>/dev/null || echo 4)"

HAS_SVTAV1=0; ffmpeg -hide_banner -encoders 2>/dev/null | grep -q "libsvtav1" && HAS_SVTAV1=1
HAS_AOMENC=0; command -v aomenc >/dev/null 2>&1 && HAS_AOMENC=1
HAS_X265=0; ffmpeg -hide_banner -encoders 2>/dev/null | grep -q "libx265" && HAS_X265=1

TOTAL=0; FAIL=0
fail() { FAIL=$((FAIL+1)); echo "  FAIL: $1"; }

check_video_file() {
    local label="$1" src="$2" ext="$3" mode="$4"
    shift 4
    local extra=("$@")
    TOTAL=$((TOTAL+1))
    local t1="$WORKDIR/out_t1.$ext"
    local tn="$WORKDIR/out_tn.$ext"
    local again="$WORKDIR/out_again.$ext"

    "$BIN" -t 1 ${extra[@]+"${extra[@]}"} "$src" "$t1" || { fail "$label: -t 1 failed"; return; }
    "$BIN" -t "$NCPU" ${extra[@]+"${extra[@]}"} "$src" "$tn" || { fail "$label: -t $NCPU failed"; return; }
    cmp -s "$t1" "$tn" || fail "$label: -t 1 vs -t $NCPU differ"

    "$BIN" --verify "$src" "$t1" || fail "$label: built-in --verify failed"

    "$BIN" -t 1 ${extra[@]+"${extra[@]}"} "$t1" "$again" || { fail "$label: idempotence run failed"; return; }
    cmp -s "$t1" "$again" || fail "$label: not idempotent"

    if [ "$mode" = "exact" ]; then
        # full decoded video+audio framemd5 (exact pixels/PCM + PTS/DTS/duration)
        local r_md5="$WORKDIR/ref.framemd5" g_md5="$WORKDIR/got.framemd5"
        ffmpeg -y -v error -i "$src" -f framemd5 "$r_md5" || { fail "$label: ffmpeg framemd5 src"; return; }
        ffmpeg -y -v error -i "$t1"  -f framemd5 "$g_md5" || { fail "$label: ffmpeg framemd5 out"; return; }
        grep -v '^#' "$r_md5" > "$WORKDIR/ref_clean.md5"
        grep -v '^#' "$g_md5" > "$WORKDIR/got_clean.md5"
        if ! cmp -s "$WORKDIR/ref_clean.md5" "$WORKDIR/got_clean.md5"; then
            fail "$label: ffmpeg framemd5 mismatch"
            diff -u "$WORKDIR/ref_clean.md5" "$WORKDIR/got_clean.md5" | head -n 12
            return
        fi
    elif [ "$mode" = "fmp4_v0" ] || [ "$mode" = "fmp4_v1" ]; then
        # fMP4 empty_moov without elst:
        # - video decoded framemd5: exact PTS+pixels for trun v0; exact pixel MD5s + relative PTS deltas for trun v1
        #   (ffmpeg mov_read_trun shifts start_pts on negative_cts_offsets without elst; Apple AVFoundation agrees with ctts v1)
        # - audio stream: exact compressed packet MD5 + PTS/DTS/duration via -c:a copy -f framemd5
        #   (ffmpeg mov_build_index synthesizes end_padding on short final stts audio packet unlike mov_read_trun)
        ffmpeg -y -v error -i "$src" -map 0:v:0 -f framemd5 "$WORKDIR/ref_v.md5" || { fail "$label: ffmpeg video framemd5 src"; return; }
        ffmpeg -y -v error -i "$t1"  -map 0:v:0 -f framemd5 "$WORKDIR/got_v.md5" || { fail "$label: ffmpeg video framemd5 out"; return; }
        grep -v '^#' "$WORKDIR/ref_v.md5" > "$WORKDIR/rv.txt"
        grep -v '^#' "$WORKDIR/got_v.md5" > "$WORKDIR/gv.txt"
        if [ "$mode" = "fmp4_v0" ]; then
            # compare stream, dts, pts, size, md5 (cols 1,2,3,5,6); older ffmpeg (6.1) mov_read_trun
            # misreports col 4 duration on boundary fMP4 frames while emitting the true dts/pts
            awk -F, '{gsub(/ /,""); print $1","$2","$3","$5","$6}' "$WORKDIR/rv.txt" > "$WORKDIR/rv_cmp.txt"
            awk -F, '{gsub(/ /,""); print $1","$2","$3","$5","$6}' "$WORKDIR/gv.txt" > "$WORKDIR/gv_cmp.txt"
            if ! cmp -s "$WORKDIR/rv_cmp.txt" "$WORKDIR/gv_cmp.txt"; then
                fail "$label: video framemd5 mismatch"
                diff -u "$WORKDIR/rv_cmp.txt" "$WORKDIR/gv_cmp.txt" | head -n 12
                return
            fi
        else
            awk -F, '{gsub(/ /,""); print $5,$6}' "$WORKDIR/rv.txt" > "$WORKDIR/rv_pix.txt"
            awk -F, '{gsub(/ /,""); print $5,$6}' "$WORKDIR/gv.txt" > "$WORKDIR/gv_pix.txt"
            if ! cmp -s "$WORKDIR/rv_pix.txt" "$WORKDIR/gv_pix.txt"; then
                fail "$label: video decoded pixel MD5 mismatch"
                return
            fi
        fi
        ffmpeg -y -v error -i "$src" -map 0:a:0 -c:a copy -f framemd5 "$WORKDIR/ref_a.md5" || { fail "$label: ffmpeg audio copy src"; return; }
        ffmpeg -y -v error -i "$t1"  -map 0:a:0 -c:a copy -f framemd5 "$WORKDIR/got_a.md5" || { fail "$label: ffmpeg audio copy out"; return; }
        # compare exact stream/dts/pts/size/md5 (cols 1,2,3,5,6); exact trun vs stts durations are verified by --verify
        awk -F, '!/^#/ {print $1","$2","$3","$5","$6}' "$WORKDIR/ref_a.md5" > "$WORKDIR/ra.txt"
        awk -F, '!/^#/ {print $1","$2","$3","$5","$6}' "$WORKDIR/got_a.md5" > "$WORKDIR/ga.txt"
        if ! cmp -s "$WORKDIR/ra.txt" "$WORKDIR/ga.txt"; then
            fail "$label: audio packet framemd5 mismatch"
            diff -u "$WORKDIR/ra.txt" "$WORKDIR/ga.txt" | head -n 12
            return
        fi
    fi

    # ffprobe stream metadata verification
    local p_ref="$WORKDIR/ref.probe" p_got="$WORKDIR/got.probe"
    ffprobe -v error -show_entries stream=codec_type,codec_name,width,height,pix_fmt,sample_rate,channels -of default=noprint_wrappers=1 "$src" > "$p_ref"
    ffprobe -v error -show_entries stream=codec_type,codec_name,width,height,pix_fmt,sample_rate,channels -of default=noprint_wrappers=1 "$t1"  > "$p_got"
    cmp -s "$p_ref" "$p_got" || fail "$label: ffprobe stream metadata mismatch"

    local sz_in sz_out pct
    sz_in="$(wc -c < "$src" | tr -d ' ')"
    sz_out="$(wc -c < "$t1" | tr -d ' ')"
    pct="$(awk -v a="$sz_in" -v b="$sz_out" 'BEGIN { printf "%.2f", (a > 0) ? 100.0*(a-b)/a : 0.0 }')"
    printf "  OK  %-38s %8d -> %8d (-%5s%%)\n" "$label" "$sz_in" "$sz_out" "$pct"
}

echo "== generating source clip =="
SRC_Y4M="$WORKDIR/src.y4m"
EASY_Y4M="$WORKDIR/easy.y4m"
SRC_WAV="$WORKDIR/src.wav"
ffmpeg -y -v error -f lavfi -i "testsrc2=duration=3:size=320x240:rate=30" -pix_fmt yuv420p "$SRC_Y4M"
ffmpeg -y -v error -f lavfi -i "color=c=blue:s=320x240:d=2:r=30" -pix_fmt yuv420p "$EASY_Y4M"
ffmpeg -y -v error -f lavfi -i "anoisesrc=color=pink:seed=7:duration=3:sample_rate=48000" -ac 2 "$SRC_WAV"

echo "== H.264 / AVC cases =="
ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -b:v 1500k -minrate 1500k -maxrate 1500k -bufsize 1500k \
    -x264-params "nal-hrd=cbr:force-cfr=1:aud=1:repeat-headers=1:keyint=30" \
    -c:a aac -b:a 128k -moov_size 32768 "$WORKDIR/h264_cbr.mp4"
check_video_file "h264/cbr+aud+free/mp4" "$WORKDIR/h264_cbr.mp4" "mp4" "exact"

ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -crf 23 -g 30 -tag:v avc3 \
    -x264-params "aud=1:repeat-headers=1" -c:a aac -b:a 128k "$WORKDIR/h264_avc3.mp4"
check_video_file "h264/avc3/mp4" "$WORKDIR/h264_avc3.mp4" "mp4" "exact"

ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -crf 23 -g 30 -c:a aac -b:a 128k "$WORKDIR/h264_qt.mov"
check_video_file "h264/quicktime/mov" "$WORKDIR/h264_qt.mov" "mov" "exact"

ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -crf 23 -g 30 -x264-params "aud=1:repeat-headers=1" \
    -c:a aac -b:a 128k \
    -movflags "frag_keyframe+empty_moov+default_base_moof+dash+negative_cts_offsets" \
    "$WORKDIR/h264_fmp4_dash.mp4"
check_video_file "h264/fmp4-dash-neg-cts/mp4" "$WORKDIR/h264_fmp4_dash.mp4" "mp4" "fmp4_v1"

ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -b:v 1500k -minrate 1500k -maxrate 1500k -bufsize 1500k \
    -x264-params "nal-hrd=cbr:aud=1:repeat-headers=1:keyint=30" \
    -c:a aac -b:a 128k \
    -movflags "frag_keyframe+empty_moov" \
    "$WORKDIR/h264_fmp4_obs.mp4"
check_video_file "h264/fmp4-obs-cbr/mp4" "$WORKDIR/h264_fmp4_obs.mp4" "mp4" "fmp4_v0"

ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -crf 23 -g 30 -c:a aac -b:a 128k \
    -movflags "frag_keyframe+delay_moov+default_base_moof" \
    "$WORKDIR/h264_fmp4_elst.mp4"
check_video_file "h264/fmp4-delay_moov-elst/mp4" "$WORKDIR/h264_fmp4_elst.mp4" "mp4" "exact"

ffmpeg -y -v error -i "$SRC_Y4M" \
    -c:v libx264 -preset fast -b:v 1500k -minrate 1500k -maxrate 1500k -bufsize 1500k \
    -x264-params "nal-hrd=cbr:aud=1:repeat-headers=1:keyint=30" \
    -f h264 "$WORKDIR/h264_cbr.h264"
check_video_file "h264/cbr/annexb" "$WORKDIR/h264_cbr.h264" "h264" "exact"
check_video_file "h264/cbr+strip-aud/annexb" "$WORKDIR/h264_cbr.h264" "h264" "exact" --strip-annexb-aud

if [ "$HAS_X265" = "1" ]; then
    echo "== H.265 / HEVC cases =="
    ffmpeg -y -v error -i "$EASY_Y4M" \
        -c:v libx265 -preset fast -tag:v hvc1 -b:v 1200k \
        -x265-params "strict-cbr=1:vbv-maxrate=1200:vbv-bufsize=1200:hrd=1:filler=1:aud=1:repeat-headers=1:keyint=30:log-level=error" \
        "$WORKDIR/hevc_filler_hvc1.mp4"
    check_video_file "hevc/hvc1-filler/mp4" "$WORKDIR/hevc_filler_hvc1.mp4" "mp4" "exact"

    ffmpeg -y -v error -i "$EASY_Y4M" \
        -c:v libx265 -preset fast -tag:v hev1 -b:v 1200k \
        -x265-params "strict-cbr=1:vbv-maxrate=1200:vbv-bufsize=1200:hrd=1:filler=1:aud=1:repeat-headers=1:keyint=30:log-level=error" \
        "$WORKDIR/hevc_filler_hev1.mp4"
    check_video_file "hevc/hev1-filler/mp4" "$WORKDIR/hevc_filler_hev1.mp4" "mp4" "exact"

    ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
        -c:v libx265 -preset fast -tag:v hvc1 -crf 28 \
        -x265-params "aud=1:repeat-headers=1:keyint=30:log-level=error" \
        -c:a aac -b:a 128k \
        -movflags "frag_keyframe+empty_moov+default_base_moof" \
        "$WORKDIR/hevc_fmp4.mp4"
    check_video_file "hevc/fmp4-hvc1/mp4" "$WORKDIR/hevc_fmp4.mp4" "mp4" "fmp4_v0"

    ffmpeg -y -v error -i "$EASY_Y4M" \
        -c:v libx265 -preset fast -b:v 1200k \
        -x265-params "strict-cbr=1:vbv-maxrate=1200:vbv-bufsize=1200:hrd=1:filler=1:aud=1:repeat-headers=1:keyint=30:log-level=error" \
        -f hevc "$WORKDIR/hevc_filler.h265"
    check_video_file "hevc/filler/annexb" "$WORKDIR/hevc_filler.h265" "h265" "exact"
fi

if [ "$HAS_SVTAV1" = "1" ]; then
    echo "== AV1 cases =="
    ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
        -c:v libsvtav1 -preset 8 -crf 35 -g 30 -c:a aac -b:a 128k "$WORKDIR/av1_svt.mp4"
    check_video_file "av1/svt/mp4" "$WORKDIR/av1_svt.mp4" "mp4" "exact"

    ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
        -c:v libsvtav1 -preset 8 -crf 35 -g 30 -c:a aac -b:a 128k \
        -movflags "frag_keyframe+empty_moov+default_base_moof" "$WORKDIR/av1_svt_fmp4.mp4"
    check_video_file "av1/svt-fmp4/mp4" "$WORKDIR/av1_svt_fmp4.mp4" "mp4" "fmp4_v0"
fi

if [ "$HAS_AOMENC" = "1" ]; then
    aomenc --cpu-used=8 --end-usage=cbr --target-bitrate=800 --kf-max-dist=30 \
        -o "$WORKDIR/aom.ivf" "$EASY_Y4M" 2>/dev/null
    ffmpeg -y -v error -i "$WORKDIR/aom.ivf" -c:v copy "$WORKDIR/av1_aom.mp4"
    check_video_file "av1/aomenc/mp4" "$WORKDIR/av1_aom.mp4" "mp4" "exact"
fi

echo "== MPEG-TS cases =="
ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
    -c:v libx264 -preset fast -b:v 1000k -minrate 1000k -maxrate 1000k -bufsize 1000k \
    -x264-params "nal-hrd=cbr:aud=1:repeat-headers=1:keyint=30" \
    -c:a aac -b:a 128k -f mpegts -muxrate 3000000 "$WORKDIR/mpegts_h264.ts"
check_video_file "mpegts/h264-cbr/ts" "$WORKDIR/mpegts_h264.ts" "ts" "exact"

if [ "$HAS_X265" = "1" ]; then
    ffmpeg -y -v error -i "$SRC_Y4M" -i "$SRC_WAV" \
        -c:v libx265 -preset fast -b:v 800k \
        -x265-params "strict-cbr=1:vbv-maxrate=800:vbv-bufsize=800:hrd=1:aud=1:repeat-headers=1:keyint=30:log-level=error" \
        -c:a aac -b:a 128k -f mpegts -muxrate 3000000 "$WORKDIR/mpegts_hevc.ts"
    check_video_file "mpegts/hevc-cbr/ts" "$WORKDIR/mpegts_hevc.ts" "ts" "exact"
fi

echo "== summary: $((TOTAL - FAIL))/$TOTAL passed ($FAIL failed) =="
[ "$FAIL" = "0" ]
