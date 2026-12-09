OUTPUT_DIR="./tests/test03-fortigate-pc-over-wifi"
DURATION_S=120              # 2 min
NAME="internet-fortigate-pc-with-wifi"
RESOLUTION="720p"
FPS="30"
BITRATE_MBPS="8"
LATENCY_MS="1200"
KEYFRAME_INTERVAL_S="1"

python3 ./deps/check_stats.py --nome "${NAME}_${RESOLUTION}_${FPS}fps_bitrate${BITRATE_MBPS}mbps_lat${LATENCY_MS}ms_gop${KEYFRAME_INTERVAL_S}s" -d "$DURATION_S" --freeze --serie -o "${OUTPUT_DIR}/resultados.csv"
