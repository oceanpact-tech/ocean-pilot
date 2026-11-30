OUTPUT_DIR="outputs"
DURATION_S=10              # 10 min
NAME="local"
RESOLUTION="720p"
FPS="30"
BITRATE_MBPS="3"
LATENCY_MS="800"
KEYFRAME_INTERVAL_S="1"

python3 check_stats.py --nome "$NAME_$RESOLUTION_$FPS_$BITRATE_MBPS_$LATENCY_MS_$KEYFRAME_INTERVAL_S" -d "$DURATION_S" --freeze --serie -o outputs/resultados.csv