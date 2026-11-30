#!/usr/bin/env python3
import argparse
import csv
import json
import re
import statistics as st
import subprocess
import threading
import time
import urllib.request
from datetime import datetime
from pathlib import Path


def get_mediamtx_srt_stats(api_url: str, path: str) -> dict | None:
    try:
        with urllib.request.urlopen(f"{api_url}/v3/srtconns/list", timeout=1.5) as resp:
            data = json.loads(resp.read().decode())
        items = data.get("items", [])
        for item in items:
            if item.get("path") == path and item.get("state") == "publish":
                return item
        return items[0] if items else None
    except Exception:
        return None


def get_num(d: dict, *keys: str, as_float: bool = False):
    for k in keys:
        if k in d and d[k] is not None:
            return float(d[k]) if as_float else int(d[k])
    return 0.0 if as_float else 0


def percentile(values: list[float], p: float) -> float | None:
    if not values:
        return None
    s = sorted(values)
    idx = min(len(s) - 1, int(len(s) * p))
    return s[idx]


def srt_poller_worker(
    api_url: str,
    path: str,
    stop_event: threading.Event,
    samples: list[dict],
):
    prev_srt = None
    prev_id = None
    next_tick = time.monotonic()

    while not stop_event.is_set():
        now_iso = datetime.now().isoformat(timespec="seconds")
        srt = get_mediamtx_srt_stats(api_url, path)

        if srt is None:
            samples.append({
                "timestamp": now_iso,
                "online": 0,
                "reconexao": 0,
                "mbps": 0.0,
                "rtt_ms": None,
                "srt_latency_ms": None,
                "buf_ms": None,
                "pkt_recv": 0,
                "pkt_loss": 0,
                "pkt_retrans": 0,
                "pkt_drop": 0,
                "remote_addr": None,
            })
            prev_srt = None
        else:
            curr_id = srt.get("id")
            curr_recv = get_num(srt, "packetsReceived")
            curr_loss = get_num(srt, "packetsReceivedLoss", "packetsReceivedLost")
            curr_retrans = get_num(srt, "packetsReceivedRetrans")
            curr_drop = get_num(srt, "packetsReceivedDrop")

            reconnected = 0
            if prev_srt is None:
                # Primeira amostra ou retorno após período offline
                if prev_id is not None and curr_id != prev_id:
                    reconnected = 1
                d_recv = d_loss = d_retrans = d_drop = 0
            else:
                prev_recv = get_num(prev_srt, "packetsReceived")
                prev_loss = get_num(prev_srt, "packetsReceivedLoss", "packetsReceivedLost")
                prev_retrans = get_num(prev_srt, "packetsReceivedRetrans")
                prev_drop = get_num(prev_srt, "packetsReceivedDrop")

                if (curr_id and prev_id and curr_id != prev_id) or (curr_recv < prev_recv):
                    reconnected = 1
                    d_recv = curr_recv
                    d_loss = curr_loss
                    d_retrans = curr_retrans
                    d_drop = curr_drop
                else:
                    d_recv = max(0, curr_recv - prev_recv)
                    d_loss = max(0, curr_loss - prev_loss)
                    d_retrans = max(0, curr_retrans - prev_retrans)
                    d_drop = max(0, curr_drop - prev_drop)

            prev_srt = srt
            if curr_id:
                prev_id = curr_id

            samples.append({
                "timestamp": now_iso,
                "online": 1,
                "reconexao": reconnected,
                "mbps": get_num(srt, "mbpsReceiveRate", as_float=True),
                "rtt_ms": get_num(srt, "msRTT", as_float=True),
                "srt_latency_ms": get_num(srt, "msReceiveTsbPdDelay", as_float=True),
                "buf_ms": get_num(srt, "msReceiveBuf", "msRcvBuf", as_float=True),
                "pkt_recv": d_recv,
                "pkt_loss": d_loss,
                "pkt_retrans": d_retrans,
                "pkt_drop": d_drop,
                "remote_addr": srt.get("remoteAddr", "N/A"),
            })

        next_tick += 1.0
        sleep_time = next_tick - time.monotonic()
        if sleep_time > 0:
            stop_event.wait(sleep_time)


def ffprobe_worker(
    rtsp_url: str,
    stop_event: threading.Event,
    video_data: dict,
    procs: list,
):
    cmd = [
        "ffprobe",
        "-v", "error",
        "-rtsp_transport", "tcp",
        "-select_streams", "v:0",
        "-show_entries", "frame=key_frame,best_effort_timestamp_time,width,height",
        "-of", "compact=p=0",
        rtsp_url,
    ]

    while not stop_event.is_set():
        proc = subprocess.Popen(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
        )
        procs.append(proc)

        seg_timestamps = []
        seg_kf_ts = []

        try:
            for line in proc.stdout:
                if stop_event.is_set():
                    break
                fields = dict(
                    item.split("=", 1) for item in line.strip().split("|") if "=" in item
                )
                ts_str = fields.get("best_effort_timestamp_time")
                if not ts_str or ts_str == "N/A":
                    continue

                if video_data["resolution"] == "N/A" and "width" in fields and "height" in fields:
                    video_data["resolution"] = f"{fields['width']}x{fields['height']}"

                ts = float(ts_str)
                seg_timestamps.append(ts)
                if fields.get("key_frame") == "1":
                    seg_kf_ts.append(ts)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()

        if len(seg_timestamps) >= 2:
            dt = seg_timestamps[-1] - seg_timestamps[0]
            if dt > 0:
                video_data["total_frames"] += len(seg_timestamps) - 1
                video_data["total_video_s"] += dt
        video_data["frames_count"] += len(seg_timestamps)
        video_data["kf_count"] += len(seg_kf_ts)
        video_data["kf_deltas"].extend(
            t2 - t1 for t1, t2 in zip(seg_kf_ts, seg_kf_ts[1:]) if (t2 - t1) > 0
        )

        if not stop_event.is_set():
            video_data["rtsp_quedas"] += 1
            stop_event.wait(1.0)


def freezedetect_worker(
    rtsp_url: str,
    stop_event: threading.Event,
    freeze_data: dict,
    procs: list,
):
    cmd = [
        "ffmpeg",
        "-hide_banner",
        "-v", "info",
        "-rtsp_transport", "tcp",
        "-rw_timeout", "5000000",
        "-i", rtsp_url,
        "-vf", "freezedetect=n=-60dB:d=0.5",
        "-an",
        "-f", "null",
        "-",
    ]
    re_freeze = re.compile(r"freeze_duration:\s*([0-9.]+)")

    while not stop_event.is_set():
        proc = subprocess.Popen(
            cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True
        )
        procs.append(proc)
        try:
            for line in proc.stderr:
                if stop_event.is_set():
                    break
                m = re_freeze.search(line)
                if m:
                    freeze_data["durations"].append(float(m.group(1)))
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()

        if not stop_event.is_set():
            stop_event.wait(1.0)


def run_test(args) -> tuple[dict, list[dict]]:
    rtsp_url = f"{args.rtsp}/{args.path}"
    start_dt = datetime.now()
    timestamp_inicio = start_dt.isoformat(timespec="seconds")

    stop_event = threading.Event()
    samples: list[dict] = []
    procs: list[subprocess.Popen] = []

    video_data = {
        "resolution": "N/A",
        "frames_count": 0,
        "total_frames": 0,
        "total_video_s": 0.0,
        "kf_count": 0,
        "kf_deltas": [],
        "rtsp_quedas": 0,
    }
    freeze_data = {"durations": []}

    t_srt = threading.Thread(
        target=srt_poller_worker,
        args=(args.api, args.path, stop_event, samples),
        daemon=True,
    )
    t_vid = threading.Thread(
        target=ffprobe_worker,
        args=(rtsp_url, stop_event, video_data, procs),
        daemon=True,
    )

    t_srt.start()
    t_vid.start()

    t_frz = None
    if args.freeze:
        t_frz = threading.Thread(
            target=freezedetect_worker,
            args=(rtsp_url, stop_event, freeze_data, procs),
            daemon=True,
        )
        t_frz.start()

    print(f"[{timestamp_inicio}] Iniciando '{args.nome}' em '{rtsp_url}' por {args.duration}s...")
    t0 = time.monotonic()
    try:
        while (time.monotonic() - t0) < args.duration:
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n[AVISO] Teste interrompido manualmente. Salvando dados coletados...")
    finally:
        stop_event.set()
        for p in procs:
            if p.poll() is None:
                p.terminate()
        t_srt.join(timeout=3)
        t_vid.join(timeout=3)
        if t_frz:
            t_frz.join(timeout=3)

    elapsed = round(time.monotonic() - t0, 1)

    # Descarta o 1º segundo da série de deltas (onde delta é 0 por não haver amostra anterior)
    valid_samples = samples[1:] if len(samples) > 1 else samples
    n = len(valid_samples)

    online_samples = [s for s in valid_samples if s["online"] == 1]
    rtts = [s["rtt_ms"] for s in online_samples if s["rtt_ms"] is not None]
    rates = [s["mbps"] for s in online_samples]
    bufs = [s["buf_ms"] for s in online_samples if s["buf_ms"] is not None]
    srt_lats = [s["srt_latency_ms"] for s in online_samples if s["srt_latency_ms"] is not None]
    remote_addrs = [s["remote_addr"] for s in online_samples if s["remote_addr"]]

    recv_list = [s["pkt_recv"] for s in valid_samples]
    loss_list = [s["pkt_loss"] for s in valid_samples]
    retr_list = [s["pkt_retrans"] for s in valid_samples]
    drop_list = [s["pkt_drop"] for s in valid_samples]

    pkt_recv = sum(recv_list)
    pkt_loss = sum(loss_list)
    pkt_retrans = sum(retr_list)
    pkt_drop = sum(drop_list)
    reconexoes = sum(s["reconexao"] for s in samples)

    # Estatísticas por janela de 60 segundos (baseadas em descartes, como no Script 2)
    minutos_pct = [
        100.0 * sum(drop_list[i:i + 60]) / max(1, sum(recv_list[i:i + 60]) + sum(drop_list[i:i + 60]))
        for i in range(0, n, 60)
    ] if n > 0 else [0.0]

    seg_sem_dados = sum(1 for s in valid_samples if s["online"] == 0 or s["pkt_recv"] == 0)
    seg_com_descarte_pct = round(100.0 * sum(1 for x in drop_list if x > 0) / n, 1) if n > 0 else 0.0
    seg_com_retrans_pct = round(100.0 * sum(1 for x in retr_list if x > 0) / n, 1) if n > 0 else 0.0

    fps = round(video_data["total_frames"] / video_data["total_video_s"], 2) if video_data["total_video_s"] > 0 else 0.0
    kf_avg = round(st.mean(video_data["kf_deltas"]), 2) if video_data["kf_deltas"] else 0.0
    loss_pct = round(100.0 * pkt_loss / pkt_recv, 2) if pkt_recv > 0 else 0.0

    res = {
        "timestamp_inicio": timestamp_inicio,
        "nome_tentativa": args.nome,
        "duracao_s": elapsed,
        "amostras_1hz": n,
        "origem": remote_addrs[-1] if remote_addrs else "N/A",
        "resolucao": video_data["resolution"],
        "fps_real": fps,
        "frames_total": video_data["frames_count"],
        "keyframe_interval_s": kf_avg,
        "keyframes_total": video_data["kf_count"],
        "bitrate_med_mbps": round(st.median(rates), 2) if rates else 0.0,
        "bitrate_avg_mbps": round(st.mean(rates), 2) if rates else 0.0,
        "srt_latency_ms": round(srt_lats[-1], 1) if srt_lats else 0.0,
        "rtt_med_ms": round(st.median(rtts), 2) if rtts else 0.0,
        "rtt_p95_ms": round(percentile(rtts, 0.95), 2) if rtts else 0.0,
        "rtt_max_ms": round(max(rtts), 2) if rtts else 0.0,
        "buf_p95_ms": round(percentile(bufs, 0.95), 1) if bufs else 0.0,
        "buf_max_ms": round(max(bufs), 1) if bufs else 0.0,
        "pkt_recv": pkt_recv,
        "pkt_retrans": pkt_retrans,
        "pkt_loss": pkt_loss,
        "pkt_loss_pct": loss_pct,
        "pkt_drop": pkt_drop,
        "perda_min_mediana_pct": round(st.median(minutos_pct), 2),
        "pior_minuto_pct": round(max(minutos_pct), 2),
        "seg_com_descarte_pct": seg_com_descarte_pct,
        "seg_com_retrans_pct": seg_com_retrans_pct,
        "seg_sem_dados": seg_sem_dados,
        "reconexoes_srt": reconexoes,
        "quedas_rtsp": video_data["rtsp_quedas"],
        "congelamentos": len(freeze_data["durations"]) if args.freeze else "N/A",
        "maior_congelamento_s": round(max(freeze_data["durations"], default=0.0), 2) if args.freeze else "N/A",
    }

    return res, samples


def save_csv(path: Path, row: dict):
    novo = not path.exists()
    with open(path, "a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(row.keys()))
        if novo:
            writer.writeheader()
        writer.writerow(row)


def save_series_csv(path: Path, samples: list[dict]):
    if not samples:
        return
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(samples[0].keys()))
        writer.writeheader()
        writer.writerows(samples)


def print_summary(r: dict):
    print("\n" + "=" * 62)
    print(f"  TENTATIVA : {r['nome_tentativa']} ({r['timestamp_inicio']})")
    print(f"  DURAÇÃO   : {r['duracao_s']}s ({r['amostras_1hz']} amostras a 1 Hz) | Origem: {r['origem']}")
    print("=" * 62)
    print(f"  1. Resolução        : {r['resolucao']}")
    print(f"  2. Bitrate (SRT)    : {r['bitrate_med_mbps']} Mbps mediana | {r['bitrate_avg_mbps']} Mbps média")
    print(f"  3. FPS real         : {r['fps_real']} fps ({r['frames_total']} frames)")
    print(f"  4. Keyframe interval: {r['keyframe_interval_s']} s ({r['keyframes_total']} keyframes)")
    print(f"  5. Latência SRT     : {r['srt_latency_ms']} ms | Buffer P95/Máx: {r['buf_p95_ms']} / {r['buf_max_ms']} ms")
    print("-" * 62)
    print(f"  6. QUALIDADE DA REDE")
    print(f"     • RTT (med/p95/máx) : {r['rtt_med_ms']} / {r['rtt_p95_ms']} / {r['rtt_max_ms']} ms")
    print(f"     • Pacotes           : {r['pkt_recv']} recv | {r['pkt_retrans']} retrans | {r['pkt_loss']} loss ({r['pkt_loss_pct']}%) | {r['pkt_drop']} drop")
    print(f"     • Perda/min (med/pior): {r['perda_min_mediana_pct']}% / {r['pior_minuto_pct']}%")
    print(f"     • Seg c/ descarte   : {r['seg_com_descarte_pct']}% | Seg c/ retrans: {r['seg_com_retrans_pct']}%")
    print(f"     • Seg sem dados     : {r['seg_sem_dados']} s | Reconexões SRT: {r['reconexoes_srt']} | Quedas RTSP: {r['quedas_rtsp']}")
    print(f"     • Congelamentos     : {r['congelamentos']} (maior: {r['maior_congelamento_s']} s)")
    print("=" * 62)


def main():
    parser = argparse.ArgumentParser(description="Mede stream SRT/RTSP no MediaMTX e salva em CSV.")
    parser.add_argument("-n", "--nome", required=True, help="Nome/rótulo da tentativa (ex: 720p_30fps_2mbps_lat200)")
    parser.add_argument("-d", "--duration", type=int, default=600, help="Duração em segundos (padrão: 600)")
    parser.add_argument("-p", "--path", default="drone_1", help="Path do stream no MediaMTX (padrão: drone_1)")
    parser.add_argument("--rtsp", default="rtsp://localhost:8554", help="Base URL RTSP")
    parser.add_argument("--api", default="http://localhost:9997", help="URL da API do MediaMTX")
    parser.add_argument("-o", "--output", default="resultados.csv", help="CSV de resumo (padrão: resultados.csv)")
    parser.add_argument("--freeze", action="store_true", help="Ativa detecção de congelamento via ffmpeg (freezedetect)")
    parser.add_argument("--serie", action="store_true", help="Salva também o CSV segundo a segundo desta tentativa")
    args = parser.parse_args()

    res, samples = run_test(args)
    print_summary(res)

    out_path = Path(args.output)
    save_csv(out_path, res)
    print(f"Resumo adicionado em: {out_path.resolve()}")

    if args.serie:
        safe_name = re.sub(r"[^a-zA-Z0-9_-]+", "_", args.nome)
        ts_tag = res["timestamp_inicio"].replace(":", "-")
        serie_path = out_path.parent / f"serie_{ts_tag}_{safe_name}.csv"
        save_series_csv(serie_path, samples)
        print(f"Série 1 Hz salva em : {serie_path.resolve()}")


if __name__ == "__main__":
    main()