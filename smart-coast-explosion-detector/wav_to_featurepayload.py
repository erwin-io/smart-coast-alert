import argparse
import json
from pathlib import Path

import librosa
import numpy as np
import requests


SAMPLE_RATE = 16000
FFT_SIZE = 512
HOP_SIZE = 512
TIME_FRAMES = 32
MEL_BINS = 20
FEATURE_TYPE = 1

TOTAL_SAMPLES = TIME_FRAMES * HOP_SIZE  # 16384


def hz_to_mel(hz: float) -> float:
    return 2595.0 * np.log10(1.0 + hz / 700.0)


def mel_to_hz(mel: float) -> float:
    return 700.0 * (10 ** (mel / 2595.0) - 1.0)


def build_mel_edges() -> np.ndarray:
    mel_min = hz_to_mel(0.0)
    mel_max = hz_to_mel(SAMPLE_RATE / 2.0)
    edges = []

    for i in range(MEL_BINS + 2):
        mel = mel_min + (mel_max - mel_min) * (i / (MEL_BINS + 1))
        hz = mel_to_hz(mel)
        bin_idx = int(np.floor(((FFT_SIZE + 1) * hz) / SAMPLE_RATE))
        bin_idx = max(0, min(bin_idx, FFT_SIZE // 2))
        edges.append(bin_idx)

    return np.array(edges, dtype=np.int32)


MEL_EDGES = build_mel_edges()


def load_audio_mono_16k(path: Path) -> np.ndarray:
    audio, _ = librosa.load(str(path), sr=SAMPLE_RATE, mono=True)
    if audio is None or len(audio) == 0:
        raise ValueError(f"Failed to load audio: {path}")

    audio = np.asarray(audio, dtype=np.float32)

    peak = np.max(np.abs(audio))
    if peak > 0:
        audio = audio / peak

    if len(audio) < TOTAL_SAMPLES:
        audio = np.pad(audio, (0, TOTAL_SAMPLES - len(audio)))
    else:
        audio = audio[:TOTAL_SAMPLES]

    return audio


def extract_sender_compatible_feature(audio: np.ndarray) -> np.ndarray:
    if len(audio) < TOTAL_SAMPLES:
        audio = np.pad(audio, (0, TOTAL_SAMPLES - len(audio)))
    else:
        audio = audio[:TOTAL_SAMPLES]

    mel_energy = np.zeros((TIME_FRAMES, MEL_BINS), dtype=np.float32)

    for t in range(TIME_FRAMES):
        start = t * HOP_SIZE
        frame = audio[start:start + FFT_SIZE]

        if len(frame) < FFT_SIZE:
            frame = np.pad(frame, (0, FFT_SIZE - len(frame)))

        frame = frame * np.hamming(FFT_SIZE).astype(np.float32)
        spec = np.fft.rfft(frame, n=FFT_SIZE)
        power = (np.abs(spec) ** 2).astype(np.float32)

        for m in range(MEL_BINS):
            left = MEL_EDGES[m]
            center = MEL_EDGES[m + 1]
            right = MEL_EDGES[m + 2]

            if center <= left:
                center = left + 1
            if right <= center:
                right = center + 1
            if right > FFT_SIZE // 2:
                right = FFT_SIZE // 2

            e = 0.0

            for k in range(left, center):
                w = (k - left) / max(1, (center - left))
                e += power[k] * w

            for k in range(center, right):
                w = (right - k) / max(1, (right - center))
                e += power[k] * w

            mel_energy[t, m] = e

    global_max = float(np.max(mel_energy))
    if global_max <= 1e-12:
        global_max = 1e-12

    feat = np.zeros((TIME_FRAMES, MEL_BINS), dtype=np.uint8)

    for t in range(TIME_FRAMES):
        for m in range(MEL_BINS):
            rel = mel_energy[t, m] / global_max
            db = 10.0 * np.log10(rel + 1e-12)
            db = max(-80.0, min(0.0, db))
            q = int(round(((db + 80.0) / 80.0) * 255.0))
            q = max(0, min(255, q))
            feat[t, m] = q

    return feat.reshape(-1).astype(np.uint8)


def build_payload_from_wav(path: Path) -> dict:
    audio = load_audio_mono_16k(path)
    features = extract_sender_compatible_feature(audio)

    payload = {
        "sample_rate": SAMPLE_RATE,
        "fft_size": FFT_SIZE,
        "hop_size": HOP_SIZE,
        "time_frames": TIME_FRAMES,
        "mel_bins": MEL_BINS,
        "feature_type": FEATURE_TYPE,
        "features": features.tolist(),
    }
    return payload


def main():
    parser = argparse.ArgumentParser(description="Convert WAV to ESP32-compatible feature payload and POST to /analyze_features")
    parser.add_argument("wav", help="Path to input WAV/audio file")
    parser.add_argument("--url", default="http://127.0.0.1:8000/analyze_features", help="FastAPI analyze_features URL")
    parser.add_argument("--save-json", default="", help="Optional path to save the payload JSON")
    args = parser.parse_args()

    wav_path = Path(args.wav)
    if not wav_path.exists():
        raise FileNotFoundError(f"Audio file not found: {wav_path}")

    payload = build_payload_from_wav(wav_path)

    if args.save_json:
        save_path = Path(args.save_json)
        save_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"[SAVE] payload JSON -> {save_path}")

    print(f"[POST] {args.url}")
    print(f"[FILE] {wav_path}")
    print(f"[INFO] feature length = {len(payload['features'])}")

    resp = requests.post(
        args.url,
        json=payload,
        headers={"Accept": "application/json"},
        timeout=30
    )

    print(f"[HTTP] status = {resp.status_code}")
    try:
        print(json.dumps(resp.json(), indent=2))
    except Exception:
        print(resp.text)


if __name__ == "__main__":
    main()