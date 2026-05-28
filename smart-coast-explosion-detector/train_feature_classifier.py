import json
import os
from pathlib import Path
from typing import List, Tuple

import joblib
import librosa
import numpy as np
from dotenv import load_dotenv
from sklearn.metrics import classification_report
from sklearn.model_selection import train_test_split
from sklearn.neural_network import MLPClassifier
from sklearn.preprocessing import StandardScaler

load_dotenv()

DATASET_DIR = Path(os.getenv("DATASET_DIR", "dataset")).resolve()
MODEL_DIR = Path(os.getenv("MODEL_DIR", "models/explosion_feature_model")).resolve()

SAMPLE_RATE = int(os.getenv("SAMPLE_RATE", "16000"))
FFT_SIZE = int(os.getenv("FFT_SIZE", "512"))
HOP_SIZE = int(os.getenv("HOP_SIZE", "512"))
TIME_FRAMES = int(os.getenv("TIME_FRAMES", "32"))
MEL_BINS = int(os.getenv("MEL_BINS", "20"))
FEATURE_TYPE = int(os.getenv("FEATURE_TYPE", "1"))

TOTAL_SAMPLES = TIME_FRAMES * HOP_SIZE  # 16384

ALLOWED_EXT = {".wav", ".mp3", ".flac", ".ogg", ".m4a"}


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
        raise ValueError(f"Empty audio: {path}")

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


def scan_dataset() -> Tuple[np.ndarray, np.ndarray, List[str]]:
    class_names = sorted([p.name for p in DATASET_DIR.iterdir() if p.is_dir()])
    if not class_names:
        raise RuntimeError("No class folders found in dataset.")

    X = []
    y = []

    for class_id, class_name in enumerate(class_names):
        class_dir = DATASET_DIR / class_name
        files = [p for p in class_dir.rglob("*") if p.suffix.lower() in ALLOWED_EXT]

        for f in files:
            print(f"[FEAT] {class_name} -> {f.name}")
            audio = load_audio_mono_16k(f)
            feat = extract_sender_compatible_feature(audio)
            X.append(feat.astype(np.float32))
            y.append(class_id)

    if not X:
        raise RuntimeError("No audio files found.")

    return np.array(X, dtype=np.float32), np.array(y, dtype=np.int32), class_names


def main():
    MODEL_DIR.mkdir(parents=True, exist_ok=True)

    X, y, class_names = scan_dataset()

    X_train, X_val, y_train, y_val = train_test_split(
        X, y, test_size=0.2, random_state=42, stratify=y
    )

    scaler = StandardScaler()
    X_train_s = scaler.fit_transform(X_train)
    X_val_s = scaler.transform(X_val)

    clf = MLPClassifier(
        hidden_layer_sizes=(256, 64),
        activation="relu",
        solver="adam",
        alpha=1e-4,
        batch_size=16,
        learning_rate_init=1e-3,
        max_iter=300,
        random_state=42,
        early_stopping=True,
        validation_fraction=0.1,
        n_iter_no_change=15,
    )

    clf.fit(X_train_s, y_train)

    pred = clf.predict(X_val_s)
    prob = clf.predict_proba(X_val_s)

    print("\n[REPORT]")
    print(classification_report(y_val, pred, target_names=class_names, digits=4))

    explosion_idx = class_names.index("explosion") if "explosion" in class_names else None
    explosion_threshold = 0.85

    if explosion_idx is not None:
        exp_probs = prob[:, explosion_idx]
        best_thr = 0.85
        best_prec = -1.0

        for thr in np.arange(0.50, 0.991, 0.01):
            pred_bin = (exp_probs >= thr).astype(np.int32)
            true_bin = (y_val == explosion_idx).astype(np.int32)

            tp = int(np.sum((pred_bin == 1) & (true_bin == 1)))
            fp = int(np.sum((pred_bin == 1) & (true_bin == 0)))

            prec = tp / (tp + fp + 1e-8)
            if prec > best_prec:
                best_prec = prec
                best_thr = float(thr)

        explosion_threshold = best_thr

    joblib.dump(clf, MODEL_DIR / "classifier.joblib")
    joblib.dump(scaler, MODEL_DIR / "scaler.joblib")

    config = {
        "sample_rate": SAMPLE_RATE,
        "fft_size": FFT_SIZE,
        "hop_size": HOP_SIZE,
        "time_frames": TIME_FRAMES,
        "mel_bins": MEL_BINS,
        "feature_type": FEATURE_TYPE,
        "feature_len": TIME_FRAMES * MEL_BINS,
        "class_names": class_names,
        "explosion_threshold": explosion_threshold
    }

    with open(MODEL_DIR / "config.json", "w", encoding="utf-8") as f:
        json.dump(config, f, indent=2)

    print(f"\n[SAVE] classifier -> {MODEL_DIR / 'classifier.joblib'}")
    print(f"[SAVE] scaler -> {MODEL_DIR / 'scaler.joblib'}")
    print(f"[SAVE] config -> {MODEL_DIR / 'config.json'}")


if __name__ == "__main__":
    main()