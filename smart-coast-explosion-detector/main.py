# serial_ai_bridge.py
import json
import os
import sys
import time
from pathlib import Path
from typing import Dict, Any, List, Tuple

import joblib
import numpy as np
import serial
from dotenv import load_dotenv


# =========================================================
# Path helpers for normal run + packaged run
# =========================================================
def get_app_base_dir() -> Path:
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


BASE_DIR = get_app_base_dir()
ENV_PATH = BASE_DIR / ".env"
load_dotenv(ENV_PATH)


def resolve_env_path(env_value: str, default_relative: str) -> Path:
    """
    Resolve path in this order:
    1. absolute path from env
    2. relative to app base dir
    """
    value = (env_value or "").strip()
    if not value:
        return (BASE_DIR / default_relative).resolve()

    p = Path(value)
    if p.is_absolute():
        return p.resolve()

    return (BASE_DIR / p).resolve()


# =========================================================
# Environment / config
# =========================================================
SERIAL_PORT = os.getenv("SERIAL_PORT", "COM12")
SERIAL_BAUD = int(os.getenv("SERIAL_BAUD", "115200"))

MODEL_DIR = resolve_env_path(
    os.getenv("MODEL_DIR", ""),
    "models/explosion_feature_model",
)
YAMNET_MODEL_DIR = resolve_env_path(
    os.getenv("YAMNET_MODEL_DIR", ""),
    "models/explosion_yamnet",
)

FEATURE_LEN = int(os.getenv("FEATURE_LEN", "640"))
DEFAULT_EXPLOSION_THRESHOLD = float(os.getenv("EXPLOSION_THRESHOLD", "0.70"))

ENABLE_CLAP = os.getenv("ENABLE_CLAP", "1").strip().lower() not in ("0", "false", "no")
CLAP_MODEL_ID = os.getenv("CLAP_MODEL_ID", "laion/clap-htsat-fused")
CLAP_EXPLOSION_THRESHOLD = float(os.getenv("CLAP_EXPLOSION_THRESHOLD", "0.32"))
FUSION_FINAL_THRESHOLD = float(os.getenv("FUSION_FINAL_THRESHOLD", "0.52"))
FEATURE_MODEL_WEIGHT = float(os.getenv("FEATURE_MODEL_WEIGHT", "0.60"))
CLAP_WEIGHT = float(os.getenv("CLAP_WEIGHT", "0.40"))

REQ_PREFIX = "@@AI_REQ@@"
RES_PREFIX = "@@AI_RES@@"

classifier_path = MODEL_DIR / "classifier.joblib"
scaler_path = MODEL_DIR / "scaler.joblib"
config_path = MODEL_DIR / "config.json"

if not classifier_path.exists():
    raise RuntimeError(f"Missing classifier file: {classifier_path}")
if not scaler_path.exists():
    raise RuntimeError(f"Missing scaler file: {scaler_path}")
if not config_path.exists():
    raise RuntimeError(f"Missing config file: {config_path}")

clf = joblib.load(classifier_path)
scaler = joblib.load(scaler_path)

with open(config_path, "r", encoding="utf-8") as f:
    model_config = json.load(f)

CLASS_NAMES = model_config["class_names"]
if "explosion" not in CLASS_NAMES:
    raise RuntimeError("Class 'explosion' not found in trained model config.")

EXPLOSION_INDEX = CLASS_NAMES.index("explosion")
# MODEL_EXPLOSION_THRESHOLD = max(
#     DEFAULT_EXPLOSION_THRESHOLD,
#     float(model_config.get("explosion_threshold", DEFAULT_EXPLOSION_THRESHOLD))
# )

MODEL_EXPLOSION_THRESHOLD = DEFAULT_EXPLOSION_THRESHOLD

# =========================================================
# Optional CLAP support
# =========================================================
CLAP_AVAILABLE = False
CLAP_ERROR = ""
clap_model = None
clap_processor = None
torch = None

CLAP_CANDIDATE_LABELS = [
    "explosion",
    "bomb explosion",
    "blast",
    "gunshot",
    "artillery fire",
    "fireworks",
    "thunder",
    "vehicle engine",
    "boat engine",
    "cat",
    "dog",
    "human speech",
    "crowd noise",
    "metal impact",
]

CLAP_POSITIVE_LABELS = {
    "explosion",
    "bomb explosion",
    "blast",
    "gunshot",
    "artillery fire",
}

CLAP_NEGATIVE_LABELS = {
    "cat",
    "dog",
    "human speech",
    "crowd noise",
    "vehicle engine",
    "boat engine",
    "metal impact",
    "thunder",
    "fireworks",
}

if ENABLE_CLAP:
    try:
        import torch as _torch
        from transformers import ClapModel, ClapProcessor

        torch = _torch
        clap_processor = ClapProcessor.from_pretrained(CLAP_MODEL_ID)
        clap_model = ClapModel.from_pretrained(CLAP_MODEL_ID)
        clap_model.eval()
        CLAP_AVAILABLE = True
    except Exception as e:
        CLAP_AVAILABLE = False
        CLAP_ERROR = str(e)


# =========================================================
# Feature debug logic
# =========================================================
def smooth2d_mean(feat2d: np.ndarray) -> np.ndarray:
    padded = np.pad(feat2d, ((1, 1), (1, 1)), mode="edge")
    out = np.zeros_like(feat2d, dtype=np.float32)
    for r in range(feat2d.shape[0]):
        for c in range(feat2d.shape[1]):
            out[r, c] = np.mean(padded[r:r + 3, c:c + 3])
    return out


def compute_feature_debug(feat_u8: np.ndarray, time_frames: int, mel_bins: int) -> dict:
    feat2d = feat_u8.reshape(time_frames, mel_bins).astype(np.float32)
    feat01 = feat2d / 255.0
    smoothed = smooth2d_mean(feat01)

    f_mean = float(np.mean(feat01))
    f_std = float(np.std(feat01))
    f_min = int(np.min(feat_u8))
    f_max = int(np.max(feat_u8))
    f_span = float(f_max - f_min)

    frame_energy = smoothed.mean(axis=1)
    band_std = smoothed.std(axis=1)

    active_ratio = float(np.mean(frame_energy > 0.23))
    high_energy_ratio = float(np.mean(frame_energy > 0.42))
    transient_ratio = float(np.mean(band_std > 0.15))
    temporal_change = float(np.mean(np.abs(np.diff(frame_energy)))) if len(frame_energy) > 1 else 0.0

    low_mean = float(np.mean(smoothed[:, : max(1, mel_bins // 4)]))
    high_mean = float(np.mean(smoothed[:, mel_bins - max(1, mel_bins // 4):]))
    high_freq_ratio = float(high_mean / (f_mean + 1e-6))
    low_freq_ratio = float(low_mean / (f_mean + 1e-6))
    burstiness = float(np.max(frame_energy) / (np.mean(frame_energy) + 1e-6))

    def in_range(x: float, lo: float, hi: float) -> bool:
        return lo <= x <= hi

    explosion_temporal_ok = in_range(temporal_change, 0.009, 0.04)
    explosion_burstiness_ok = in_range(burstiness, 1.03, 1.4)
    explosion_high_freq_ok = in_range(high_freq_ratio, 0.71, 0.99)

    looks_low_information = bool((f_std < 0.03) and (f_span < 20.0))
    looks_background_like = bool((not explosion_temporal_ok) or (not explosion_burstiness_ok))
    looks_metallic_artifact = bool(not explosion_high_freq_ok)
    looks_sustained_noise = bool(
        high_energy_ratio >= 0.90 and
        (not explosion_temporal_ok) and
        (not explosion_burstiness_ok)
    )

    return {
        "mean": round(f_mean, 4),
        "std": round(f_std, 4),
        "min": f_min,
        "max": f_max,
        "span": round(f_span, 4),
        "active_ratio": round(active_ratio, 4),
        "high_energy_ratio": round(high_energy_ratio, 4),
        "transient_ratio": round(transient_ratio, 4),
        "temporal_change": round(temporal_change, 4),
        "low_mean": round(low_mean, 4),
        "high_freq_ratio": round(high_freq_ratio, 4),
        "low_freq_ratio": round(low_freq_ratio, 4),
        "burstiness": round(burstiness, 4),
        "looks_low_information": looks_low_information,
        "looks_background_like": looks_background_like,
        "looks_metallic_artifact": looks_metallic_artifact,
        "looks_sustained_noise": looks_sustained_noise,
    }


# =========================================================
# CLAP helper
# =========================================================
def feature_to_audio_proxy(feat_u8: np.ndarray, time_frames: int, mel_bins: int) -> np.ndarray:
    """
    Build a pseudo 1D signal from the 2D feature map so CLAP has something consistent to score.
    This is not as good as real audio, but it lets you add a semantic second opinion
    without changing the MCU payload yet.
    """
    feat2d = feat_u8.reshape(time_frames, mel_bins).astype(np.float32) / 255.0

    temporal = feat2d.mean(axis=1)
    temporal = np.repeat(temporal, 512).astype(np.float32)

    temporal = temporal - np.mean(temporal)
    max_abs = np.max(np.abs(temporal)) + 1e-6
    temporal = temporal / max_abs

    return temporal.astype(np.float32)


def run_clap_second_opinion(
    feat_u8: np.ndarray,
    time_frames: int,
    mel_bins: int
) -> Dict[str, Any]:
    if not CLAP_AVAILABLE:
        return {
            "enabled": ENABLE_CLAP,
            "available": False,
            "error": CLAP_ERROR,
            "top_label": "",
            "top_score": 0.0,
            "positive_score": 0.0,
            "negative_score": 0.0,
            "explosion_like": False,
            "scores": [],
        }

    try:
        audio_proxy = feature_to_audio_proxy(feat_u8, time_frames, mel_bins)

        inputs = clap_processor(
            text=CLAP_CANDIDATE_LABELS,
            audios=audio_proxy,
            sampling_rate=48000,
            return_tensors="pt",
            padding=True,
        )

        with torch.no_grad():
            outputs = clap_model(**inputs)
            logits_per_audio = outputs.logits_per_audio
            probs = torch.softmax(logits_per_audio, dim=-1)[0].cpu().numpy()

        pairs: List[Tuple[str, float]] = list(zip(CLAP_CANDIDATE_LABELS, probs.tolist()))
        pairs.sort(key=lambda x: x[1], reverse=True)

        top_label, top_score = pairs[0]

        positive_score = max((score for label, score in pairs if label in CLAP_POSITIVE_LABELS), default=0.0)
        negative_score = max((score for label, score in pairs if label in CLAP_NEGATIVE_LABELS), default=0.0)

        explosion_like = bool(
            (positive_score >= CLAP_EXPLOSION_THRESHOLD) and
            (positive_score > negative_score)
        )

        return {
            "enabled": True,
            "available": True,
            "error": "",
            "top_label": top_label,
            "top_score": round(float(top_score), 4),
            "positive_score": round(float(positive_score), 4),
            "negative_score": round(float(negative_score), 4),
            "explosion_like": explosion_like,
            "scores": [
                {"label": label, "score": round(float(score), 4)}
                for label, score in pairs[:8]
            ],
        }
    except Exception as e:
        return {
            "enabled": True,
            "available": False,
            "error": str(e),
            "top_label": "",
            "top_score": 0.0,
            "positive_score": 0.0,
            "negative_score": 0.0,
            "explosion_like": False,
            "scores": [],
        }


# =========================================================
# Analyzer
# =========================================================
def analyze_feature_request(req: Dict[str, Any]) -> Dict[str, Any]:
    session_id = int(req.get("session_id", 0))
    sample_rate = int(req["sample_rate"])
    fft_size = int(req["fft_size"])
    hop_size = int(req["hop_size"])
    time_frames = int(req["time_frames"])
    mel_bins = int(req["mel_bins"])
    feature_type = int(req["feature_type"])
    features_hex = req["features_hex"]

    feat_bytes = bytes.fromhex(features_hex)

    if len(feat_bytes) != FEATURE_LEN:
        raise ValueError(f"Feature length mismatch. Got {len(feat_bytes)}, expected {FEATURE_LEN}")

    if time_frames * mel_bins != FEATURE_LEN:
        raise ValueError(f"time_frames * mel_bins mismatch. Got {time_frames * mel_bins}, expected {FEATURE_LEN}")

    feat_u8 = np.frombuffer(feat_bytes, dtype=np.uint8)
    debug = compute_feature_debug(feat_u8, time_frames, mel_bins)

    x = feat_u8.astype(np.float32).reshape(1, -1)
    x_s = scaler.transform(x)

    probs = clf.predict_proba(x_s)[0]
    pred_idx = int(np.argmax(probs))
    pred_label = CLASS_NAMES[pred_idx]
    pred_conf = float(probs[pred_idx])
    explosion_score = float(probs[EXPLOSION_INDEX])

    top_idx = np.argsort(probs)[::-1][:5]
    top_predictions = [
        {
            "label": CLASS_NAMES[int(i)],
            "score": round(float(probs[int(i)]), 4)
        }
        for i in top_idx
    ]

    background_gate = bool(debug["looks_low_information"] or debug["looks_background_like"])
    metallic_artifact_gate = bool(debug["looks_metallic_artifact"])
    sustained_noise_gate = bool(debug["looks_sustained_noise"])

    feature_model_explosion = bool(
        (pred_label == "explosion")
        and (explosion_score >= MODEL_EXPLOSION_THRESHOLD)
        and (not background_gate)
        and (not metallic_artifact_gate)
        and (not sustained_noise_gate)
    )

    if feature_model_explosion:
        feature_reason = "passed_classifier_and_gates"
    elif sustained_noise_gate:
        feature_reason = "rejected_sustained_noise"
    elif metallic_artifact_gate:
        feature_reason = "rejected_metallic_artifact"
    elif background_gate:
        feature_reason = "rejected_background_gate"
    elif pred_label != "explosion":
        feature_reason = "top_class_not_explosion"
    else:
        feature_reason = "below_threshold"

    clap_result = run_clap_second_opinion(feat_u8, time_frames, mel_bins)

    clap_positive = float(clap_result.get("positive_score", 0.0))
    fused_score = (FEATURE_MODEL_WEIGHT * explosion_score) + (CLAP_WEIGHT * clap_positive)

    fused_explosion = bool(
        feature_model_explosion
        or (
            clap_result.get("available", False)
            and clap_result.get("explosion_like", False)
            and fused_score >= FUSION_FINAL_THRESHOLD
        )
        or (
            explosion_score >= max(0.55, MODEL_EXPLOSION_THRESHOLD * 0.75)
            and clap_positive >= CLAP_EXPLOSION_THRESHOLD
        )
    )

    if fused_explosion and feature_model_explosion:
        fusion_reason = "feature_model_confirmed"
    elif fused_explosion and clap_result.get("explosion_like", False):
        fusion_reason = "clap_second_opinion_triggered"
    else:
        fusion_reason = f"no_consensus_feature={feature_reason}"

    final_label = "EXPLOSION" if fused_explosion else "NON_EXPLOSION"

    serial_monitor = (
        f"pred={pred_label} "
        f"pred_conf={pred_conf:.4f} "
        f"explosion_score={explosion_score:.4f} "
        f"clap_top={clap_result.get('top_label','')} "
        f"clap_pos={clap_positive:.4f} "
        f"fused_score={fused_score:.4f} "
        f"final={final_label} "
        f"reason={fusion_reason}"
    )

    return {
        "session_id": session_id,
        "ok": True,
        "explosion": fused_explosion,
        "label": final_label,
        "serial_monitor": serial_monitor,
        "raw_model_prediction": {
            "predicted_class": pred_label,
            "predicted_class_confidence": round(pred_conf, 4),
            "explosion_score": round(explosion_score, 4),
            "top_predictions": top_predictions,
        },
        "clap_second_opinion": clap_result,
        "fusion": {
            "feature_model_weight": round(FEATURE_MODEL_WEIGHT, 4),
            "clap_weight": round(CLAP_WEIGHT, 4),
            "fused_score": round(float(fused_score), 4),
            "fused_explosion": fused_explosion,
            "reason": fusion_reason,
            "fusion_threshold": round(FUSION_FINAL_THRESHOLD, 4),
        },
        "final_decision": {
            "accepted_as_explosion": fused_explosion,
            "reason": fusion_reason,
            "feature_model_reason": feature_reason,
            "explosion_threshold": round(MODEL_EXPLOSION_THRESHOLD, 4),
            "clap_explosion_threshold": round(CLAP_EXPLOSION_THRESHOLD, 4),
            "background_gate": background_gate,
            "metallic_artifact_gate": metallic_artifact_gate,
            "sustained_noise_gate": sustained_noise_gate,
        },
        "feature_debug": debug,
        "meta": {
            "sample_rate": sample_rate,
            "fft_size": fft_size,
            "hop_size": hop_size,
            "time_frames": time_frames,
            "mel_bins": mel_bins,
            "feature_type": feature_type,
            "clap_enabled": ENABLE_CLAP,
            "clap_available": CLAP_AVAILABLE,
            "clap_model_id": CLAP_MODEL_ID,
            "base_dir": str(BASE_DIR),
            "model_dir": str(MODEL_DIR),
            "yamnet_model_dir": str(YAMNET_MODEL_DIR),
        }
    }


# =========================================================
# Serial helpers
# =========================================================
def send_response(ser: serial.Serial, payload: Dict[str, Any]) -> None:
    line = RES_PREFIX + json.dumps(payload, separators=(",", ":")) + "\n"
    ser.write(line.encode("utf-8"))
    ser.flush()


def open_serial() -> serial.Serial:
    ser = serial.Serial(
        SERIAL_PORT,
        SERIAL_BAUD,
        timeout=0.2,
        write_timeout=1,
        dsrdtr=False,
        rtscts=False,
        xonxoff=False,
    )

    try:
        ser.setDTR(False)
        ser.setRTS(False)
    except Exception:
        pass

    time.sleep(2.0)

    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
    except Exception:
        pass

    return ser


# =========================================================
# Main loop
# =========================================================
def main() -> None:
    print("======================================")
    print(" Serial AI Bridge with CLAP Fusion")
    print("======================================")
    print(f"Base dir: {BASE_DIR}")
    print(f"ENV path: {ENV_PATH}")
    print(f"Port: {SERIAL_PORT}")
    print(f"Baud: {SERIAL_BAUD}")
    print(f"Feature model dir: {MODEL_DIR}")
    print(f"YAMNet model dir: {YAMNET_MODEL_DIR}")
    print(f"Feature len: {FEATURE_LEN}")
    print(f"Feature explosion threshold: {MODEL_EXPLOSION_THRESHOLD}")
    print(f"CLAP enabled: {ENABLE_CLAP}")
    print(f"CLAP available: {CLAP_AVAILABLE}")
    print(f"CLAP model: {CLAP_MODEL_ID}")
    if CLAP_ERROR:
        print(f"CLAP error: {CLAP_ERROR}")
    print("Waiting for ESP32 serial requests...")
    print("")

    ser = open_serial()
    idle_last = time.time()

    try:
        while True:
            raw = ser.readline()
            if not raw:
                if time.time() - idle_last > 5:
                    print("[IDLE] no @@AI_REQ@@ received yet")
                    idle_last = time.time()
                continue

            line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            if not line.startswith(REQ_PREFIX):
                print(line)
                continue

            body = line[len(REQ_PREFIX):].strip()
            session_id = 0

            try:
                req = json.loads(body)
                session_id = int(req.get("session_id", 0))

                print(f"[REQ] session={session_id} feature_hex_len={len(req.get('features_hex', ''))}")

                result = analyze_feature_request(req)
                send_response(ser, result)

                print(f"[AI] {result['serial_monitor']}")

                clap = result["clap_second_opinion"]
                if clap.get("available", False):
                    print(
                        "[CLAP] "
                        f"top={clap['top_label']} "
                        f"top_score={clap['top_score']:.4f} "
                        f"positive_score={clap['positive_score']:.4f} "
                        f"negative_score={clap['negative_score']:.4f} "
                        f"explosion_like={clap['explosion_like']}"
                    )
                else:
                    print(f"[CLAP] unavailable error={clap.get('error','')}")

                print(
                    "[DBG] "
                    f"mean={result['feature_debug']['mean']} "
                    f"std={result['feature_debug']['std']} "
                    f"low_mean={result['feature_debug']['low_mean']} "
                    f"high_freq_ratio={result['feature_debug']['high_freq_ratio']} "
                    f"low_freq_ratio={result['feature_debug']['low_freq_ratio']} "
                    f"temporal_change={result['feature_debug']['temporal_change']} "
                    f"burstiness={result['feature_debug']['burstiness']}"
                )

            except Exception as e:
                err_payload = {
                    "session_id": session_id,
                    "ok": False,
                    "error": str(e)
                }
                send_response(ser, err_payload)
                print(f"[ERR] session={session_id} error={e}")

    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()