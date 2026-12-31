#!/usr/bin/env python3
"""
Ramu On-Device Semantic Doorway Pilot (Pillar 3)
================================================
Tiered architecture (zero CPU choke on i5-8300H!):
  1. Optional Cloud VLM (GEMINI_API_KEY in ~/ramu_ws/.env) -> ~1 s, 0 MB Ubuntu RAM.
  2. Optional Remote GPU Ollama (RAMU_VLM_URL e.g. Apple Silicon Mac on LAN!) -> ~1-2 s.
  3. Built-in <20 ms On-Device RGB+Depth+YOLO Doorway Classifier (100% offline, 0 MB RAM):
       - Rejects sunny outdoor balconies (sun_frac >= 0.16)
       - Rejects furniture/person clutter (YOLO chair/couch/person/bed < 1.55 m)
       - Rejects close flat walls / closed doors (open_m < 2.05 m or gap_w_m < 0.55 m)
       - Boosts genuine wide open doorways & corridors (open_m >= 2.05 m & gap_w_m >= 0.55 m)!

Note: Local CPU-only Ollama moondream took >60 s/tile and 316% CPU on i5-8300H (benchmarked
2026-12-31), so CPU Ollama is intentionally skipped unless RAMU_VLM_URL points to a GPU host.
"""

import base64
import json
import os
import re
import sys
import time
import urllib.request

STRIP_PATH = "/tmp/ramu_pano_strip.jpg"
META_PATH = "/tmp/ramu_pano_tiles/meta.json"
ADVICE_PATH = "/tmp/ramu_vlm_advice.json"
ENV_PATH = os.path.expanduser("~/ramu_ws/.env")

STRIP_PROMPT = (
    "You are guiding a home mapping robot. This image is an 8-tile 360-degree contact sheet "
    "stamped with map heading angles (e.g. 45d, 90d, ...). Pick the heading angles pointing toward "
    "WIDE OPEN DOORWAYS or CORRIDORS leading into unmapped rooms, and list angles pointing at closed doors, "
    "sofas, chairs, dumbbells, tables, or balconies to avoid. Respond ONLY with strict JSON: "
    '{"best_yaw_deg": <int>, "open_yaws_deg": [<int>, ...], "avoid_yaws_deg": [<int>, ...], "reason": "<short>"}'
)


def load_env_key(name: str) -> str:
    val = os.environ.get(name, "").strip()
    if val:
        return val
    if os.path.exists(ENV_PATH):
        try:
            with open(ENV_PATH, "r") as f:
                for line in f:
                    line = line.strip()
                    if line.startswith(name + "="):
                        return line.split("=", 1)[1].strip().strip('"').strip("'")
        except Exception:
            pass
    return ""


def call_gemini_strip(api_key: str):
    if not os.path.exists(STRIP_PATH):
        return None
    with open(STRIP_PATH, "rb") as f:
        b64 = base64.b64encode(f.read()).decode("ascii")
    model = os.environ.get("RAMU_GEMINI_MODEL", "gemini-2.5-flash")
    url = f"https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent?key={api_key}"
    body = {
        "contents": [{
            "parts": [
                {"text": STRIP_PROMPT},
                {"inline_data": {"mime_type": "image/jpeg", "data": b64}},
            ]
        }],
        "generationConfig": {"temperature": 0.1, "maxOutputTokens": 200},
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=8.0) as resp:
        data = json.loads(resp.read().decode("utf-8"))
    txt = data["candidates"][0]["content"]["parts"][0]["text"]
    m = re.search(r"\{.*\}", txt, flags=re.S)
    if not m:
        return None
    obj = json.loads(m.group(0))
    return {
        "ts": round(time.time(), 2),
        "backend": "gemini",
        "best_yaw_deg": float(obj["best_yaw_deg"]) % 360.0 if obj.get("best_yaw_deg") is not None else None,
        "open_yaws_deg": [float(a) % 360.0 for a in (obj.get("open_yaws_deg") or []) if isinstance(a, (int, float))],
        "avoid_yaws_deg": [float(a) % 360.0 for a in (obj.get("avoid_yaws_deg") or []) if isinstance(a, (int, float))],
        "reason": str(obj.get("reason", ""))[:180],
    }


def run_fast_ondevice_classifier():
    """<20 ms 100% offline RGB + Metric Depth + YOLO doorway classifier."""
    if not os.path.exists(META_PATH):
        return None
    t0 = time.time()
    meta = json.load(open(META_PATH, "r"))
    tiles = meta.get("tiles") or []
    open_yaws = []
    avoid_yaws = []
    verdicts = []
    best_yaw = None
    best_score = -1.0

    for t in tiles:
        yd = float(t.get("yaw_deg", 0.0)) % 360.0
        om = float(t.get("open_m", 0.0))
        gw = float(t.get("gap_w_m", 0.0))
        sun = float(t.get("sun_frac", 0.0))
        blk = str(t.get("blocked", "") or "")

        if sun >= 0.16:
            cls = "BALCONY"
            avoid_yaws.append(round(yd, 1))
            verdicts.append(f"{int(round(yd))}d=BALCONY(sun={sun:.0%})")
        elif blk:
            cls = "BLOCKED"
            avoid_yaws.append(round(yd, 1))
            verdicts.append(f"{int(round(yd))}d=BLK({blk})")
        elif om >= 2.05 and gw >= 0.55:
            cls = "OPEN_DOOR"
            open_yaws.append(round(yd, 1))
            sc = om + 1.5 * min(gw, 2.0)
            if sc > best_score:
                best_score = sc
                best_yaw = round(yd, 1)
            verdicts.append(f"{int(round(yd))}d=OPEN({om:.1f}m,w{gw:.1f})")
        else:
            cls = "WALL"
            if om < 1.35:
                avoid_yaws.append(round(yd, 1))
            verdicts.append(f"{int(round(yd))}d=WALL({om:.1f}m)")

    return {
        "ts": round(time.time(), 2),
        "backend": "ondevice_rgbd_yolo",
        "elapsed_s": round(time.time() - t0, 4),
        "best_yaw_deg": best_yaw,
        "open_yaws_deg": open_yaws,
        "avoid_yaws_deg": avoid_yaws,
        "reason": " | ".join(verdicts)[:180],
    }


def write_advice(payload: dict):
    tmp = ADVICE_PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(payload, f)
    os.replace(tmp, ADVICE_PATH)


def main():
    api_key = load_env_key("GEMINI_API_KEY")
    if api_key:
        try:
            res = call_gemini_strip(api_key)
            if res:
                write_advice(res)
                print(json.dumps(res))
                return 0
        except Exception as exc:
            print(f"[vlm_pilot] gemini error: {exc}", file=sys.stderr)

    res = run_fast_ondevice_classifier()
    if res:
        write_advice(res)
        print(json.dumps(res))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
