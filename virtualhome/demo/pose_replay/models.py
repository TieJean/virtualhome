"""Single-frame STARBench caption generation and normalized document embeddings."""

import base64
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import re
import tempfile
import time
from urllib.request import Request, urlopen
from urllib.error import HTTPError, URLError

import numpy as np

from visibility import atomic_json

QWEN = "Qwen/Qwen4-35B-A3B-FP8"
NEMOTRON = "nvidia/Nemotron-3.5-Embed-1B-NVFP4"
QWEN_REV = "96ea0a8503cae69ab63ba4710bce595e50d2998e"
NEMOTRON_REV = "74be9a95780080480b909a4ee4a1d3a70a63d09f"
CAPTION_API = "http://127.0.0.1:18423"
EMBED_API = "http://127.0.0.1:18424"
DIM = 2048
MODES = {"realistic": "nframe1", "oracle": "gt"}

PROMPT = (
    "Write a visual memory for a household robot searching for objects. "
    "Describe this one view in 2 to 4 concise sentences. Prioritize small movable objects, "
    "their distinguishing colors, patterns and shapes, the surfaces they rest on or containers "
    "they are in, and nearby landmarks. Include left/right positions when useful. "
    "Mention doors and drawers only when visibly open. If the view is obstructed or empty, "
    "say what is visible. Omit absent objects. Avoid speculation, invented writing and lists. "
    "Output only the observation in English."
)
HINT = (
    " Use these visible segmentation labels to disambiguate objects, including small or partial ones. "
    "Mention the labeled books, magazines, toys, folders and food when present. "
    "Rough locations in the image are in parentheses. Do not discuss the labels, coordinates, "
    "or anything outside this view. "
)
NAMES = {
    "bathroomcounter": "bathroom counter",
    "bathroomcabinet": "bathroom cabinet",
    "kitchencabinet": "kitchen cabinet",
    "kitchencounter": "kitchen counter",
    "kitchentable": "kitchen table",
    "wallshelf": "wall shelf",
    "tvstand": "TV stand",
    "coffeetable": "coffee table",
    "creamybuns": "cream buns",
    "mincedmeat": "minced meat",
    "washingmachine": "washing machine",
    "computerchair": "computer chair",
    "pictureframe": "picture frame",
    "dishwashingliquid": "dishwashing liquid",
    "cookingpot": "cooking pot",
    "coffeemaker": "coffee maker",
    "clothespile": "pile of clothes",
    "wineglass": "wine glass",
    "refrigerator": "refrigerator",
    "waterglass": "drinking glass",
    "towelrack": "towel rack",
    "lightswitch": "light switch",
    "powersocket": "power outlet",
    "garbagecan": "trash can",
    "bedroom": "bedroom",
    "kitchencabinetdrawer": "kitchen drawer",
    "tablelamp": "table lamp",
    "walllamp": "wall lamp",
    "coffeepot": "coffee pot",
    "wallpictureframe": "framed picture",
    "bathroommirror": "bathroom mirror",
    "nightstand": "nightstand",
    "toiletpaper": "toilet paper",
    "condimentbottle": "condiment bottle",
    "facecream": "face cream",
    "condimentshaker": "condiment shaker",
    "hairproduct": "hair product",
    "washingsponge": "washing sponge",
}
IGNORE = {"floor", "wall", "ceiling", "doorjamb", "character", "ceilinglight", "baseboard"}
FOCUS = {
    "magazine",
    "book",
    "toy",
    "folder",
    "apple",
    "bananas",
    "creamybuns",
    "mincedmeat",
    "cupcake",
    "cereal",
}


def caption_path(folder, mode):
    return folder / f"caption_qwen4_{MODES[mode]}.json"


def embedding_path(folder, mode):
    return folder / f"embedding_nemotron_{MODES[mode]}.npz"


def post(url, body):
    req = Request(url, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    for attempt in range(4):
        try:
            with urlopen(req, timeout=400) as resp:
                return json.load(resp)
        except HTTPError as exc:
            error = exc.read().decode(errors="replace")[:400]
            if exc.code < 500 and exc.code != 429 or attempt == 3:
                raise RuntimeError(f"Model server HTTP {exc.code}: {error}") from exc
        except (URLError, TimeoutError, ConnectionError):
            if attempt == 3:
                raise
        time.sleep(2**attempt)


def visible_context(graph, rows):
    # Both ends of a support relation must be in the current masks. Use no
    # task text, hidden entities, prefab numbers, dates or other recordings.
    names, supports = graph
    visible = {ids[0] for ids, _, _ in rows if len(ids) == 1}
    labels = []
    for ids, pixels, (x, y, width, height) in rows:
        cls = names[ids[0]]
        if cls in IGNORE or (pixels < 80 and cls not in FOCUS):
            continue
        term = NAMES.get(cls, cls)
        loc = ["left", "center", "right"][min(2, int((x + width / 2) * 3 / 640))]
        vertical = ["top", "middle", "bottom"][min(2, int((y + height / 2) * 3 / 480))]
        if len(ids) == 1:
            for relation, parent in supports.get(ids[0], ()):
                if parent in visible and names[parent] not in IGNORE:
                    term += f" {relation} " + NAMES.get(names[parent], names[parent])
                    break
        labels.append((cls not in FOCUS, -pixels, f"{term} ({vertical} {loc})"))
    return ", ".join(row[-1] for row in sorted(labels)[:24])


def graph_context(folder):
    graph = json.loads((folder / "agent_graph.json").read_text())
    names = {n["id"]: n["class_name"] for n in graph["nodes"]}
    supports = defaultdict(list)
    for edge in graph["edges"]:
        if edge["relation_type"] in ("ON", "INSIDE"):
            supports[edge["from_id"]].append((edge["relation_type"].lower(), edge["to_id"]))
    return names, supports


def usable_caption(text):
    """Flag off-language generations, leaked reasoning, refusals and loops."""
    if not isinstance(text, str) or not text.strip():
        return False
    return not re.search(
        r"[\u3400-\u9fff\u3040-\u30ff\uac00-\ud7af]|<[/]?think>|<\|im_|"
        r"^(?:as an ai|i (?:cannot|can't) (?:see|describe|provide)|i(?:'m| am) sorry)|"
        r"\b(\w{2,})(?:\s+\1){3,}\b",
        text,
        re.IGNORECASE,
    )


def generate(path, context="", endpoint=CAPTION_API, retry=False):
    data = base64.b64encode(path.read_bytes()).decode("ascii")
    text = PROMPT + (HINT + context + "." if context else "")
    for limit in (192, 320, 320):
        instruction = " Write only an English description of the visible scene. Use plain English sentences."
        body = {
            "model": QWEN,
            "messages": [
                {
                    "role": "user",
                    "content": [
                        {"type": "image_url", "image_url": {"url": "data:image/png;base64," + data}},
                        {"type": "text", "text": text + (instruction if retry else "")},
                    ],
                }
            ],
            "max_tokens": limit,
            "temperature": 0,
            "chat_template_kwargs": {"enable_thinking": False},
        }
        response = post(endpoint + "/v1/chat/completions", body)
        if response["model"] != QWEN:
            raise ValueError("Wrong caption model")
        choice = response["choices"][0]
        out = " ".join((choice["message"].get("content") or "").split())
        if choice.get("finish_reason") == "stop" and usable_caption(out):
            return out
        retry = not usable_caption(out)
    raise ValueError(f"Empty, off-language or truncated caption for {path}")


def caption(folder, visibility, workers=64, endpoint=CAPTION_API):
    poses = json.loads((folder / "poses.json").read_text())["frames"]
    context = graph_context(folder)
    if visibility.keys() != poses.keys():
        raise ValueError("Mask and pose keys disagree")
    keys = sorted(poses)
    for mode in MODES:
        output = caption_path(folder, mode)
        previous = {}
        if output.exists():
            rows = json.loads(output.read_text())
            if [r["start_frame"] for r in rows] != keys:
                raise ValueError(f"Unexpected existing caption keys in {output}")
            previous = {r["start_frame"]: r for r in rows if usable_caption(r["base_caption"])}
            if len(previous) == len(keys):
                continue
            print(folder.parent.name, mode, "regenerating", sorted(set(keys) - previous.keys()), flush=True)

        def one(key):
            if key in previous:
                return previous[key]
            rgb = folder / f"Action_{key}_0_normal.png"
            hints = visible_context(context, visibility[key]) if mode == "oracle" else ""
            description = generate(rgb, hints, endpoint, retry=bool(previous))
            pose = poses[key]
            return {
                "start_frame": key,
                "end_frame": key,
                "time": int(key) / 5,
                "base_position": pose["root_position"],
                "base_rotation": pose["root_rotation"],
                "theta": pose["theta"],
                "base_caption": description,
            }

        start = time.monotonic()
        with ThreadPoolExecutor(max_workers=workers) as pool:
            rows = list(pool.map(one, keys))
        atomic_json(output, rows)
        print(f"{folder.parent.name} {mode} {len(rows)} captions {time.monotonic() - start:.1f}s", flush=True)


def encode(texts, input_type="document", endpoint=EMBED_API, batch=128):
    if not texts or input_type not in ("query", "document"):
        raise ValueError("Expected at least one query or document")
    output = []
    for offset in range(0, len(texts), batch):
        body = {
            "model": NEMOTRON,
            "input_type": input_type,
            "embedding_types": ["float"],
            "truncate": "END",
            "inputs": [{"content": [{"type": "text", "text": t}]} for t in texts[offset : offset + batch]],
        }
        output.extend(post(endpoint + "/v2/embed", body)["embeddings"]["float"])
    v = np.asarray(output, dtype=np.float32)
    if v.shape != (len(texts), DIM) or not np.isfinite(v).all():
        raise ValueError(f"Unexpected vectors {v.shape}")
    norms = np.linalg.norm(v, axis=1, keepdims=True)
    if np.any(norms < 1e-12):
        raise ValueError("Zero-length vector")
    return v / norms


def embed(folder, endpoint=EMBED_API):
    for mode in MODES:
        output = embedding_path(folder, mode)
        source = caption_path(folder, mode)
        if output.exists() and output.stat().st_mtime_ns >= source.stat().st_mtime_ns:
            continue
        rows = json.loads(source.read_text())
        keys = np.array([int(r["start_frame"]) for r in rows], dtype=np.int32)
        vectors = encode([r["base_caption"] for r in rows], endpoint=endpoint)
        with tempfile.NamedTemporaryFile(dir=folder, delete=False) as f:
            np.savez(f, frame_ids=keys, embeddings=vectors)
        Path(f.name).replace(output)
        print(f"{folder.parent.name} {mode} {vectors.shape} embeddings", flush=True)
