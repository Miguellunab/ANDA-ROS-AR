#!/usr/bin/env python3
"""Descarga y estratificación reproducible de muestras reales para ANDA AI Lab (bajo consumo RAM)."""

from __future__ import annotations

import argparse
import gc
import hashlib
import io
import json
from pathlib import Path
import sys
import urllib.request

import numpy as np
from PIL import Image
import pyarrow.parquet as pq

LAB_ROOT = Path(__file__).resolve().parent
if str(LAB_ROOT) not in sys.path:
    sys.path.insert(0, str(LAB_ROOT))

from dataset_mappings import (  # noqa: E402
    ADE20K_STAIR_IDS_0BASED,
    CLASS_KEYS,
    IGNORE_LABEL,
    map_ade20k_raw_to_anda,
    map_cocostuff_raw_to_anda,
    map_sunrgbd_raw_to_anda,
)
from models_registry import CACHE_DIR, DATA_DIR, OUTPUTS_DIR  # noqa: E402

PARQUET_SOURCES = {
    "ade20k": {
        "url": "https://huggingface.co/api/datasets/danjacobellis/scene_parse_150/parquet/default/validation/0.parquet",
        "filename": "ade20k_val_0.parquet",
        "dataset": "danjacobellis/scene_parse_150",
        "split": "validation",
        "license": "BSD-3-Clause (repositorio) / ADE20K MIT CSAIL (imágenes/anotaciones, investigación y evaluación)",
    },
    "sunrgbd": {
        "url": "https://huggingface.co/api/datasets/wyrx/SUNRGBD_seg/parquet/uint8/test/0.parquet",
        "filename": "sunrgbd_test_0.parquet",
        "dataset": "wyrx/SUNRGBD_seg",
        "split": "test (uint8)",
        "license": "SUN RGB-D (investigación académica; mezcla NYU/B3DO/SUN3D)",
    },
    "cocostuff": {
        "url": "https://huggingface.co/api/datasets/GATE-engine/COCOStuff164K/parquet/default/val/0.parquet",
        "filename": "cocostuff_val_0.parquet",
        "dataset": "GATE-engine/COCOStuff164K",
        "split": "val",
        "license": "CC-BY 4.0 (imágenes MS COCO, sujeto a términos Flickr) + anotaciones COCO-Stuff",
    },
}

INDOOR_KEYWORDS = (
    "corridor", "hallway", "living_room", "office", "kitchen", "bedroom",
    "lobby", "atrium", "shopping_mall", "supermarket", "classroom", "hotel_room",
    "dining_room", "conference_room", "waiting_room", "bookstore", "library",
    "bathroom", "airport_terminal", "subway_interior", "basement", "staircase",
    "escalator_indoor",
)
OUTDOOR_KEYWORDS = (
    "street", "sidewalk", "crosswalk", "alley", "plaza", "promenade", "park",
    "courtyard", "driveway", "parking_lot", "highway", "road", "bridge",
    "market_outdoor", "campus", "patio", "boardwalk", "pedestrian", "walkway",
    "building_facade",
)

COCO_INDOOR_FLOOR_IDS = np.array([100, 113, 114, 115, 116, 117, 130, 151], dtype=np.uint8)
COCO_OUTDOOR_FLOOR_IDS = np.array([110, 123, 124, 139, 148, 153], dtype=np.uint8)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1024 * 1024):
            h.update(chunk)
    return h.hexdigest()


def ensure_parquet(key: str) -> Path:
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    info = PARQUET_SOURCES[key]
    dest = CACHE_DIR / info["filename"]
    if dest.exists() and dest.stat().st_size > 1_000_000:
        print(f"[CACHE] Usando {dest.name} ({dest.stat().st_size / 1e6:.1f} MB)", flush=True)
        return dest
    print(f"[DL] Descargando {info['url']} -> {dest.name} ...", flush=True)
    tmp = dest.with_suffix(".parquet.tmp")
    req = urllib.request.Request(info["url"], headers={"User-Agent": "anda-ai-lab/1.0"})
    with urllib.request.urlopen(req, timeout=300) as resp, tmp.open("wb") as out:
        while chunk := resp.read(1024 * 1024):
            out.write(chunk)
    tmp.replace(dest)
    print(f"[OK] {dest.name} ({dest.stat().st_size / 1e6:.1f} MB)", flush=True)
    return dest


def class_ratios_anda(mask_anda: np.ndarray) -> dict:
    valid = mask_anda != IGNORE_LABEL
    total = int(np.count_nonzero(valid))
    if total == 0:
        return {k: 0.0 for k in CLASS_KEYS}
    counts = np.bincount(mask_anda[valid], minlength=5)
    return {k: round(float(counts[i]) / total, 4) for i, k in enumerate(CLASS_KEYS)}


def iter_parquet_rows(parquet_path: Path, columns: list[str]):
    """Itera fila a fila leyendo un row-group a la vez para mantener RAM baja."""
    pf = pq.ParquetFile(parquet_path)
    global_idx = 0
    for rg_idx in range(pf.num_row_groups):
        tbl = pf.read_row_group(rg_idx, columns=columns)
        n = tbl.num_rows
        for local_idx in range(n):
            row = {col: tbl.column(col)[local_idx].as_py() for col in columns}
            yield global_idx, rg_idx, local_idx, row
            global_idx += 1
        del tbl
        gc.collect()


def fetch_specific_rows(parquet_path: Path, target_indices: set[int], columns: list[str]) -> dict[int, dict]:
    """Recupera únicamente las filas seleccionadas leyendo solo los row-groups necesarios."""
    pf = pq.ParquetFile(parquet_path)
    result = {}
    offset = 0
    for rg_idx in range(pf.num_row_groups):
        rg_rows = pf.metadata.row_group(rg_idx).num_rows
        needed_local = [
            idx - offset for idx in sorted(target_indices) if offset <= idx < offset + rg_rows
        ]
        if needed_local:
            tbl = pf.read_row_group(rg_idx, columns=columns)
            for local_idx in needed_local:
                g_idx = offset + local_idx
                result[g_idx] = {col: tbl.column(col)[local_idx].as_py() for col in columns}
            del tbl
            gc.collect()
        offset += rg_rows
    return result


def save_sample(
    out_dir: Path,
    sample_id: str,
    subgroup: str,
    dataset_key: str,
    row_idx: int,
    img_rgb: Image.Image,
    raw_mask: np.ndarray,
    anda_mask: np.ndarray,
    extra: dict | None = None,
) -> dict:
    sample_dir = out_dir / sample_id
    sample_dir.mkdir(parents=True, exist_ok=True)
    img_path = sample_dir / "image.png"
    raw_path = sample_dir / "mask_raw.png"
    anda_path = sample_dir / "mask_anda.png"

    img_rgb.convert("RGB").save(img_path, format="PNG")
    Image.fromarray(raw_mask.astype(np.uint8), mode="L").save(raw_path, format="PNG")
    Image.fromarray(anda_mask.astype(np.uint8), mode="L").save(anda_path, format="PNG")

    ratios = class_ratios_anda(anda_mask)
    entry = {
        "sample_id": sample_id,
        "subgroup": subgroup,
        "dataset": PARQUET_SOURCES[dataset_key]["dataset"],
        "split": PARQUET_SOURCES[dataset_key]["split"],
        "license": PARQUET_SOURCES[dataset_key]["license"],
        "row_idx": int(row_idx),
        "width": int(img_rgb.width),
        "height": int(img_rgb.height),
        "rel_image": str(img_path.relative_to(LAB_ROOT)),
        "rel_mask_raw": str(raw_path.relative_to(LAB_ROOT)),
        "rel_mask_anda": str(anda_path.relative_to(LAB_ROOT)),
        "image_sha256": sha256_file(img_path),
        "mask_anda_sha256": sha256_file(anda_path),
        "class_ratios": ratios,
    }
    if extra:
        entry.update(extra)
    return entry


def select_ade20k_samples(parquet_path: Path) -> tuple[list[dict], list[dict]]:
    pf = pq.ParquetFile(parquet_path)
    scene_field = pf.schema_arrow.field("scene_category")
    # Leer diccionario de ClassLabel si existe en metadatos Arrow
    cat_names: list[str] = []
    meta = pf.schema_arrow.metadata or {}
    if b"huggingface" in meta:
        try:
            hf_meta = json.loads(meta[b"huggingface"].decode("utf-8"))
            cat_names = hf_meta.get("info", {}).get("features", {}).get("scene_category", {}).get("names", [])
        except Exception:
            cat_names = []
    _ = scene_field

    indoor_pool = []
    outdoor_pool = []
    stairs_pool = []
    stair_1based = np.array([sid + 1 for sid in sorted(ADE20K_STAIR_IDS_0BASED)], dtype=np.uint8)

    for idx, _, _, row in iter_parquet_rows(parquet_path, ["annotation", "scene_category"]):
        ann_im = Image.open(io.BytesIO(row["annotation"]["bytes"]))
        assert ann_im.format == "PNG", f"Máscara ADE20K no PNG en row {idx}: {ann_im.format}"
        w, h = ann_im.size
        if min(w, h) < 256:
            continue
        raw = np.array(ann_im, dtype=np.uint8)
        anda = map_ade20k_raw_to_anda(raw)
        ratios = class_ratios_anda(anda)
        cat_id = row.get("scene_category")
        cat_name = cat_names[cat_id] if (isinstance(cat_id, int) and 0 <= cat_id < len(cat_names)) else str(cat_id)
        stair_ratio = float(np.mean(np.isin(raw, stair_1based)))
        floor_r = ratios["floor"]
        hazard_r = ratios["wall"] + ratios["obstacle"] + ratios["person"]
        has_person = ratios["person"] >= 0.008

        item = (idx, cat_name, stair_ratio, has_person)
        if stair_ratio >= 0.025 and (floor_r >= 0.03 or hazard_r >= 0.15):
            stairs_pool.append(item)
        elif any(kw in cat_name for kw in INDOOR_KEYWORDS) and floor_r >= 0.06 and hazard_r >= 0.15:
            indoor_pool.append(item)
        elif any(kw in cat_name for kw in OUTDOOR_KEYWORDS) and floor_r >= 0.08 and hazard_r >= 0.10:
            outdoor_pool.append(item)

    print(
        f"[ADE20K] Pools: indoor={len(indoor_pool)}, stairs={len(stairs_pool)}, outdoor={len(outdoor_pool)}",
        flush=True,
    )

    def pick_balanced(pool: list, count: int, min_person: int) -> list:
        with_p = [x for x in pool if x[3]]
        without_p = [x for x in pool if not x[3]]
        chosen = with_p[:min_person]
        rest_pool = with_p[min_person:] + without_p
        seen_cats: set[str] = {x[1] for x in chosen}
        for x in rest_pool:
            if len(chosen) >= count:
                break
            if x[1] not in seen_cats:
                chosen.append(x)
                seen_cats.add(x[1])
        for x in rest_pool:
            if len(chosen) >= count:
                break
            if x not in chosen:
                chosen.append(x)
        return chosen[:count]

    chosen_stairs = pick_balanced(stairs_pool, 8, min_person=2)
    used_rows = {x[0] for x in chosen_stairs}

    chosen_indoor = pick_balanced([x for x in indoor_pool if x[0] not in used_rows], 20, min_person=7)
    used_rows.update(x[0] for x in chosen_indoor)

    chosen_outdoor = pick_balanced([x for x in outdoor_pool if x[0] not in used_rows], 20, min_person=8)
    used_rows.update(x[0] for x in chosen_outdoor)

    chosen_cal = [x for x in indoor_pool if x[0] not in used_rows][:8] + [
        x for x in outdoor_pool if x[0] not in used_rows
    ][:8]
    cal_rows = {x[0] for x in chosen_cal}
    assert used_rows.isdisjoint(cal_rows), "¡Fuga entre evaluación y calibración!"

    needed = used_rows | cal_rows
    fetched = fetch_specific_rows(parquet_path, needed, ["image", "annotation"])

    eval_entries = []
    eval_dir = DATA_DIR / "eval"
    for subgroup, items in [
        ("ade20k_indoor", chosen_indoor),
        ("ade20k_stairs", chosen_stairs),
        ("ade20k_outdoor", chosen_outdoor),
    ]:
        for k, (row_idx, cat_name, stair_ratio, _) in enumerate(items):
            r = fetched[row_idx]
            img = Image.open(io.BytesIO(r["image"]["bytes"]))
            raw = np.array(Image.open(io.BytesIO(r["annotation"]["bytes"])), dtype=np.uint8)
            anda = map_ade20k_raw_to_anda(raw)
            eval_entries.append(
                save_sample(
                    eval_dir,
                    f"{subgroup}_{k:02d}",
                    subgroup,
                    "ade20k",
                    row_idx,
                    img,
                    raw,
                    anda,
                    extra={"scene_category": cat_name, "stair_ratio": round(stair_ratio, 4)},
                )
            )

    cal_entries = []
    cal_dir = DATA_DIR / "calibration_ade20k"
    for k, (row_idx, cat_name, _, _) in enumerate(chosen_cal):
        r = fetched[row_idx]
        img = Image.open(io.BytesIO(r["image"]["bytes"]))
        raw = np.array(Image.open(io.BytesIO(r["annotation"]["bytes"])), dtype=np.uint8)
        anda = map_ade20k_raw_to_anda(raw)
        cal_entries.append(
            save_sample(
                cal_dir,
                f"cal_ade20k_{k:02d}",
                "calibration_ade20k",
                "ade20k",
                row_idx,
                img,
                raw,
                anda,
                extra={"scene_category": cat_name},
            )
        )

    del fetched
    gc.collect()
    return eval_entries, cal_entries


def select_sunrgbd_samples(parquet_path: Path, count: int = 16) -> list[dict]:
    with_person = []
    without_person = []

    for idx, _, _, row in iter_parquet_rows(parquet_path, ["label"]):
        if idx >= 900:
            break
        lbl_im = Image.open(io.BytesIO(row["label"]["bytes"]))
        assert lbl_im.format == "PNG", f"Máscara SUNRGBD no PNG en row {idx}: {lbl_im.format}"
        raw = np.array(lbl_im, dtype=np.uint8)
        assert int(raw.max()) <= 37, f"Valor inesperado >37 en SUNRGBD row {idx}: {raw.max()}"
        anda = map_sunrgbd_raw_to_anda(raw)
        ratios = class_ratios_anda(anda)
        valid_ratio = float(np.mean(anda != IGNORE_LABEL))
        if valid_ratio < 0.65 or ratios["floor"] < 0.08 or ratios["obstacle"] < 0.12:
            continue
        if ratios["person"] >= 0.015:
            with_person.append(idx)
        else:
            without_person.append(idx)
        if len(with_person) >= 8 and len(without_person) >= 24:
            break

    print(f"[SUNRGBD] Candidatos: with_person={len(with_person)}, without_person={len(without_person)}", flush=True)
    chosen = with_person[:6]
    need = count - len(chosen)
    if need > 0:
        step = max(1, len(without_person) // need)
        chosen.extend(without_person[::step][:need])
    chosen = chosen[:count]

    fetched = fetch_specific_rows(parquet_path, set(chosen), ["image", "label"])
    entries = []
    eval_dir = DATA_DIR / "eval"
    for k, row_idx in enumerate(chosen):
        r = fetched[row_idx]
        img = Image.open(io.BytesIO(r["image"]["bytes"]))
        raw = np.array(Image.open(io.BytesIO(r["label"]["bytes"])), dtype=np.uint8)
        anda = map_sunrgbd_raw_to_anda(raw)
        entries.append(
            save_sample(eval_dir, f"sunrgbd_indoor_{k:02d}", "sunrgbd_indoor", "sunrgbd", row_idx, img, raw, anda)
        )
    del fetched
    gc.collect()
    return entries


def select_cocostuff_samples(parquet_path: Path, count: int = 16) -> list[dict]:
    indoor_pool = []
    outdoor_pool = []

    for idx, _, _, row in iter_parquet_rows(parquet_path, ["mask"]):
        msk_im = Image.open(io.BytesIO(row["mask"]["bytes"]))
        assert msk_im.format == "PNG", f"Máscara COCOStuff no PNG en row {idx}: {msk_im.format}"
        w, h = msk_im.size
        if min(w, h) < 320:
            continue
        raw = np.array(msk_im, dtype=np.uint8)
        anda = map_cocostuff_raw_to_anda(raw)
        ratios = class_ratios_anda(anda)
        valid_ratio = float(np.mean(anda != IGNORE_LABEL))
        if valid_ratio < 0.65 or ratios["floor"] < 0.08 or (ratios["obstacle"] + ratios["wall"]) < 0.15:
            continue

        in_floor = float(np.mean(np.isin(raw, COCO_INDOOR_FLOOR_IDS)))
        out_floor = float(np.mean(np.isin(raw, COCO_OUTDOOR_FLOOR_IDS)))
        has_person = ratios["person"] >= 0.02

        if in_floor >= 0.07 and out_floor < 0.02:
            indoor_pool.append((idx, has_person))
        elif out_floor >= 0.08 and in_floor < 0.02:
            outdoor_pool.append((idx, has_person))

        if len(indoor_pool) >= 24 and len(outdoor_pool) >= 24:
            break

    print(f"[COCOStuff] Candidatos: indoor={len(indoor_pool)}, outdoor={len(outdoor_pool)}", flush=True)

    def pick_half(pool: list, n: int) -> list[int]:
        with_p = [x[0] for x in pool if x[1]]
        without_p = [x[0] for x in pool if not x[1]]
        picked = with_p[: n // 2] + without_p[: n - min(len(with_p), n // 2)]
        if len(picked) < n:
            picked = (with_p + without_p)[:n]
        return picked[:n]

    half = count // 2
    chosen_in = pick_half(indoor_pool, half)
    chosen_out = pick_half(outdoor_pool, count - half)
    fetched = fetch_specific_rows(parquet_path, set(chosen_in) | set(chosen_out), ["image", "mask"])

    entries = []
    eval_dir = DATA_DIR / "eval"
    for k, row_idx in enumerate(chosen_in):
        r = fetched[row_idx]
        img = Image.open(io.BytesIO(r["image"]["bytes"]))
        raw = np.array(Image.open(io.BytesIO(r["mask"]["bytes"])), dtype=np.uint8)
        anda = map_cocostuff_raw_to_anda(raw)
        entries.append(
            save_sample(
                eval_dir,
                f"cocostuff_indoor_{k:02d}",
                "cocostuff_ood",
                "cocostuff",
                row_idx,
                img,
                raw,
                anda,
                extra={"domain_hint": "indoor"},
            )
        )
    for k, row_idx in enumerate(chosen_out):
        r = fetched[row_idx]
        img = Image.open(io.BytesIO(r["image"]["bytes"]))
        raw = np.array(Image.open(io.BytesIO(r["mask"]["bytes"])), dtype=np.uint8)
        anda = map_cocostuff_raw_to_anda(raw)
        entries.append(
            save_sample(
                eval_dir,
                f"cocostuff_outdoor_{k:02d}",
                "cocostuff_ood",
                "cocostuff",
                row_idx,
                img,
                raw,
                anda,
                extra={"domain_hint": "outdoor"},
            )
        )
    del fetched
    gc.collect()
    return entries


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--keep-cache", action="store_true", help="Conservar archivos .parquet descargados")
    args = parser.parse_args()

    DATA_DIR.mkdir(parents=True, exist_ok=True)
    OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

    p_ade = ensure_parquet("ade20k")
    ade_eval, ade_cal = select_ade20k_samples(p_ade)
    gc.collect()

    p_sun = ensure_parquet("sunrgbd")
    sun_eval = select_sunrgbd_samples(p_sun, count=16)
    gc.collect()

    p_coco = ensure_parquet("cocostuff")
    coco_eval = select_cocostuff_samples(p_coco, count=16)
    gc.collect()

    all_eval = ade_eval + sun_eval + coco_eval
    subgroups = {}
    for e in all_eval:
        subgroups[e["subgroup"]] = subgroups.get(e["subgroup"], 0) + 1

    manifest = {
        "total_eval_samples": len(all_eval),
        "total_calibration_samples": len(ade_cal),
        "subgroups": subgroups,
        "eval_samples": all_eval,
        "calibration_samples": ade_cal,
    }
    manifest_path = OUTPUTS_DIR / "dataset_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"[OK] Guardado {manifest_path} | eval={len(all_eval)} | cal={len(ade_cal)} | subgroups={subgroups}", flush=True)

    if not args.keep_cache:
        for p in (p_ade, p_sun, p_coco):
            if p.exists():
                p.unlink()
                print(f"[CLEAN] Eliminado caché temporal {p.name}", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
