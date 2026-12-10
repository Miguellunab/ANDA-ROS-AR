#!/usr/bin/env python3
"""Exporta modelos candidatos a ONNX FP32/INT8, realiza cirugía de cabeza (150->5/3) y verifica paridad."""

from __future__ import annotations

import argparse
import gc
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort
from onnxruntime.quantization import (
    CalibrationDataReader,
    CalibrationMethod,
    QuantFormat,
    QuantType,
    quant_pre_process,
    quantize_dynamic,
    quantize_static,
)
import torch

LAB_ROOT = Path(__file__).resolve().parent
REPO_ROOT = LAB_ROOT.parents[1]
PERCEPTION_ROOT = REPO_ROOT / "src" / "anda_ar_perception"
for p in (str(LAB_ROOT), str(PERCEPTION_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from anda_ar_perception.segmenter import (  # noqa: E402
    aggregate_logits_to_superclass_probs,
    probs_to_mask,
)
from arch.efficientvit_seg import build_efficientvit_b1_ade20k  # noqa: E402
from arch.seaformer import build_seaformer_tiny_ade20k  # noqa: E402
from arch.segnext import build_segnext_tiny_ade20k  # noqa: E402
from arch.topformer import build_topformer_small_ade20k  # noqa: E402
from dataset_mappings import build_reduced_superclass_matrix  # noqa: E402
from models_registry import (  # noqa: E402
    MODELS_CATALOG,
    ONNX_DIR,
    OUTPUTS_DIR,
    TARGET_RESOLUTIONS,
    WEIGHTS_DIR,
)

BUILDERS = {
    "efficientvit_b1": build_efficientvit_b1_ade20k,
    "topformer_small": build_topformer_small_ade20k,
    "segnext_tiny": build_segnext_tiny_ade20k,
    "seaformer_tiny": build_seaformer_tiny_ade20k,
}


def preprocess_rgb(frame_rgb: np.ndarray, width: int, height: int, mean: tuple, std: tuple) -> np.ndarray:
    if (frame_rgb.shape[1], frame_rgb.shape[0]) != (width, height):
        resized = cv2.resize(frame_rgb, (width, height), interpolation=cv2.INTER_LINEAR)
    else:
        resized = frame_rgb
    arr = resized.astype(np.float32) / 255.0
    m = np.asarray(mean, dtype=np.float32)
    s = np.asarray(std, dtype=np.float32)
    arr = (arr - m) / s
    nchw = np.transpose(arr, (2, 0, 1))[None, ...]
    return np.ascontiguousarray(nchw, dtype=np.float32)


class CalibrationReader(CalibrationDataReader):
    """Lector determinista sobre las 16 imágenes de calibración ADE20K disjuntas."""

    def __init__(self, input_name: str, image_paths: List[Path], width: int, height: int, mean: tuple, std: tuple) -> None:
        self.input_name = input_name
        self.tensors: List[np.ndarray] = []
        for p in image_paths:
            bgr = cv2.imread(str(p))
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            self.tensors.append(preprocess_rgb(rgb, width, height, mean, std))
        self._iter = iter(self.tensors)

    def get_next(self) -> Optional[Dict[str, np.ndarray]]:
        val = next(self._iter, None)
        if val is None:
            return None
        return {self.input_name: val}

    def rewind(self) -> None:
        self._iter = iter(self.tensors)


def load_sanity_samples(manifest: dict) -> List[dict]:
    indoor = [s for s in manifest["eval_samples"] if s["subgroup"] == "ade20k_indoor"][:2]
    outdoor = [s for s in manifest["eval_samples"] if s["subgroup"] == "ade20k_outdoor"][:1]
    return indoor + outdoor


def run_onnx_sanity(
    onnx_path: Path,
    width: int,
    height: int,
    mean: tuple,
    std: tuple,
    sanity_samples: List[dict],
) -> dict:
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
    sess = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    out_name = sess.get_outputs()[0].name

    ious, accs = [], []
    logits_shape = None
    for s in sanity_samples:
        img_rgb = cv2.cvtColor(cv2.imread(str(LAB_ROOT / s["rel_image"])), cv2.COLOR_BGR2RGB)
        gt = cv2.imread(str(LAB_ROOT / s["rel_mask_anda"]), cv2.IMREAD_GRAYSCALE)
        inp = preprocess_rgb(img_rgb, width, height, mean, std)
        logits = sess.run([out_name], {in_name: inp})[0]
        logits_shape = list(logits.shape)
        probs = aggregate_logits_to_superclass_probs(logits)
        mask, _ = probs_to_mask(probs, (img_rgb.shape[1], img_rgb.shape[0]), 0.0)
        valid = gt != 255
        pf = (mask == 1) & valid
        gf = (gt == 1) & valid
        inter = int(np.count_nonzero(pf & gf))
        union = int(np.count_nonzero(pf | gf))
        ious.append(inter / union if union else 1.0)
        accs.append(float(np.mean(mask[valid] == gt[valid])))

    del sess
    return {
        "mean_floor_iou": round(float(np.mean(ious)), 4),
        "mean_pixel_acc": round(float(np.mean(accs)), 4),
        "logits_shape": logits_shape,
        "size_mb": round(onnx_path.stat().st_size / (1024 * 1024), 3),
    }


def check_pt_vs_onnx_parity(
    pt_model: torch.nn.Module,
    onnx_path: Path,
    width: int,
    height: int,
    mean: tuple,
    std: tuple,
    sample_img_path: Path,
) -> dict:
    rgb = cv2.cvtColor(cv2.imread(str(sample_img_path)), cv2.COLOR_BGR2RGB)
    inp = preprocess_rgb(rgb, width, height, mean, std)
    with torch.no_grad():
        pt_out = pt_model(torch.from_numpy(inp)).numpy()
    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    ort_out = sess.run(None, {in_name: inp})[0]
    del sess

    diff = np.abs(pt_out - ort_out)
    max_diff = float(np.max(diff))
    mean_diff = float(np.mean(diff))
    argmax_agree = float(np.mean(np.argmax(pt_out[0], axis=0) == np.argmax(ort_out[0], axis=0)))
    return {
        "max_abs_diff": round(max_diff, 6),
        "mean_abs_diff": round(mean_diff, 7),
        "argmax_agreement": round(argmax_agree, 6),
        "passed": bool(max_diff < 1e-2 and argmax_agree > 0.995),
    }


def find_last_150_conv_initializer(model: onnx.ModelProto) -> Optional[Tuple[onnx.NodeProto, str, Optional[str]]]:
    """Localiza el último nodo Conv con salida de 150 canales."""
    init_map = {init.name: init for init in model.graph.initializer}
    for node in reversed(model.graph.node):
        if node.op_type == "Conv" and len(node.input) >= 2:
            w_name = node.input[1]
            if w_name in init_map and len(init_map[w_name].dims) == 4 and init_map[w_name].dims[0] == 150:
                b_name = node.input[2] if len(node.input) >= 3 and node.input[2] in init_map else None
                return node, w_name, b_name
    return None


def make_head_surgery_onnx(src_fp32_onnx: Path, dst_onnx: Path, num_classes: int) -> dict:
    """Crea variante ONNX con cabeza reducida (150 -> K clases) para medir ahorro real de cómputo."""
    model = onnx.load(str(src_fp32_onnx))
    found = find_last_150_conv_initializer(model)
    if found is None:
        raise RuntimeError(f"No se encontró Conv final de 150 canales en {src_fp32_onnx}")
    node, w_name, b_name = found

    # Proyección lineal estructural: promedio normalizado de los pesos por superclase ANDA
    proj = build_reduced_superclass_matrix(num_classes)  # (K, 150)
    proj_norm = proj / np.maximum(proj.sum(axis=1, keepdims=True), 1.0)

    for init in model.graph.initializer:
        if init.name == w_name:
            w_arr = numpy_helper.to_array(init)  # (150, C, kH, kW)
            new_w = np.einsum("ka,achw->kchw", proj_norm, w_arr).astype(np.float32)
            init.CopyFrom(numpy_helper.from_array(new_w, name=w_name))
        elif b_name and init.name == b_name:
            b_arr = numpy_helper.to_array(init)  # (150,)
            new_b = (proj_norm @ b_arr).astype(np.float32)
            init.CopyFrom(numpy_helper.from_array(new_b, name=b_name))

    # Actualizar dimensión de salida en el grafo si es fija
    out_tensor = model.graph.output[0]
    dims = out_tensor.type.tensor_type.shape.dim
    if len(dims) == 4:
        dims[1].ClearField("dim_param")
        dims[1].dim_value = int(num_classes)

    # Limpiar value_info antiguo para evitar conflicto de shapes intermedios
    del model.graph.value_info[:]
    onnx.checker.check_model(model)
    onnx.save(model, str(dst_onnx))
    return {
        "src": src_fp32_onnx.name,
        "dst": dst_onnx.name,
        "num_classes": num_classes,
        "size_mb": round(dst_onnx.stat().st_size / (1024 * 1024), 3),
    }


def quantize_variant(
    fp32_path: Path,
    model_name: str,
    width: int,
    height: int,
    mean: tuple,
    std: tuple,
    cal_images: List[Path],
    sanity_samples: List[dict],
    fp32_sanity: dict,
) -> dict:
    results = {}
    pre_path = fp32_path.with_name(fp32_path.stem + "_pre.onnx")
    try:
        quant_pre_process(str(fp32_path), str(pre_path), skip_symbolic_shape=False)
    except Exception:
        quant_pre_process(str(fp32_path), str(pre_path), skip_symbolic_shape=True)

    # 1. INT8 Dinámico
    dyn_path = ONNX_DIR / f"{model_name}_{width}x{height}_int8_dyn.onnx"
    quantize_dynamic(
        model_input=str(pre_path),
        model_output=str(dyn_path),
        weight_type=QuantType.QUInt8,
    )
    dyn_sanity = run_onnx_sanity(dyn_path, width, height, mean, std, sanity_samples)
    results["int8_dyn"] = {"path": dyn_path.name, **dyn_sanity}

    # 2. INT8 Estático QDQ completo (Conv + MatMul/Attention)
    qdq_path = ONNX_DIR / f"{model_name}_{width}x{height}_int8_qdq.onnx"
    reader = CalibrationReader("pixel_values", cal_images, width, height, mean, std)
    quantize_static(
        model_input=str(pre_path),
        model_output=str(qdq_path),
        calibration_data_reader=reader,
        quant_format=QuantFormat.QDQ,
        activation_type=QuantType.QUInt8,
        weight_type=QuantType.QInt8,
        per_channel=True,
        calibrate_method=CalibrationMethod.MinMax,
    )
    qdq_sanity = run_onnx_sanity(qdq_path, width, height, mean, std, sanity_samples)
    drop = fp32_sanity["mean_floor_iou"] - qdq_sanity["mean_floor_iou"]
    results["int8_qdq"] = {"path": qdq_path.name, "iou_drop_vs_fp32": round(drop, 4), **qdq_sanity}

    # 3. Si QDQ completo degrada > 0.05 en floor_iou, probar QDQ selectivo solo sobre Conv (protege atención/NMF)
    if drop > 0.05:
        qdq_conv_path = ONNX_DIR / f"{model_name}_{width}x{height}_int8_qdq_conv.onnx"
        reader.rewind()
        quantize_static(
            model_input=str(pre_path),
            model_output=str(qdq_conv_path),
            calibration_data_reader=reader,
            quant_format=QuantFormat.QDQ,
            activation_type=QuantType.QUInt8,
            weight_type=QuantType.QInt8,
            per_channel=True,
            op_types_to_quantize=["Conv"],
            calibrate_method=CalibrationMethod.MinMax,
        )
        conv_sanity = run_onnx_sanity(qdq_conv_path, width, height, mean, std, sanity_samples)
        conv_drop = fp32_sanity["mean_floor_iou"] - conv_sanity["mean_floor_iou"]
        results["int8_qdq_conv"] = {
            "path": qdq_conv_path.name,
            "iou_drop_vs_fp32": round(conv_drop, 4),
            **conv_sanity,
        }

    if pre_path.exists():
        pre_path.unlink()
    return results


def export_single_model(model_name: str, skip_quant: bool = False) -> dict:
    info = MODELS_CATALOG[model_name]
    manifest = json.loads((OUTPUTS_DIR / "dataset_manifest.json").read_text(encoding="utf-8"))
    sanity_samples = load_sanity_samples(manifest)
    cal_images = [LAB_ROOT / e["rel_image"] for e in manifest["calibration_samples"]]
    mean, std = info["mean"], info["std"]

    wpath = WEIGHTS_DIR / info["weight_filename"]
    if not wpath.is_file():
        raise FileNotFoundError(f"Falta peso {wpath}")

    pt_model = BUILDERS[model_name](str(wpath))
    model_report: dict = {"model": model_name, "resolutions": {}, "head_surgery": {}}

    for w, h in TARGET_RESOLUTIONS:
        res_key = f"{w}x{h}"
        fp32_path = ONNX_DIR / f"{model_name}_{res_key}_fp32.onnx"
        dummy = torch.randn(1, 3, h, w, dtype=torch.float32)

        t0 = time.perf_counter()
        torch.onnx.export(
            pt_model,
            dummy,
            str(fp32_path),
            opset_version=17,
            do_constant_folding=True,
            input_names=["pixel_values"],
            output_names=["logits"],
        )
        export_s = round(time.perf_counter() - t0, 2)

        parity = check_pt_vs_onnx_parity(
            pt_model, fp32_path, w, h, mean, std, LAB_ROOT / sanity_samples[0]["rel_image"]
        )
        fp32_sanity = run_onnx_sanity(fp32_path, w, h, mean, std, sanity_samples)
        assert parity["passed"], f"Falló paridad PT->ONNX para {model_name} {res_key}: {parity}"
        assert fp32_sanity["mean_floor_iou"] > 0.45, (
            f"Falló sanity semántico para {model_name} {res_key}: {fp32_sanity}"
        )

        res_entry = {
            "export_s": export_s,
            "fp32": {"path": fp32_path.name, **fp32_sanity},
            "parity": parity,
            "quantized": {},
        }
        if not skip_quant:
            res_entry["quantized"] = quantize_variant(
                fp32_path, model_name, w, h, mean, std, cal_images, sanity_samples, fp32_sanity
            )

        # Cirugía de cabeza 150 -> 5 y 150 -> 3 para 256x192 y 320x256 en candidatos clave
        if model_name in ("efficientvit_b1", "topformer_small") and (w, h) in ((256, 192), (320, 256)):
            for k_cls in (5, 3):
                dst_fp32 = ONNX_DIR / f"{model_name}_{res_key}_k{k_cls}_fp32.onnx"
                surg_info = make_head_surgery_onnx(fp32_path, dst_fp32, k_cls)
                # También variante INT8 QDQ (o QDQ conv) para la cabeza reducida
                dst_pre = dst_fp32.with_name(dst_fp32.stem + "_pre.onnx")
                try:
                    quant_pre_process(str(dst_fp32), str(dst_pre), skip_symbolic_shape=False)
                except Exception:
                    quant_pre_process(str(dst_fp32), str(dst_pre), skip_symbolic_shape=True)
                dst_qdq = ONNX_DIR / f"{model_name}_{res_key}_k{k_cls}_int8_qdq.onnx"
                reader = CalibrationReader("pixel_values", cal_images, w, h, mean, std)
                q_kwargs = dict(
                    model_input=str(dst_pre),
                    model_output=str(dst_qdq),
                    calibration_data_reader=reader,
                    quant_format=QuantFormat.QDQ,
                    activation_type=QuantType.QUInt8,
                    weight_type=QuantType.QInt8,
                    per_channel=True,
                    calibrate_method=CalibrationMethod.MinMax,
                )
                if model_name == "efficientvit_b1":
                    q_kwargs["op_types_to_quantize"] = ["Conv"]
                quantize_static(**q_kwargs)
                if dst_pre.exists():
                    dst_pre.unlink()
                surg_info["int8_qdq_path"] = dst_qdq.name
                surg_info["int8_qdq_size_mb"] = round(dst_qdq.stat().st_size / (1024 * 1024), 3)
                model_report["head_surgery"][f"{res_key}_k{k_cls}"] = surg_info

        model_report["resolutions"][res_key] = res_entry
        print(
            f"[EXPORT OK] {model_name} {res_key} | FP32 floor_iou={fp32_sanity['mean_floor_iou']} | "
            f"quant={ {k: v['mean_floor_iou'] for k, v in res_entry['quantized'].items()} }",
            flush=True,
        )

    del pt_model
    gc.collect()
    return model_report


def export_segformer_extras() -> dict:
    """Verifica SegFormer-B0/B1 de referencia y crea variantes de cabeza reducida 150->5/3 en SegFormer-B0."""
    manifest = json.loads((OUTPUTS_DIR / "dataset_manifest.json").read_text(encoding="utf-8"))
    sanity_samples = load_sanity_samples(manifest)
    cal_images = [LAB_ROOT / e["rel_image"] for e in manifest["calibration_samples"]]
    info_b0 = MODELS_CATALOG["segformer_b0"]

    report: dict = {"segformer_b0": {}, "segformer_b1": {}, "head_surgery": {}}
    for res_w, res_h in TARGET_RESOLUTIONS:
        rk = f"{res_w}x{res_h}"
        report["segformer_b0"][rk] = {
            "fp32": run_onnx_sanity(
                ONNX_DIR / "segformer-b0-ade20k-fp32.onnx",
                res_w, res_h, info_b0["mean"], info_b0["std"], sanity_samples,
            ),
            "int8": run_onnx_sanity(
                ONNX_DIR / "segformer-b0-ade20k-int8.onnx",
                res_w, res_h, info_b0["mean"], info_b0["std"], sanity_samples,
            ),
        }
        report["segformer_b1"][rk] = {
            "int8": run_onnx_sanity(
                ONNX_DIR / "segformer-b1-ade20k-int8.onnx",
                res_w, res_h, info_b0["mean"], info_b0["std"], sanity_samples,
            )
        }

    # Cirugía de cabeza en SegFormer-B0 (FP32 + INT8 dinámico) para comparar 150 vs 5 vs 3
    sf_fp32 = ONNX_DIR / "segformer-b0-ade20k-fp32.onnx"
    for k_cls in (5, 3):
        dst_fp32 = ONNX_DIR / f"segformer_b0_k{k_cls}_fp32.onnx"
        surg_info = make_head_surgery_onnx(sf_fp32, dst_fp32, k_cls)
        dst_dyn = ONNX_DIR / f"segformer_b0_k{k_cls}_int8_dyn.onnx"
        quantize_dynamic(model_input=str(dst_fp32), model_output=str(dst_dyn), weight_type=QuantType.QUInt8)
        surg_info["int8_dyn_path"] = dst_dyn.name
        surg_info["int8_dyn_size_mb"] = round(dst_dyn.stat().st_size / (1024 * 1024), 3)
        report["head_surgery"][f"k{k_cls}"] = surg_info

    # Además probar SegFormer-B0 Static QDQ en 256x192 para comparar con Dynamic INT8 de Xenova
    sf_pre = ONNX_DIR / "segformer_b0_pre.onnx"
    try:
        quant_pre_process(str(sf_fp32), str(sf_pre), skip_symbolic_shape=True)
        sf_qdq = ONNX_DIR / "segformer_b0_256x192_int8_qdq.onnx"
        reader = CalibrationReader("pixel_values", cal_images, 256, 192, info_b0["mean"], info_b0["std"])
        quantize_static(
            model_input=str(sf_pre),
            model_output=str(sf_qdq),
            calibration_data_reader=reader,
            quant_format=QuantFormat.QDQ,
            activation_type=QuantType.QUInt8,
            weight_type=QuantType.QInt8,
            per_channel=True,
            calibrate_method=CalibrationMethod.MinMax,
        )
        report["segformer_b0"]["256x192"]["int8_qdq"] = {
            "path": sf_qdq.name,
            **run_onnx_sanity(sf_qdq, 256, 192, info_b0["mean"], info_b0["std"], sanity_samples),
        }
    except Exception as exc:
        report["segformer_b0"]["256x192"]["int8_qdq_error"] = str(exc)
    finally:
        if sf_pre.exists():
            sf_pre.unlink()

    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--model",
        default="all",
        choices=("all", "segformer_extras", *BUILDERS.keys()),
        help="Modelo a exportar (por defecto ejecuta cada uno en un subproceso aislado).",
    )
    parser.add_argument("--skip-quant", action="store_true")
    args = parser.parse_args()

    ONNX_DIR.mkdir(parents=True, exist_ok=True)
    OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)

    if args.model != "all":
        if args.model == "segformer_extras":
            res = export_segformer_extras()
        else:
            res = export_single_model(args.model, skip_quant=args.skip_quant)
        out_part = OUTPUTS_DIR / f"export_part_{args.model}.json"
        out_part.write_text(json.dumps(res, indent=2), encoding="utf-8")
        return 0

    # Orquestador: cada modelo en subproceso limpio para evitar acumulación de RAM (5.7 GiB host)
    full_report = {"models": {}, "references": {}}
    for target in ("segformer_extras", *BUILDERS.keys()):
        cmd = [sys.executable, str(Path(__file__).resolve()), "--model", target]
        if args.skip_quant:
            cmd.append("--skip-quant")
        print(f"[RUN] Subproceso export -> {target}", flush=True)
        subprocess.run(cmd, check=True)
        part_path = OUTPUTS_DIR / f"export_part_{target}.json"
        part_data = json.loads(part_path.read_text(encoding="utf-8"))
        part_path.unlink(missing_ok=True)
        if target == "segformer_extras":
            full_report["references"] = part_data
        else:
            full_report["models"][target] = part_data

    ver_path = OUTPUTS_DIR / "export_verification.json"
    ver_path.write_text(json.dumps(full_report, indent=2), encoding="utf-8")
    print(f"[OK] Exportación y verificación completa guardada en {ver_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
