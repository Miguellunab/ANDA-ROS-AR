"""Registro central de modelos, fuentes, licencias y resoluciones de ANDA AI Lab."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List

AI_LAB_ROOT = Path(__file__).resolve().parent
DATA_DIR = AI_LAB_ROOT / "data"
WEIGHTS_DIR = AI_LAB_ROOT / "weights"
ONNX_DIR = AI_LAB_ROOT / "onnx"
CACHE_DIR = AI_LAB_ROOT / "cache"
OUTPUTS_DIR = AI_LAB_ROOT / "outputs"
FIGURES_DIR = OUTPUTS_DIR / "figures"

TARGET_RESOLUTIONS = [
    (256, 192),
    (320, 256),
    (384, 288),
]

# Preprocesamiento estándar RGB ImageNet usado en ADE20K (0..255 -> float32 normalized)
IMAGENET_MEAN = (0.485, 0.456, 0.406)
IMAGENET_STD = (0.229, 0.224, 0.225)

# SegNeXt en MMSegmentation usa mean/std 0..255 en RGB (bgr_to_rgb=True)
MMSEG_MEAN_255 = (123.675, 116.28, 103.53)
MMSEG_STD_255 = (58.395, 57.12, 57.375)

# PaddleSeg usa RGB con mean=0.5, std=0.5 (verificar por modelo en config)
PADDLESEG_MEAN = (0.5, 0.5, 0.5)
PADDLESEG_STD = (0.5, 0.5, 0.5)

MODELS_CATALOG: Dict[str, dict] = {
    "segformer_b0": {
        "display_name": "SegFormer-B0 (Referencia)",
        "family": "Transformer jerárquico + MLP",
        "params_m": 3.75,
        "gflops_512": 8.4,
        "ade20k_miou_512": 37.4,
        "upstream_repo": "nvidia/segformer-b0-finetuned-ade-512-512",
        "export_repo": "Xenova/segformer-b0-finetuned-ade-512-512",
        "code_license": "Apache-2.0 (HuggingFace Transformers)",
        "weights_license": "NVIDIA Source Code License for SegFormer (NO comercial)",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "ROJO",
        "mean": IMAGENET_MEAN,
        "std": IMAGENET_STD,
        "fp32_url": "https://huggingface.co/Xenova/segformer-b0-finetuned-ade-512-512/resolve/d3e5499fa8701ff0453ca940a8dfeae39b2f1504/onnx/model.onnx",
        "fp32_sha256": "3e5c18a4be395f16646438d54c42377ddc202edfa33d5eced0c9506de75c44c2",
        "int8_url": "https://huggingface.co/Xenova/segformer-b0-finetuned-ade-512-512/resolve/d3e5499fa8701ff0453ca940a8dfeae39b2f1504/onnx/model_quantized.onnx",
        "int8_sha256": "9a98d6daf3d926869ab8cc4c2ed7374a2bc23b889bb7ca3b0915d15e3c4756bb",
    },
    "segformer_b1": {
        "display_name": "SegFormer-B1 (Ancla misma familia)",
        "family": "Transformer jerárquico + MLP",
        "params_m": 13.7,
        "gflops_512": 15.9,
        "ade20k_miou_512": 42.2,
        "upstream_repo": "nvidia/segformer-b1-finetuned-ade-512-512",
        "export_repo": "Xenova/segformer-b1-finetuned-ade-512-512",
        "code_license": "Apache-2.0 (HuggingFace Transformers)",
        "weights_license": "NVIDIA Source Code License for SegFormer (NO comercial)",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "ROJO",
        "mean": IMAGENET_MEAN,
        "std": IMAGENET_STD,
        "int8_url": "https://huggingface.co/Xenova/segformer-b1-finetuned-ade-512-512/resolve/main/onnx/model_quantized.onnx",
    },
    "efficientvit_b1": {
        "display_name": "EfficientViT-Seg-B1",
        "family": "CNN + Linear Attention ViT",
        "params_m": 4.8,
        "gflops_512": 3.1,
        "ade20k_miou_512": 42.84,
        "upstream_repo": "mit-han-lab/efficientvit",
        "export_repo": "han-cai/efficientvit-seg",
        "code_license": "Apache-2.0",
        "weights_license": "Apache-2.0 (han-cai/efficientvit-seg)",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "AMARILLO",
        "mean": IMAGENET_MEAN,
        "std": IMAGENET_STD,
        "weight_url": "https://huggingface.co/han-cai/efficientvit-seg/resolve/main/efficientvit_seg_b1_ade20k.pt",
        "weight_filename": "efficientvit_seg_b1_ade20k.pt",
    },
    "topformer_small": {
        "display_name": "TopFormer-Small",
        "family": "Mobile CNN + Token Pyramid Transformer (ARM)",
        "params_m": 3.1,
        "gflops_512": 1.2,
        "ade20k_miou_512": 35.6,
        "upstream_repo": "hustvl/TopFormer (via PaddleSeg)",
        "export_repo": "PaddlePaddle/PaddleSeg",
        "code_license": "Apache-2.0",
        "weights_license": "Apache-2.0",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "AMARILLO",
        "mean": PADDLESEG_MEAN,
        "std": PADDLESEG_STD,
        "weight_url": "https://paddleseg.bj.bcebos.com/dygraph/ade20k/topformer_small_ade20k_512x512_160k/model.pdparams",
        "weight_filename": "topformer_small_ade20k.pdparams",
    },
    "segnext_tiny": {
        "display_name": "SegNeXt MSCAN-Tiny",
        "family": "Conv Multi-Scale Attention + LightHam",
        "params_m": 4.3,
        "gflops_512": 6.6,
        "ade20k_miou_512": 41.5,
        "upstream_repo": "Visual-Attention-Network/SegNeXt (via MMSegmentation)",
        "export_repo": "open-mmlab/mmsegmentation",
        "code_license": "Apache-2.0",
        "weights_license": "Apache-2.0 con nota upstream 'contact authors for commercial use'",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "AMARILLO",
        "mean": IMAGENET_MEAN,
        "std": IMAGENET_STD,
        "weight_url": "https://download.openmmlab.com/mmsegmentation/v0.5/segnext/segnext_mscan-t_1x16_512x512_adamw_160k_ade20k/segnext_mscan-t_1x16_512x512_adamw_160k_ade20k_20230210_140244-05bd8466.pth",
        "weight_filename": "segnext_mscan_t_ade20k.pth",
    },
    "seaformer_tiny": {
        "display_name": "SeaFormer-Tiny",
        "family": "Squeeze-Enhanced Axial Transformer (ARM)",
        "params_m": 1.7,
        "gflops_512": 0.6,
        "ade20k_miou_512": 34.58,
        "upstream_repo": "fudan-zvg/SeaFormer (via PaddleSeg)",
        "export_repo": "PaddlePaddle/PaddleSeg",
        "code_license": "Apache-2.0 (PaddleSeg); sin archivo LICENSE en repo original",
        "weights_license": "Apache-2.0 en PaddleSeg; origen sin licencia explícita",
        "dataset_license": "ADE20K (MIT CSAIL / investigación y evaluación)",
        "commercial_status": "AMARILLO-RIESGO",
        "mean": PADDLESEG_MEAN,
        "std": PADDLESEG_STD,
        "weight_url": "https://bj.bcebos.com/paddleseg/dygraph/ade20k/seaformer_tiny_ade20k_512x512_160k/model.pdparams",
        "weight_filename": "seaformer_tiny_ade20k.pdparams",
    },
}


def get_model_names() -> List[str]:
    return list(MODELS_CATALOG.keys())
