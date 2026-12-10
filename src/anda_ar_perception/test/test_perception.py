"""Pruebas unitarias para anda_ar_perception."""

import json
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np

from anda_ar_perception.model_registry import (
    BUILTIN_MODEL_SPECS,
    IMAGENET_MEAN,
    IMAGENET_STD,
    PADDLESEG_MEAN,
    PADDLESEG_STD,
    get_model_spec,
    list_model_ids,
    load_config_file,
    resolve_perception_config,
)
from anda_ar_perception.segmenter import (
    OnnxSemanticSegmenter,
    SegFormerSegmenter,
    aggregate_logits_to_superclass_probs,
    aggregate_logits_with_safety_probs,
    aggregate_logits_with_veto_probs,
    compute_class_ratios,
    probs_to_mask,
    render_segmentation_rgb,
)
from anda_ar_perception.taxonomy import (
    ADE20K_TO_ANDA_LUT,
    CLASS_COLORS_RGB,
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
    NUM_ADE20K_CLASSES,
    NUM_ANDA_CLASSES,
    SUPERCLASS_MATRIX,
)


def _find_ai_lab_onnx_dir() -> Path | None:
    for candidate in (
        Path("/ai-lab-onnx"),
        Path("/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx"),
    ):
        if candidate.is_dir():
            return candidate
    return None


class TestPerceptionTaxonomyAndSegmenter(unittest.TestCase):
    def test_ade20k_mapping_complete_and_safety_critical(self):
        self.assertEqual(ADE20K_TO_ANDA_LUT.shape, (NUM_ADE20K_CLASSES,))
        self.assertTrue(np.all((ADE20K_TO_ANDA_LUT >= 0) & (ADE20K_TO_ANDA_LUT < NUM_ANDA_CLASSES)))
        self.assertEqual(SUPERCLASS_MATRIX.shape, (NUM_ANDA_CLASSES, NUM_ADE20K_CLASSES))
        self.assertTrue(np.allclose(SUPERCLASS_MATRIX.sum(axis=0), 1.0))

        # Clases críticas para asistencia de la marcha:
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[3]), CLASS_FLOOR)     # floor
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[28]), CLASS_FLOOR)    # rug
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[0]), CLASS_WALL)      # wall
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[14]), CLASS_WALL)     # door
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[12]), CLASS_PERSON)   # person
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[15]), CLASS_OBSTACLE) # table
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[19]), CLASS_OBSTACLE) # chair
        # Escaleras deben ser obstáculo (riesgo de caída), no suelo:
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[53]), CLASS_OBSTACLE) # stairs
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[59]), CLASS_OBSTACLE) # stairway
        self.assertEqual(int(ADE20K_TO_ANDA_LUT[5]), CLASS_UNKNOWN)   # ceiling

    def test_builtin_model_specs_and_preprocessing(self):
        expected_ids = {
            "segformer_b0_int8",
            "segformer_b0_fp32",
            "topformer_small_int8_qdq",
            "topformer_small_fp32",
            "seaformer_tiny_fp32",
            "segnext_tiny_fp32",
        }
        self.assertEqual(set(list_model_ids()), expected_ids)

        for mid in expected_ids:
            spec = get_model_spec(mid)
            self.assertEqual(spec.postprocess_defaults.num_model_classes, 150)
            self.assertEqual(spec.postprocess_defaults.taxonomy, "ade20k_5class")
            self.assertEqual(spec.preprocess.color_order, "rgb")

        # SeaFormer usa normalización PaddleSeg 0.5/0.5; SegFormer y TopFormer usan ImageNet.
        sea = BUILTIN_MODEL_SPECS["seaformer_tiny_fp32"]
        self.assertEqual(sea.preprocess.normalization, "paddleseg")
        self.assertEqual(sea.preprocess.mean, PADDLESEG_MEAN)
        self.assertEqual(sea.preprocess.std, PADDLESEG_STD)

        for mid in ("segformer_b0_int8", "segformer_b0_fp32", "topformer_small_int8_qdq", "topformer_small_fp32", "segnext_tiny_fp32"):
            spec = BUILTIN_MODEL_SPECS[mid]
            self.assertEqual(spec.preprocess.normalization, "imagenet")
            self.assertEqual(spec.preprocess.mean, IMAGENET_MEAN)
            self.assertEqual(spec.preprocess.std, IMAGENET_STD)

    def test_superclass_aggregation_and_confidence_threshold(self):
        logits = np.full((NUM_ADE20K_CLASSES, 2, 2), -10.0, dtype=np.float32)
        logits[3, 0, 0] = 6.0
        logits[[0, 3, 12], 0, 1] = 1.0
        logits[15, 1, 0] = 3.0
        logits[19, 1, 0] = 3.0
        logits[0, 1, 1] = 6.0

        probs_5 = aggregate_logits_to_superclass_probs(logits)
        self.assertEqual(probs_5.shape, (NUM_ANDA_CLASSES, 2, 2))
        self.assertTrue(np.allclose(probs_5.sum(axis=0), 1.0, atol=1e-5))

        mask, mean_conf = probs_to_mask(probs_5, (2, 2), confidence_threshold=0.50)
        self.assertEqual(mask.dtype, np.uint8)
        self.assertEqual(int(mask[0, 0]), CLASS_FLOOR)
        self.assertEqual(int(mask[0, 1]), CLASS_UNKNOWN)
        self.assertEqual(int(mask[1, 0]), CLASS_OBSTACLE)
        self.assertEqual(int(mask[1, 1]), CLASS_WALL)
        self.assertGreater(mean_conf, 0.5)

        ratios = compute_class_ratios(mask)
        self.assertAlmostEqual(sum(ratios.values()), 1.0, places=3)

    def test_floor_confidence_threshold_asymmetric(self):
        # (0,0): floor=0.80 -> FLOOR
        # (0,1): floor=0.60, obstacle=0.40 -> rechazado por floor_thr=0.70 -> UNKNOWN
        # (1,0): obstacle=0.60, floor=0.40 -> sigue siendo OBSTACLE con conf_thr=0.50
        # (1,1): person=0.58, floor=0.42 -> sigue siendo PERSON con conf_thr=0.50
        probs_5 = np.zeros((NUM_ANDA_CLASSES, 2, 2), dtype=np.float32)
        probs_5[CLASS_FLOOR, 0, 0] = 0.80
        probs_5[CLASS_WALL, 0, 0] = 0.20

        probs_5[CLASS_FLOOR, 0, 1] = 0.60
        probs_5[CLASS_OBSTACLE, 0, 1] = 0.40

        probs_5[CLASS_OBSTACLE, 1, 0] = 0.60
        probs_5[CLASS_FLOOR, 1, 0] = 0.40

        probs_5[CLASS_PERSON, 1, 1] = 0.58
        probs_5[CLASS_FLOOR, 1, 1] = 0.42

        mask, _ = probs_to_mask(
            probs_5,
            (2, 2),
            confidence_threshold=0.50,
            floor_confidence_threshold=0.70,
        )
        self.assertEqual(int(mask[0, 0]), CLASS_FLOOR)
        self.assertEqual(int(mask[0, 1]), CLASS_UNKNOWN)
        self.assertEqual(int(mask[1, 0]), CLASS_OBSTACLE)
        self.assertEqual(int(mask[1, 1]), CLASS_PERSON)

    def test_config_resolution_precedence_and_validation(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            dummy_onnx = tmp / "topformer_small_320x256_int8_qdq.onnx"
            dummy_onnx.write_bytes(b"dummy")
            dummy_256 = tmp / "topformer_small_256x192_int8_qdq.onnx"
            dummy_256.write_bytes(b"dummy")

            cfg_yaml = tmp / "cfg.yaml"
            cfg_yaml.write_text(
                "\n".join(
                    [
                        "schema_version: 1",
                        "model_id: topformer_small_int8_qdq",
                        "input_width: 320",
                        "input_height: 256",
                        "intra_op_threads: 3",
                        "target_fps: 12.0",
                        "postprocess:",
                        "  confidence_threshold: 0.55",
                        "  floor_confidence_threshold: 0.65",
                        "  temporal_alpha: 0.2",
                    ]
                ),
                encoding="utf-8",
            )
            loaded = load_config_file(cfg_yaml)
            self.assertEqual(loaded["model_id"], "topformer_small_int8_qdq")

            # Preset < config file
            cfg1 = resolve_perception_config(config_file=cfg_yaml, models_dir=str(tmp))
            self.assertEqual(cfg1.spec.model_id, "topformer_small_int8_qdq")
            self.assertEqual(cfg1.model_path, dummy_onnx)
            self.assertEqual((cfg1.input_width, cfg1.input_height), (320, 256))
            self.assertEqual(cfg1.intra_op_threads, 3)
            self.assertEqual(cfg1.target_fps, 12.0)
            self.assertAlmostEqual(cfg1.postprocess.confidence_threshold, 0.55)
            self.assertAlmostEqual(cfg1.postprocess.floor_confidence_threshold, 0.65)
            self.assertAlmostEqual(cfg1.postprocess.temporal_alpha, 0.2)

            # Config file < explicit overrides
            cfg2 = resolve_perception_config(
                config_file=cfg_yaml,
                models_dir=str(tmp),
                input_width=256,
                input_height=192,
                intra_op_threads=1,
                confidence_threshold=0.60,
                floor_confidence_threshold=0.75,
            )
            self.assertEqual(cfg2.model_path, dummy_256)
            self.assertEqual(cfg2.intra_op_threads, 1)
            self.assertAlmostEqual(cfg2.postprocess.confidence_threshold, 0.60)
            self.assertAlmostEqual(cfg2.postprocess.floor_confidence_threshold, 0.75)

            # Rechazar claves desconocidas, schema_version inválido y cabezas reducidas
            bad_cfg = tmp / "bad.json"
            bad_cfg.write_text(json.dumps({"schema_version": 1, "unknown_key": True}), encoding="utf-8")
            with self.assertRaises(ValueError):
                load_config_file(bad_cfg)

            bad_heads = tmp / "bad_heads.json"
            bad_heads.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "model_id": "topformer_small_int8_qdq",
                        "postprocess": {"num_model_classes": 5},
                    }
                ),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                resolve_perception_config(config_file=bad_heads, models_dir=str(tmp))

            with self.assertRaises(ValueError):
                resolve_perception_config(
                    model_id="topformer_small_int8_qdq",
                    input_width=512,
                    input_height=512,
                    models_dir=str(tmp),
                )

    def test_render_colors_and_visual_mirror(self):
        frame = np.zeros((120, 160, 3), dtype=np.uint8)
        mask = np.zeros((120, 160), dtype=np.uint8)
        mask[:, :80] = CLASS_FLOOR
        mask[:, 80:] = CLASS_PERSON

        vis = render_segmentation_rgb(
            frame_rgb=frame,
            mask=mask,
            overlay_alpha=1.0,
            mirror=False,
            show_legend=False,
            show_hud=False,
        )
        self.assertTrue(np.array_equal(vis[60, 20], CLASS_COLORS_RGB[CLASS_FLOOR]))
        self.assertTrue(np.array_equal(vis[60, 120], CLASS_COLORS_RGB[CLASS_PERSON]))

        vis_mirrored = render_segmentation_rgb(
            frame_rgb=frame,
            mask=mask,
            overlay_alpha=1.0,
            mirror=True,
            show_legend=False,
            show_hud=False,
        )
        self.assertTrue(np.array_equal(vis_mirrored[60, 20], CLASS_COLORS_RGB[CLASS_PERSON]))
        self.assertTrue(np.array_equal(vis_mirrored[60, 120], CLASS_COLORS_RGB[CLASS_FLOOR]))

    def test_real_onnx_inference_if_present(self):
        model_path = Path("/workspace/models/segformer-b0-ade20k-int8.onnx")
        if not model_path.is_file():
            self.skipTest(f"Modelo no presente en {model_path}")

        seg = SegFormerSegmenter(model_path, input_width=256, input_height=192, intra_op_threads=2)
        dummy = np.full((480, 640, 3), 128, dtype=np.uint8)
        res = seg.segment(dummy, confidence_threshold=0.50, temporal_alpha=0.2)
        self.assertEqual(res.mask.shape, (480, 640))
        self.assertEqual(res.mask.dtype, np.uint8)
        self.assertTrue(np.all((res.mask >= 0) & (res.mask < NUM_ANDA_CLASSES)))
        self.assertGreater(res.inference_ms, 0.0)

    def test_real_five_models_and_contract_checks_if_ai_lab_mounted(self):
        onnx_dir = _find_ai_lab_onnx_dir()
        if onnx_dir is None:
            self.skipTest("Directorio de AI Lab ONNX no montado en el entorno actual")

        dummy = np.full((480, 640, 3), 128, dtype=np.uint8)
        for model_id in list_model_ids():
            cfg = resolve_perception_config(model_id=model_id, models_dir=str(onnx_dir), intra_op_threads=2)
            seg = OnnxSemanticSegmenter(config=cfg)
            res = seg.segment(dummy)
            self.assertEqual(res.mask.shape, (480, 640))
            self.assertEqual(res.model_id, model_id)
            self.assertTrue(np.all((res.mask >= 0) & (res.mask < NUM_ANDA_CLASSES)))

        # Verificar que SeaFormer produce normalización [-1, 1] sobre 0/255 y ImageNet distinta
        sea_cfg = resolve_perception_config(model_id="seaformer_tiny_fp32", models_dir=str(onnx_dir))
        sea_seg = OnnxSemanticSegmenter(config=sea_cfg)
        tensor_zero = sea_seg.preprocess(np.zeros((256, 320, 3), dtype=np.uint8))
        tensor_max = sea_seg.preprocess(np.full((256, 320, 3), 255, dtype=np.uint8))
        self.assertTrue(np.allclose(tensor_zero, -1.0, atol=1e-5))
        self.assertTrue(np.allclose(tensor_max, 1.0, atol=1e-5))

        # Verificar rechazo de resolución estática incorrecta en ONNX real
        bad_static = onnx_dir / "topformer_small_320x256_int8_qdq.onnx"
        if bad_static.is_file():
            with self.assertRaises(ValueError):
                OnnxSemanticSegmenter(bad_static, input_width=256, input_height=192, intra_op_threads=2)

        # Verificar rechazo de cabeza reducida k5 si está presente
        k5_model = onnx_dir / "topformer_small_320x256_k5_int8_qdq.onnx"
        if k5_model.is_file():
            with self.assertRaises(ValueError):
                OnnxSemanticSegmenter(k5_model, input_width=320, input_height=256, intra_op_threads=2)

    def test_probs_to_mask_fast_path_agreement(self):
        logits = np.full((NUM_ADE20K_CLASSES, 48, 64), -6.0, dtype=np.float32)
        logits[0, :20, :] = 3.5          # pared
        logits[3, 20:, :] = 3.5          # suelo
        logits[15, 22:36, 22:42] = 4.2   # obstáculo
        probs_5 = aggregate_logits_to_superclass_probs(logits)

        mask_full, conf_full = probs_to_mask(probs_5, (640, 480), confidence_threshold=0.50, max_prob_size=(640, 480))
        mask_fast, conf_fast = probs_to_mask(probs_5, (640, 480), confidence_threshold=0.50)
        agreement = float(np.mean(mask_full == mask_fast))
        self.assertGreater(agreement, 0.98)
        self.assertLess(abs(conf_full - conf_fast), 0.01)

    def test_water_elevated_and_darkness_vetoes(self):
        logits = np.full((NUM_ADE20K_CLASSES, 4, 4), -10.0, dtype=np.float32)
        # Suelo limpio en fila 0
        logits[3, 0, :] = 6.0
        # Agua mezclada con floor en fila 1 (P(water) >= 0.24 -> veto a UNKNOWN)
        logits[3, 1, :] = 3.5
        logits[21, 1, :] = 2.8
        # Mesa mezclada con floor en fila 2 (P(table) >= 0.22 -> veto a OBSTACLE)
        logits[3, 2, :] = 4.0
        logits[15, 2, :] = 3.2
        # Suelo en fila 3, oscuridad extrema en (3, 0..1) y arena/agua turbia en (3, 3) -> UNKNOWN
        logits[3, 3, :] = 6.0
        logits[21, 3, 2] = 1.5
        logits[46, 3, 3] = 5.5
        logits[3, 3, 3] = 3.0

        probs_5, water_p, elev_p, sand_p, sand_earth_p, rock_p = aggregate_logits_with_safety_probs(logits)
        luma = np.full((4, 4), 120, dtype=np.uint8)
        luma[3, :2] = 6

        mask, _ = probs_to_mask(
            probs_5,
            (4, 4),
            confidence_threshold=0.50,
            water_probs=water_p,
            elevated_probs=elev_p,
            frame_luma_u8=luma,
            sand_probs=sand_p,
            sand_earth_probs=sand_earth_p,
            rock_mtn_probs=rock_p,
        )
        self.assertTrue(np.all(mask[0, :] == CLASS_FLOOR))
        self.assertTrue(np.all(mask[1, :] == CLASS_UNKNOWN))
        self.assertTrue(np.all(mask[2, :] == CLASS_OBSTACLE))
        self.assertEqual(int(mask[3, 0]), CLASS_UNKNOWN)
        self.assertEqual(int(mask[3, 2]), CLASS_FLOOR)
        self.assertEqual(int(mask[3, 3]), CLASS_UNKNOWN)

    def test_dynamic_model_adapts_portrait_input_size(self):
        repo_root = Path(__file__).resolve().parents[3]
        seg_int8 = repo_root / "models" / "segformer-b0-ade20k-int8.onnx"
        if not seg_int8.is_file():
            self.skipTest("Modelo segformer-b0-ade20k-int8.onnx no encontrado.")
        segmenter = OnnxSemanticSegmenter(model_path=seg_int8, input_width=256, input_height=192, intra_op_threads=2)
        portrait_rgb = np.full((640, 360, 3), 180, dtype=np.uint8)
        res = segmenter.segment(portrait_rgb)
        self.assertEqual(res.mask.shape, (640, 360))
        self.assertEqual((res.input_width, res.input_height), (192, 256))

    def test_segnext_preset_resolution(self):
        repo_root = Path(__file__).resolve().parents[3]
        preset = repo_root / "config" / "perception" / "segnext_tiny_fp32_256x192.yaml"
        if not preset.is_file():
            self.skipTest("Preset segnext_tiny_fp32_256x192.yaml no encontrado.")
        with tempfile.TemporaryDirectory() as tmp_dir:
            tmp = Path(tmp_dir)
            (tmp / "segnext_tiny_256x192_fp32.onnx").write_bytes(b"dummy")
            cfg = resolve_perception_config(config_file=preset, models_dir=str(tmp))
            self.assertEqual(cfg.spec.model_id, "segnext_tiny_fp32")
            self.assertEqual((cfg.input_width, cfg.input_height), (256, 192))
            self.assertEqual(cfg.target_fps, 0.0)
            self.assertEqual(cfg.preprocess.normalization, "imagenet")


if __name__ == "__main__":
    unittest.main()
