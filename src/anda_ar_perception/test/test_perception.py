"""Pruebas unitarias para anda_ar_perception."""

from pathlib import Path
import unittest

import numpy as np

from anda_ar_perception.segmenter import (
    SegFormerSegmenter,
    aggregate_logits_to_superclass_probs,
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

    def test_superclass_aggregation_and_confidence_threshold(self):
        # Construimos logits [150, 2, 2]:
        # (0,0): piso claro (3: floor)
        # (0,1): ambigüedad entre floor (3), wall (0) y person (12) -> ~0.33 cada una (< 0.50) -> gris (0)
        # (1,0): dos muebles suman prob > 0.50 (15: table + 19: chair) -> obstáculo (3)
        # (1,1): pared clara (0: wall)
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

    def test_probs_to_mask_fast_path_agreement(self):
        # Logits estructurados (pared arriba, obstáculo central, suelo abajo) con borde suavizado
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


if __name__ == "__main__":
    unittest.main()
